//! The special cases among the intersections of two surfaces in closed form, for the positions the families of the
//! common axis and the parallel direction leave:
//!
//! | Pair | Position | Result |
//! |---|---|---|
//! | plane × cylinder | oblique to the axis | an ellipse: centre where the axis meets the plane, the minor semi-axis the radius along axis × normal, the major the radius over the cosine of the angle between axis and normal |
//! | plane × cone | oblique, not through the apex | an ellipse where the plane meets every generator of the half cone (by Dandelin's spheres in the plane of symmetry); a parabola or a hyperbola traced from its vertex, which the closed form gives, without a search for start points |
//! | plane × cone | through the apex | none, one (`Tangential`) or two generators, ending at the apex in a point `Junction`; or only the apex, `Touching` |
//! | plane × torus | the axis in the plane | the two circles of the tube rotated into the plane (about the axis moved into it, within the tolerance), lines of constant u; on a spindle torus the arcs end at its points on the axis in points `Junction` |
//! | cone × cone | apices within the tolerance of each other | the common generators: directions at the half angle of each cone from its axis, none, one (`Tangential`) or two, lines from the apex of the first cone, ending there in a point `Junction`; each states how far it runs from the generators of both cones |
//! | cone × cone, cone × cylinder | axes crossing in O, a sphere about O touching both from inside | a point p of a cone lies from its circle of touch, along its generator, by the distance L(p) that the tangents from p to the sphere have, linear in p; the tangents have one length, so L₁(p) = ±L₂(p): two planes, in each the section of the cone (plane × cone), which cross where both circles of touch cross. Where the circles touch, one plane touches both surfaces along a common generator (`Tangential`), and the other section crosses it there. Each is split at those points `Junction` |
//! | cylinder × cylinder | equal radii, axes crossing in O | every common point has equal distances from both axes, so lies in one of the planes (p − O) · (d₁ ∓ d₂) = 0: two ellipses (plane × cylinder each), crossing at O ± r · (d₁ × d₂) / \|d₁ × d₂\| where the cylinders touch; there each is split, the four arcs ending in two points `Junction` |
//!
//! Lines and circles have exact curves in the parameter planes (generators and circles of the tube are parameter
//! lines); an ellipse on a cylinder or a cone has a fitted one.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_geometry::{
    Circle, Cone, Curve, CurveEval, Cylinder, DomainLimit, Ellipse, Frame, Line, Line2, PCurve, PCurveEval, Plane,
    Surface, SurfaceEval, Torus,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, Placement, Range, Vec2, Vec3, atan2, classify,
    compare_exact, compare_parameters, compare_with_tolerance, larger_exact, larger_tolerance, sin_cos, sqrt,
};

use crate::create::{in_plane, on_plane};
use crate::curve_distance::project;
use crate::surface_lift::{Lift, Lifted, Pair, Stop, emit};
use crate::surface_surface::{Geometry, Unclosed};
use crate::surface_traced::traced_from;
use crate::{Contact, Hints, IntersectionPoint, PointKind, SearchRegion};

/// The special case of the pair, see the module; empty if its position is none of them. Every unordered pair once, the
/// reverse order swapped.
///
/// # Errors
/// [`Unclosed::Traced`] where a curve does not lie in a plane within the linear resolution, which its exact curve
/// there needs ([`crate::create::in_plane`]);
/// [`Unclosed::Failed`] if a fit or the tracing of a conic fails.
pub(crate) fn special(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<Option<Geometry>, Unclosed> {
    let pair = Pair { a, b, region, tol };
    match (a, b) {
        (Surface::Plane(p), Surface::Cylinder(c)) => plane_cylinder(pair, p, c, tol),
        (Surface::Plane(p), Surface::Cone(k)) => plane_cone(pair, p, k, hints, tol),
        (Surface::Plane(p), Surface::Torus(t)) => plane_torus(pair, p, t, tol),
        (Surface::Cylinder(x), Surface::Cylinder(y)) => cylinders(pair, x, y, tol),
        (Surface::Cone(x), Surface::Cone(y)) => match cones(pair, x, y, tol)? {
            Some(geometry) => Ok(Some(geometry)),
            None => about_one_sphere(pair, x),
        },
        (Surface::Cone(x), Surface::Cylinder(_)) => about_one_sphere(pair, x),
        (Surface::Cylinder(_) | Surface::Cone(_) | Surface::Torus(_), Surface::Plane(_))
        | (Surface::Cylinder(_), Surface::Cone(_)) => {
            Ok(special(b, a, &region.swapped(), hints, tol)?.map(Geometry::swapped))
        }
        _ => Ok(None),
    }
}

/// The size of the search region, for the rules of directions.
fn size(region: &SearchRegion) -> f64 {
    region.space.diagonal()
}

/// The ellipse in which `plane` cuts `cylinder` obliquely; empty where the plane runs along the axis (the family of the
/// parallel direction, its normal perpendicular to the axis within the angular resolution) or across it (the common
/// axis).
fn ellipse_of(plane: &Plane, cylinder: &Cylinder) -> Option<Ellipse> {
    let (n, f) = (plane.frame().z(), cylinder.frame());
    let z = f.z();
    let cos = n.dot(z);
    let minor = z.cross(n).normalized()?;
    // The cosine of the angle between the unit normal and the axis against the angular resolution: within it the plane
    // runs along the axis, and there is no ellipse.
    match classify(cos, ANGULAR_RESOLUTION) {
        Comparison::Within => return None,
        Comparison::Less | Comparison::Greater => {}
    }
    let centre = f.origin() + z * ((plane.frame().origin() - f.origin()).dot(n) / cos);
    let major = n.cross(minor);
    let r = cylinder.radius();
    Some(Ellipse::new(
        Frame::from_axes(centre, major, minor, major.cross(minor)),
        r / cos.abs(),
        r,
    ))
}

/// The lifts of a closed curve on a plane (exact) and on a curved surface (`curved`), with the bound of the distance
/// by which the lift on the plane moves its points ([`on_plane`]).
///
/// # Errors
/// [`Unclosed::Traced`] where the curve does not lie in the plane within the linear resolution
/// ([`crate::create::in_plane`]).
fn on_plane_and(curve: &Curve, plane: &Plane, curved: Lift) -> Result<([Lift; 2], f64), Unclosed> {
    let Some((pcurve, shift)) = in_plane(curve, plane, 0.0, TAU) else {
        return Err(Unclosed::Traced);
    };
    Ok(([Lift::Exact(pcurve), curved], shift))
}

/// A plane oblique to the axis of a cylinder: the ellipse, closed.
fn plane_cylinder(pair: Pair<'_>, plane: &Plane, cylinder: &Cylinder, tol: f64) -> Result<Option<Geometry>, Unclosed> {
    let (n, z) = (plane.frame().z(), cylinder.frame().z());
    let s = size(pair.region);
    if n.is_perpendicular_within(z, s, tol) || n.is_parallel_within(z, s, tol) {
        return Ok(None);
    }
    let Some(ellipse) = ellipse_of(plane, cylinder) else {
        return Ok(None);
    };
    let curve = Curve::Ellipse(ellipse);
    let ([la, lb], shift) = on_plane_and(&curve, plane, Lift::on_cylinder(&curve, cylinder))?;
    let mut geometry = Geometry::default();
    if curve.bounding_box(0.0, TAU).intersects(&pair.region.space) {
        let lifted = Lifted {
            curve: &curve,
            range: (0.0, TAU, true),
            lifts: [&la, &lb],
            stops: &[],
            contact: Contact::Transversal,
            deviation: larger_tolerance(LINEAR_RESOLUTION, shift),
        };
        emit(pair, &lifted, &mut geometry)?;
    }
    Ok(Some(geometry))
}

/// The lift of `line` onto `cone` along a generator, over the parameters from 0 to `reach`: the line of constant u at
/// the azimuth of its direction about the axis (0 for a direction along the axis), from v at the apex, and the largest
/// distance of the line from that generator at the same parameter. The line and the generator are both affine in the
/// parameter, so their distance is convex and largest at an end of the range: at 0 the distance of the start of the
/// line from the apex, at `reach` that of the two after their directions have run apart over it. For a line from the
/// apex along a generator both vanish up to the rounding; any other line is told how far it runs from the generator.
///
/// # Cost
/// Two evaluations of the cone.
fn along_generator(cone: &Cone, line: &Line, reach: f64) -> (Lift, f64) {
    let u = cone.frame().local_vector(line.direction()).azimuth();
    let v = cone.apex_v();
    let apart = |t: f64| line.eval(t).dist(cone.eval(u, v + t));
    let lift = Lift::Exact(PCurve::Line2(Line2::new(Vec2::new(u, v), Vec2::Y)));
    (lift, larger_tolerance(apart(0.0), apart(reach)))
}

/// The generators of a cone in the directions `ds` from its apex, each a line from the apex (shared as the point
/// `apex`) along the generator: on the cone the line of constant u from v at the apex, on `other` the curve of `lift`.
/// A direction decided as a touch within a tolerance misses the cone by a small angle; the deviation of its line
/// states how far it runs from its generator over its reach ([`along_generator`]), and from `other` what the lift
/// there gives.
fn generators(
    pair: Pair<'_>,
    cone_is_a: bool,
    cone: &Cone,
    ds: &[Vec3],
    other: impl Fn(&Curve, f64) -> Result<(Lift, f64), Unclosed>,
    contact: Contact,
    geometry: &mut Geometry,
) -> Result<(), Unclosed> {
    let top = cone.apex();
    let point = geometry.points.len();
    geometry.points.push(IntersectionPoint {
        position: top,
        uv_a: Vec2::ZERO,
        uv_b: Vec2::ZERO,
        kind: match ds.len() {
            0 => PointKind::Touching,
            1 => PointKind::Boundary(Some(DomainLimit::Pole)),
            _ => PointKind::Junction,
        },
        hint: None,
    });
    let reach = pair.region.space.diagonal() + pair.region.space.center().dist(top);
    for &d in ds {
        let line = Line::new(top, d);
        let (on_cone, own) = along_generator(cone, &line, reach);
        let line = Curve::Line(line);
        let (on_other, shift) = other(&line, reach)?;
        let lifts = if cone_is_a {
            [&on_cone, &on_other]
        } else {
            [&on_other, &on_cone]
        };
        let lifted = Lifted {
            curve: &line,
            range: (0.0, reach, false),
            lifts,
            stops: &[Stop::Shared(0.0, point)],
            contact,
            deviation: larger_tolerance(own, shift),
        };
        emit(pair, &lifted, geometry)?;
    }
    // The apex in both parameter planes: the first branch from it knows them.
    if let Some(first) = geometry.branches.iter().find(|r| r.ends[0] == Some(point)) {
        geometry.points[point].uv_a = first.pcurve_a.eval(first.t0);
        geometry.points[point].uv_b = first.pcurve_b.eval(first.t0);
    } else {
        let p = &mut geometry.points[point];
        p.uv_a = crate::surface_distance::project(pair.a, top, pair.region.uv_a).0;
        p.uv_b = crate::surface_distance::project(pair.b, top, pair.region.uv_b).0;
    }
    Ok(())
}

/// The unit directions d with d · z₁ = c₁ and d · z₂ = c₂ (unit z₁, z₂ not parallel): the circles of two cones of
/// directions on the unit sphere, met in none, one (touching within `slack`, a bound on 1 − |b|² for the direction b
/// between the two, the square of the sine of half the angle between them) or two directions.
fn common_directions(z1: Vec3, c1: f64, z2: Vec3, c2: f64, slack: f64) -> (Vec<Vec3>, Contact) {
    let c = z1.dot(z2);
    let det = 1.0 - c * c;
    let (l1, l2) = ((c1 - c * c2) / det, (c2 - c * c1) / det);
    let base = z1 * l1 + z2 * l2;
    let across = z1.cross(z2);
    let rest = 1.0 - base.dot(base);
    match classify(rest, slack) {
        Comparison::Less => (Vec::new(), Contact::Transversal),
        // Within the slack the circles touch: one direction, between the two they would give.
        Comparison::Within => {
            let d = base.normalized().expect("a direction of length near one");
            (vec![d], Contact::Tangential)
        }
        Comparison::Greater => {
            let m = sqrt(rest / across.dot(across));
            (vec![base + across * m, base - across * m], Contact::Transversal)
        }
    }
}

/// A plane against a cone: through the apex the generators, otherwise the ellipse where it meets every generator of
/// the half cone, a parabola or a hyperbola traced from its vertex; empty where the plane is perpendicular to the axis
/// (the common axis).
fn plane_cone(
    pair: Pair<'_>,
    plane: &Plane,
    cone: &Cone,
    hints: &Hints,
    tol: f64,
) -> Result<Option<Geometry>, Unclosed> {
    let (n, z) = (plane.frame().z(), cone.frame().z());
    let s = size(pair.region);
    if n.is_parallel_within(z, s, tol) {
        return Ok(None);
    }
    let top = cone.apex();
    let (sin, cos) = sin_cos(cone.half_angle());
    let mut geometry = Geometry::default();
    // The distance of the apex from the plane against the tolerance: within it the plane runs through the apex.
    let through_apex = match classify((top - plane.frame().origin()).dot(n), tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    if through_apex {
        // Through the apex: the generators in the plane, at the half angle from the axis. Two generators at ±θ from
        // the one between them leave 1 − |base|² = sin²α · θ² to `common_directions`, and the plane then misses the
        // plane tangent along the middle one by the angle φ = θ² · sin α · cos α / 2, so lies off the cone by φ · L
        // at the distance L from the apex. By the rule for directions it touches the cone if φ times the size of the
        // region is at most the tolerance: a slack of 2 · tan α · tol / size. On a flat cone the plane hugs it over a
        // wide strip: a cone of 84° touched by a plane 2·10⁻⁹ off was cut in two generators 0.005 apart, both lines
        // within the tolerance of the touch, which split the face of the plane into a sliver.
        let slack = 2.0 * (sin / cos) * tol / s;
        let (ds, contact) = common_directions(z, cos, n, 0.0, slack);
        let lift = |curve: &Curve, reach: f64| -> Result<(Lift, f64), Unclosed> {
            let Some((pcurve, shift)) = in_plane(curve, plane, 0.0, reach) else {
                return Err(Unclosed::Traced);
            };
            Ok((Lift::Exact(pcurve), shift))
        };
        generators(pair, false, cone, &ds, lift, contact, &mut geometry)?;
        return Ok(Some(geometry));
    }
    // Where the plane meets the axis, q along z from the apex, and the steepest direction in the plane.
    let along = n.dot(z);
    let steepest = (z - n * along)
        .normalized()
        .expect("the plane is not perpendicular to the axis");
    // The plane closes around the cone (an ellipse) where the angle of its normal to the axis is smaller than that of
    // the normal of a plane along a generator: |n · z| above sin α, by the rule for directions over the size of the
    // region. Within it the plane runs along a generator, a parabola by the rule, and a plane perpendicular to the
    // axis direction is a hyperbola: both are traced from the vertex, the general way of the conics.
    let opening = match classify((along.abs() - sin) * s, tol) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    };
    if opening && !n.is_perpendicular_within(z, s, tol) {
        let q = (plane.frame().origin() - top).dot(n) / along;
        if compare_exact(
            q,
            0.0,
            "the place of the plane on the axis, the distance of the apex from it (beyond the tolerance) over n · z: its \
             sign is far from the rounding",
        ) != Ordering::Greater
        {
            // The ellipse lies on the other half of the cone, which is not part of the surface.
            return Ok(Some(geometry));
        }
        let Some(ellipse) = cone_ellipse(top, z, sin, cos, top + z * q, steepest, n) else {
            return Ok(None);
        };
        let curve = Curve::Ellipse(ellipse);
        let ([la, lb], shift) = on_plane_and(&curve, plane, Lift::Fitted)?;
        if curve.bounding_box(0.0, TAU).intersects(&pair.region.space) {
            let lifted = Lifted {
                curve: &curve,
                range: (0.0, TAU, true),
                lifts: [&la, &lb],
                stops: &[],
                contact: Contact::Transversal,
                deviation: larger_tolerance(LINEAR_RESOLUTION, shift),
            };
            emit(pair, &lifted, &mut geometry)?;
        }
        return Ok(Some(geometry));
    }
    // A parabola or a hyperbola: traced from its vertex, the point of the plane of symmetry (through the axis and the
    // normal of the plane) on the half cone nearest to the apex, where a generator in it meets the plane.
    let w = (n - z * along).normalized();
    let vertices: Vec<Vec3> = [1.0, -1.0]
        .into_iter()
        .filter_map(|sign| {
            let w = w? * sign;
            let generator = z * cos + w * sin;
            // A generator along the plane meets it at no point: the one of a parabola that runs off to infinity, whose
            // other generator holds its vertex.
            if generator.is_perpendicular_within(n, s, tol) {
                return None;
            }
            // top + λ · generator in the plane: (top + λ g − p0) · n = 0.
            let lambda = (plane.frame().origin() - top).dot(n) / generator.dot(n);
            // The distance of the apex from the plane is beyond the tolerance, and |g · n| ≤ 1: λ is too, so its sign
            // is far from the rounding.
            (lambda.is_finite()
                && compare_exact(
                    lambda,
                    0.0,
                    "a distance along a generator to a plane that misses the apex beyond the tolerance: its sign is far \
                     from the rounding",
                ) == Ordering::Greater)
                .then(|| top + generator * lambda)
        })
        .collect();
    Ok(Some(traced_from(pair.a, pair.b, pair.region, hints, tol, &vertices)?))
}

/// The ellipse of a plane through `q` on the axis with the steepest direction `m` and the normal `n` on the half cone
/// with the apex `top`, the axis `z` and the half angle with sine and cosine `sin`, `cos`: the vertices where the
/// steepest line meets the two generators in the plane of symmetry, the minor semi-axis from the circle of the cone at
/// the height of the centre.
fn cone_ellipse(top: Vec3, z: Vec3, sin: f64, cos: f64, q: Vec3, m: Vec3, n: Vec3) -> Option<Ellipse> {
    let w = (m - z * m.dot(z)).normalized()?;
    let tan = sin / cos;
    let height = (q - top).dot(z);
    let ends: Vec<f64> = [1.0, -1.0]
        .into_iter()
        .map(|sign| {
            // At s along m: height q + s (m · z), distance from the axis s (m · w'), on the generator where the
            // distance is the height times tan α.
            let across = m.dot(w * sign);
            height * tan / (across - m.dot(z) * tan)
        })
        .collect();
    let (s1, s2) = (ends[0], ends[1]);
    let centre = q + m * ((s1 + s2) / 2.0);
    let a = (s1 - s2).abs() / 2.0;
    let h = (centre - top).dot(z);
    let off = (centre - top - z * h).length();
    let rho = h * tan;
    let b = sqrt(larger_exact(
        rho * rho - off * off,
        0.0,
        "a square, below 0 only by rounding; a tie changes nothing",
    ));
    // The precondition of the ellipse, exact: a degenerate one gives no closed form, and the pair is traced.
    let valid = compare_exact(b, 0.0, "a semi-axis against the exact precondition of the ellipse") == Ordering::Greater
        && compare_exact(a, b, "the semi-axes against the exact precondition of the ellipse") != Ordering::Less;
    if !valid {
        return None;
    }
    let minor = n.cross(m);
    Some(Ellipse::new(Frame::from_axes(centre, m, minor, m.cross(minor)), a, b))
}

/// A plane through the axis of a torus: the circles of the tube rotated into the two half planes of the plane, lines
/// of constant u on the torus; empty in every other position. On a spindle torus both arcs end at its two points on
/// the axis, where they meet in points `Junction`.
///
/// The position is decided with the tolerance, so the axis may miss the plane by up to it. The circles are then built
/// about the axis moved into the plane (its foot and its direction projected onto the plane): they lie in the plane
/// exactly, so their curves there are exact, and on the torus within the distance of the moved axis from the axis
/// over the reach of the tube, which their deviation states.
fn plane_torus(pair: Pair<'_>, plane: &Plane, torus: &Torus, tol: f64) -> Result<Option<Geometry>, Unclosed> {
    let (n, f) = (plane.frame().z(), torus.frame());
    let s = size(pair.region);
    let offset = (f.origin() - plane.frame().origin()).dot(n);
    // The distance of the centre from the plane against the tolerance: within it the axis lies in the plane.
    let centred = match classify(offset, tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    if !n.is_perpendicular_within(f.z(), s, tol) || !centred {
        return Ok(None);
    }
    // The axis moved into the plane, and the direction w in the plane across it, perpendicular to both axes.
    let origin = f.origin() - n * offset;
    let axis = (f.z() - n * n.dot(f.z()))
        .normalized()
        .expect("the axis runs along the plane");
    let w = n.cross(f.z()).normalized().expect("the plane runs along the axis");
    let u0 = f.local_vector(w).xy().azimuth();
    let reach = torus.major().abs() + torus.minor();
    let deviation = offset.abs() + f.z().cross(axis).length() * reach;
    let circles = [(u0, w), (u0 + PI, -w)].map(|(u, r)| {
        let frame = Frame::from_axes(origin + r * torus.major(), r, axis, r.cross(axis));
        (u, Curve::Circle(Circle::new(frame, torus.minor())))
    });
    let mut geometry = Geometry::default();
    let range = if torus.is_spindle() {
        (-torus.spindle_end(), torus.spindle_end(), false)
    } else {
        (-PI, PI, true)
    };
    let mut stops = Vec::new();
    if torus.is_spindle() {
        for v in [-torus.spindle_end(), torus.spindle_end()] {
            // Both circles pass through this point of the moved axis.
            let position = circles[0].1.eval(v);
            stops.push(Stop::Shared(v, geometry.points.len()));
            geometry.points.push(IntersectionPoint {
                position,
                uv_a: crate::surface_distance::project(pair.a, position, pair.region.uv_a).0,
                uv_b: Vec2::new(u0, v),
                kind: PointKind::Junction,
                hint: None,
            });
        }
    }
    for (u, circle) in &circles {
        // A circle about the axis moved into the plane lies in it: its precondition, checked by the conversion. Its
        // move onto the plane adds to the deviation from the torus, whose axis the plane holds only within it.
        let (pcurve, shift) = on_plane(circle, plane, 0.0, TAU);
        let on_torus = Lift::Exact(PCurve::Line2(Line2::new(Vec2::new(*u, 0.0), Vec2::Y)));
        let on_plane_lift = Lift::Exact(pcurve);
        let lifted = Lifted {
            curve: circle,
            range,
            lifts: [&on_plane_lift, &on_torus],
            stops: &stops,
            contact: Contact::Transversal,
            deviation: larger_tolerance(deviation, shift),
        };
        emit(pair, &lifted, &mut geometry)?;
    }
    Ok(Some(geometry))
}

/// Two cones whose apices lie within the tolerance of each other, not about a common axis: their common generators, as
/// lines from the apex of the first. On the second cone a line lies along the generator at its azimuth from the apex
/// of that cone, off it by the distance of the apices and by what its direction misses that generator
/// ([`along_generator`]).
fn cones(pair: Pair<'_>, x: &Cone, y: &Cone, tol: f64) -> Result<Option<Geometry>, Unclosed> {
    let (zx, zy) = (x.frame().z(), y.frame().z());
    if !x.apex().coincides(y.apex(), tol) || zx.is_parallel_within(zy, size(pair.region), tol) {
        return Ok(None);
    }
    let (_, cx) = sin_cos(x.half_angle());
    let (_, cy) = sin_cos(y.half_angle());
    let (ds, contact) = common_directions(zx, cx, zy, cy, ANGULAR_RESOLUTION);
    let mut geometry = Geometry::default();
    let on_y = |line: &Curve, reach: f64| -> Result<(Lift, f64), Unclosed> {
        let Curve::Line(l) = line else {
            unreachable!("a generator is a line")
        };
        Ok(along_generator(y, l, reach))
    };
    generators(pair, true, x, &ds, on_y, contact, &mut geometry)?;
    Ok(Some(geometry))
}

/// A cone or a cylinder as straight generators about an axis: a point of the axis, the direction `z` along which the
/// radius does not shrink, the sine and the cosine of the half angle α of the generators against it (0 for a
/// cylinder), and the radius `r` at the point.
///
/// Invariant: `z` is a unit vector, `sin` ≥ 0, `cos` > 0, `r` ≥ 0; on a cone the point is the apex and `r` is 0.
/// Established by the constructors.
struct Generators<'s> {
    surface: &'s Surface,
    point: Vec3,
    z: Vec3,
    sin: f64,
    cos: f64,
    r: f64,
    /// The apex, beyond which the generators are no part of the surface.
    apex: Option<Vec3>,
}

impl<'s> Generators<'s> {
    /// Those of `surface`; empty where it is no cone and no cylinder.
    fn of(surface: &'s Surface) -> Option<Generators<'s>> {
        match surface {
            Surface::Cone(c) => {
                let (sin, cos) = sin_cos(c.half_angle());
                Some(Generators {
                    surface,
                    point: c.apex(),
                    z: c.frame().z(),
                    sin,
                    cos,
                    r: 0.0,
                    apex: Some(c.apex()),
                })
            }
            Surface::Cylinder(c) => Some(Generators {
                surface,
                point: c.frame().origin(),
                z: c.frame().z(),
                sin: 0.0,
                cos: 1.0,
                r: c.radius(),
                apex: None,
            }),
            _ => None,
        }
    }

    /// The radius of the sphere about the point of the axis at the height `h` over [`Generators::point`] that touches
    /// the generators from inside; negative beyond the apex.
    fn inscribed(&self, h: f64) -> f64 {
        self.r + h * self.sin
    }

    /// True if `p`, a point of the generators, lies on the surface and not beyond its apex.
    fn holds(&self, p: Vec3) -> bool {
        self.apex.is_none_or(|apex| {
            compare_exact(
                (p - apex).dot(self.z),
                0.0,
                "the side of the apex on which a point in the middle of a branch lies: the sections of both sides meet \
                 at the apex alone",
            ) == Ordering::Greater
        })
    }

    /// The curve of `line`, which runs along a generator, on the surface: the line of constant u through the foot of
    /// its point at `t1`, and the largest distance of the line from it over [t0, t1]. Both are affine in the parameter,
    /// so it is largest at an end.
    fn along(&self, line: &Curve, direction: Vec3, (t0, t1): (f64, f64)) -> (Lift, f64) {
        let foot = self
            .surface
            .uv_of(line.eval(t1), Vec2::ZERO)
            .expect("a cone and a cylinder have feet in closed form");
        let sign = match compare_exact(
            direction.dot(self.z),
            0.0,
            "the turn of a generator against the axis: their angle is less than a right one, its cosine far from 0",
        ) {
            Ordering::Greater | Ordering::Equal => 1.0,
            Ordering::Less => -1.0,
        };
        let start = Vec2::new(foot.x, foot.y - sign * t1);
        let apart = |t: f64| line.eval(t).dist(self.surface.eval(start.x, start.y + sign * t));
        let lift = Lift::Exact(PCurve::Line2(Line2::new(start, Vec2::new(0.0, sign))));
        (lift, larger_tolerance(apart(t0), apart(t1)))
    }
}

/// A cone `cone` (the surface a of `pair`) and a cone or a cylinder (b) whose axes cross in a point O and whose
/// generators touch one sphere about O from inside. The tangents from a point p to the sphere have one length; along
/// the generator through p that is its distance L(p) from the circle in which the sphere touches the surface, with a
/// sign: L(p) = (p − O) · z / cos α + ρ · tan α, ρ the radius of the sphere. So the common points lie in the planes
/// L_a(p) = ±L_b(p), and every point of the cone in one of them lies on the other surface or beyond its apex. Per plane
/// the branches are its section of the cone ([`plane_cone`]) with their curves on the other surface.
///
/// Both planes hold the line L_a = L_b = 0, in which the planes of the circles of touch meet: the sections cross where
/// it meets the sphere, at the points where both circles cross and the surfaces touch. Where it touches the sphere, the
/// circles touch in one point, and one of the planes touches both surfaces along the generator through it.
///
/// Empty where the position is another one, where the circles of touch come so near to touching that the tolerance does
/// not tell whether they cross, and where the family of the common axis has a section.
///
/// # Errors
/// As for [`plane_cone`]; [`Unclosed::Failed`] if a fit fails.
fn about_one_sphere(pair: Pair<'_>, cone: &Cone) -> Result<Option<Geometry>, Unclosed> {
    let (Some(a), Some(b)) = (Generators::of(pair.a), Generators::of(pair.b)) else {
        return Ok(None);
    };
    let (s, tol) = (size(pair.region), pair.tol);
    if a.z.is_parallel_within(b.z, s, tol) {
        return Ok(None);
    }
    let (ha, hb) = Vec3::nearest_on_lines(a.point, a.z, b.point, b.z);
    let (o, other) = (a.point + a.z * ha, b.point + b.z * hb);
    let (rho, second) = (a.inscribed(ha), b.inscribed(hb));
    // The axes cross within the tolerance; the radii of the spheres, measured lengths, are equal within it and more
    // than it, on the side of the surfaces.
    if !o.coincides(other, tol)
        || compare_with_tolerance(rho, second, tol) != Comparison::Within
        || classify(rho, tol) != Comparison::Greater
    {
        return Ok(None);
    }
    // The line of both planes: through the point `foot` of the plane of the axes, along `across`.
    let across = a.z.cross(b.z).normalized().expect("the axes are not parallel");
    let c = a.z.dot(b.z);
    let (qa, qb) = (-rho * a.sin, -rho * b.sin);
    let foot = o + (a.z * (qa - c * qb) + b.z * (qb - c * qa)) * (1.0 / (1.0 - c * c));
    // Half the chord of the line in the sphere, squared, against what the tolerance of the radius changes in it.
    let half = rho * rho - (foot - o).dot(foot - o);
    let crossing = classify(half, 2.0 * rho * tol);

    // The sections of the cone in both planes, each over the region of the pair.
    let reach = s + pair.region.space.center().dist(o);
    let mut sections = Vec::with_capacity(2);
    for sign in [-1.0, 1.0] {
        let normal = a.z * (1.0 / a.cos) + b.z * (sign / b.cos);
        let offset = rho * (a.sin / a.cos + sign * b.sin / b.cos);
        let origin = o - normal * (offset / normal.dot(normal));
        let frame = Frame::new(origin, normal, across).expect("the line of both planes lies in each");
        let plane = Plane::new(frame);
        let surface = Surface::Plane(plane);
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-reach, -reach), Vec2::new(reach, reach)),
            uv_b: pair.region.uv_a,
            space: pair.region.space,
        };
        let of_plane = Pair {
            a: &surface,
            b: pair.a,
            region: &region,
            tol,
        };
        let Some(section) = plane_cone(of_plane, &plane, cone, &Hints::default(), tol)? else {
            return Ok(None);
        };
        if !section.uncertain.is_empty() {
            return Ok(None);
        }
        sections.extend(section.branches);
    }
    let touching = sections.iter().any(|raw| raw.contact == Contact::Tangential);
    let meetings = match (crossing, touching) {
        (Comparison::Within, true) => vec![foot],
        (Comparison::Greater, false) => {
            let half = sqrt(half);
            vec![foot + across * half, foot - across * half]
        }
        (Comparison::Less, false) => Vec::new(),
        (Comparison::Within, false) | (Comparison::Less | Comparison::Greater, true) => return Ok(None),
    };

    let mut geometry = Geometry::default();
    for &position in &meetings {
        geometry.points.push(IntersectionPoint {
            position,
            uv_a: crate::surface_distance::project(pair.a, position, pair.region.uv_a).0,
            uv_b: crate::surface_distance::project(pair.b, position, pair.region.uv_b).0,
            kind: PointKind::Junction,
            hint: None,
        });
    }
    // The curves lie on the cone; the other surface is off them by what the axes and the spheres miss each other by.
    let missed = o.dist(other) + (rho - second).abs();
    for mut raw in sections {
        // A generator of the cone along the other surface runs through the apex of that one, and beyond it is no part
        // of it. Every other section keeps to one side of the apex, which lies on no other common point.
        let mut apex_at = None;
        if let (Curve::Line(line), Some(apex)) = (&raw.curve, b.apex) {
            let t = (apex - line.origin()).dot(line.direction());
            if Range::new(raw.t0, raw.t1).holds(t) == Placement::Within {
                if b.holds(raw.curve.eval((t + raw.t1) / 2.0)) {
                    raw.t0 = t;
                } else {
                    raw.t1 = t;
                }
                apex_at = Some(Stop::Pole(t));
            }
        }
        let range = (raw.t0, raw.t1);
        if compare_parameters(raw.t0, raw.t1) != Comparison::Less {
            continue;
        }
        if !b.holds(raw.curve.eval((raw.t0 + raw.t1) / 2.0)) {
            continue;
        }
        let stops: Vec<Stop> = meetings
            .iter()
            .enumerate()
            .filter_map(|(i, &p)| {
                let (t, distance) = project(&raw.curve, p, raw.t0, raw.t1);
                (classify(distance, tol + raw.deviation) == Comparison::Within).then_some(Stop::Shared(t, i))
            })
            .chain(apex_at)
            .collect();
        let (on_b, own) = match (&raw.curve, pair.b) {
            (Curve::Line(line), _) => b.along(&raw.curve, line.direction(), range),
            (curve, Surface::Cylinder(cylinder)) => (Lift::on_cylinder(curve, cylinder), 0.0),
            _ => (Lift::Fitted, 0.0),
        };
        let lifted = Lifted {
            curve: &raw.curve,
            range: (raw.t0, raw.t1, raw.closed),
            lifts: [&Lift::Exact(raw.pcurve_b.clone()), &on_b],
            stops: &stops,
            contact: raw.contact,
            deviation: larger_tolerance(raw.deviation, larger_tolerance(own, missed)),
        };
        emit(pair, &lifted, &mut geometry)?;
    }
    Ok(Some(geometry))
}

/// Two cylinders of equal radius whose axes cross: the two ellipses, split where they cross.
fn cylinders(pair: Pair<'_>, x: &Cylinder, y: &Cylinder, tol: f64) -> Result<Option<Geometry>, Unclosed> {
    let (fx, fy) = (x.frame(), y.frame());
    let (d1, d2) = (fx.z(), fy.z());
    let across = d1.cross(d2);
    // Radii, measured lengths: within the tolerance they are equal.
    let equal_radii = match compare_with_tolerance(x.radius(), y.radius(), tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    if !equal_radii || d1.is_parallel_within(d2, size(pair.region), tol) {
        return Ok(None);
    }
    // The point of each axis nearest to the other: the axes cross if they are within the tolerance.
    let w = fy.origin() - fx.origin();
    let c = d1.dot(d2);
    let det = 1.0 - c * c;
    let s1 = (w.dot(d1) - c * w.dot(d2)) / det;
    let s2 = (c * w.dot(d1) - w.dot(d2)) / det;
    let (p1, p2) = (fx.origin() + d1 * s1, fy.origin() + d2 * s2);
    if !p1.coincides(p2, tol) {
        return Ok(None);
    }
    let o = p1;
    let out = across.normalized().expect("the axes are not parallel") * x.radius();
    let mut geometry = Geometry::default();
    let touch = [o + out, o - out];
    for position in touch {
        geometry.points.push(IntersectionPoint {
            position,
            uv_a: crate::surface_distance::project(pair.a, position, pair.region.uv_a).0,
            uv_b: crate::surface_distance::project(pair.b, position, pair.region.uv_b).0,
            kind: PointKind::Junction,
            hint: None,
        });
    }
    for normal in [d1 - d2, d1 + d2] {
        let normal = normal.normalized().expect("the axes are not parallel");
        let plane = Plane::new(Frame::new(o, normal, out).expect("the touch lies in both planes"));
        let ellipse = ellipse_of(&plane, x).expect("the plane is oblique to the axis");
        let curve = Curve::Ellipse(ellipse);
        let stops: Vec<Stop> = touch
            .iter()
            .enumerate()
            .map(|(i, &p)| {
                let local = ellipse.frame().local(p);
                Stop::Shared(atan2(local.y / ellipse.minor(), local.x / ellipse.major()), i)
            })
            .collect();
        let lifted = Lifted {
            curve: &curve,
            range: (0.0, TAU, true),
            lifts: [&Lift::on_cylinder(&curve, x), &Lift::on_cylinder(&curve, y)],
            stops: &stops,
            contact: Contact::Transversal,
            // Equal radii and crossing axes within the tolerance: the curves lie on the second cylinder within the
            // difference.
            deviation: (x.radius() - y.radius()).abs() + p1.dist(p2),
        };
        emit(pair, &lifted, &mut geometry)?;
    }
    Ok(Some(geometry))
}

#[cfg(test)]
mod tests {
    use pm_geometry::Sphere;
    use pm_numerics::Box3;

    use super::*;
    use crate::surface_test_support::{TOL, frame, on_both, plane, region, same_as_traced};
    use crate::{BranchEnds, GeometricAlgorithmsSurface, IntersectionBranch, SurfaceIntersection};

    /// A cone with its apex at the origin about z, half angle 30°.
    fn cone() -> Surface {
        let c = Cone::new(
            frame(Vec3::new(0.0, 0.0, 2.0 * pm_numerics::sqrt(3.0)), Vec3::Z),
            2.0,
            std::f64::consts::FRAC_PI_6,
        );
        assert!(c.apex().length() < 1e-12, "the apex lies at the origin");
        Surface::Cone(c)
    }

    fn intersect(a: &Surface, b: &Surface) -> SurfaceIntersection {
        let x = a
            .intersect(b, &region(a, b), &Hints::default(), TOL)
            .expect("a closed form");
        on_both(a, b, &x);
        x
    }

    /// What the rounding of the evaluations may add to a measured distance of points of the tests, which lie within
    /// 40 of the origin: a few hundred spacings of `f64` numbers there.
    const MEASURED: f64 = 1e-12;

    /// Every branch lies within the deviation it states of its images on both surfaces, the points of its curves in
    /// the parameter planes at the same parameter, up to the rounding of the measurement.
    fn within_its_deviation(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
        for br in &x.branches {
            for k in 0..=16 {
                let t = br.t0 + (br.t1 - br.t0) * k as f64 / 16.0;
                let p = br.curve.eval(t);
                for (s, uv) in [(a, br.pcurve_a.eval(t)), (b, br.pcurve_b.eval(t))] {
                    let d = s.eval(uv.x, uv.y).dist(p);
                    assert!(
                        d <= br.deviation + MEASURED,
                        "{d} off {s:?} at {t}, stated {}",
                        br.deviation
                    );
                }
            }
        }
    }

    /// The cone of [`cone`] turned to the axis `w` about the common apex and moved by `offset`.
    fn cone_about(w: Vec3, offset: Vec3) -> Surface {
        let height = 2.0;
        let radius = height * pm_numerics::tan(std::f64::consts::FRAC_PI_6);
        Surface::Cone(Cone::new(
            frame(w * height + offset, w),
            radius,
            std::f64::consts::FRAC_PI_6,
        ))
    }

    #[test]
    fn a_plane_oblique_to_a_cone_cuts_an_ellipse_where_it_meets_every_generator() {
        let k = cone();
        let flat = plane(Vec3::new(0.0, 0.0, 4.0), Vec3::new(0.3, 0.1, 1.0));
        let x = same_as_traced(&flat, &k);
        assert_eq!(x.branches.len(), 1);
        assert!(matches!(x.branches[0].curve, Curve::Ellipse(_)));
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        // Below the apex the plane meets only the other half of the cone, which the surface does not have.
        let below = plane(Vec3::new(0.0, 0.0, -4.0), Vec3::new(0.3, 0.1, 1.0));
        assert!(intersect(&below, &k).branches.is_empty());
    }

    #[test]
    fn a_steep_plane_cuts_a_cone_in_a_hyperbola_or_a_parabola_traced_from_its_vertex() {
        let k = cone();
        // Parallel to the axis: a hyperbola.
        let steep = plane(Vec3::new(1.5, 0.0, 0.0), Vec3::X);
        let x = same_as_traced(&steep, &k);
        assert_eq!(x.branches.len(), 1, "one branch on the half cone");
        assert!(matches!(x.branches[0].curve, Curve::Nurbs(_)));
        // Parallel to the generator (sin 30°, 0, cos 30°): a parabola, z = √3 (x + 1) on the half cone z = √3 ρ.
        let (s, c) = sin_cos(std::f64::consts::FRAC_PI_6);
        let parallel = plane(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(c, 0.0, -s));
        let x = same_as_traced(&parallel, &k);
        assert_eq!(x.branches.len(), 1);
        // The same plane through (1, 0, 0) meets only the other half of the cone.
        let other = plane(Vec3::new(1.0, 0.0, 0.0), Vec3::new(c, 0.0, -s));
        assert!(intersect(&other, &k).branches.is_empty());
    }

    #[test]
    fn a_parabola_has_no_vertex_on_the_generator_along_its_plane() {
        let k = cone();
        let (s, c) = sin_cos(std::f64::consts::FRAC_PI_6);
        // Turned about the axis, the normal is perpendicular to the generator only up to a rounding, which makes the
        // meeting of that generator with the plane a point at some 10¹⁵.
        for step in 0..32 {
            let (sa, ca) = sin_cos(f64::from(step) * TAU / 32.0);
            let parallel = plane(Vec3::new(-ca, -sa, 0.0), Vec3::new(c * ca, c * sa, -s));
            assert_eq!(intersect(&parallel, &k).branches.len(), 1, "at step {step}");
        }
    }

    #[test]
    fn a_hyperbola_whose_vertex_lies_outside_the_range_of_the_cone_is_found_by_the_search() {
        // A nearly flat cone of 127 at its base, cut in a ring around that radius, and a plane 0.127 beside its axis:
        // the vertex of the hyperbola lies next to the apex, 100 mm inside the ring.
        let half_angle = 1.5645787903345014;
        let k = Surface::Cone(Cone::new(
            frame(Vec3::new(0.0, 0.0, 0.12446), Vec3::Z),
            127.0,
            half_angle,
        ));
        let beside = plane(Vec3::new(0.127, 0.0, 0.0), Vec3::X);
        let ring = SearchRegion {
            uv_a: Box2::new(Vec2::new(-200.0, -200.0), Vec2::new(200.0, 200.0)),
            uv_b: Box2::new(Vec2::new(0.0, -25.4), Vec2::new(TAU, 5.77)),
            space: Box3::new(Vec3::new(-200.0, -200.0, -2.0), Vec3::new(200.0, 200.0, 2.0)),
        };
        let x = beside
            .intersect(&k, &ring, &Hints::default(), TOL)
            .expect("the search finds the branches from the rims of the ring");
        on_both(&beside, &k, &x);
        assert_eq!(
            x.branches.len(),
            2,
            "the plane crosses the ring on either side of the axis"
        );
    }

    #[test]
    fn a_plane_through_the_apex_cuts_two_generators_or_touches_one() {
        let k = cone();
        let through = plane(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.2));
        let x = intersect(&through, &k);
        assert_eq!(x.branches.len(), 2);
        let junction = x
            .points
            .iter()
            .position(|p| p.kind == PointKind::Junction)
            .expect("the apex");
        assert!(x.points[junction].position.length() < 1e-12);
        for br in &x.branches {
            assert!(matches!(br.curve, Curve::Line(_)));
            assert!(matches!(br.ends, BranchEnds::Open(s, _) if s == junction));
        }
        // Tangent along the generator (sin 30°, 0, cos 30°): the normal perpendicular to it in its meridian plane.
        let (s, c) = sin_cos(std::f64::consts::FRAC_PI_6);
        let tangent = plane(Vec3::ZERO, Vec3::new(c, 0.0, -s));
        let x = intersect(&tangent, &k);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
        // Steeper than the cone: only the apex.
        let away = plane(Vec3::ZERO, Vec3::new(0.1, 0.0, 1.0));
        let x = intersect(&away, &k);
        assert!(x.branches.is_empty());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].kind, PointKind::Touching);
    }

    #[test]
    fn a_plane_through_the_apex_touches_a_flat_cone_where_it_misses_the_tangent_plane_within_the_tolerance() {
        // A cone of 84° about z, its generator g along x and the plane tangent along it (normal t), tilted about the
        // tangent across g by φ: it cuts the generators at ±θ, θ² = 2φ / (sin α cos α), and lies off the cone by
        // φ · L at the distance L from the apex.
        let half = 84.0 * PI / 180.0;
        let (s, co) = sin_cos(half);
        let k = Surface::Cone(Cone::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z), s / co, half));
        let Surface::Cone(c) = &k else { unreachable!() };
        assert!(c.apex().length() < 1e-9, "the apex lies at the origin");
        let (g, t) = (Vec3::new(s, 0.0, co), Vec3::new(co, 0.0, -s));
        let size = region(&k, &k).space.diagonal();
        let tilted = |phi: f64| {
            let (sp, cp) = sin_cos(phi);
            plane(Vec3::ZERO, t * cp + g * sp)
        };
        // A quarter of the tolerance over the region: one generator, touching, though the two of the exact plane
        // part by 2 sin α · θ · 10 ≈ 0.016 at the rim of the region.
        let within = intersect(&tilted(TOL / 4.0 / size), &k);
        assert_eq!(within.branches.len(), 1);
        assert_eq!(within.branches[0].contact, Contact::Tangential);
        assert!(within.branches[0].deviation <= TOL);
        let Curve::Line(line) = &within.branches[0].curve else {
            panic!("a generator is a line");
        };
        assert!(
            line.direction().dist(g) < 1e-6,
            "the generator between the two, got {line:?}"
        );
        // Twice the tolerance over the region: the two generators.
        let beyond = intersect(&tilted(2.0 * TOL / size), &k);
        assert_eq!(beyond.branches.len(), 2);
        assert!(beyond.branches.iter().all(|b| b.contact == Contact::Transversal));
    }

    /// Checks the intersection `x` of the cone `a` with `b` against the generators of the cone: every point where one
    /// of them, a line in space, meets `b` within the region lies on a branch. The points are the changes of sign of
    /// the distance from `b`; a generator along which the surfaces touch has none.
    fn holds_every_crossing_of_a_generator(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
        const GENERATORS: usize = 48;
        const PLACES: usize = 400;
        let r = region(a, b);
        let Surface::Cone(cone) = a else {
            panic!("the first surface is a cone")
        };
        let gap = |p: Vec3| match b {
            Surface::Cone(c) => {
                let (s, co) = sin_cos(c.half_angle());
                let w = p - c.apex();
                let h = w.dot(c.frame().z());
                (w - c.frame().z() * h).length() * co - h * s
            }
            Surface::Cylinder(c) => {
                let w = p - c.frame().origin();
                (w - c.frame().z() * w.dot(c.frame().z())).length() - c.radius()
            }
            _ => panic!("the second surface is a cone or a cylinder"),
        };
        let mut found = 0;
        for i in 0..GENERATORS {
            let u = (i as f64 + 0.3) * TAU / GENERATORS as f64;
            let at = |k: usize| cone.apex_v() + 20.0 * k as f64 / PLACES as f64;
            for k in 0..PLACES {
                let (mut lo, mut hi) = (at(k), at(k + 1));
                if gap(a.eval(u, lo)) * gap(a.eval(u, hi)) >= 0.0 {
                    continue;
                }
                for _ in 0..60 {
                    let mid = (lo + hi) / 2.0;
                    if gap(a.eval(u, lo)) * gap(a.eval(u, mid)) <= 0.0 {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                let p = a.eval(u, lo);
                // At its apex, where all its generators end, the cone may touch the other surface.
                if !r.space.contains(p) || p.dist(cone.apex()) < 1e-6 {
                    continue;
                }
                found += 1;
                let near = x.branches.iter().any(|br| project(&br.curve, p, br.t0, br.t1).1 < 1e-4);
                assert!(near, "{p:?} of the generator at {u} lies on no branch");
            }
        }
        assert!(found > GENERATORS / 4, "the generators cross the surface: {found}");
    }

    /// A cone of the half angle `half` about `axis` that touches the sphere of radius `rho` about `centre` from
    /// outside.
    fn cone_about_sphere(centre: Vec3, rho: f64, axis: Vec3, half: f64) -> Surface {
        let (s, c) = sin_cos(half);
        // At the height of the centre over the apex, rho / sin α, the radius is rho / cos α.
        assert!(s > 0.0);
        Surface::Cone(Cone::new(frame(centre, axis), rho / c, half))
    }

    #[test]
    fn two_cones_about_one_sphere_that_touch_along_a_generator_cross_it_in_a_parabola() {
        // Two countersinks of 45° whose axes cross at a right angle, as at the corner of two holes: they touch along
        // the generator in the plane of the axes and meet in the plane between the axes, along a parabola.
        let centre = Vec3::new(1.0, -0.5, 0.25);
        for turned in [Vec3::X, Vec3::new(0.6, 0.8, 0.0)] {
            let k = cone_about_sphere(centre, 2.0, Vec3::Z, PI / 4.0);
            let l = cone_about_sphere(centre, 2.0, turned, PI / 4.0);
            let x = intersect(&k, &l);
            within_its_deviation(&k, &l, &x);
            holds_every_crossing_of_a_generator(&k, &l, &x);
            let junctions: Vec<usize> = (0..x.points.len())
                .filter(|&i| x.points[i].kind == PointKind::Junction)
                .collect();
            // Both circles of touch meet in the point of the sphere opposite to the middle direction of the axes.
            let touch = centre - (Vec3::Z + turned) * pm_numerics::sqrt(2.0);
            assert_eq!(junctions.len(), 1);
            assert!(x.points[junctions[0]].position.dist(touch) < 1e-9, "{:?}", x.points);
            let ends_there = |br: &IntersectionBranch| match br.ends {
                BranchEnds::Open(s, e) => [s, e].contains(&junctions[0]),
                BranchEnds::Closed => false,
            };
            let (touching, crossing): (Vec<_>, Vec<_>) =
                x.branches.iter().partition(|br| br.contact == Contact::Tangential);
            assert_eq!((touching.len(), crossing.len()), (2, 2), "{:?}", x.branches);
            assert!(
                touching
                    .iter()
                    .all(|br| matches!(br.curve, Curve::Line(_)) && ends_there(br))
            );
            assert!(crossing.iter().all(|br| ends_there(br)));
        }
    }

    #[test]
    fn a_cone_and_a_cone_or_a_cylinder_about_one_sphere_meet_in_two_plane_sections() {
        let centre = Vec3::new(0.5, 0.0, -0.5);
        let k = cone_about_sphere(centre, 2.0, Vec3::Z, PI / 6.0);
        let others = [
            cone_about_sphere(centre, 2.0, Vec3::X, PI / 6.0),
            cone_about_sphere(centre, 2.0, Vec3::new(0.8, 0.0, 0.6), PI / 9.0),
            Surface::Cylinder(Cylinder::new(frame(centre, Vec3::new(0.0, 0.8, 0.6)), 2.0)),
        ];
        for other in &others {
            let x = intersect(&k, other);
            within_its_deviation(&k, other, &x);
            holds_every_crossing_of_a_generator(&k, other, &x);
            let junctions = x.points.iter().filter(|p| p.kind == PointKind::Junction).count();
            assert_eq!(junctions, 2, "the circles of touch cross twice");
            assert!(x.branches.iter().all(|br| br.contact == Contact::Transversal));
            // The other way round it is the same intersection.
            let y = intersect(other, &k);
            assert_eq!(y.branches.len(), x.branches.len());
        }
        // Spheres of different radii: no section in a plane, and the pair is left to the search.
        let apart = cone_about_sphere(centre, 2.1, Vec3::X, PI / 6.0);
        let r = region(&k, &apart);
        assert!(matches!(special(&k, &apart, &r, &Hints::default(), TOL), Ok(None)));
    }

    #[test]
    fn a_plane_through_the_axis_of_a_torus_cuts_the_circles_of_its_tube() {
        let ring = Surface::Torus(Torus::new(frame(Vec3::new(0.5, 0.0, 0.0), Vec3::Z), 4.0, 1.5));
        let through = plane(Vec3::new(0.5, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
        let x = same_as_traced(&through, &ring);
        assert_eq!(x.branches.len(), 2);
        assert!(
            x.branches
                .iter()
                .all(|b| b.ends == BranchEnds::Closed && matches!(b.pcurve_b, PCurve::Line2(_)))
        );
        // An apple: the arcs of the tube meet on the axis.
        let apple = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 1.0, 2.0));
        let axial = plane(Vec3::ZERO, Vec3::Y);
        let x = intersect(&axial, &apple);
        assert_eq!(x.branches.len(), 2);
        let meeting: Vec<usize> = (0..x.points.len())
            .filter(|&i| x.points[i].kind == PointKind::Junction)
            .collect();
        assert_eq!(meeting.len(), 2, "the two points on the axis");
        for &i in &meeting {
            assert!(x.points[i].position.xy().length() < 1e-9);
        }
        // Both arcs end in both points.
        for b in &x.branches {
            let BranchEnds::Open(s, e) = b.ends else {
                panic!("an arc of an apple is open: {b:?}");
            };
            assert!(meeting.contains(&s) && meeting.contains(&e) && s != e, "{b:?}");
        }
    }

    #[test]
    fn a_plane_through_the_axis_within_the_tolerance_cuts_the_circles_rotated_into_it() {
        // The axis 2·10⁻⁸ off the plane and tilted against it by 4·10⁻¹¹, as a sketch line on the axis of a revolution
        // leaves it: through the axis within the tolerance, but the circles of the torus miss the plane by more than
        // the resolutions allow for their curves in it. They are built in the plane, about the axis moved into it.
        let (offset, tilt) = (2e-8, 4e-11);
        let normal = Vec3::new(1.0, 0.0, tilt).normalized().expect("not zero");
        let near = plane(Vec3::new(offset, 0.0, 0.0), normal);
        let Surface::Plane(p) = &near else {
            unreachable!("a plane")
        };
        let in_plane = |b: &IntersectionBranch| {
            (0..=8).all(|k| {
                let t = b.t0 + (b.t1 - b.t0) * f64::from(k) / 8.0;
                p.frame().local(b.curve.eval(t)).z.abs() < 1e-12
            })
        };
        // A ring: the same as tracing, the general case.
        let ring = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 4.0, 1.5));
        let x = same_as_traced(&near, &ring);
        assert_eq!(x.branches.len(), 2);
        for b in &x.branches {
            assert!(matches!(b.curve, Curve::Circle(_)) && matches!(b.pcurve_b, PCurve::Line2(_)));
            assert!(b.ends == BranchEnds::Closed && in_plane(b), "{b:?}");
            assert!(
                b.deviation >= offset,
                "the deviation covers the offset of the axis: {b:?}"
            );
        }
        // An apple, which tracing cannot pass at its poles: two arcs in the plane, meeting there.
        let apple = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 1.0, 2.0));
        let x = intersect(&near, &apple);
        assert_eq!(x.branches.len(), 2);
        let meeting: Vec<usize> = (0..x.points.len())
            .filter(|&i| x.points[i].kind == PointKind::Junction)
            .collect();
        assert_eq!(meeting.len(), 2, "the two points on the axis");
        for b in &x.branches {
            assert!(matches!(b.curve, Curve::Circle(_)) && in_plane(b), "{b:?}");
            assert!(matches!(b.ends, BranchEnds::Open(s, e) if s != e && meeting.contains(&s) && meeting.contains(&e)));
        }
    }

    #[test]
    fn two_cones_with_a_common_apex_meet_in_common_generators() {
        // Both with half angle 30° and the apex at the origin, the axes 45° apart: less than the sum of the half
        // angles, so two common generators.
        let a = cone();
        let w = Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero");
        let height = 2.0;
        let radius = height * pm_numerics::tan(std::f64::consts::FRAC_PI_6);
        let tilted = Cone::new(frame(w * height, w), radius, std::f64::consts::FRAC_PI_6);
        assert!(tilted.apex().length() < 1e-12, "the same apex");
        let x = intersect(&a, &Surface::Cone(tilted));
        assert_eq!(x.branches.len(), 2, "the cones cross along two generators");
        for br in &x.branches {
            assert!(matches!(br.curve, Curve::Line(_)));
        }
    }

    #[test]
    fn a_line_beside_a_generator_lies_off_it_by_the_larger_distance_of_its_ends() {
        let Surface::Cone(k) = cone() else {
            unreachable!("the fixture is a cone")
        };
        let reach = 12.0;
        // The generator at u = 0.7 and the normal of the cone along it: a line turned towards the normal keeps its
        // azimuth, so it is lifted onto this generator.
        let g = k.eval(0.7, k.apex_v() + 1.0) - k.apex();
        let n = k.normal(0.7, 0.0);
        // The distance of a line from its lift at 65 places over the reach: the general way.
        let sampled = |line: &Line, lift: &Lift| -> Vec<f64> {
            let Lift::Exact(pcurve) = lift else {
                panic!("a generator is a parameter line, got {lift:?}")
            };
            (0..=64)
                .map(|i| {
                    let t = reach * i as f64 / 64.0;
                    let uv = pcurve.eval(t);
                    k.eval(uv.x, uv.y).dist(line.eval(t))
                })
                .collect()
        };
        let largest = |distances: &[f64]| distances.iter().copied().fold(0.0, f64::max);

        // The generator itself: on it.
        let on = Line::new(k.apex(), g.normalized().expect("a generator has a direction"));
        let (lift, deviation) = along_generator(&k, &on, reach);
        assert!(deviation < MEASURED, "{deviation}");
        assert!(largest(&sampled(&on, &lift)) < MEASURED);

        // From beside the apex, running away from the generator: farthest at the end of the reach.
        let start = k.apex() + Vec3::new(3e-4, -2e-4, 1e-4);
        let away = (g + Vec3::new(0.3, -0.5, 0.2) * 1e-3)
            .normalized()
            .expect("near the generator");
        let leaving = Line::new(start, away);
        let (lift, deviation) = along_generator(&k, &leaving, reach);
        let distances = sampled(&leaving, &lift);
        assert!((deviation - largest(&distances)).abs() < MEASURED);
        assert!((deviation - distances[64]).abs() < MEASURED, "largest at the end");
        assert!(
            deviation > 2.0 * distances[0],
            "{deviation} against {} at the start",
            distances[0]
        );

        // From beside the apex along the normal, running towards the generator and half way to it over the reach:
        // farthest at the start, the distance from the apex.
        let beside = 4e-4;
        let towards = (g - n * (beside / (2.0 * reach)))
            .normalized()
            .expect("near the generator");
        let nearing = Line::new(k.apex() + n * beside, towards);
        let (lift, deviation) = along_generator(&k, &nearing, reach);
        let distances = sampled(&nearing, &lift);
        assert!((deviation - largest(&distances)).abs() < MEASURED);
        assert!(
            (deviation - beside).abs() < MEASURED,
            "largest at the start: {deviation}"
        );
        assert!(distances[64] < 0.75 * beside, "{} at the end", distances[64]);
    }

    #[test]
    fn the_generators_of_two_cones_whose_apices_lie_apart_within_the_tolerance_state_how_far_they_run_from_both() {
        // The cones of `two_cones_with_a_common_apex_meet_in_common_generators`, the tilted one moved across by 0.6 of
        // the tolerance: the apices are one within the tolerance, the lines start at the apex of the first cone and run
        // along generators of the second beside them, the distance of the apices away. Whichever cone is first.
        let tol = 100.0 * LINEAR_RESOLUTION;
        let apart = 0.6 * tol;
        let a = cone();
        let w = Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero");
        let b = cone_about(w, Vec3::X * apart);
        for (first, second) in [(&a, &b), (&b, &a)] {
            let x = first
                .intersect(second, &region(first, second), &Hints::default(), tol)
                .expect("a closed form");
            assert_eq!(x.branches.len(), 2, "the cones cross along two generators");
            within_its_deviation(first, second, &x);
            for br in &x.branches {
                assert!(matches!(br.curve, Curve::Line(_)));
                assert!(
                    (br.deviation - apart).abs() < MEASURED,
                    "{} stated, the apices {apart} apart",
                    br.deviation
                );
            }
        }
    }

    #[test]
    fn the_generator_along_which_two_cones_touch_states_how_far_it_runs_from_both() {
        // Half angles of 30° and the axes 60° apart: the cones touch along the generator between the axes. The second
        // moved across that generator by 0.6 of the tolerance.
        let tol = 100.0 * LINEAR_RESOLUTION;
        let apart = 0.6 * tol;
        let a = cone();
        let (sin, cos) = sin_cos(std::f64::consts::FRAC_PI_3);
        let b = cone_about(Vec3::new(sin, 0.0, cos), Vec3::Y * apart);
        for (first, second) in [(&a, &b), (&b, &a)] {
            let x = first
                .intersect(second, &region(first, second), &Hints::default(), tol)
                .expect("a closed form");
            assert_eq!(x.branches.len(), 1, "the cones touch along one generator");
            assert_eq!(x.branches[0].contact, Contact::Tangential);
            within_its_deviation(first, second, &x);
            assert!(
                (x.branches[0].deviation - apart).abs() < MEASURED,
                "{} stated, the apices {apart} apart",
                x.branches[0].deviation
            );
        }
    }

    #[test]
    fn a_sphere_meets_no_special_case() {
        let s = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 1.0));
        let c = cone();
        assert!(
            special(&s, &c, &region(&s, &c), &Hints::default(), TOL)
                .expect("no failure")
                .is_none()
        );
    }
}
