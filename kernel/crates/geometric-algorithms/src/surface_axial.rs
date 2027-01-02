//! The intersection of two surfaces of revolution about a common axis, in closed form: their profiles in a common half
//! plane through the axis are intersected as curves, and every point of the profiles turns about the axis into a
//! circle.
//!
//! Surfaces of revolution are the cylinder, the cone and the torus about their axis, the sphere about every axis
//! through its centre and the plane about every axis along its normal. Two of them have a common axis if their fixed
//! axes are the same, if the centre of a sphere lies on the fixed axis of the other, if the normal of a plane runs
//! along it; two spheres share the line through their centres, a plane and a sphere the normal through the centre.
//! Each decision is the rule for positions of the tolerance model: directions parallel if their angle times the size
//! of the search region is at most the tolerance, points on an axis within the tolerance.
//!
//! In the half plane through the axis spanned by x (the distance ρ from the axis) and z (the height h along it), the
//! profiles are: a plane the line h = h₀ for ρ ≥ 0, a cylinder the line ρ = R, a cone the ray from its apex, a sphere
//! the half circle ρ ≥ 0 about its centre, a torus the circle (or the arc of an apple or a lemon) of its tube. Each
//! profile carries the parameter v of its surface (a sphere off its own axis its latitude about the common one), so
//! that the parameter of an intersection point on the profile is the v of the circle on the surface.
//!
//! | Profiles | Result |
//! |---|---|
//! | cross at ρ > 0 | a circle about the axis with radius ρ, `Transversal` |
//! | touch at ρ > 0 | a circle, `Tangential` |
//! | meet on the axis | a point `Touching` |
//! | lie on each other | a region where the surfaces lie on each other |
//!
//! A circle is a line of constant v on a cylinder, a cone, a torus and a sphere about its own axis: its curve in the
//! parameter plane is exact, u = φ + s · t with φ the angle of the common x in the frame of the surface and s = ±1 by
//! the turn of the frame. On a plane it is exact as well (`on_plane`). On a sphere about another axis it is fitted,
//! split at a pole it runs through; a great circle through both poles is two half meridians with exact curves. A
//! circle is closed unless the parameter ranges of the search region on a periodic surface with an exact curve cut it
//! into arcs.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{Circle, Curve, CurveEval, Frame, Line, Line2, PCurve, Sphere, Surface, covers_period};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Meeting, Range, TARGET_DIVISOR, Vec2, Vec3, atan2, classify,
    compare_exact, compare_with_tolerance, larger_tolerance, largest_exact,
};

use crate::create::in_plane;
use crate::curve_distance::project;
use crate::surface_lift::{Lift, Lifted, Pair, Stop, emit};
use crate::surface_surface::{Geometry, Unclosed, orientation};
use crate::{
    CoincidentRegion, CurveIntersection, CurveOverlap, GeometricAlgorithmsCurve, IntersectionError, IntersectionPoint,
    Orientation, PointKind, SearchRegion,
};

/// The common axis of two surfaces with a right-handed frame on it: origin on the axis, z along it, x and y across.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Axis {
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    z: Vec3,
}

impl Axis {
    /// The axis through `origin` along the unit `z`, with x across it from the frame of the first surface where it has
    /// one, so that the result depends only on the pair.
    fn new(origin: Vec3, z: Vec3, hint: Vec3) -> Axis {
        let frame = Frame::new(origin, z, hint)
            .or_else(|| Frame::new(origin, z, Vec3::X))
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .expect("a direction is parallel to at most one of x and y");
        Axis {
            origin,
            x: frame.x(),
            y: frame.y(),
            z,
        }
    }

    /// The point at distance ρ from the axis in the half plane of x and at height h.
    fn at(&self, rho: f64, h: f64) -> Vec3 {
        self.origin + self.x * rho + self.z * h
    }

    /// The height of a point along the axis.
    fn height(&self, p: Vec3) -> f64 {
        (p - self.origin).dot(self.z)
    }
}

/// True if `s` turns about an axis into itself (see the module): only such a surface has a profile, and a plane is
/// one about every axis along its normal.
pub(crate) fn is_of_revolution(s: &Surface) -> bool {
    match s {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => true,
        Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => false,
    }
}

/// The fixed axis of a cylinder, a cone or a torus: a point on it and its direction.
fn fixed_axis(s: &Surface) -> Option<(Vec3, Vec3, Vec3)> {
    let f = match s {
        Surface::Cylinder(c) => c.frame(),
        Surface::Cone(c) => c.frame(),
        Surface::Torus(t) => t.frame(),
        Surface::Plane(_)
        | Surface::Sphere(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            return None;
        }
    };
    Some((f.origin(), f.z(), f.x()))
}

/// The common axis of the pair if it has one, see the module; directions are parallel by the rule for directions over
/// the space `space` of the search region. Reads nothing else of the region.
pub(crate) fn common_axis(a: &Surface, b: &Surface, space: &Box3, tol: f64) -> Option<Axis> {
    let size = space.diagonal();
    let parallel = |d: Vec3, e: Vec3| d.is_parallel_within(e, size, tol);
    // The distance of a point from the axis through o along z against the tolerance: within it the point is on it.
    let on_axis = |p: Vec3, o: Vec3, z: Vec3| classify((p - o).perpendicular_to(z).length(), tol) == Comparison::Within;
    let fixed = |s: &Surface, other: &Surface| -> Option<Axis> {
        let (o, z, x) = fixed_axis(s)?;
        let fits = match other {
            Surface::Cylinder(_) | Surface::Cone(_) | Surface::Torus(_) => {
                let (q, w, _) = fixed_axis(other).expect("a fixed axis");
                parallel(z, w) && on_axis(q, o, z)
            }
            Surface::Sphere(sp) => on_axis(sp.frame().origin(), o, z),
            Surface::Plane(p) => parallel(p.frame().z(), z),
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => false,
        };
        fits.then(|| Axis::new(o, z, x))
    };
    if let Some(axis) = fixed(a, b).or_else(|| fixed(b, a)) {
        return Some(axis);
    }
    match (a, b) {
        (Surface::Sphere(p), Surface::Sphere(q)) => {
            let (c, d) = (p.frame().origin(), q.frame().origin());
            let z = (d - c).normalized().unwrap_or(p.frame().z());
            Some(Axis::new(c, z, p.frame().x()))
        }
        (Surface::Sphere(s), Surface::Plane(p)) | (Surface::Plane(p), Surface::Sphere(s)) => {
            Some(Axis::new(s.frame().origin(), p.frame().z(), s.frame().x()))
        }
        _ => None,
    }
}

/// The profile of a surface in the half plane of the axis: a line or a circle there, parametrized by the v of the
/// surface (the latitude about the axis for a sphere off its own axis, ρ for a plane), over the range in which it lies
/// in the search region.
struct Profile {
    curve: Curve,
    t0: f64,
    t1: f64,
}

/// The range of heights and the largest distance from the axis over the box of the search region in space.
fn extent(axis: &Axis, region: &SearchRegion) -> (f64, f64, f64) {
    let corners = region.space.corners();
    let (lo, hi) = Range::hull(corners.map(|c| axis.height(c)))
        .expect("a box has corners")
        .ends();
    let far = largest_exact(
        corners
            .iter()
            .map(|&c| (c - axis.origin).perpendicular_to(axis.z).length()),
        0.0,
        "distances of the corners from the axis, the largest of which bounds them; a tie changes nothing",
    );
    (lo, hi, far)
}

/// The meet of a range of parameters with another; empty where they are apart by more than the parameter resolution.
/// Ranges that touch within the resolution meet in a range of a point, e.g. the range of heights of a region against
/// that of a cylinder whose rim it ends at, where a plane cuts it in the circle of the rim.
fn met(a: Range, b: Range) -> Option<Range> {
    match a.meet(b) {
        Meeting::Overlap(range) | Meeting::Touch(range) => Some(range),
        Meeting::Apart => None,
    }
}

/// The sign of the direction `d` along the axis: +1 or −1.
///
/// # Preconditions
/// `d` is a unit vector parallel to the axis (the fixed axis of a surface about the common one, or the own axis of a
/// sphere): d · z is ±1 within the angular resolution.
fn along(axis: &Axis, d: Vec3) -> f64 {
    match compare_exact(
        d.dot(axis.z),
        0.0,
        "a direction parallel to the axis: d · z is near ±1, its sign far from the rounding",
    ) {
        Ordering::Greater | Ordering::Equal => 1.0,
        Ordering::Less => -1.0,
    }
}

/// How far a curve taken for exact may lie off the circle it stands for: the target of the linear resolution, so that
/// the lane stays well within the tolerance of its edge, as for every exact lift. Depends on [`LINEAR_RESOLUTION`] and
/// [`TARGET_DIVISOR`].
const EXACT_LIFT_DEVIATION: f64 = LINEAR_RESOLUTION / TARGET_DIVISOR;

/// True if the axis of the sphere `sp` is the common axis `axis`: the sine of the angle between them times the radius,
/// by which a circle tilted by it leaves a line of constant v, within [`EXACT_LIFT_DEVIATION`]. About its own axis a
/// circle is a line of constant v on the sphere; about another one its curve there is fitted.
fn about_own_axis(sp: &Sphere, axis: &Axis) -> bool {
    sp.frame()
        .z()
        .is_parallel_within(axis.z, sp.radius(), EXACT_LIFT_DEVIATION)
}

/// The profile of `s` about `axis` within the search region (`uv` its parameter range on `s`); empty if it misses the
/// region.
fn profile(s: &Surface, axis: &Axis, uv: Box2, region: &SearchRegion) -> Option<Profile> {
    let (h_lo, h_hi, far) = extent(axis, region);
    let v_range = Range::new(uv.min.y, uv.max.y);
    let (curve, range) = match s {
        Surface::Plane(p) => {
            let h = axis.height(p.frame().origin());
            (Curve::Line(Line::new(axis.at(0.0, h), axis.x)), Range::new(0.0, far))
        }
        Surface::Cylinder(c) => {
            let f = c.frame();
            let sign = along(axis, f.z());
            let h = axis.height(f.origin());
            let line = Curve::Line(Line::new(axis.at(c.radius(), h), axis.z * sign));
            // v runs along ±z from the height of the origin; the heights of the region bound it, in either order.
            let by_height = Range::spanning((h_lo - h) * sign, (h_hi - h) * sign);
            (line, met(v_range, by_height)?)
        }
        Surface::Cone(c) => {
            let f = c.frame();
            let sign = along(axis, f.z());
            let (sin, cos) = pm_numerics::sin_cos(c.half_angle());
            let h = axis.height(f.origin());
            let direction = axis.x * sin + axis.z * (cos * sign);
            let line = Curve::Line(Line::new(axis.at(c.radius(), h), direction));
            let by_height = Range::spanning((h_lo - h) * sign / cos, (h_hi - h) * sign / cos);
            let by_distance = Range::new(c.apex_v(), (far - c.radius()) / sin);
            (line, met(met(v_range, by_height)?, by_distance)?)
        }
        Surface::Sphere(sp) => {
            let h = axis.height(sp.frame().origin());
            let frame = Frame::from_axes(axis.at(0.0, h), axis.x, axis.z, axis.x.cross(axis.z));
            let half = Curve::Circle(Circle::new(frame, sp.radius()));
            // About its own axis the latitude is ±v of the sphere, and the region bounds it.
            let latitudes = Range::new(-FRAC_PI_2, FRAC_PI_2);
            let range = if about_own_axis(sp, axis) {
                met(latitudes, v_range.scaled(along(axis, sp.frame().z())))?
            } else {
                latitudes
            };
            (half, range)
        }
        Surface::Torus(t) => {
            let f = t.frame();
            let sign = along(axis, f.z());
            let h = axis.height(f.origin());
            let tube = Frame::from_axes(
                axis.at(t.major(), h),
                axis.x,
                axis.z * sign,
                axis.x.cross(axis.z * sign),
            );
            let circle = Curve::Circle(Circle::new(tube, t.minor()));
            let valid = if t.is_spindle() {
                Range::new(-t.spindle_end(), t.spindle_end())
            } else {
                Range::new(-PI, PI)
            };
            let narrow = !covers_period(v_range.lo(), v_range.hi(), TAU);
            let v = match (t.is_spindle(), narrow) {
                (true, true) => met(valid, v_range)?,
                (false, true) => v_range,
                (_, false) => valid,
            };
            (circle, v)
        }
        Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            unreachable!("only surfaces of revolution have a profile")
        }
    };
    Some(Profile {
        curve,
        t0: range.lo(),
        t1: range.hi(),
    })
}

/// How the parameter t of a circle about the axis maps to u on a surface with an exact curve: u = φ + s · t.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Turn {
    pub(crate) phi: f64,
    pub(crate) sign: f64,
}

impl Turn {
    /// The turn of a circle whose frame has the axes `x` and `y` across the axis of a periodic surface with the frame
    /// `frame`: φ the angle of `x` in the frame, s the sign of the turn of (`x`, `y`) seen in the frame.
    ///
    /// # Preconditions
    /// `x` and `y` are perpendicular unit vectors perpendicular to the z of `frame`.
    pub(crate) fn of(frame: &Frame, x: Vec3, y: Vec3) -> Turn {
        let x = frame.local_vector(x).xy();
        let y = frame.local_vector(y).xy();
        Turn {
            phi: x.azimuth(),
            sign: match compare_exact(
                x.cross(y),
                0.0,
                "the turn of perpendicular unit vectors across the axis: x × y is ±1, its sign far from the rounding",
            ) {
                Ordering::Greater | Ordering::Equal => 1.0,
                Ordering::Less => -1.0,
            },
        }
    }

    /// The exact curve of the circle on the surface at `v`: the line of constant v with u = φ + s · t.
    pub(crate) fn line(self, v: f64) -> PCurve {
        PCurve::Line2(Line2::new(Vec2::new(self.phi, v), Vec2::new(self.sign, 0.0)))
    }
}

/// The turn of a periodic surface about the axis whose frame is `frame`, see [`Turn::of`].
fn turn(frame: &Frame, axis: &Axis) -> Turn {
    Turn::of(frame, axis.x, axis.y)
}

/// The exact curve of a circle about the axis on a periodic surface, see [`Turn::line`].
fn line(turn: Turn, v: f64) -> Lift {
    Lift::Exact(turn.line(v))
}

/// The curve of the circle at (ρ, h) (parameter `v` on the profile of `s`) on `s`, with the bound of the distance by
/// which it moves the points of the circle: on a plane that of the conversion ([`crate::create::on_plane`]), on a
/// sphere that of [`sphere_lift`], 0 on every other surface, whose exact curve is a line of its parameter plane through
/// the circle itself.
///
/// # Errors
/// [`Unclosed::Traced`] if the circle does not lie in a plane within the linear resolution
/// ([`crate::create::in_plane`]).
fn lift(s: &Surface, axis: &Axis, circle: &Curve, v: f64) -> Result<(Lift, f64), Unclosed> {
    let lift = match s {
        Surface::Plane(p) => {
            let Some((pcurve, shift)) = in_plane(circle, p, 0.0, TAU) else {
                return Err(Unclosed::Traced);
            };
            return Ok((Lift::Exact(pcurve), shift));
        }
        Surface::Cylinder(c) => line(turn(c.frame(), axis), v),
        Surface::Cone(c) => line(turn(c.frame(), axis), v),
        Surface::Torus(t) => line(turn(t.frame(), axis), v),
        Surface::Sphere(sp) => return Ok(sphere_lift(sp, axis, circle)),
        Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            unreachable!("only surfaces of revolution lift circles")
        }
    };
    Ok((lift, 0.0))
}

/// The curve of a circle about the axis on a sphere, see [`Lift`], with the bound of the distance by which it moves the
/// points of the circle: 0 but for a great circle taken for one through both poles.
///
/// A great circle that runs through the poles within the linear resolution runs through them, as it stops there
/// ([`poles_on`]): in the parameter plane it is two half meridians, off the circle by what it misses the poles by. No
/// curve can be fitted to it there, since beside a pole it turns by half a period over the distance it misses it by.
fn sphere_lift(sp: &Sphere, axis: &Axis, circle: &Curve) -> (Lift, f64) {
    let f = sp.frame();
    if about_own_axis(sp, axis) {
        let Curve::Circle(c) = circle else {
            unreachable!("the curve about an axis is a circle")
        };
        let local = f.local(c.frame().origin() + c.frame().x() * c.radius());
        let v = atan2(local.z, local.radial_distance());
        return (line(turn(f, axis), v), 0.0);
    }
    let Curve::Circle(c) = circle else {
        unreachable!("the curve about an axis is a circle")
    };
    // Every other circle is fitted.
    meridian_lift(sp, c).unwrap_or((Lift::Fitted, 0.0))
}

/// The curve on a sphere of a great circle in a plane through the axis of the sphere, which runs through both poles
/// along two meridians, exactly ([`Lift::Meridian`]), with the bound of the distance by which it moves the points of
/// the circle. Empty for every other circle: the centre and the radius are those of the sphere within the linear
/// resolution, and the unit normal is perpendicular to the axis over the radius within it.
///
/// # Cost
/// O(1).
pub(crate) fn meridian_lift(sp: &Sphere, c: &Circle) -> Option<(Lift, f64)> {
    let f = sp.frame();
    let great = c.frame().origin().coincides(f.origin(), LINEAR_RESOLUTION)
        && compare_with_tolerance(c.radius(), sp.radius(), LINEAR_RESOLUTION) == Comparison::Within
        && c.frame()
            .z()
            .is_perpendicular_within(f.z(), sp.radius(), LINEAR_RESOLUTION);
    if !great {
        return None;
    }
    let north = f.origin() + f.z() * sp.radius();
    let t_north = c.frame().local(north).azimuth();
    let x = f.local_vector(c.frame().radial(t_north - FRAC_PI_2)).xy();
    // The meridians are the circle moved onto the centre and the radius of the sphere and turned about x by the
    // angle between its plane and the axis.
    let moved = c.frame().origin().dist(f.origin())
        + (c.radius() - sp.radius()).abs()
        + c.frame().z().dot(f.z()).abs() * sp.radius();
    Some((Lift::Meridian(x.azimuth(), t_north - FRAC_PI_2), moved))
}

/// The parameters at which a circle runs through a pole of a sphere: the poles within the linear resolution of it.
fn poles_on(circle: &Circle, s: &Surface) -> Vec<f64> {
    let Surface::Sphere(sp) = s else {
        return Vec::new();
    };
    let f = sp.frame();
    [1.0, -1.0]
        .into_iter()
        .filter_map(|sign| {
            let pole = f.origin() + f.z() * (sp.radius() * sign);
            let local = circle.frame().local(pole);
            let t = local.azimuth();
            circle.eval(t).coincides(pole, LINEAR_RESOLUTION).then_some(t)
        })
        .collect()
}

/// The intersection of two surfaces of revolution about a common axis, see the module. Empty if they have none.
///
/// # Errors
/// [`Unclosed::Traced`] where a circle does not lie in a plane within the linear resolution, which its exact curve
/// needs ([`crate::create::in_plane`]); [`Unclosed::Failed`] if a profile intersection or a fit fails.
pub(crate) fn axial(a: &Surface, b: &Surface, region: &SearchRegion, tol: f64) -> Result<Option<Geometry>, Unclosed> {
    let Some(axis) = common_axis(a, b, &region.space, tol) else {
        return Ok(None);
    };
    about(a, b, &axis, region, tol).map(Some)
}

/// The profiles of two surfaces about their common axis and how they meet: the one reading of the profiles behind
/// the whole intersection ([`about`]) and behind the question alone whether the surfaces lie on each other
/// ([`lying_about`]).
struct Profiles<'p> {
    a: &'p Surface,
    b: &'p Surface,
    axis: &'p Axis,
    region: &'p SearchRegion,
    tol: f64,
    pa: Profile,
    pb: Profile,
    meet: CurveIntersection,
}

impl<'p> Profiles<'p> {
    /// The profiles of `a` and `b` about their common axis `axis` ([`common_axis`] over the space of `region`) with
    /// their intersection. Empty if one of them misses the region.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the intersection of the profiles fails.
    fn of(
        a: &'p Surface,
        b: &'p Surface,
        axis: &'p Axis,
        region: &'p SearchRegion,
        tol: f64,
    ) -> Result<Option<Profiles<'p>>, IntersectionError> {
        let (Some(pa), Some(pb)) = (
            profile(a, axis, region.uv_a, region),
            profile(b, axis, region.uv_b, region),
        ) else {
            return Ok(None);
        };
        let meet = pa.curve.intersect_curve(&pb.curve, pa.t0, pa.t1, pb.t0, pb.t1, tol)?;
        Ok(Some(Profiles {
            a,
            b,
            axis,
            region,
            tol,
            pa,
            pb,
            meet,
        }))
    }

    /// Adds what the points where the profiles meet turn into about the axis to `geometry`: a circle per point off
    /// the axis, a point `Touching` on it.
    ///
    /// # Errors
    /// [`Unclosed::Traced`] where a circle does not lie in a plane within the linear resolution, which its exact
    /// curve needs ([`crate::create::in_plane`]); [`Unclosed::Failed`] if a fit fails.
    fn circles(&self, geometry: &mut Geometry) -> Result<(), Unclosed> {
        let Profiles {
            a,
            b,
            axis,
            region,
            tol,
            pa,
            pb,
            meet,
        } = self;
        let (a, b, tol) = (*a, *b, *tol);
        for p in &meet.points {
            // Against a plane the circle lies in it: at the point of the profile of the plane, which keeps its height,
            // and on the other profile at the foot of that point; off it only as far as the plane tilts against the
            // axis within the rule for directions, which its lift reports. A touch of the profiles within the tolerance
            // (e.g. over a range of the other profile shorter than the tolerance, where every direction counts as
            // parallel) lies anywhere within the tolerance, and a circle off the plane by more than the linear
            // resolution has no exact curve in it.
            let (at, ta, sb) = match (a, b) {
                (Surface::Plane(_), _) => {
                    let at = pa.curve.eval(p.t);
                    (at, p.t, project(&pb.curve, at, pb.t0, pb.t1).0)
                }
                (_, Surface::Plane(_)) => {
                    let at = pb.curve.eval(p.s);
                    (at, project(&pa.curve, at, pa.t0, pa.t1).0, p.s)
                }
                _ => (p.position, p.t, p.s),
            };
            let (rho, h) = ((at - axis.origin).dot(axis.x), axis.height(at));
            // The distance of the point from the axis in the half plane against the tolerance: beyond it on the other
            // side the point belongs to no profile, within it the circle shrinks to a point on the axis.
            let on_axis = match classify(rho, tol) {
                Comparison::Less => continue,
                Comparison::Within => true,
                Comparison::Greater => false,
            };
            if on_axis {
                let position = axis.at(0.0, h);
                geometry.points.push(IntersectionPoint {
                    position,
                    uv_a: crate::surface_distance::project(a, position, region.uv_a).0,
                    uv_b: crate::surface_distance::project(b, position, region.uv_b).0,
                    kind: PointKind::Touching,
                    hint: None,
                });
                continue;
            }
            let frame = Frame::from_axes(axis.at(0.0, h), axis.x, axis.y, axis.z);
            let c = Circle::new(frame, rho);
            let circle = Curve::Circle(c);
            let ((la, shift_a), (lb, shift_b)) = (lift(a, axis, &circle, ta)?, lift(b, axis, &circle, sb)?);
            if !circle.bounding_box(0.0, TAU).intersects(&region.space) {
                continue;
            }
            // A curve on a sphere off its own axis ends at every pole it runs through.
            let mut stops = Vec::new();
            for (l, s) in [(&la, a), (&lb, b)] {
                if !matches!(l, Lift::Exact(_)) {
                    stops.extend(poles_on(&c, s).into_iter().map(Stop::Pole));
                }
            }
            let lifted = Lifted {
                curve: &circle,
                range: (0.0, TAU, true),
                lifts: [&la, &lb],
                stops: &stops,
                contact: p.contact,
                // The circle lies on both surfaces of revolution about their axis; a lift onto a plane moves its
                // points by up to the linear resolution, as far as the plane may lie from it.
                deviation: larger_tolerance(shift_a, shift_b),
            };
            emit(Pair { a, b, region, tol }, &lifted, geometry)?;
        }
        Ok(())
    }

    /// How the normals of the surfaces lie on the section `overlap` of the profiles.
    fn orientation_on(&self, overlap: &CurveOverlap) -> Orientation {
        let middle = self.pa.curve.eval((overlap.t0 + overlap.t1) / 2.0);
        orientation(self.a, self.b, middle, self.region)
    }

    /// See [`lying_about`].
    fn lying(&self) -> Result<Option<Orientation>, Unclosed> {
        let Some(first) = self.meet.overlaps.first() else {
            return Ok(None);
        };
        self.circles(&mut Geometry::default())?;
        Ok(Some(self.orientation_on(first)))
    }
}

/// The intersection of two surfaces of revolution about their common axis `axis` ([`common_axis`] over the space of
/// `region`), see the module.
///
/// # Errors
/// As [`axial`].
fn about(a: &Surface, b: &Surface, axis: &Axis, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    let Some(profiles) = Profiles::of(a, b, axis, region, tol)? else {
        return Ok(Geometry::default());
    };
    let mut geometry = Geometry::default();
    profiles.circles(&mut geometry)?;
    for o in &profiles.meet.overlaps {
        geometry.regions.push(CoincidentRegion {
            orientation: profiles.orientation_on(o),
        });
    }
    Ok(geometry)
}

/// How two surfaces of revolution lie on each other about their common axis `axis` ([`common_axis`] over the space of
/// `region`): the orientation of the first region of [`about`], empty if it has none. The question alone costs no
/// curve in a parameter plane where the profiles have no overlap, or nothing but overlaps.
///
/// Where the profiles have both an overlap and a point beside it (the tubes of two tori that overlap on one side and
/// touch on the other), the point still turns into its circle, and a failure there is the answer, as in [`about`].
/// Without an overlap the answer is empty whatever the circles do.
///
/// # Errors
/// As [`axial`], the circles only where the profiles also overlap.
pub(crate) fn lying_about(
    a: &Surface,
    b: &Surface,
    axis: &Axis,
    region: &SearchRegion,
    tol: f64,
) -> Result<Option<Orientation>, Unclosed> {
    let Some(profiles) = Profiles::of(a, b, axis, region, tol)? else {
        return Ok(None);
    };
    profiles.lying()
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Cone, Cylinder, DomainLimit, PCurveEval, Plane, SurfaceEval, Torus};
    use pm_numerics::{Box2, Vec2};

    use super::*;
    use crate::{BranchEnds, Contact, CurvePoint, GeometricAlgorithmsSurface, Hints};

    use crate::surface_test_support::{TOL, frame, on_both, region, same_as_traced};

    #[test]
    fn a_plane_cuts_a_sphere_in_a_circle_about_its_normal() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 0.5, 0.0), Vec3::Z), 3.0));
        // Parallel to the equator: an exact line of constant latitude.
        let flat = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.2), Vec3::Z)));
        let x = same_as_traced(&flat, &sphere);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        assert!(matches!(x.branches[0].pcurve_b, PCurve::Line2(_)));
        let Curve::Circle(c) = &x.branches[0].curve else {
            panic!("a circle");
        };
        assert!((c.radius() - pm_numerics::sqrt(3.0 * 3.0 - 1.2 * 1.2)).abs() < 1e-12);
        // Oblique: still a circle, its curve on the sphere fitted.
        let oblique = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.3, 0.2, 1.0))));
        let x = same_as_traced(&oblique, &sphere);
        assert_eq!(x.branches.len(), 1);
        assert!(matches!(x.branches[0].curve, Curve::Circle(_)));
        assert!(matches!(x.branches[0].pcurve_b, PCurve::Nurbs2(_)));
    }

    #[test]
    fn a_plane_through_the_axis_of_a_sphere_cuts_two_half_meridians() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let half = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0))));
        let x = sphere
            .intersect(&half, &region(&sphere, &half), &Hints::default(), TOL)
            .expect("a closed form");
        on_both(&sphere, &half, &x);
        assert_eq!(x.branches.len(), 2, "split at both poles");
        for br in &x.branches {
            assert!(
                matches!(br.pcurve_a, PCurve::Line2(_)),
                "a meridian is a line of constant u"
            );
            let BranchEnds::Open(s, e) = br.ends else {
                panic!("open at the poles");
            };
            for i in [s, e] {
                assert_eq!(x.points[i].kind, PointKind::Boundary(Some(DomainLimit::Pole)));
                assert!((x.points[i].position.z.abs() - 2.0).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn a_great_circle_beside_the_poles_within_the_resolution_is_the_one_through_them() {
        // A plane through the centre of a sphere, turned out of its axis so that its circle misses the poles by a share
        // of the linear resolution: it stops at the poles, and between them it is a half meridian, which its deviation
        // states. Beyond the resolution it runs past the poles, a closed curve.
        let radius = 5.0;
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), radius));
        for share in [0.0, 0.05, 0.15, 0.5, 0.9] {
            let missed = share * LINEAR_RESOLUTION;
            let normal = Vec3::new(1.0, 1.0, 0.0).normalized().expect("a direction") + Vec3::Z * (missed / radius);
            let half = Surface::Plane(Plane::new(frame(Vec3::ZERO, normal)));
            let x = sphere
                .intersect(&half, &region(&sphere, &half), &Hints::default(), TOL)
                .expect("a closed form");
            assert_eq!(x.branches.len(), 2, "split at both poles, {missed} beside them");
            for br in &x.branches {
                assert!(matches!(br.pcurve_a, PCurve::Line2(_)), "a line of constant u");
                assert!(matches!(br.ends, BranchEnds::Open(..)), "open at the poles");
                assert!(br.deviation >= missed * (1.0 - 1e-9), "{} for {missed}", br.deviation);
                for k in 0..=16 {
                    let t = br.t0 + (br.t1 - br.t0) * f64::from(k) / 16.0;
                    let uv = br.pcurve_a.eval(t);
                    let off = sphere.eval(uv.x, uv.y).dist(br.curve.eval(t));
                    assert!(off <= br.deviation + 1e-12, "{off} off the meridian at {t}");
                }
            }
        }
    }

    #[test]
    fn coaxial_surfaces_meet_in_circles() {
        let z = Vec3::Z;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 2.0));
        let cone = Surface::Cone(Cone::new(frame(Vec3::new(0.0, 0.0, -1.0), z), 1.0, 0.4));
        let x = same_as_traced(&cylinder, &cone);
        assert_eq!(x.branches.len(), 1);
        assert!(
            matches!(x.branches[0].pcurve_a, PCurve::Line2(_)) && matches!(x.branches[0].pcurve_b, PCurve::Line2(_))
        );
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(0.0, 0.0, 0.5), z), 3.0));
        let x = same_as_traced(&cylinder, &sphere);
        assert_eq!(x.branches.len(), 2, "two latitude circles");
        let torus = Surface::Torus(Torus::new(frame(Vec3::new(0.0, 0.0, 0.3), -z), 2.5, 1.0));
        let x = same_as_traced(&cylinder, &torus);
        assert_eq!(x.branches.len(), 2, "the cylinder through the tube");
        let x = same_as_traced(&sphere, &torus);
        assert!(!x.branches.is_empty());
        let other = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 1.0, 1.0), z), 2.5));
        let x = same_as_traced(&sphere, &other);
        assert_eq!(x.branches.len(), 1, "two spheres meet in one circle");
    }

    #[test]
    fn touching_surfaces_meet_in_a_tangential_circle_or_a_point() {
        let z = Vec3::Z;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 2.0));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(0.0, 0.0, 1.0), z), 2.0));
        let r = region(&cylinder, &sphere);
        let x = cylinder
            .intersect(&sphere, &r, &Hints::default(), TOL)
            .expect("a closed form");
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 3.0), z)));
        let x = plane
            .intersect(&sphere, &region(&plane, &sphere), &Hints::default(), TOL)
            .expect("a closed form");
        assert!(x.branches.is_empty());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].kind, PointKind::Touching);
        assert!(x.points[0].position.dist(Vec3::new(0.0, 0.0, 3.0)) < 1e-9);
    }

    #[test]
    fn a_plane_across_the_axis_tilted_within_the_resolution_touches_a_torus_in_its_circle() {
        // A torus touched by the plane across its axis at the height of its tube, the plane tilted by 3.75·10⁻¹¹ as the
        // side of a sweep from the residues of a sketch (bug report 2026-11-11-155044): the closed form, the circle of
        // the major radius as a tangential branch, as for the plane without the tilt.
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 8.0, 2.0));
        let touch = |tilt: f64| {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 2.0), Vec3::new(tilt, 0.0, 1.0))));
            axial(&plane, &torus, &region(&plane, &torus), TOL)
                .expect("a closed form")
                .expect("a common axis")
        };
        for tilt in [0.0, 3.75e-11] {
            let x = touch(tilt);
            assert_eq!(x.branches.len(), 1, "{x:?}");
            let branch = &x.branches[0];
            assert_eq!(branch.contact, Contact::Tangential);
            let Curve::Circle(c) = &branch.curve else {
                panic!("a circle, got {:?}", branch.curve);
            };
            assert!((c.radius() - 8.0).abs() < 1e-9 && c.frame().origin().dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-9);
            // The deviation holds how far the circle lies off the plane, which its lift moved it onto: 0 without the
            // tilt, above the largest measured distance with it.
            let n = Vec3::new(tilt, 0.0, 1.0).normalized().expect("not zero");
            let off = (0..=360)
                .map(|k| {
                    let t = branch.t0 + (branch.t1 - branch.t0) * k as f64 / 360.0;
                    ((branch.curve.eval(t) - Vec3::new(0.0, 0.0, 2.0)).dot(n)).abs()
                })
                .fold(0.0, f64::max);
            if tilt == 0.0 {
                assert_eq!(branch.deviation, 0.0, "{branch:?}");
            } else {
                assert!(
                    branch.deviation > 0.0 && branch.deviation >= off,
                    "{} against {off}",
                    branch.deviation
                );
            }
        }
    }

    #[test]
    fn the_range_of_u_cuts_a_circle_into_an_arc() {
        let z = Vec3::Z;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 2.0));
        let cap = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), z)));
        let mut r = region(&cap, &cylinder);
        r.uv_b = Box2::new(Vec2::new(1.0, -5.0), Vec2::new(2.5, 5.0));
        let x = cap
            .intersect(&cylinder, &r, &Hints::default(), TOL)
            .expect("a closed form");
        assert_eq!(x.branches.len(), 1);
        let br = &x.branches[0];
        assert!(matches!(br.ends, BranchEnds::Open(..)));
        assert!((br.t1 - br.t0 - 1.5).abs() < 1e-9, "the arc of 1.5 radians: {br:?}");
        on_both(&cap, &cylinder, &x);
    }

    #[test]
    fn a_plane_at_the_end_of_a_short_profile_cuts_its_circle_exactly_in_the_plane() {
        // The cap z = 1 at the end of the range of v of the cylinder, in a space that reaches the tolerance beyond
        // it (as two faces meeting at an edge give it): the profile of the cylinder is only one tolerance long, every
        // direction is parallel over it, and the profiles touch somewhere along it. The circle still lies in the
        // plane, exactly, and on the cylinder at v = 1. The tolerance of three resolutions puts the middle of the
        // profile more than the linear resolution off the plane.
        let tol = 3.0 * TOL;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let cap = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)));
        let mut r = region(&cylinder, &cap);
        r.uv_a = Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 1.0));
        r.space = pm_numerics::Box3::new(Vec3::new(-3.0, -3.0, 1.0 - tol), Vec3::new(3.0, 3.0, 1.0 + tol));
        let x = axial(&cylinder, &cap, &r, tol)
            .expect("a closed form")
            .expect("a common axis");
        assert_eq!(x.branches.len(), 1);
        let br = &x.branches[0];
        let Curve::Circle(c) = &br.curve else {
            panic!("a circle");
        };
        assert_eq!(c.frame().origin().z, 1.0, "the circle lies in the plane");
        assert!((c.radius() - 2.0).abs() <= tol);
        let PCurve::Line2(on_cylinder) = &br.pcurve_a else {
            panic!("a line of constant v");
        };
        assert!((on_cylinder.origin().y - 1.0).abs() < 1e-12, "{on_cylinder:?}");
    }

    #[test]
    fn a_circle_cut_by_a_range_across_its_start_stays_one_arc() {
        // The circle starts at u = 0 of the cylinder; the range [−0.5, 0.5] holds the arc across its start.
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let cap = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)));
        let mut r = region(&cap, &cylinder);
        r.uv_b = Box2::new(Vec2::new(-0.5, -5.0), Vec2::new(0.5, 5.0));
        let x = cap
            .intersect(&cylinder, &r, &Hints::default(), TOL)
            .expect("a closed form");
        on_both(&cap, &cylinder, &x);
        assert_eq!(
            x.branches.len(),
            1,
            "one arc, not two meeting where the parameter of the circle begins"
        );
        assert!(
            (x.branches[0].t1 - x.branches[0].t0 - 1.0).abs() < 1e-9,
            "{:?}",
            x.branches[0]
        );
    }

    /// The surfaces and the region of a question about their common axis, for [`about`] and [`lying_about`] alike.
    fn both_answers(a: &Surface, b: &Surface, r: &SearchRegion) -> (Option<Orientation>, Option<Orientation>) {
        let axis = common_axis(a, b, &r.space, TOL).expect("a common axis");
        let whole = about(a, b, &axis, r, TOL).expect("a closed form");
        let alone = lying_about(a, b, &axis, r, TOL).expect("a closed form");
        (whole.regions.first().map(|g| g.orientation), alone)
    }

    /// A torus about the z axis whose tube is the circle in the half plane, with the range `v` of its parameter v.
    fn tube(v: (f64, f64)) -> (Surface, Box2) {
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 5.0, 1.0));
        (torus, Box2::new(Vec2::new(0.0, v.0), Vec2::new(TAU, v.1)))
    }

    #[test]
    fn the_question_alone_answers_as_the_whole_intersection() {
        let z = Vec3::Z;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 2.0));
        let turned = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0, 1.0), -z), 2.0));
        let wider = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 3.0));
        let cone = Surface::Cone(Cone::new(frame(Vec3::ZERO, z), 2.0, 0.4));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, z), 2.0));
        let tilted = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::new(0.3, 0.2, 1.0)), 2.0));
        let flat = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), z)));
        let cases = [
            (&cylinder, &turned, true),
            (&cylinder, &wider, false),
            (&cylinder, &cone, false),
            (&cylinder, &sphere, false),
            (&cylinder, &flat, false),
            (&sphere, &tilted, true),
            (&tilted, &sphere, true),
            (&sphere, &flat, false),
        ];
        for (a, b, lying) in cases {
            let (whole, alone) = both_answers(a, b, &region(a, b));
            assert_eq!(alone, whole, "{a:?} against {b:?}");
            assert_eq!(alone.is_some(), lying, "{a:?} against {b:?}");
        }
    }

    #[test]
    fn a_point_of_the_profiles_beside_an_overlap_keeps_the_answer_of_the_whole_intersection() {
        // Two ranges of the tube, overlapping on [3, 4] and touching where the second ends a period after the first
        // starts: the circle of a point beside the region of the overlap.
        let (a, range_a) = tube((0.0, 4.0));
        let (b, range_b) = tube((3.0, TAU));
        let mut r = region(&a, &b);
        (r.uv_a, r.uv_b) = (range_a, range_b);
        let axis = common_axis(&a, &b, &r.space, TOL).expect("a common axis");
        let profiles = Profiles::of(&a, &b, &axis, &r, TOL)
            .expect("the profiles meet")
            .expect("both in the region");
        assert_eq!(profiles.meet.overlaps.len(), 1);
        assert_eq!(profiles.meet.points.len(), 1);
        let (whole, alone) = both_answers(&a, &b, &r);
        assert_eq!(alone, whole);
        assert_eq!(alone, Some(Orientation::Same));
    }

    #[test]
    fn a_circle_that_fails_beside_an_overlap_keeps_the_pair_from_lying_on_each_other() {
        // The state of a pair whose point beside an overlap fails, from the profiles of a plane and a cylinder that
        // the plane does not stand square on: the circle at the point lies off the plane by more than its exact curve
        // there allows. No two real profiles of this pair have an overlap; the decision is what is under test.
        let tilted = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::new(0.3, 0.0, 1.0))));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let r = region(&tilted, &cylinder);
        let axis = Axis::new(Vec3::ZERO, Vec3::Z, Vec3::X);
        let line = |d: Vec3| Curve::Line(Line::new(axis.at(2.0, 0.0), d));
        let profile = |d: Vec3| Profile {
            curve: line(d),
            t0: 0.0,
            t1: 1.0,
        };
        let point = CurvePoint {
            t: 0.0,
            s: 0.0,
            position: axis.at(2.0, 0.0),
            contact: Contact::Transversal,
        };
        let overlap = CurveOverlap {
            t0: 0.5,
            t1: 1.0,
            s0: 0.5,
            s1: 1.0,
            same_direction: true,
            deviation: 0.0,
        };
        let with = |points: Vec<CurvePoint>| Profiles {
            a: &tilted,
            b: &cylinder,
            axis: &axis,
            region: &r,
            tol: TOL,
            pa: profile(axis.x),
            pb: profile(axis.z),
            meet: CurveIntersection {
                points,
                overlaps: vec![overlap],
            },
        };
        assert!(matches!(with(vec![point]).lying(), Err(Unclosed::Traced)));
        assert!(matches!(with(Vec::new()).lying(), Ok(Some(_))));
    }

    #[test]
    fn only_surfaces_that_turn_into_themselves_are_of_revolution() {
        let z = Vec3::Z;
        for s in [
            Surface::Plane(Plane::new(frame(Vec3::ZERO, z))),
            Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, z), 2.0)),
            Surface::Cone(Cone::new(frame(Vec3::ZERO, z), 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame(Vec3::ZERO, z), 2.0)),
            Surface::Torus(Torus::new(frame(Vec3::ZERO, z), 5.0, 1.0)),
        ] {
            assert!(is_of_revolution(&s), "{s:?}");
        }
        assert!(!is_of_revolution(&crate::surface_test_support::growing_blend()));
    }

    #[test]
    fn a_circle_through_a_pole_of_a_sphere_ends_there() {
        // A plane through the north pole, tilted: the circle runs through the pole, where its curve on the sphere
        // jumps in longitude; it is one arc from the pole round to it.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let tilted = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.5, 0.0, 1.0))));
        let x = tilted
            .intersect(&sphere, &region(&tilted, &sphere), &Hints::default(), TOL)
            .expect("a closed form");
        on_both(&tilted, &sphere, &x);
        assert_eq!(x.branches.len(), 1);
        let BranchEnds::Open(s, e) = x.branches[0].ends else {
            panic!("open at the pole");
        };
        for i in [s, e] {
            assert_eq!(x.points[i].kind, PointKind::Boundary(Some(DomainLimit::Pole)));
            assert!(x.points[i].position.dist(Vec3::new(0.0, 0.0, 2.0)) < 1e-9);
        }
    }

    #[test]
    fn a_circle_through_a_pole_of_both_spheres_is_one_arc_from_the_pole_round_to_it() {
        // Two spheres of radius 2 whose centres lie 2 apart, each with a pole at the origin, which lies on both: their
        // circle runs through the pole of each at the same parameter. The two stops there gave a piece of no length
        // between them, which no curve in the parameter plane fits; the circle is one arc from the pole round to it.
        let along = Vec3::new(1.0, pm_numerics::sqrt(3.0), 0.0);
        let a = Surface::Sphere(Sphere::new(frame(Vec3::new(2.0, 0.0, 0.0), Vec3::X), 2.0));
        let b = Surface::Sphere(Sphere::new(frame(along, along), 2.0));
        let x = a
            .intersect(&b, &region(&a, &b), &Hints::default(), TOL)
            .expect("a closed form");
        on_both(&a, &b, &x);
        assert_eq!(x.branches.len(), 1);
        let BranchEnds::Open(s, e) = x.branches[0].ends else {
            panic!("open at the pole");
        };
        for i in [s, e] {
            assert!(x.points[i].position.dist(Vec3::ZERO) < 1e-9);
        }
        let branch = &x.branches[0];
        assert!((branch.t1 - branch.t0 - TAU).abs() < 1e-12, "the whole circle");
    }
}
