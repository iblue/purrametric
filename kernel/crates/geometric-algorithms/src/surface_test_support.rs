//! Checks shared by the tests of the closed forms of the intersection of two surfaces: a search region for a pair,
//! that every branch lies on both surfaces, and the closed form against tracing, the general way; and the blend
//! surfaces the tests of the procedural ways share.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, CurveEval, Cylinder, Frame, Law, Line,
    NormalSide, PCurveEval, Plane, Sample, Surface, SurfaceEval,
};
use pm_numerics::{Box2, Box3, FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, sin_cos};

use crate::surface_traced::traced;
use crate::{
    BranchEnds, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve, GeometricAlgorithmsSurface, Hints,
    IntersectionBranch, SearchRegion, SurfaceIntersection,
};

/// The tolerance of the tests: the linear resolution.
pub(crate) const TOL: f64 = LINEAR_RESOLUTION;

/// The distance within which a point of one result lies on a branch of the other: well above the fits on both
/// sides, well below any feature of the shapes of the tests.
const SAME_POINT: f64 = 1e-4;

/// A frame at `origin` with the axis `z`.
pub(crate) fn frame(origin: Vec3, z: Vec3) -> Frame {
    Frame::new(origin, z, Vec3::X)
        .or_else(|| Frame::new(origin, z, Vec3::Y))
        .expect("not parallel")
}

/// A region of ±10 in space, one period in u and wide ranges in v for every surface.
pub(crate) fn region(a: &Surface, b: &Surface) -> SearchRegion {
    let uv = |s: &Surface| match s {
        Surface::Plane(_) => Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
        Surface::Sphere(_) => Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2)),
        Surface::Torus(_) => Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI)),
        Surface::Cone(c) => Box2::new(Vec2::new(0.0, c.apex_v()), Vec2::new(TAU, 20.0)),
        _ => Box2::new(Vec2::new(0.0, -20.0), Vec2::new(TAU, 20.0)),
    };
    SearchRegion {
        uv_a: uv(a),
        uv_b: uv(b),
        space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
    }
}

/// Every branch lies on both surfaces by its curves in the parameter planes, within the fit; one that ends at a point
/// `Junction`, where a zone of touch may end it, within its deviation, which covers how far apart the surfaces lie
/// there (the data of a branch keep no mark of its zones).
pub(crate) fn on_both(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
    for br in &x.branches {
        let zoned = match br.ends {
            BranchEnds::Open(s, e) => [s, e].iter().any(|&i| x.points[i].kind == crate::PointKind::Junction),
            BranchEnds::Closed => false,
        };
        let allowed = if zoned {
            br.deviation.max(2.0 * FIT_ACCURACY)
        } else {
            2.0 * FIT_ACCURACY
        };
        for k in 0..=16 {
            let t = if k == 16 {
                br.t1
            } else {
                br.t0 + (br.t1 - br.t0) * k as f64 / 16.0
            };
            let p = br.curve.eval(t);
            let (ua, ub) = (br.pcurve_a.eval(t), br.pcurve_b.eval(t));
            assert!(a.eval(ua.x, ua.y).dist(p) < allowed, "on a at {t}: {br:?}");
            assert!(b.eval(ub.x, ub.y).dist(p) < allowed, "on b at {t}: {br:?}");
        }
    }
}

/// The closed form against the general way: every point of a branch of one lies on a branch of the other.
pub(crate) fn same_as_traced(a: &Surface, b: &Surface) -> SurfaceIntersection {
    let r = region(a, b);
    let closed = a.intersect(b, &r, &Hints::default(), TOL).expect("a closed form");
    on_both(a, b, &closed);
    let general = traced(a, b, &r, &Hints::default(), TOL).expect("traced");
    let near = |p: Vec3, branches: &[IntersectionBranch]| {
        branches
            .iter()
            .any(|br| br.curve.project(p, br.t0, br.t1).1 < SAME_POINT)
    };
    let general: Vec<IntersectionBranch> = general
        .branches
        .into_iter()
        .map(|r| IntersectionBranch {
            curve: r.curve,
            pcurve_a: r.pcurve_a,
            pcurve_b: r.pcurve_b,
            t0: r.t0,
            t1: r.t1,
            ends: BranchEnds::Closed,
            contact: r.contact,
            deviation: r.deviation,
        })
        .collect();
    for br in &closed.branches {
        for k in 0..8 {
            let p = br.curve.eval(br.t0 + (br.t1 - br.t0) * k as f64 / 8.0);
            assert!(near(p, &general), "{p:?} of the closed form lies on no traced branch");
        }
    }
    for br in &general {
        for k in 0..8 {
            let p = br.curve.eval(br.t0 + (br.t1 - br.t0) * k as f64 / 8.0);
            assert!(
                near(p, &closed.branches),
                "{p:?} of tracing lies on no branch of the closed form"
            );
        }
    }
    closed
}

/// A plane through `origin` with the normal `normal`.
pub(crate) fn plane(origin: Vec3, normal: Vec3) -> Surface {
    Surface::Plane(Plane::new(frame(origin, normal)))
}

/// How far the window of the blend surfaces of the tests reaches beyond [t0, t1], in lengths of that range: far
/// enough that the searches of the tests beyond the edge stay within the data, and that a blend on a periodic edge
/// reaches the end after a period ([`pm_geometry::DomainLimit::Loop`]) on the shortest edge of the tests, a fifth of a
/// turn.
const WINDOW_LENGTHS: f64 = 8.0;

/// The blend surface between `left` and `right` along `edge` over [t0, t1], started at the edge, its data over the
/// window of [`WINDOW_LENGTHS`] lengths of the range beyond each end, as an operation names it.
fn blend(left: &Surface, right: &Surface, law: Law, edge: &Curve, (t0, t1): (f64, f64)) -> Surface {
    let reach = WINDOW_LENGTHS * (t1 - t0);
    Surface::Blend(Arc::new(
        blend_over(left, right, law, edge, (t0, t1)).extended(t0 - reach, t1 + reach),
    ))
}

/// The blend surface of [`blend`] with its data over [t0, t1] alone, where they end
/// ([`pm_geometry::DomainLimit::EndOfData`]).
fn blend_over(left: &Surface, right: &Surface, law: Law, edge: &Curve, (t0, t1): (f64, f64)) -> BlendSurface {
    let at = |s: &Surface| s.uv_of(edge.eval(t0), Vec2::ZERO).expect("an analytic support");
    BlendSurface::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Circular(law)),
        edge.clone(),
        t0,
        t1,
        BlendStart::Edge([at(left), at(right)]),
    )
    .expect("a cross section everywhere")
}

/// A blend surface between a front and a top plane along the edge x in [0, 10] at height 10, its radius growing
/// from 1 to 3: procedural, it does not fold.
pub(crate) fn growing_blend() -> Surface {
    let (top, front) = (plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z), plane(Vec3::ZERO, -Vec3::Y));
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let law = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
    blend(&front, &top, law, &edge, (0.0, 10.0))
}

/// The procedural blend surface of radius 2 between the front plane y = 0 and the top plane z = 10 (its supports, with
/// [`box_top`]) along their edge x in [0, 10]: a straight round, its contact curve on the top the line y = 2, z = 10.
pub(crate) fn box_blend() -> Surface {
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    blend(&front, &box_top(), Law::Constant(2.0), &edge, (0.0, 10.0))
}

/// [`box_blend`] with its data over [0, 10] alone: its cross sections at the ends of the data lie in the planes x = 0
/// and x = 10.
pub(crate) fn box_blend_without_window() -> Surface {
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    Surface::Blend(Arc::new(blend_over(
        &front,
        &box_top(),
        Law::Constant(2.0),
        &edge,
        (0.0, 10.0),
    )))
}

/// The top support of [`box_blend`], the plane z = 10.
pub(crate) fn box_top() -> Surface {
    plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z)
}

/// The procedural blend surface of radius 1 along the rim of a cylinder of radius 5 about z with its top plane at
/// height 3, over [0.5, 2] of the rim: a part of a torus as a fit, curved in u.
pub(crate) fn rim_blend() -> Surface {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
    let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 5.0));
    blend(&mantle, &top, Law::Constant(1.0), &rim, (0.5, 2.0))
}

/// The procedural blend surface of radius 1 between the plane x = 2 and the plane z = `top` along their edge, y in
/// [0, 6]: a straight round whose band crosses that of [`rim_blend`] at about y = 4.5 for `top` = 2.5, its curve of
/// centres half a radius below that of the rim; for `top` = 3, the top of the rim, both tubes touch that plane from
/// below and touch each other where their curves of centres cross.
pub(crate) fn crossing_blend(top: f64) -> Surface {
    let roof = plane(Vec3::new(0.0, 0.0, top), Vec3::Z);
    let side = plane(Vec3::new(2.0, 0.0, 0.0), Vec3::X);
    let edge = Curve::Line(Line::new(Vec3::new(2.0, 0.0, top), Vec3::Y));
    blend(&side, &roof, Law::Constant(1.0), &edge, (0.0, 6.0))
}

/// The angle by which the cones of [`channel_blend`] are tilted towards the axis: enough that the planes through the
/// contact points are no planes, small enough that the cones keep a positive radius.
const CHANNEL_TILT: f64 = 0.35;

/// The procedural blend of radius 5 whose ball runs on the circle of radius 4.9 about z at z = 0 between two cones
/// about z that touch it above and below, tilted by [`CHANNEL_TILT`] towards the axis, along a quarter of the circle of
/// radius 2.45 inside it as its edge, u in [0, π/2]: the band runs from the upper cone over the side towards the axis
/// to the lower one, and since the path of its centre is curved more tightly than its radius, it folds on that side,
/// about v = ±0.2 from the shoulder.
pub(crate) fn channel_blend() -> Surface {
    let (path, radius) = (4.9, 5.0);
    let (s, c) = sin_cos(CHANNEL_TILT);
    let centre = Vec3::new(path, 0.0, 0.0);
    // The cone through the contact point centre + r · d, perpendicular to d, about z.
    let cone = |up: f64| {
        let contact = centre + Vec3::new(-s, 0.0, up * c) * radius;
        let surface = Surface::Cone(Cone::new(
            frame(Vec3::new(0.0, 0.0, contact.z), Vec3::Z * up),
            contact.x,
            FRAC_PI_2 - CHANNEL_TILT,
        ));
        let uv = surface.uv_of(contact, Vec2::ZERO).expect("a cone has a closed form");
        let side = if surface.normal(uv.x, uv.y).dot(centre - contact) > 0.0 {
            NormalSide::Positive
        } else {
            NormalSide::Negative
        };
        (surface, side, uv)
    };
    let ((upper, upper_side, upper_uv), (lower, lower_side, lower_uv)) = (cone(1.0), cone(-1.0));
    let edge = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), path / 2.0));
    let blend = BlendSurface::new(
        BlendSupport::Surface(upper, upper_side),
        BlendSupport::Surface(lower, lower_side),
        Arc::new(BlendSection::Circular(Law::Constant(radius))),
        edge,
        0.0,
        FRAC_PI_2,
        BlendStart::Section(0.0, [upper_uv, lower_uv]),
    )
    .expect("the ball fits between the cones");
    let reach = WINDOW_LENGTHS * FRAC_PI_2;
    Surface::Blend(Arc::new(blend.extended(-reach, FRAC_PI_2 + reach)))
}
