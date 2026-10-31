//! Checks shared by the tests of the closed forms of the intersection of two surfaces: a search region for a pair,
//! that every branch lies on both surfaces, and the closed form against tracing, the general way; and the blend
//! surfaces the tests of the procedural ways share.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Curve, CurveEval, Cylinder, FIT_ACCURACY, Frame, Law,
    Line, NormalSide, PCurveEval, Plane, Sample, Surface, SurfaceEval,
};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3};

use crate::surface_traced::traced;
use crate::{
    BranchEnds, GeometricAlgorithmsCurve, GeometricAlgorithmsSurface, Hints, IntersectionBranch, SearchRegion,
    SurfaceIntersection,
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

/// Every branch lies on both surfaces by its curves in the parameter planes, within the fit; one with a zone of touch
/// within its deviation, which covers how far apart the surfaces lie there.
pub(crate) fn on_both(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
    for br in &x.branches {
        let zoned = matches!(&br.curve, Curve::Intersection(c) if c.touch_zones().iter().any(Option::is_some));
        let allowed = if zoned { br.deviation } else { 2.0 * FIT_ACCURACY };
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

/// The blend surface between `left` and `right` along `edge` over [t0, t1], started at the edge.
fn blend(left: &Surface, right: &Surface, law: Law, edge: &Curve, (t0, t1): (f64, f64)) -> Surface {
    let at = |s: &Surface| s.uv_of(edge.eval(t0), Vec2::ZERO).expect("an analytic support");
    let blend = BlendSurface::new(
        BlendSupport::Surface(left.clone(), NormalSide::Negative),
        BlendSupport::Surface(right.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Circular(law)),
        edge.clone(),
        t0,
        t1,
        BlendStart::Edge([at(left), at(right)]),
    )
    .expect("a cross section everywhere");
    Surface::Blend(Arc::new(blend))
}

/// A blend surface between a front and a top plane along the edge x in [0, 10] at height 10, its radius growing
/// from 1 to 3: procedural, it does not fold.
pub(crate) fn growing_blend() -> Surface {
    let (top, front) = (plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z), plane(Vec3::ZERO, -Vec3::Y));
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let law = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
    blend(&front, &top, law, &edge, (0.0, 10.0))
}

/// The procedural blend surface of radius 1 along the rim of a cylinder of radius 5 about z with its top plane at
/// height 3, over [0.5, 2] of the rim: a part of a torus as a fit, curved in u.
pub(crate) fn rim_blend() -> Surface {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
    let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 5.0));
    blend(&mantle, &top, Law::Constant(1.0), &rim, (0.5, 2.0))
}
