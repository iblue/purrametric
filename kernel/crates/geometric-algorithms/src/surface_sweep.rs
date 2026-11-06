//! The family of the common motion among the intersections of two surfaces in closed form: two sweep surfaces that
//! move their profiles by the same motion (the same spine in the same plane with the same twist; the parameter at which
//! each profile lies and the profiles themselves may differ).
//!
//! Such surfaces are each the union of the images of one cross section under a family of rigid motions M(v) that is
//! the same for both up to where it starts: the motion from v* to v is F(v) · Rot_z(rate · (s(v) − s(v*))) · F(v*)⁻¹
//! for both. So their cross sections at a common v* (the u lines) are intersected as curves: every crossing point
//! travels along its path (the v line through it, exact) as a branch, every touch as a branch with `Tangential`, every
//! common piece is a region where the surfaces lie on each other. E.g. the side faces of the pieces of a twisted sweep
//! that runs through itself, which meet on the same surfaces.

use pm_geometry::{CurveEval, Line2, PCurve, ParameterAxis, Surface, SurfaceEval, SweepSurface, covers_period};
use pm_numerics::{Box2, Range, Vec2, equal_exact};

use crate::surface_surface::{Geometry, Raw, Unclosed, orientation};
use crate::{CoincidentRegion, GeometricAlgorithmsCurve, SearchRegion};

/// True if the two sweep surfaces move their profiles by the same motion: the same spine, the same normal of its plane
/// and the same twist, bit for bit, as the pieces of one sweep and the faces merged from them have them.
fn same_motion(a: &SweepSurface, b: &SweepSurface) -> bool {
    equal_exact(
        a.spine(),
        b.spine(),
        "stored spines of two sweep surfaces: one motion has the same bits in both",
    ) && equal_exact(
        &a.binormal(),
        &b.binormal(),
        "stored normals of the planes of two spines: one motion has the same bits in both",
    ) && equal_exact(
        &a.twist(),
        &b.twist(),
        "stored twists of two sweep surfaces: one motion has the same bits in both",
    )
}

/// The range of u of `uv` on a profile with the period `period`: one period from 0 where the range is unbounded, one
/// period from its start where it covers one, otherwise the range itself.
fn u_range(uv: Box2, period: Option<f64>) -> (f64, f64) {
    match period {
        Some(p) if !(uv.min.x.is_finite() && uv.max.x.is_finite()) => (0.0, p),
        Some(p) if covers_period(uv.min.x, uv.max.x, p) => (uv.min.x, uv.min.x + p),
        _ => (uv.min.x, uv.max.x),
    }
}

/// The family of the common motion for a pair of sweep surfaces; empty for every other pair, and for two sweep surfaces
/// of different motions, which are traced.
///
/// # Errors
/// [`Unclosed::Failed`] if the intersection of the cross sections fails.
pub(crate) fn common_motion(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    tol: f64,
) -> Result<Option<Geometry>, Unclosed> {
    let (Surface::Sweep(x), Surface::Sweep(y)) = (a, b) else {
        return Ok(None);
    };
    if !same_motion(x, y) {
        return Ok(None);
    }
    let (ua, ub) = (region.uv_a, region.uv_b);
    if !(ua.is_finite() && ub.is_finite()) {
        // A cross section needs a place in the middle of a bounded range; an unbounded one is traced.
        return Ok(None);
    }
    let Some(span) = Range::new(ua.min.y, ua.max.y).overlap(Range::new(ub.min.y, ub.max.y)) else {
        return Ok(Some(Geometry::default()));
    };
    let (v0, v1) = span.ends();
    let middle = (v0 + v1) / 2.0;
    let section = |s: &SweepSurface| s.parameter_line(ParameterAxis::U, middle).expect("a moved profile");
    let (ca, cb) = (section(x), section(y));
    let (a0, a1) = u_range(region.uv_a, x.profile().period());
    let (b0, b1) = u_range(region.uv_b, y.profile().period());
    let crossing = ca.intersect_curve(&cb, a0, a1, b0, b1, tol)?;
    let along = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let mut geometry = Geometry::default();
    for p in &crossing.points {
        let Some(path) = x.parameter_line(ParameterAxis::V, p.t) else {
            continue;
        };
        geometry
            .branches
            .push(Raw::exact(path, along(p.t), along(p.s), (v0, v1), false, p.contact));
    }
    for o in &crossing.overlaps {
        let point = ca.eval((o.t0 + o.t1) / 2.0);
        geometry.regions.push(CoincidentRegion {
            orientation: orientation(a, b, point, region),
        });
    }
    Ok(Some(geometry))
}
