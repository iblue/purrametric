//! The tests of the places where a blend surface the build makes folds, on a channel curved more tightly than its
//! radius and on one that is not.

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Cone, Curve, Frame, Law, NormalSide, Surface,
    SurfaceEval, WaveZeros,
};
use pm_numerics::{Vec2, Vec3, sin_cos};

use crate::prelude::*;

/// The blend of radius `radius` whose ball runs on the circle of radius `path` about z between two cones that
/// touch it above and below, along a quarter of the edge of radius `path` / 2 inside it.
fn channel(path: f64, radius: f64) -> BlendSurface {
    let tilt: f64 = 0.35;
    let (s, c) = sin_cos(tilt);
    let centre = Vec3::new(path, 0.0, 0.0);
    let cone = |up: f64| {
        let contact = centre + Vec3::new(-s, 0.0, up * c) * radius;
        let frame = Frame::new(Vec3::new(0.0, 0.0, contact.z), Vec3::Z * up, Vec3::X).expect("frame");
        let surface = Surface::Cone(Cone::new(frame, contact.x, FRAC_PI_2 - tilt));
        let uv = surface.uv_of(contact, Vec2::ZERO).expect("closed form");
        let side = if surface.normal(uv.x, uv.y).dot(centre - contact) > 0.0 {
            NormalSide::Positive
        } else {
            NormalSide::Negative
        };
        (BlendSupport::Surface(surface, side), uv)
    };
    let ((upper, upper_uv), (lower, lower_uv)) = (cone(1.0), cone(-1.0));
    let edge = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        path / 2.0,
    ));
    BlendSurface::new(
        upper,
        lower,
        Arc::new(BlendSection::Circular(Law::Constant(radius))),
        edge,
        0.0,
        FRAC_PI_2,
        BlendStart::Section(0.0, [upper_uv, lower_uv]),
    )
    .expect("the ball fits between the cones")
}

#[test]
fn a_channel_curved_more_tightly_than_its_radius_folds_where_s_u_turns_into_the_plane_of_the_circle() {
    let folding = channel(4.9, 5.0);
    for u in [0.3, 0.8, 1.3] {
        let WaveZeros::Two(a, b) = folding.fold_places(u) else {
            panic!("folds at {u}");
        };
        for v in [a, b] {
            // The special case against the general one: the normal S_u × S_v vanishes there, against its size a
            // quarter turn beside it.
            let normal = |w: f64| {
                let d = folding.derivatives(u, w, 1);
                d.at(1, 0).cross(d.at(0, 1)).length()
            };
            let beside = normal(v + TAU / 4.0);
            assert!(beside > 1e-3, "at ({u}, {v}): {beside}");
            assert!(normal(v) < 1e-9 * beside, "at ({u}, {v}): {}", normal(v));
        }
    }
    // A path wider than the radius: the band moves forward everywhere.
    assert!(matches!(channel(8.0, 5.0).fold_places(0.8), WaveZeros::None));
}
