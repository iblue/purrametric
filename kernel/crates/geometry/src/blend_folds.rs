//! Where a blend surface folds along a cross section: the places of its circle at which the surface stops moving
//! along the axis of the circle, from the fit at any u. [`BlendSurface::band_folds`] asks the same of the exact
//! cross sections at the knots between the contact points; a search near a fold asks it of the fit at its own u.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::ANGULAR_RESOLUTION;

use crate::blend_surface::BlendSurface;
use crate::eval::SurfaceEval;
use crate::wave::{Wave, WaveZeros};

impl BlendSurface {
    /// The places v on the circle at u where the surface folds: where S_u = M′ + cos v · X′ + sin v · Y′ has no
    /// component along the unit axis a of the circle (X × Y normalized), so that S_u lies in the plane of the circle,
    /// along S_v (S_u of a channel surface is perpendicular to the radius) and S_u × S_v vanishes. These are the zeros
    /// of the wave A + B · cos v + C · sin v with A = M′ · a, B = X′ · a, C = Y′ · a ([`Wave::zeros`]); M′, X′ and Y′
    /// come from S_u at v = 0, π/2 and π (M′ ± X′ and M′ + Y′). The tolerance of the zeros is the angular resolution,
    /// as in [`BlendSurface::band_folds`]: u runs along the spine as a length, so S_u · a is a ratio of lengths, the
    /// sine of an angle. [`WaveZeros::None`] where the circle moves along its axis everywhere, or where it contracts
    /// to a point (no axis). None on a chord too, whose band folds only with a contact curve
    /// ([`BlendSurface::band_folds`]).
    ///
    /// # Cost
    /// Three evaluations of the fit with the first derivatives and one of the circle.
    pub fn fold_places(&self, u: f64) -> WaveZeros {
        if self.is_chord() {
            return WaveZeros::None;
        }
        let circle = self.circle(u);
        let Some(axis) = circle.x.cross(circle.y).normalized() else {
            return WaveZeros::None;
        };
        let rate = |v: f64| self.derivatives(u, v, 1).at(1, 0);
        let (s0, s1, s2) = (rate(0.0), rate(FRAC_PI_2), rate(PI));
        let centre = (s0 + s2) * 0.5;
        let (x, y) = ((s0 - s2) * 0.5, s1 - centre);
        Wave::new(centre.dot(axis), x.dot(axis), y.dot(axis)).zeros(ANGULAR_RESOLUTION)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, TAU};
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3, sin_cos};

    use super::*;
    use crate::blend::{BlendSection, BlendSupport, Law, NormalSide};
    use crate::blend_surface::BlendStart;
    use crate::circle::Circle;
    use crate::cone::Cone;
    use crate::curve::Curve;
    use crate::frame::Frame;
    use crate::surface::Surface;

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
}
