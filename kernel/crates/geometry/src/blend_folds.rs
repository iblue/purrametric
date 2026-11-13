//! Where a blend surface folds along a cross section: the places of its circle at which the surface stops moving
//! along the axis of the circle, from the fit at any u. `BlendSurface::band_folds` asks the same of the exact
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
    /// as in `BlendSurface::band_folds`: u runs along the spine as a length, so S_u · a is a ratio of lengths, the
    /// sine of an angle. [`WaveZeros::None`] where the circle moves along its axis everywhere, or where it contracts
    /// to a point (no axis). None on a chord too, whose band folds only with a contact curve
    /// (`BlendSurface::band_folds`).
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
