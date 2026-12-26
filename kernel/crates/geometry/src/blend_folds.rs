//! Where a blend surface folds along a cross section: the places of its circle at which the surface stops moving
//! along the axis of the circle, from the fit at any u. `BlendSurface::band_folds` asks the same of the exact
//! cross sections at the knots between the contact points; a search near a fold asks it of the fit at its own u.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::{ANGULAR_RESOLUTION, Vec3};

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
    /// sine of an angle, with S_u as long as it is in the space of the definition, whose lengths u measures.
    /// [`WaveZeros::None`] where the circle moves along its axis everywhere, or where it contracts
    /// to a point (no axis). None on a chord too, whose band folds only with a contact curve, and on a conic, whose
    /// motion along the axis is no wave: a band of either that folds between its contact curves fails its blend
    /// (`BlendSurface::band_folds`, which takes every profile), so no face lies on its fold.
    ///
    /// # Cost
    /// Three evaluations of the fit with the first derivatives and one of the circle.
    pub fn fold_places(&self, u: f64) -> WaveZeros {
        if !self.profile().is_circle() {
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
        let along = |d: Vec3| self.length_in_definition(d.dot(axis));
        Wave::new(along(centre), along(x), along(y)).zeros(ANGULAR_RESOLUTION)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::test_support::blend_fixtures::{box_round, folding};

    /// The places on a circle at which the tests compare S_u with the axis.
    const PLACES_AROUND: usize = 64;

    #[test]
    fn a_blend_that_moves_its_circle_along_its_axis_everywhere_folds_nowhere() {
        // The round of a box edge and the round between a mantle and a floor short of its fold: no zero of S_u · a at
        // any place of their circles, against S_u · a sampled around each circle, which keeps its sign.
        for b in [box_round(), folding()] {
            let (lo, hi) = b.data_range();
            for u in [lo, (lo + hi) / 2.0, hi] {
                assert!(matches!(b.fold_places(u), WaveZeros::None), "at {u}");
                let circle = b.circle(u);
                let axis = circle.x.cross(circle.y).normalized().expect("a circle");
                let along: Vec<f64> = (0..PLACES_AROUND)
                    .map(|k| {
                        b.derivatives(u, TAU * k as f64 / PLACES_AROUND as f64, 1)
                            .at(1, 0)
                            .dot(axis)
                    })
                    .collect();
                assert!(
                    along.iter().all(|&d| d > 0.0) || along.iter().all(|&d| d < 0.0),
                    "at {u}: {along:?}"
                );
            }
        }
    }
}
