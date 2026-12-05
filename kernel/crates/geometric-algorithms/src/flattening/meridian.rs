//! The flat in closed form of patches of double curvature on one torus: its meridians keep their lengths and stay
//! straight, its parallels become parallel straight lines or concentric circles ([`Development::Strip`],
//! [`Development::Sector`]), and of these maps it is the one of least strain over the patches. The axis of a torus is
//! part of its shape, so these maps depend on the shape alone, not on how the torus is parametrized.
//!
//! **The maps.** With s = r·(v − v_ref) the length along a meridian from a reference parallel (r the radius of the
//! tube) and ρ(v) = |R + r·cos v| the radius of the parallel at v, such a map gives the parallel at s the length
//! ρ₀ + κ·s per unit of the angle u about the axis: for κ = 0 a strip, otherwise a sector about the point at the signed
//! distance ρ₀ / κ from the reference parallel. It strains the surface only along the parallels, by the factor
//! λ = (ρ₀ + κ·s) / ρ.
//!
//! **The fit.** E(ρ₀, κ) = Σ ∫∫ ((λ² − 1) / 2)² dA over the patches, dA = ρ·r du dv, is a polynomial of degree four in
//! the two numbers, its coefficients integrals of s^k / ρ³ and s^k / ρ over the patches in their parameters
//! ([`PatchRegion::integral_across`]). Newton's method, damped as Levenberg and Marquardt damp it, finds its least
//! from the strip of least E.
//!
//! **Around the tube.** Patches that go around the tube repeat along their meridians only under a strip, κ = 0, whose
//! ρ₀ is then given in closed form.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{Development, PCurveEval, Surface, Torus, periods_between};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec2, classify, compare_exact, larger_exact, sin_cos, smaller_exact, sqrt,
};

use super::region::PatchRegion;
use super::{FlatJoin, FlatPatch, FlatteningError, LargestChange};

/// The samples along the meridian of each patch at which the change of lengths is taken: λ is smooth in v, so the
/// largest between two samples differs from the larger of them by the second order of their distance, far below the
/// precision a change is shown with. Depends on nothing else.
pub(super) const CHANGE_SAMPLES: usize = 256;

/// The steps of the fit of ρ₀ and κ at most: from the strip of least E, Newton's method converges quadratically within
/// a few; a damping that grows from a failed step reaches a step that lowers E within the rest. Depends on nothing else.
const FIT_STEPS: usize = 64;

/// The damping of the fit after a step that did not lower E, from none, and the factor by which it grows after each
/// further one and falls after one that does: Marquardt's ten. Depends on nothing else.
const FIT_DAMPING: f64 = 1e-6;

/// The factor of [`FIT_DAMPING`].
const FIT_DAMPING_FACTOR: f64 = 10.0;

/// The radius of the parallel of `torus` at v.
fn parallel(torus: &Torus, v: f64) -> f64 {
    (torus.major() + torus.minor() * sin_cos(v).1).abs()
}

/// How patches of one torus lie along its meridians: per patch the periods of v its parameters lie beyond those of the
/// first patch, so that s continues across the joins, and whether they go around the tube.
struct Meridians {
    periods: Vec<f64>,
    around: bool,
}

/// How `patches` of one torus, joined by `joins`, lie along its meridians ([`Meridians`]).
///
/// # Preconditions
/// The patches are connected through the joins.
///
/// # Cost
/// O(patches · joins), two evaluations of a curve per join.
fn meridians(patches: &[FlatPatch], joins: &[FlatJoin]) -> Meridians {
    let mut periods: Vec<Option<f64>> = vec![None; patches.len()];
    periods[0] = Some(0.0);
    let mut around = patches.iter().any(|patch| patch.winds == Some(1));
    // The point of side k of a join at the middle of its range, the same point of its edge on both sides.
    let on = |join: &FlatJoin, k: usize| -> Vec2 {
        let (p, l, i) = join.sides[k];
        let lane = &patches[p].loops[l][i];
        lane.pcurve.eval((lane.range.0 + lane.range.1) / 2.0)
    };
    // Each pass reaches the patches joined to those reached before, so one pass per patch reaches all.
    for _ in 0..patches.len() {
        for join in joins {
            let (a, b) = (join.sides[0].0, join.sides[1].0);
            // v on b is v on a and this many periods.
            let step = periods_between(on(join, 0).y, on(join, 1).y, TAU);
            match (periods[a], periods[b]) {
                (Some(at), None) => periods[b] = Some(at + step),
                (None, Some(at)) => periods[a] = Some(at - step),
                (Some(at_a), Some(at_b)) => {
                    around |= compare_exact(at_b, at_a + step, "whole numbers of periods") != Ordering::Equal;
                }
                (None, None) => {}
            }
        }
    }
    Meridians {
        periods: periods
            .into_iter()
            .map(|p| p.expect("the patches are connected through the joins, so every pass reaches one more"))
            .collect(),
        around,
    }
}

/// The integrals of the energy of the meridian maps over the patches, with s' = s / `length` for the lengths s along the
/// meridians: M_k = ∫∫ s'^k / ρ³ for k = 0 to 4 and N_k = ∫∫ s'^k / ρ for k = 0 to 2, over u and v.
#[derive(Clone, Copy, Debug)]
struct Moments {
    cubed: [f64; 5],
    once: [f64; 3],
}

impl Moments {
    /// E of the map with ρ₀ = `radius` and κ·length = `slope`, up to the factor a / 4 and the part that does not depend
    /// on them.
    fn energy(&self, radius: f64, slope: f64) -> f64 {
        let [m0, m1, m2, m3, m4] = self.cubed;
        let [n0, n1, n2] = self.once;
        let (p, q) = (radius, slope);
        let quartic = m0 * p * p * p * p
            + 4.0 * m1 * p * p * p * q
            + 6.0 * m2 * p * p * q * q
            + 4.0 * m3 * p * q * q * q
            + m4 * q * q * q * q;
        quartic - 2.0 * (n0 * p * p + 2.0 * n1 * p * q + n2 * q * q)
    }

    /// The gradient of [`Moments::energy`] and its second derivatives (by ρ₀ twice, by both, by κ·length twice).
    fn derivatives(&self, radius: f64, slope: f64) -> ([f64; 2], [f64; 3]) {
        let [m0, m1, m2, m3, m4] = self.cubed;
        let [n0, n1, n2] = self.once;
        let (p, q) = (radius, slope);
        let gradient = [
            4.0 * (m0 * p * p * p + 3.0 * m1 * p * p * q + 3.0 * m2 * p * q * q + m3 * q * q * q - n0 * p - n1 * q),
            4.0 * (m1 * p * p * p + 3.0 * m2 * p * p * q + 3.0 * m3 * p * q * q + m4 * q * q * q - n1 * p - n2 * q),
        ];
        let second = [
            4.0 * (3.0 * (m0 * p * p + 2.0 * m1 * p * q + m2 * q * q) - n0),
            4.0 * (3.0 * (m1 * p * p + 2.0 * m2 * p * q + m3 * q * q) - n1),
            4.0 * (3.0 * (m2 * p * p + 2.0 * m3 * p * q + m4 * q * q) - n2),
        ];
        (gradient, second)
    }

    /// ρ₀ of the strip of least E, κ = 0.
    fn strip(&self) -> f64 {
        sqrt(self.once[0] / self.cubed[0])
    }

    /// ρ₀ and κ·length of least E, from the strip of least E, to within the linear resolution; none where the fit does
    /// not converge.
    fn fitted(&self) -> Option<(f64, f64)> {
        let (mut radius, mut slope) = (self.strip(), 0.0);
        let mut energy = self.energy(radius, slope);
        let mut damping = 0.0;
        for _ in 0..FIT_STEPS {
            let ([gp, gq], [hpp, hpq, hqq]) = self.derivatives(radius, slope);
            let (dpp, dqq) = (hpp + damping * hpp.abs(), hqq + damping * hqq.abs());
            let determinant = dpp * dqq - hpq * hpq;
            let positive = |x: f64| {
                compare_exact(
                    x,
                    0.0,
                    "a pivot of the second derivatives, positive for a step downhill",
                ) == Ordering::Greater
            };
            let step = (positive(dpp) && positive(determinant))
                .then(|| ((hpq * gq - dqq * gp) / determinant, (hpq * gp - dpp * gq) / determinant));
            if let Some((p, q)) = step {
                if classify(p.abs() + q.abs(), LINEAR_RESOLUTION) != Comparison::Greater {
                    return Some((radius + p, slope + q));
                }
                let next = self.energy(radius + p, slope + q);
                if compare_exact(next, energy, "energies of one rule, the lower of which is kept") == Ordering::Less {
                    (radius, slope, energy) = (radius + p, slope + q, next);
                    damping /= FIT_DAMPING_FACTOR;
                    continue;
                }
            }
            damping = larger_exact(
                damping * FIT_DAMPING_FACTOR,
                FIT_DAMPING,
                "dampings, at least the first",
            );
        }
        None
    }
}

/// The flats in closed form of `patches`, every one of double curvature, joined by `joins`, their regions `regions`
/// (module doc): per patch its map, and the largest change of lengths and angles. None where they have no such flat:
/// they lie on more than one surface, or on another than a torus.
///
/// # Errors
/// [`FlatteningError::Folds`] where the map of least E would give a parallel on a patch no length or a negative one;
/// [`FlatteningError::NotComputed`] where the fit does not converge.
///
/// # Preconditions
/// At least one patch, connected through the joins; the regions those of the patches; no patch reaches a pole of its
/// surface.
///
/// # Cost
/// O(points of the regions) for the integrals, and [`CHANGE_SAMPLES`] points per patch.
#[allow(clippy::type_complexity)]
pub(super) fn flats(
    patches: &[FlatPatch],
    joins: &[FlatJoin],
    regions: &[PatchRegion],
) -> Option<Result<(Vec<(usize, Development)>, LargestChange), FlatteningError>> {
    let surface = &patches[0].surface;
    let Surface::Torus(torus) = surface else {
        return None;
    };
    if patches.iter().any(|patch| patch.surface != *surface) {
        return None;
    }
    let all: Vec<usize> = (0..patches.len()).collect();
    let Meridians { periods, around } = meridians(patches, joins);
    // The range of v of the patches, brought together along the meridians.
    let (low, high) = regions
        .iter()
        .zip(&periods)
        .map(|(region, &k)| {
            let bounds = region.bounds();
            (bounds.min.y - TAU * k, bounds.max.y - TAU * k)
        })
        .reduce(|a, b| {
            (
                smaller_exact(a.0, b.0, "ends of ranges of v, the outer of which bound the patches"),
                larger_exact(a.1, b.1, "ends of ranges of v, the outer of which bound the patches"),
            )
        })
        .expect("a flat has a patch");
    let reference = Vec2::new(regions[0].middle().x, (low + high) / 2.0);
    let along = torus.minor();
    let origin = |f: usize| Vec2::new(reference.x, reference.y + TAU * periods[f]);
    // s of the parameter v of patch f.
    let length_at = |f: usize, v: f64| along * (v - origin(f).y);

    // ρ₀ and κ. The length that scales s in the integrals, so that the two unknowns of the fit are lengths alike.
    let length = along * (high - low) / 2.0;
    let mut moments = Moments {
        cubed: [0.0; 5],
        once: [0.0; 3],
    };
    for (f, region) in regions.iter().enumerate() {
        let parts: [f64; 8] = region.integral_across(|v| {
            let once = 1.0 / parallel(torus, v);
            let cubed = once * once * once;
            // Around the tube only the strip is allowed, which the integrals without s decide; s does not repeat.
            let s = if around { 0.0 } else { length_at(f, v) / length };
            [
                cubed,
                s * cubed,
                s * s * cubed,
                s * s * s * cubed,
                s * s * s * s * cubed,
                once,
                s * once,
                s * s * once,
            ]
        });
        for (sum, part) in moments.cubed.iter_mut().zip(&parts[..5]) {
            *sum += part;
        }
        for (sum, part) in moments.once.iter_mut().zip(&parts[5..]) {
            *sum += part;
        }
    }
    let (radius, rate) = if around {
        (moments.strip(), 0.0)
    } else {
        let Some((radius, slope)) = moments.fitted() else {
            return Some(Err(FlatteningError::NotComputed(0)));
        };
        // A sector that differs from the strip by less than the resolution over the patches, where the least E has κ = 0
        // but for the rounding, is the strip of least E: at an angle θ about the axis and the length s from the
        // reference parallel the two differ by κ·(ρ₀·θ² / 2 + s·θ) in the first order of κ.
        let kappa = slope / length;
        let turned = regions
            .iter()
            .map(|region| {
                let bounds = region.bounds();
                bounds.max.x - bounds.min.x
            })
            .sum::<f64>();
        let apart = kappa.abs() * turned * (radius * turned / 2.0 + length);
        if classify(apart, LINEAR_RESOLUTION) == Comparison::Greater {
            (radius, kappa)
        } else {
            (moments.strip(), 0.0)
        }
    };

    // Every parallel on the patches has a length: it is least at an end of their range of s.
    let lengths = [along * (low - reference.y), along * (high - reference.y)].map(|s| radius + rate * s);
    if lengths
        .iter()
        .any(|&at| classify(at, LINEAR_RESOLUTION) != Comparison::Greater)
    {
        return Some(Err(FlatteningError::Folds(all)));
    }

    let mut largest = LargestChange::NONE;
    for (f, region) in regions.iter().enumerate() {
        let bounds = region.bounds();
        for i in 0..=CHANGE_SAMPLES {
            let v = bounds.min.y + (bounds.max.y - bounds.min.y) * i as f64 / CHANGE_SAMPLES as f64;
            let stretch = (radius + rate * length_at(f, v)) / parallel(torus, v);
            largest = largest.with(LargestChange::of_stretches((
                larger_exact(
                    stretch,
                    1.0,
                    "the stretches along and across the parallels, the larger first",
                ),
                smaller_exact(
                    stretch,
                    1.0,
                    "the stretches along and across the parallels, the larger first",
                ),
            )));
        }
    }

    let maps = (0..patches.len())
        .map(|f| {
            let strip = compare_exact(rate, 0.0, "a rate that is zero exactly where the flat is a strip");
            let development = if strip == Ordering::Equal {
                Development::Strip {
                    radius,
                    scale: along,
                    origin: origin(f),
                    closes_v: true,
                }
            } else {
                Development::Sector {
                    distance: radius / rate,
                    rate,
                    scale: along,
                    origin: origin(f),
                }
            };
            (f, development)
        })
        .collect();
    Some(Ok((maps, largest)))
}
