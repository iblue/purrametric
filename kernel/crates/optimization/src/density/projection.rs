//! Volume threshold and the differentiable material indicator on the filtered grid.
//! All integration weights use the same physical cell volumes as the elasticity solve.

use pm_numerics::{Comparison, MEASURE_ACCURACY, clamp_exact, compare_with_tolerance, exp};

use super::{Pools, positive, samples::Samples};

/// Ten bits of histogram resolution give about a thousandth of a density step.
/// The second search compensates for the volume error measured at the unrounded samples.
const BINS: usize = 1 << 10;
/// A half mantissa of threshold bits leaves the histogram error dominant.
const CUT_STEPS: usize = f64::MANTISSA_DIGITS as usize / 2;

/// The normalized tanh step. Its numerator and denominator share the terms in
/// exp(2βη), so that the exponential of each sample can be reused during bisection.
#[derive(Clone, Copy)]
pub(super) struct Projection {
    pub(super) eta: f64,
    twice_beta: f64,
    threshold: f64,
    scale: f64,
}

impl Projection {
    /// Forms the ratio (tanh(βη) + tanh(β(x − η))) / (tanh(βη) + tanh(β(1 − η))).
    /// Both β and η lie in the prescribed continuation interval.
    fn new(beta: f64, eta: f64) -> Self {
        let twice_beta = 2.0 * beta;
        let threshold = exp(twice_beta * eta);
        let full = exp(twice_beta);
        Self {
            eta,
            twice_beta,
            threshold,
            scale: (full + threshold) / (full - 1.0),
        }
    }

    /// The projected value given exp(2βx). Endpoints stay within the unit interval.
    fn value(self, e: f64) -> f64 {
        clamp_exact(
            self.scale * (e - 1.0) / (e + self.threshold),
            0.0,
            1.0,
            "range of the normalized hyperbolic tangent",
        )
    }

    /// Density and partial derivative with respect to the filtered value at a fixed threshold.
    fn sample(self, x: f64) -> (f64, f64) {
        let e = exp(self.twice_beta * x);
        let d = e + self.threshold;
        let slope = self.twice_beta * self.scale * e * (1.0 + self.threshold) / (d * d);
        (self.value(e), slope)
    }

    /// Search the monotone volume for one threshold. The feasible endpoint wins
    /// when the volume is indistinguishable from the target.
    fn search(beta: f64, bins: &[(f64, f64)], fixed: f64, target: f64) -> Self {
        let mut lo = 0.0;
        let mut hi = 1.0;
        let tolerance = MEASURE_ACCURACY * target.abs();
        for _ in 0..CUT_STEPS {
            let at = Self::new(beta, (lo + hi) / 2.0);
            let volume = bins.iter().fold(fixed, |sum, &(e, v)| sum + v * at.value(e));
            match compare_with_tolerance(volume, target, tolerance) {
                Comparison::Greater => lo = at.eta,
                Comparison::Less | Comparison::Within => hi = at.eta,
            }
        }
        Self::new(beta, (lo + hi) / 2.0)
    }

    /// Integrate the exact sites once between two searches of the rounded histogram.
    /// Prescribed cells enter the base volume and never contribute a design derivative.
    pub(super) fn fit(beta: f64, target: f64, fixed: f64, sites: &[(f64, f64)]) -> Self {
        let mut histogram = [0.0; BINS + 1];
        for &(x, v) in sites {
            histogram[(x * BINS as f64).round() as usize] += v;
        }
        let bins: Vec<_> = histogram
            .into_iter()
            .enumerate()
            .filter(|&(_, v)| positive(v))
            .map(|(i, v)| (exp(2.0 * beta * (i as f64 / BINS as f64)), v))
            .collect();
        let first = Self::search(beta, &bins, fixed, target);
        let actual = sites.iter().fold(fixed, |sum, &(x, v)| sum + v * first.sample(x).0);
        Self::search(beta, &bins, fixed, target + (target - actual))
    }
}

/// One physical field. A fixed or inactive site has zero slope, including every
/// site of a constrained block connected to prescribed material.
pub(super) struct Physical {
    pub(super) samples: Vec<f64>,
    pub(super) connected: Option<Vec<f64>>,
    pub(super) eta: f64,
    pub(super) mass: f64,
    pub(super) slope: Vec<f64>,
    pub(super) pools: Option<Pools>,
}

impl Physical {
    /// Applies a common projection to the equality groups and supported blocks.
    /// Group masses and the target are in kg. The common density factor cancels.
    pub(super) fn project(
        sites: &Samples,
        mut filtered: Vec<f64>,
        pools: Option<Pools>,
        beta: f64,
        target: f64,
    ) -> Self {
        let free = |i| pools.as_ref().is_none_or(|p| p.active(i));
        let mut fixed = 0.0;
        let mut densities = Vec::with_capacity(sites.orbits.len());
        for g in sites.orbits.iter() {
            if g.enabled {
                let i = g.members[0];
                if g.free && free(i) {
                    densities.push((filtered[i], g.mass));
                } else {
                    fixed += g.mass;
                }
            }
        }
        let cut = Projection::fit(beta, target, fixed, &densities);
        let mut slope = vec![0.0; filtered.len()];
        let mut mass = 0.0;
        for g in sites.orbits.iter() {
            let i = g.members[0];
            let (rho, derivative) = if !g.enabled {
                (0.0, 0.0)
            } else if !g.free || !free(i) {
                (1.0, 0.0)
            } else {
                cut.sample(filtered[i])
            };
            for &j in &g.members {
                filtered[j] = rho;
                slope[j] = derivative;
            }
            mass += rho * g.mass;
        }
        Self {
            samples: filtered,
            connected: None,
            eta: cut.eta,
            mass,
            slope,
            pools,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounded_histogram_uses_the_mismatch_at_unrounded_sites() {
        let sites = [
            (0.085, 1.0),
            (0.942, 1.0),
            (0.43, 2.0),
            (0.62, 1.0),
            (0.48, 2.0),
            (0.597, 1.0),
            (0.704, 1.0),
        ];
        // One fixed element of unit volume. Two elements have twice that
        // volume. Both move the threshold more than one histogram step.
        for (beta, eta, density, slope, volume) in [
            (
                1.0,
                0.6969079300761223,
                0.43370285475970954,
                1.0645225419284374,
                5.460000151101905,
            ),
            (
                3.125,
                0.5445515587925911,
                0.40341261706074816,
                1.6436828007811355,
                5.460000023467388,
            ),
            (
                8.0,
                0.5295573100447655,
                0.31156642284748237,
                3.4343069659223793,
                5.459999481675191,
            ),
            (
                16.0,
                0.5178283825516701,
                0.22961113251319581,
                5.660477074804691,
                5.459984630824401,
            ),
        ] {
            let cut = Projection::fit(beta, 5.46, 1.0, &sites);
            assert_eq!(cut.eta, eta);
            let (rho, derivative) = cut.sample(0.48);
            assert!((rho - density).abs() < 1e-14);
            assert!((derivative - slope).abs() < 1e-13);
            let total = 1.0 + sites.iter().map(|&(x, v)| cut.sample(x).0 * v).sum::<f64>();
            assert!((total - volume).abs() < 1e-13);
        }
    }

    #[test]
    fn complementary_projections_agree_and_the_slope_matches_a_finite_difference() {
        for beta in [1.0, 2.0, 3.5, 16.0] {
            for threshold in [0.0, 0.03, 0.5, 0.7, 1.0] {
                let cut = Projection::new(beta, threshold);
                let complement = Projection::new(beta, 1.0 - threshold);
                assert_eq!(cut.sample(0.0).0, 0.0);
                assert!((cut.sample(1.0).0 - 1.0).abs() < 1e-14);
                for i in 1..50 {
                    let x = i as f64 / 50.0;
                    let (rho, derivative) = cut.sample(x);
                    let h = 1.0e-6;
                    let slope = (cut.sample(x + h).0 - cut.sample(x - h).0) / (2.0 * h);
                    assert!((rho + complement.sample(1.0 - x).0 - 1.0).abs() < 1e-14);
                    assert!((derivative - slope).abs() < 1.0e-8);
                }
            }
        }
    }

    #[test]
    fn an_unreachable_volume_uses_the_limiting_threshold() {
        for (volume, eta) in [(0.0, 1.0), (2.0, 0.0)] {
            let cut = Projection::fit(1.0, volume, 1.0, &[(0.6, 1.0)]);
            assert!((cut.eta - eta).abs() < 1e-8);
        }
    }
}
