//! Optimality criteria on the current leaves. The same volume measure maps the
//! design to a new tree and returns the sensitivities of its sites to a shared variable.

use pm_numerics::{
    Comparison, EQUILIBRIUM_RESIDUAL, MEASURE_ACCURACY, clamp_exact, compare_with_tolerance, larger_exact,
    smaller_exact, sqrt,
};

use std::sync::Arc;

use super::{Domain, Failure, Physical, Response, Samples, Structure, Topo, positive};

/// The minimum design variable permits growth after a cut. It is an order
/// of magnitude smaller than the minimum starting density.
const SEED: f64 = 0.001;
/// Search the normalized multiplier across twelve orders either side of one.
/// This spans the square of the maximum stiffness contrast in both directions.
const MULTIPLIER_MIN: f64 = EQUILIBRIUM_RESIDUAL * EQUILIBRIUM_RESIDUAL;
/// A limit of sixty logarithmic bisections covers the mantissa even when the
/// volume is flat between two successive active sets.
const MULTIPLIER_STEPS: usize = 60;

/// One bounded multiplicative update per independent octree leaf. The mass
/// coefficient includes every fine sample belonging to the leaf.
#[derive(Clone, Copy, Default)]
struct Variable {
    mass: f64,
    lower: f64,
    upper: f64,
    rate: f64,
}

impl Variable {
    fn new(x: f64, move_limit: f64, mass: f64, fixed: bool, gain: f64) -> Self {
        let minimum = if fixed { 1.0 } else { SEED };
        Self {
            mass,
            lower: larger_exact(minimum, x - move_limit, "lower bound of a design step"),
            upper: smaller_exact(1.0, x + move_limit, "upper bound of a design step"),
            rate: x * sqrt(gain),
        }
    }

    /// The square-root law is monotone in the inverse multiplier.
    fn trial(self, factor: f64) -> f64 {
        clamp_exact(
            self.rate * factor,
            self.lower,
            self.upper,
            "admissible range of an element density",
        )
    }

    /// Normalization by the largest sensitivity keeps the bracket independent
    /// of load units. The last evaluated trial supplies the accepted field.
    fn solve(changes: &[Self], target: f64) -> Vec<f64> {
        let mut next = vec![0.0; changes.len()];
        let tolerance = MEASURE_ACCURACY * target;
        let mut low = MULTIPLIER_MIN;
        let mut high = 1.0 / low;
        for _ in 0..MULTIPLIER_STEPS {
            let multiplier = sqrt(low * high);
            let factor = 1.0 / sqrt(multiplier);
            let mut mass = 0.0;
            for (value, change) in next.iter_mut().zip(changes) {
                *value = change.trial(factor);
                mass += change.mass * *value;
            }
            match compare_with_tolerance(mass, target, tolerance) {
                Comparison::Greater => low = multiplier,
                Comparison::Less | Comparison::Within => high = multiplier,
            }
            match compare_with_tolerance(high / low, 1.0, EQUILIBRIUM_RESIDUAL) {
                Comparison::Within => break,
                Comparison::Greater | Comparison::Less => {}
            }
        }
        next
    }
}

impl Topo {
    /// Apply both adjoints in reverse order. Sensitivity is twice the elastic
    /// energy per unit volume of the unscaled element. The filter integrates
    /// each right-hand side with the element volume.
    pub(super) fn adjoints(
        &mut self,
        field: &Physical,
        system: &Structure,
        response: &Response,
        p: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), Failure> {
        let mut gain: Vec<_> = field
            .samples
            .iter()
            .zip(&field.slope)
            .zip(self.samples.sites.gather(&response.sensitivity))
            .map(|((&rho, &d), energy)| Topo::stiffness_slope(rho, p) * energy * d)
            .collect();
        if let Some(pools) = &field.pools {
            pools.share(system, &mut gain);
        } else {
            self.samples.share(&mut gain);
        }
        // The projection slope is constant within each constrained block.
        // The volume solve also supplies the start for the next design filter.
        Ok((
            self.fem.filter(&self.samples.sites, &gain, &mut self.gain_start)?,
            self.fem
                .filter(&self.samples.sites, &field.slope, &mut self.volume_start)?,
        ))
    }
}

/// Quantities accumulated over the free sites of one leaf. Prescribed
/// sites of the same leaf stay solid and have no share in its variable.
#[derive(Clone, Copy, Default)]
struct Integral {
    mass: f64,
    density: f64,
    compliance: f64,
    volume: f64,
}

impl Integral {
    /// All free sites of a leaf contribute to a single design move. The
    /// gradients hold one mean per leaf.
    fn collect(samples: &Samples, domain: &Domain, x: &[f64], (dc, dv): (&[f64], &[f64])) -> Vec<Self> {
        let mut integrals = vec![Self::default(); dc.len()];
        for (i, &density) in x.iter().enumerate() {
            if !samples.enabled[i] || samples.required[i] {
                continue;
            }
            let leaf = samples.sites.leaf(i);
            let integral = &mut integrals[leaf];
            let mass = samples.sites.volume(i) * domain.kg_per_volume;
            integral.mass += mass;
            integral.density += mass * density;
            integral.compliance += mass * dc[leaf];
            integral.volume += mass * dv[leaf];
        }
        integrals
    }

    /// A zero volume slope has no resolved descent ratio below the unit
    /// density accuracy. Roundoff in an unloaded element cannot drive growth.
    fn gain(self) -> f64 {
        let dc = larger_exact(0.0, self.compliance, "nonnegative strain energy");
        let dv = larger_exact(
            self.volume,
            MEASURE_ACCURACY * self.mass,
            "floor of the volume derivative",
        );
        if positive(dv) { dc / dv } else { 0.0 }
    }

    /// Mean design density of the free cells, solid in a leaf without any.
    fn mean(self) -> f64 {
        if positive(self.mass) {
            self.density / self.mass
        } else {
            1.0
        }
    }
}

impl Topo {
    /// Move the latest design to the sites of a new mesh by averaging over
    /// the free volume. Splitting copies the parent value.
    pub(super) fn transfer(&mut self, system: &Structure, samples: Samples) {
        self.volume_start = Default::default();
        self.gain_start = Default::default();
        let old = self.samples.sites.spread(&self.x);
        self.x = samples.sites.average(system, &old).into();
        self.samples = Arc::new(samples);
    }

    /// Solve the volume-constrained update and retain the new variables in
    /// site order for the next projection or mesh transfer.
    pub(super) fn update(
        &mut self,
        domain: &Domain,
        movement: f64,
        gradients: (&[f64], &[f64]),
    ) -> Result<(), Failure> {
        let samples = &self.samples;
        let leaves = Integral::collect(samples, domain, &self.x, gradients);
        let mut maximum = 0.0;
        for leaf in &leaves {
            let gain = leaf.gain();
            if !gain.is_finite() {
                return Err(Failure::Equilibrium);
            }
            maximum = larger_exact(maximum, gain, "largest sensitivity per unit volume");
        }
        if !positive(maximum) {
            maximum = 1.0;
        }
        let changes = leaves
            .into_iter()
            .map(|leaf| {
                Variable::new(
                    leaf.mean(),
                    movement,
                    leaf.mass,
                    !positive(leaf.mass),
                    leaf.gain() / maximum,
                )
            })
            .collect::<Vec<_>>();
        let prescribed = samples
            .orbits
            .iter()
            .filter(|o| o.enabled && !o.free)
            .map(|o| o.mass)
            .sum::<f64>();
        self.x = samples.assign(&Variable::solve(&changes, self.target - prescribed));
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_multiplier_keeps_prescribed_material_and_obeys_both_move_bounds() {
        let x = [1.0, 0.085, 0.942, 0.43, 0.62, 0.48, 0.597, 0.704];
        let mass = [1.0, 1.0, 1.0, 2.0, 1.0, 2.0, 1.0, 1.0];
        let projected = [
            1.0,
            0.023393650391199262,
            0.9757665909137373,
            0.32433035503815405,
            0.6392045844056682,
            0.40341261706074816,
            0.6013860162200575,
            0.7647632373389212,
        ];
        let energy = [0.23, 0.7, 0.83, 0.94, 0.062, 0.109, 0.013, 0.022];
        let expected = [
            1.0,
            0.02733283818533629,
            1.0,
            0.63,
            0.6212251902363485,
            0.32522118290008073,
            0.397,
            0.504,
        ];
        // With the identity filter the projection slope cancels in the ratio.
        let gain: [f64; 8] = std::array::from_fn(|i| {
            if i == 0 {
                0.0
            } else {
                Topo::stiffness_slope(projected[i], 2.42) * energy[i] / mass[i]
            }
        });
        let maximum = gain.into_iter().fold(0.0, f64::max);
        let moves: Vec<_> = (0..x.len())
            .map(|i| Variable::new(x[i], 0.2, mass[i], i == 0, gain[i] / maximum))
            .collect();
        let next = Variable::solve(&moves, 5.46);
        for (&value, reference) in next.iter().zip(expected) {
            assert!((value - reference).abs() < 1e-12, "{next:?}");
        }
        let work: f64 = projected
            .into_iter()
            .zip(energy)
            .map(|(r, e)| Topo::stiffness(r, 2.42) * e)
            .sum();
        assert!((work - 1.1222603572866294).abs() < 1e-14);
    }

    #[test]
    fn no_energy_keeps_the_seed_and_fully_fixed_sites() {
        let changes = [
            Variable::new(1.0, 0.12, 1.0, true, 0.0),
            Variable::new(0.01, 0.12, 1.0, false, 0.0),
            Variable::new(0.7, 0.12, 1.0, false, 0.0),
        ];
        let result = Variable::solve(&changes, 2.0);
        assert_eq!(result, [1.0, SEED, 0.7 - 0.12]);
    }
}
