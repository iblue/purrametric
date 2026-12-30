//! A continuous material field for the topology search. The design variables
//! are the spline coefficients. Their volume derivatives are exactly the
//! integrated basis functions over the free part of the domain.

use super::{Level, Space};
use crate::design::{Design, Rules};
use crate::structure::{Response, Structure};
use crate::{Failure, positive};
use pm_numerics::{
    Comparison, MEASURE_ACCURACY, clamp_exact, compare_with_tolerance, larger_exact, smaller_exact, sqrt,
};

/// The interpolated phase approaches zero stiffness continuously. A residual
/// 1/10000 of the parent modulus limits stiffness contrast during the search.
/// A sharp design is always reanalysed with absent elements completely removed.
const SOFT: f64 = 1.0 / 10000.0;
/// Move at most one fifth of the distance between phases per equilibrium
/// solve. A coefficient can traverse the complete range in five updates.
pub(crate) const SWEEP: usize = 5;
const MOVE: f64 = 1.0 / SWEEP as f64;
/// A coefficient at the lower end retains a growth direction. Its cubic
/// contribution is at most one hundredth of the residual stiffness.
const SEED: f64 = 1.0 / 100.0;
/// A mantissa of bisections bounds the work even at an unattainable volume.
const BISECTIONS: usize = f64::MANTISSA_DIGITS as usize;

/// Variables on one of two nested coefficient lattices. Values stay in the
/// unit interval. The finer lattice is introduced after coarse load paths form.
#[derive(Clone, Debug)]
pub(crate) struct Phase {
    coefficients: Vec<f64>,
    fine: bool,
    pub(crate) sharpness: usize,
    allowance: f64,
    moves: Vec<Motion>,
}

/// Move history on one control lattice. A direction reversal halves
/// the local radius. Persistent directions recover one fifth per move.
#[derive(Clone, Copy, Debug)]
struct Motion {
    direction: Comparison,
    radius: f64,
}

impl Motion {
    const FIRST: Self = Self {
        direction: Comparison::Within,
        radius: 1.0,
    };

    fn next(self, delta: f64) -> Self {
        let direction = pm_numerics::classify(delta, MEASURE_ACCURACY);
        let radius = match (self.direction, direction) {
            (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => self.radius * 0.5,
            (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => smaller_exact(
                self.radius * (1.0 + MOVE),
                1.0,
                "recover at most the initial trust radius",
            ),
            (Comparison::Within, _) | (_, Comparison::Within) => self.radius,
        };
        Self {
            direction,
            radius: larger_exact(
                radius,
                pm_numerics::sqrt(pm_numerics::EQUILIBRIUM_RESIDUAL),
                "positive floor for active control movement",
            ),
        }
    }
}

/// One integrated design iterate. The physical density has the same value
/// on each member of an orbit, regardless of the loads on its images.
pub(crate) struct Layout {
    /// The previous work was measured on a different displacement space.
    pub(crate) refined: bool,
    /// At least one initially available group has crossed into void.
    pub(crate) opened: bool,
    /// Connectivity imposed at least one additional equality.
    pub(crate) bridged: bool,
    pub(crate) level: Vec<f64>,
    pub(crate) samples: Vec<f64>,
    slope: Vec<f64>,
    pools: Option<crate::design::Pools>,
    pub(crate) scale: Vec<f64>,
    pub(crate) response: Response,
    pub(crate) motion: Vec<f64>,
    pub(crate) mass: f64,
}

/// A bounded monotone update as a function of the inverse square root
/// of the Lagrange multiplier for material.
struct Update {
    lower: f64,
    upper: f64,
    rate: f64,
    volume: f64,
}

impl Update {
    fn at(&self, step: f64) -> f64 {
        clamp_exact(step * self.rate, self.lower, self.upper, "bounded coefficient move")
    }
}

impl Rules {
    /// Volume-weighted projection on the equality constraints. It is
    /// self-adjoint in the volume inner product, including unequal layers.
    fn share(&self, system: &Structure, samples: &mut [f64]) {
        for group in &self.groups {
            if group.cells.len() < 2 {
                continue;
            }
            let mut integral = 0.0;
            let mut volume = 0.0;
            for &i in &group.cells {
                let v = system.volume(i);
                integral += v * samples[i];
                volume += v;
            }
            let value = integral / volume;
            for &i in &group.cells {
                samples[i] = value;
            }
        }
    }
}

impl Phase {
    pub(crate) fn full(space: &Space, allowance: f64) -> Self {
        Self {
            coefficients: vec![1.0; space.coarse.count],
            fine: false,
            sharpness: 0,
            allowance,
            moves: Vec::new(),
        }
    }

    fn level<'a>(&self, space: &'a Space) -> &'a Level {
        if self.fine { &space.fine } else { &space.coarse }
    }

    /// Double the odds exponent at each continuation level, around
    /// the same zero contour. The second value is the exact derivative.
    fn project(&self, value: f64) -> (f64, f64) {
        let mut x = clamp_exact(value, 0.0, 1.0, "convex combination of coefficients");
        let mut slope = 1.0;
        for _ in 0..self.sharpness {
            let y = 1.0 - x;
            let sum = x * x + y * y;
            slope *= 2.0 * x * y / (sum * sum);
            x = x * x / sum;
        }
        (x, slope)
    }

    /// Correct the nonlinear projected volume after a coefficient update or
    /// a change of projection exponent. Uniform interpolation towards either
    /// bound commutes with the spline basis and with all free pool averages.
    /// No fixed sample is moved. A bracket safeguards the Newton step near
    /// a pair of saturated phases, where the derivative can vanish.
    fn balance(&mut self, rules: &Rules, initial: &Design, samples: &mut [f64], pools: Option<&crate::design::Pools>) {
        let active = |i| pools.is_none_or(|p| p.active(i));
        let mut locked = 0.0;
        let mut free = Vec::new();
        for group in &rules.groups {
            if initial.enabled(group) {
                let i = group.cells[0];
                if group.free && active(i) {
                    free.push((samples[i], group.mass));
                } else {
                    locked += group.mass;
                }
            }
        }
        let target = self.allowance - locked;
        let tolerance = MEASURE_ACCURACY * self.allowance;
        let sum: f64 = free.iter().map(|&(x, m)| self.project(x).0 * m).sum();
        let end = match compare_with_tolerance(sum, target, tolerance) {
            Comparison::Less => 1.0,
            Comparison::Greater => 0.0,
            Comparison::Within => return,
        };
        let direction = 2.0 * end - 1.0;
        let mut lo = 0.0;
        let mut hi = 1.0;
        let mut t = 0.0;
        for _ in 0..BISECTIONS {
            let mut change = 0.0;
            let mut mass = 0.0;
            for &(x, m) in &free {
                let (r, s) = self.project(x + t * (end - x));
                mass += m * r;
                change += m * s * (end - x);
            }
            match pm_numerics::classify((mass - target) * direction, tolerance) {
                Comparison::Less => lo = t,
                Comparison::Greater => hi = t,
                Comparison::Within => break,
            }
            let mut next = 0.5 * (lo + hi);
            if positive(change.abs()) {
                let trial = t + (target - mass) / change;
                if matches!(compare_with_tolerance(trial, lo, MEASURE_ACCURACY), Comparison::Greater)
                    && matches!(compare_with_tolerance(trial, hi, MEASURE_ACCURACY), Comparison::Less)
                {
                    next = trial;
                }
            }
            t = next;
        }
        for x in &mut self.coefficients {
            *x += t * (end - *x);
        }
        for (i, x) in samples.iter_mut().enumerate() {
            if initial.material[i] && active(i) {
                *x += t * (end - *x);
            }
        }
    }

    /// The material fraction and the equilibrium under the penalized material
    /// law. Required and prohibited sites are independent of every coefficient.
    pub(crate) fn solve(
        &mut self,
        space: &Space,
        system: &Structure,
        rules: &Rules,
        initial: &Design,
        analysis: &mut Option<std::sync::Arc<crate::structure::Analysis>>,
        history: (&[f64], &[f64]),
    ) -> Result<Layout, Failure> {
        let (previous, prior) = history;
        let mut samples = vec![0.0; initial.material.len()];
        let mut bridges = None;
        let mut refined = false;
        // A bridge is an equality for this equilibrium. Support constraints
        // are inequalities and can become slack when the bridge is present.
        // Each gap joins at least two previously distinct bridge components.
        let (opened, pools) = loop {
            samples.fill(0.0);
            self.level(space).add(&self.coefficients, &mut samples);
            rules.share(system, &mut samples);
            let pools = rules.project_field(system, initial, &mut samples, bridges.as_mut());
            self.balance(rules, initial, &mut samples, pools.as_ref());
            let mut opened = false;
            let mut solid = vec![false; samples.len()];
            for group in &rules.groups {
                if !initial.enabled(group) {
                    continue;
                }
                let inside = !group.free || crate::design::solid(self.project(samples[group.cells[0]]).0);
                opened |= !inside;
                if inside {
                    for &i in &group.cells {
                        solid[i] = true;
                    }
                }
            }
            let Some(gap) = rules.gap(solid) else {
                break (opened, pools);
            };
            refined |= crate::structure::Analysis::resolve(analysis, system, &initial.material, &gap.detached);
            let links = bridges.get_or_insert_with(|| pm_numerics::DisjointSets::new(samples.len()));
            gap.link(rules, initial, system, &samples, prior, links);
        };
        let level = samples.clone();
        let mut slope = vec![0.0; samples.len()];
        let mut mass = 0.0;
        for g in &rules.groups {
            let value = if !initial.enabled(g) {
                0.0
            } else if !g.free {
                1.0
            } else {
                let (r, s) = self.project(samples[g.cells[0]]);
                for &i in &g.cells {
                    if pools.as_ref().is_none_or(|p| p.active(i)) {
                        slope[i] = s;
                    }
                }
                r
            };
            for &i in &g.cells {
                samples[i] = value;
            }
            mass += value * g.mass;
        }
        let scale: Vec<_> = samples.iter().map(|&x| SOFT + (1.0 - SOFT) * x * x * x).collect();
        let (response, motion) = system.relaxed(&initial.material, &scale, analysis.as_deref(), previous)?;
        Ok(Layout {
            refined,
            opened,
            bridged: bridges.is_some(),
            level,
            samples,
            slope,
            pools,
            scale,
            response,
            motion,
            mass,
        })
    }

    /// The derivative of compliance is −uᵀ(dK)u. Normalize its negative by
    /// the derivative of volume to compare controls with different supports.
    pub(crate) fn advance(
        &self,
        space: &Space,
        system: &Structure,
        rules: &Rules,
        initial: &Design,
        layout: &Layout,
        target: f64,
    ) -> Self {
        let mut derivative = vec![0.0; initial.material.len()];
        let mut free = vec![false; initial.material.len()];
        let mut free_mass = 0.0;
        let mut volume = 0.0;
        for group in &rules.groups {
            if !initial.enabled(group) {
                continue;
            }
            if !group.free {
                continue;
            }
            free_mass += group.mass;
            for &i in &group.cells {
                volume += system.volume(i);
                let x = layout.samples[i];
                derivative[i] = 3.0 * (1.0 - SOFT) * x * x * layout.response.sensitivity[i];
                free[i] = true;
            }
        }
        if let Some(pools) = &layout.pools {
            pools.share(system, &mut derivative);
        } else {
            rules.share(system, &mut derivative);
        }
        let level = self.level(space);
        let sums = level.integrate(system, |i| free[i].then_some((derivative[i], layout.slope[i])));
        // A cut spends the allowance only on removal. The next equilibrium
        // supplies the gradient for redistribution at the new mass. A build
        // constraint couples growth and removal across supported layers.
        let cut = rules.separate_cuts
            && match compare_with_tolerance(target, self.allowance, MEASURE_ACCURACY * self.allowance) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            };
        // In a section a single coefficient moves the whole column. Hold
        // its radius fixed for the multiplier solve so the damped move
        // lies in the tangent plane of the requested volume. A volume
        // lattice damps reversals immediately after the multiplier solve.
        let section = !cut && level.axes[2].knots.is_none();
        let weight = |i: usize, volume: f64| {
            if section {
                volume * self.motion(i).radius
            } else {
                volume
            }
        };
        let total: f64 = sums.iter().enumerate().map(|(i, &(_, v))| weight(i, v)).sum();
        let current: f64 = sums
            .iter()
            .zip(&self.coefficients)
            .enumerate()
            .map(|(i, ((_, v), x))| weight(i, *v) * x)
            .sum();
        let budget = if positive(free_mass) {
            current + volume * ((target - layout.mass) / free_mass)
        } else {
            0.0
        };
        let limit = MOVE / (1 << self.sharpness) as f64;
        let changes: Vec<_> = self
            .coefficients
            .iter()
            .zip(sums)
            .enumerate()
            .map(|(i, (&x, (d, v)))| Update {
                lower: larger_exact(x - limit, 0.0, "lower step bound"),
                upper: if cut {
                    x
                } else {
                    smaller_exact(x + limit, 1.0, "upper step bound")
                },
                rate: if positive(v) && positive(d) {
                    larger_exact(x, SEED, "initial growth from an empty control") * sqrt(d / v)
                } else {
                    0.0
                },
                volume: weight(i, v),
            })
            .collect();
        let step = Self::multiplier(&changes, budget, total);
        // A projected density can alternate between two values on successive
        // linearized volume constraints. Half relaxation cancels a two-cycle
        // while preserving the weighted mean when the mass is at its target.
        let (coefficients, moves) = changes
            .iter()
            .zip(&self.coefficients)
            .enumerate()
            .map(|(i, (c, &x))| {
                let proposed = c.at(step);
                let motion = self.motion(i);
                // Only comparable redistribution steps can reverse direction.
                if cut {
                    return (proposed, motion);
                }
                let delta = proposed - x;
                let next = motion.next(delta);
                let radius = if section { motion.radius } else { next.radius };
                (x + delta * 0.5 * radius, next)
            })
            .unzip();
        Self {
            coefficients,
            moves,
            fine: self.fine,
            sharpness: self.sharpness,
            allowance: target,
        }
    }

    fn motion(&self, i: usize) -> Motion {
        self.moves.get(i).copied().unwrap_or(Motion::FIRST)
    }

    /// Whether the nested control lattice has been introduced.
    pub(crate) fn fine(&self) -> bool {
        self.fine
    }

    /// Insert knots without moving the contour. The new controls have
    /// different supports and start without a direction history.
    pub(crate) fn refine(&mut self, space: &Space) {
        assert!(!self.fine, "the design space admits one bisection");
        self.coefficients = space.refine(std::mem::take(&mut self.coefficients));
        self.moves.clear();
        self.fine = true;
    }

    /// Finds the largest admissible update. The two endpoints also handle
    /// a target beyond the current move limits.
    fn multiplier(changes: &[Update], budget: f64, total: f64) -> f64 {
        let mut lo = 0.0;
        let mut hi = pm_numerics::largest_exact(
            changes.iter().map(|c| c.rate / SEED),
            0.0,
            "multiplier bounding every positive update by the growth seed",
        );
        if !positive(hi) {
            return 0.0;
        }
        let tolerance = MEASURE_ACCURACY * total;
        for _ in 0..BISECTIONS {
            let at = 0.5 * (lo + hi);
            let volume = changes.iter().map(|c| c.volume * c.at(1.0 / at)).sum();
            match compare_with_tolerance(volume, budget, tolerance) {
                Comparison::Less => hi = at,
                Comparison::Greater => lo = at,
                Comparison::Within => return 1.0 / at,
            }
        }
        2.0 / (lo + hi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Action, domain::Domain};
    use pm_numerics::Vec3;

    #[test]
    fn a_cut_keeps_the_redistribution_history_and_bisection_preserves_the_field() {
        let (world, mut study) = crate::tests::bar();
        study.loads[0].1 = Action::Force(-Vec3::Z);
        let mut domain = Domain::new(&world, &study).unwrap();
        let space = Space::new(&domain.grid);
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, design) = Rules::new(&mut domain, &system).unwrap();
        let mut phase = Phase::full(&space, design.mass);
        let prior = Motion {
            direction: Comparison::Greater,
            radius: 0.25,
        };
        phase.moves = vec![prior; phase.coefficients.len()];
        let layout = phase
            .solve(&space, &system, &rules, &design, &mut None, (&[], &[]))
            .unwrap();
        let target = design.mass * 0.95;
        let mut cut = phase.advance(&space, &system, &rules, &design, &layout, target);
        for (i, &x) in cut.coefficients.iter().enumerate() {
            assert!(x <= phase.coefficients[i]);
            assert_eq!(cut.motion(i).direction, prior.direction);
            assert_eq!(cut.motion(i).radius, prior.radius);
        }
        let mut before = vec![0.0; domain.grid.count()];
        space.coarse.add(&cut.coefficients, &mut before);
        let mass: f64 = rules
            .groups
            .iter()
            .map(|g| {
                let density = if g.free { before[g.cells[0]] } else { 1.0 };
                g.mass * density
            })
            .sum();
        assert!((mass - target).abs() <= MEASURE_ACCURACY * design.mass);
        cut.refine(&space);
        let mut after = vec![0.0; domain.grid.count()];
        space.fine.add(&cut.coefficients, &mut after);
        assert!(cut.moves.is_empty());
        for (a, b) in before.into_iter().zip(after) {
            assert!((a - b).abs() <= MEASURE_ACCURACY);
        }
    }
}
