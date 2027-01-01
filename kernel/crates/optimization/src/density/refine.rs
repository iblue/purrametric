//! Marking of octree leaves from phase jumps and changes in elastic energy.
//! A leaf samples the adjacent leaf just across the midpoint of each side.

use pm_numerics::{Comparison, MEASURE_ACCURACY, compare_with_tolerance, larger_exact, pow, total_order_key};
use std::cmp::Reverse;

use super::schedule::{FINE_FORECAST, LAYOUT_LEVEL, MIN_FORECAST};
use super::{Budget, Fem, Samples};
use crate::grid::Grid;

/// A jump of a quarter or a quarter of peak intermediate density marks
/// an interface. Only the lowest three percent permit coarsening.
const INTERFACE: f64 = 0.25;
const PLAIN: f64 = 0.03;
/// Below five percent, voids may coarsen to one level below the initial mesh.
const VOID: f64 = 0.05;
const INITIAL_LEVEL: usize = 2;
/// Within solid material mark steep gradients at two and a half times the
/// mean and permit merging below seven tenths of the mean.
const HOT: f64 = 2.5;
const CALM: f64 = 0.7;
/// A jump of ten times the mean ranks alongside one level of missing
/// resolution. The denominator stays positive even for a uniform field.
const JUMP_SCALE: f64 = 10.0;
const ENERGY_FLOOR: f64 = 1.0e-30;
/// Forecast that nine out of ten leaves remain after merging siblings.
const RETAINED: f64 = 0.9;

/// Every level of refinement covers the border between solid and void with four times the
/// leaves, and the blurred regions of a layout with eight times as many.
const BORDER_GROWTH: f64 = 4.0;
const LAYOUT_GROWTH: f64 = 8.0;
/// A mesh keeps its finest level as long as the minimum number of steps fits the budget, so
/// one solve with many rounds does not discard the refinement. The same holds for the first level
/// beyond the layout, without which a sharp field has no resolved border.
const KEEP: f64 = FINE_FORECAST / MIN_FORECAST;
/// A layout refines further only if half of its time suffices. Load paths need many steps
/// more than fine leaves.
const LAYOUT_SHARE: f64 = 0.5;

/// State of one leaf. Energy and density are volume means over its element.
#[derive(Default)]
struct Leaf {
    level: usize,
    density: f64,
    energy: f64,
    indicator: f64,
    gradient: f64,
}

impl Leaf {
    /// Only resolved solid participates in the energy jump statistic.
    fn solid(&self) -> bool {
        match compare_with_tolerance(self.density, crate::design::INTERFACE, MEASURE_ACCURACY) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }

    /// Measure the largest phase and solid energy jumps across the six sides.
    fn indicators(id: usize, leaves: &[Self], mesh: &Fem, grid: &Grid) -> (f64, f64) {
        let leaf = &leaves[id];
        let mut jump = 4.0 * leaf.density * (1.0 - leaf.density);
        let mut gradient = 0.0;
        for side in 0..crate::grid::SIDES.len() {
            let Some(i) = mesh.adjacent(grid, id, side) else {
                continue;
            };
            let other = &leaves[i];
            jump = larger_exact(jump, (leaf.density - other.density).abs(), "largest density indicator");
            if leaf.solid() && other.solid() {
                gradient = larger_exact(
                    gradient,
                    (leaf.energy - other.energy).abs(),
                    "largest local energy jump",
                );
            }
        }
        (jump, gradient)
    }

    /// Whether the border between solid and void crosses the leaf or one of its sides.
    fn border(&self) -> bool {
        match compare_with_tolerance(self.indicator, INTERFACE, MEASURE_ACCURACY) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }

    /// Prefer interfaces, jumps in solid energy and coarse leaves. Ties in score
    /// retain the octree's spatial ordering.
    fn mark(&self, mean: f64, maximum: usize) -> (usize, Option<f64>) {
        let interface = self.border();
        let accuracy = MEASURE_ACCURACY * mean;
        let hot = self.solid()
            && match compare_with_tolerance(self.gradient, HOT * mean, accuracy) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            };
        if interface || hot {
            if self.level >= maximum {
                return (self.level, None);
            }
            let score = usize::from(interface) as f64
                + self.indicator
                + self.gradient / (JUMP_SCALE * mean + ENERGY_FLOOR)
                + (maximum - self.level) as f64;
            return (self.level, Some(score));
        }
        let plain = match compare_with_tolerance(self.indicator, PLAIN, MEASURE_ACCURACY) {
            Comparison::Less => true,
            Comparison::Greater | Comparison::Within => false,
        };
        let merge = match compare_with_tolerance(self.density, VOID, MEASURE_ACCURACY) {
            Comparison::Less => self.level > INITIAL_LEVEL - 1,
            Comparison::Within | Comparison::Greater => {
                self.level > INITIAL_LEVEL
                    && match compare_with_tolerance(self.gradient, CALM * mean, accuracy) {
                        Comparison::Less => true,
                        Comparison::Greater | Comparison::Within => false,
                    }
            }
        };
        (self.level - usize::from(plain && merge), None)
    }
}

impl Budget {
    /// The deepest level at which the whole border fits the budget. An evenly resolved
    /// border has no steps between fine and coarse patches. An uneven one can always use
    /// the deepest admissible level.
    fn deepest(&self, leaves: &[Leaf], depth: usize) -> usize {
        if !self.even {
            return self.level.min(depth);
        }
        let current = leaves.iter().map(|leaf| leaf.level).max().unwrap_or(LAYOUT_LEVEL);
        let inside = leaves.iter().filter(|leaf| !leaf.border()).count() as f64;
        let growth = if self.sharp { BORDER_GROWTH } else { LAYOUT_GROWTH };
        let fits = |level: usize| {
            let border = leaves
                .iter()
                .filter(|leaf| leaf.border())
                .map(|leaf| pow(growth, level as f64 - leaf.level as f64))
                .sum::<f64>();
            let room = if level <= current || (self.sharp && level == LAYOUT_LEVEL + 1) {
                KEEP * self.leaves
            } else if self.sharp {
                self.leaves
            } else {
                LAYOUT_SHARE * self.leaves
            };
            !matches!(
                compare_with_tolerance(inside + border, room, MEASURE_ACCURACY * room),
                Comparison::Greater
            )
        };
        let most = self.level.min(depth);
        (LAYOUT_LEVEL + 1..=most)
            .rev()
            .find(|&level| fits(level))
            .unwrap_or(LAYOUT_LEVEL.min(most))
    }

    /// Returns the target level of every leaf and the deepest level of the mesh. A
    /// selected split consumes seven new leaves and the last fractional slot permits one split.
    /// Density has one value per site, energy one per leaf.
    pub(super) fn levels(
        &self,
        fem: &Fem,
        grid: &Grid,
        samples: &Samples,
        density: &[f64],
        energy: &[f64],
    ) -> (Vec<usize>, usize) {
        let mut leaves: Vec<_> = energy
            .iter()
            .enumerate()
            .map(|(i, &energy)| Leaf {
                level: fem.level(i),
                energy,
                ..Leaf::default()
            })
            .collect();
        for (i, rho) in density.iter().enumerate() {
            if let Some(leaf) = leaves.get_mut(samples.sites.leaf(i)) {
                leaf.density += rho * samples.sites.volume(i);
            }
        }
        for (i, leaf) in leaves.iter_mut().enumerate() {
            leaf.density /= fem.volume(i);
        }
        let mut sum = 0.0;
        let mut count = 0usize;
        for i in 0..leaves.len() {
            let (indicator, gradient) = Leaf::indicators(i, &leaves, fem, grid);
            leaves[i].indicator = indicator;
            leaves[i].gradient = gradient;
            if leaves[i].solid() {
                sum += gradient;
                count += 1;
            }
        }
        let mean = sum / count.max(1) as f64;
        let deepest = self.deepest(&leaves, fem.depth());
        let mut ranking = Vec::new();
        let mut levels = Vec::with_capacity(leaves.len());
        for (id, leaf) in leaves.iter().enumerate() {
            let (level, score) = leaf.mark(mean, deepest);
            levels.push(level);
            if let Some(priority) = score {
                ranking.push((Reverse(total_order_key(priority)), id));
            }
        }
        ranking.sort_unstable();
        let extra = (crate::element::CORNERS - 1) as f64;
        let room = (self.leaves - RETAINED * leaves.len() as f64) / extra;
        for (_, id) in ranking.into_iter().take(room as usize + 1) {
            levels[id] += 1;
        }
        (levels, deepest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn intermediate_material_and_energy_jumps_refine_while_quiet_leaves_merge() {
        let mut leaf = Leaf {
            level: 3,
            ..Leaf::default()
        };
        let mean = 1.0;
        leaf.density = 0.5;
        leaf.indicator = 1.0;
        assert_eq!(leaf.mark(mean, 5), (3, Some(4.0)));
        assert_eq!(leaf.mark(mean, 3), (3, None));
        leaf.density = 1.0;
        leaf.indicator = 0.0;
        leaf.gradient = 10.0;
        assert_eq!(leaf.mark(mean, 5), (3, Some(3.0)));
        leaf.gradient = 1.0;
        assert_eq!(leaf.mark(mean, 5), (3, None));
        leaf.gradient = 0.1;
        assert_eq!(leaf.mark(mean, 5), (2, None));
        leaf.level = 2;
        assert_eq!(leaf.mark(mean, 5), (2, None));
        leaf.density = 0.0;
        assert_eq!(leaf.mark(mean, 5), (1, None));
        leaf.level = 1;
        assert_eq!(leaf.mark(mean, 5), (1, None));
    }
}
