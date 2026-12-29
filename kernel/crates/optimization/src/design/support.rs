//! Feasible density fields in the build direction. Increasing the level
//! on an upper layer requires sufficient material below it at every
//! threshold. Pool adjacent violations before the structural solve.

use super::{Design, Rules, Structure};
use pm_numerics::{Comparison, DisjointSets, MEASURE_ACCURACY, compare_with_tolerance};

/// The sample-to-pool map for a single projected field. An average is an
/// orthogonal projection in the volume inner product. The same projection
/// acts on the gradient while the constraint is active.
pub(crate) struct Pools {
    roots: Vec<usize>,
    blocks: Vec<Block>,
}

/// All members of a block have one density. A block containing a fixed
/// feature has value one and zero derivative.
#[derive(Clone, Copy, Default)]
struct Block {
    value: f64,
    volume: f64,
    fixed: bool,
}

impl Block {
    fn join(self, other: Self) -> Self {
        let volume = self.volume + other.volume;
        let fixed = self.fixed || other.fixed;
        let value = if fixed {
            1.0
        } else {
            (self.value * self.volume + other.value * other.volume) / volume
        };
        Self { value, volume, fixed }
    }
}

impl Rules {
    /// Project the volume averages of the design groups onto the
    /// supported densities. Each strict violation joins two blocks,
    /// so at most one fewer than the number of groups can occur.
    pub(crate) fn project_field(
        &self,
        system: &Structure,
        initial: &Design,
        samples: &mut [f64],
        prior: Option<Pools>,
        gap: Option<(&super::continuity::Gap, &[f64])>,
    ) -> Option<Pools> {
        if self.support.is_empty() && gap.is_none() {
            return None;
        }
        let n = samples.len();
        let mut sets = DisjointSets::new(n);
        let mut blocks = vec![Block::default(); n];
        for g in &self.groups {
            if !initial.enabled(g) {
                continue;
            }
            let first = g.cells[0];
            let mut volume = 0.0;
            for &i in &g.cells {
                sets.union(first, i);
                volume += system.volume(i);
            }
            blocks[sets.find(first)] = Block {
                value: if g.free { samples[first] } else { 1.0 },
                volume,
                fixed: !g.free,
            };
        }
        if let Some(prior) = prior {
            for (i, &j) in prior.roots.iter().enumerate() {
                if i != j {
                    Self::pool(&mut sets, &mut blocks, i, j);
                }
            }
        }
        if let Some((gap, prior)) = gap {
            gap.link(self, initial, system, samples, prior, |i, j| {
                Self::pool(&mut sets, &mut blocks, i, j)
            });
        }
        loop {
            let mut changed = false;
            for (i, below) in self.support.iter().enumerate() {
                if below.is_empty() || !initial.material[i] {
                    continue;
                }
                let upper = sets.find(i);
                let mut best = None;
                for &j in below {
                    if !initial.material[j] {
                        continue;
                    }
                    let b = sets.find(j);
                    if let Some(old) = best {
                        let previous: Block = blocks[old];
                        match compare_with_tolerance(blocks[b].value, previous.value, MEASURE_ACCURACY) {
                            Comparison::Within | Comparison::Less => continue,
                            Comparison::Greater => {}
                        }
                    }
                    best = Some(b);
                }
                let lower = best.expect("each active upper cell has an admissible support");
                match compare_with_tolerance(blocks[upper].value, blocks[lower].value, MEASURE_ACCURACY) {
                    Comparison::Less | Comparison::Within => continue,
                    Comparison::Greater => {}
                }
                Self::pool(&mut sets, &mut blocks, upper, lower);
                changed = true;
            }
            if !changed {
                break;
            }
        }
        let roots: Vec<_> = (0..n).map(|i| sets.find(i)).collect();
        for (i, density) in samples.iter_mut().enumerate() {
            *density = blocks[roots[i]].value;
        }
        Some(Pools { roots, blocks })
    }

    fn pool(sets: &mut DisjointSets, blocks: &mut [Block], a: usize, b: usize) {
        let (a, b) = (sets.find(a), sets.find(b));
        if a != b {
            sets.union(a, b);
            blocks[sets.find(a)] = blocks[a].join(blocks[b]);
        }
    }
}

impl Pools {
    /// Apply the transpose of the local density map in the volume metric.
    /// The sharpening slope is constant within each block.
    pub(crate) fn share(&self, system: &Structure, derivative: &mut [f64]) {
        let mut sums = vec![0.0; self.blocks.len()];
        for (i, &j) in self.roots.iter().enumerate() {
            sums[j] += derivative[i] * system.volume(i);
        }
        for (i, &j) in self.roots.iter().enumerate() {
            derivative[i] = if self.active(i) {
                sums[j] / self.blocks[j].volume
            } else {
                0.0
            };
        }
    }

    pub(crate) fn active(&self, i: usize) -> bool {
        let block = self.blocks[self.roots[i]];
        !block.fixed && crate::positive(block.volume)
    }
}
