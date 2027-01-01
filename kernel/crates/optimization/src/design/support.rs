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
    /// With support confined to the column below, an entire cantilever
    /// can otherwise terminate on the bed without ever reaching a load.
    /// Each reachable layer component grows from its prescribed regions.
    /// Reverse breadth-first order puts the most distant samples first.
    ///
    /// # Preconditions
    /// The initial design has passed build support and connectivity checks.
    ///
    /// # Cost
    /// Linear in the number of cells. One distance and at most one queue
    /// entry per cell, plus the reverse links used by individual removals.
    pub(super) fn connect_layers(&mut self, required: &[bool], initial: &Design) {
        if self.support.is_empty() || self.support.iter().any(|below| below.len() > 1) {
            return;
        }
        let mut order: Vec<_> = required
            .iter()
            .enumerate()
            .filter_map(|(i, &v)| v.then_some(i))
            .collect();
        let seeds = order.len();
        let mut seen = required.to_vec();
        self.extend(&mut order, &mut seen, &initial.material, true, super::LATERAL);
        if order.len() == seeds {
            return;
        }
        self.distance = vec![usize::MAX; required.len()];
        for &seed in &order[..seeds] {
            self.distance[seed] = 0;
        }
        order.drain(..seeds);
        for &i in &order {
            let neighbors = &self.neighbors[i][..super::LATERAL];
            let next = neighbors
                .iter()
                .flatten()
                .map(|&j| self.distance[j])
                .min()
                .expect("the flood reached this cell from a neighbour in the layer");
            self.distance[i] = next + 1;
            for &j in neighbors.iter().flatten() {
                if self.distance[j] == next {
                    self.dependents[j].push(i);
                }
            }
        }
        order.reverse();
        self.routes = order;
    }

    /// The full set of shortest paths remains available. A move can
    /// change the route by changing which neighbour is occupied.
    fn nearer(&self, i: usize) -> impl Iterator<Item = usize> + '_ {
        self.neighbors[i][..super::LATERAL]
            .iter()
            .flatten()
            .copied()
            .filter(move |&j| self.distance[j] < self.distance[i])
    }

    /// Both the support below and a route to an anchor in this layer
    /// must survive a sharp move. Layers without anchors need only support.
    pub(super) fn supported(&self, design: &Design, i: usize) -> bool {
        (self.support.is_empty() || self.support[i].is_empty() || self.support[i].iter().any(|&j| design.material[j]))
            && (self.distance.is_empty()
                || matches!(self.distance[i], 0 | usize::MAX)
                || self.nearer(i).any(|j| design.material[j]))
    }

    /// Project the volume averages of the design groups onto the
    /// supported densities. Each strict violation joins two blocks,
    /// so at most one fewer than the number of groups can occur.
    pub(crate) fn project_field(
        &self,
        system: &Structure,
        initial: &Design,
        samples: &mut [f64],
        bridges: Option<&mut DisjointSets>,
    ) -> Option<Pools> {
        if self.support.is_empty() && bridges.is_none() {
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
        if let Some(bridges) = bridges {
            for i in 0..n {
                let j = bridges.find(i);
                if i != j {
                    Self::pool(&mut sets, &mut blocks, i, j);
                }
            }
        }
        loop {
            let mut changed = false;
            for (i, below) in self.support.iter().enumerate() {
                if below.is_empty() || !initial.material[i] {
                    continue;
                }
                let candidates = below.iter().copied().filter(|&j| initial.material[j]);
                changed |= Self::enforce(&mut sets, &mut blocks, i, candidates);
            }
            for &i in &self.routes {
                changed |= Self::enforce(&mut sets, &mut blocks, i, self.nearer(i));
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

    /// Enforce one density inequality using the strongest admissible
    /// support. Equal values retain the first side in grid order.
    fn enforce(
        sets: &mut DisjointSets,
        blocks: &mut [Block],
        i: usize,
        candidates: impl Iterator<Item = usize>,
    ) -> bool {
        let upper = sets.find(i);
        let mut best = None;
        for j in candidates {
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
            Comparison::Less | Comparison::Within => false,
            Comparison::Greater => {
                Self::pool(sets, blocks, upper, lower);
                true
            }
        }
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Shape, design::solid, domain::Domain, tests::bar};
    use pm_numerics::Vec3;

    #[test]
    fn in_plane_routes_accept_either_predecessor_and_do_not_cross_the_bed() {
        let (world, mut study) = bar();
        study.shapes = vec![Shape::Print(Vec3::Z, 0.0)];
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        // One prescribed corner on the bed. The sample diagonally
        // opposite in its first square has two equally short paths.
        domain.required.fill(false);
        domain.required[0] = true;
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let at = |x, y, z| domain.grid.index([x, y, z]);
        let a = at(1, 0, 0);
        let b = at(0, 1, 0);
        let diagonal = at(1, 1, 0);
        assert_eq!(rules.distance[diagonal], 2);
        assert_eq!(rules.distance[at(1, 1, 1)], usize::MAX);
        let mut design = initial.clone();
        design.material[a] = false;
        assert!(rules.supported(&design, diagonal));
        design.material[b] = false;
        assert!(!rules.supported(&design, diagonal));
        design.material[a] = true;
        assert!(rules.supported(&design, diagonal));
        let mut density = vec![0.0; initial.material.len()];
        density[b] = 0.5;
        density[diagonal] = 1.0;
        rules.project_field(&system, &initial, &mut density, None).unwrap();
        assert_eq!(density[diagonal], density[b]);
        assert!((density[b] - 0.75).abs() < 1e-10);
        assert_eq!(density[a], 0.0);
    }

    #[test]
    fn a_solid_bridge_releases_the_layer_it_already_supports() {
        let (world, mut study) = bar();
        study.shapes = vec![Shape::Print(Vec3::Z, 0.0)];
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        // Two vertical columns of prescribed material with a gap one cell wide.
        domain.required.fill(false);
        for z in 0..domain.grid.n[2] {
            for x in [0, 2] {
                domain.required[domain.grid.index([x, 0, z])] = true;
            }
        }
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let bed = domain.grid.index([1, 0, 0]);
        let upper = domain.grid.index([1, 0, 1]);
        let mut samples = vec![0.0; domain.grid.count()];
        samples[bed] = 0.1;
        samples[upper] = 0.6;
        let mut field = samples.clone();
        rules.project_field(&system, &initial, &mut field, None).unwrap();
        assert_eq!(field[bed], field[upper]);
        let gap = rules.gap(field.iter().copied().map(solid).collect()).unwrap();
        let mut bridges = DisjointSets::new(field.len());
        gap.link(&rules, &initial, &system, &field, &[], &mut bridges);
        let pools = rules
            .project_field(&system, &initial, &mut samples, Some(&mut bridges))
            .unwrap();
        assert_eq!(samples[bed], 1.0);
        assert_eq!(samples[upper], 0.6);
        assert!(rules.gap(samples.iter().copied().map(solid).collect()).is_none());
        let mut derivative = vec![1.0; samples.len()];
        pools.share(&system, &mut derivative);
        assert_eq!(derivative[bed], 0.0);
        assert_eq!(derivative[upper], 1.0);
    }
}
