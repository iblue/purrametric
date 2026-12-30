//! A free component and its least expensive route to a boundary condition
//! share one variable. The elastic solve evaluates the entire path, including
//! its cost in material, and its sensitivity is returned to all contributors.

use super::{Design, INTERFACE, Rules, SIDES, Structure};
use pm_numerics::{DisjointSets, total_order_key};
use std::{cmp::Reverse, collections::BinaryHeap};

/// The components on either side of an interruption in the density field.
/// Every occupied site is in exactly one of these two masks.
pub(crate) struct Gap {
    attached: Vec<bool>,
    pub(crate) detached: Vec<bool>,
}

impl Rules {
    /// One prescribed site seeds the flood. A detached load pad needs
    /// a bridge even though its own density cannot be changed.
    pub(crate) fn gap(&self, mut solid: Vec<bool>) -> Option<Gap> {
        let start = self
            .groups
            .iter()
            .find(|g| !g.free)
            .expect("an accepted study has at least one fixture")
            .cells[0];
        let attached = self.flood(vec![start], &solid, true, SIDES.len());
        if solid == attached {
            return None;
        }
        for (i, s) in solid.iter_mut().enumerate() {
            *s &= !attached[i];
        }
        Some(Gap {
            attached,
            detached: solid,
        })
    }
}

impl Gap {
    /// Join each free component to the intervening cells on one route.
    /// The volume deficit of a site is independent of the incoming side,
    /// so the first settled neighbour gives its cheapest predecessor.
    /// Equal costs prefer fewer sites and then the grid index.
    pub(crate) fn link(
        &self,
        rules: &Rules,
        initial: &Design,
        system: &Structure,
        samples: &[f64],
        prior: &[f64],
        bridges: &mut DisjointSets,
    ) {
        let mut prescribed = vec![false; samples.len()];
        for g in rules.groups.iter().filter(|g| !g.free) {
            for &i in &g.cells {
                prescribed[i] = true;
            }
        }
        let mut visited = vec![false; samples.len()];
        let mut cost = vec![0.0; samples.len()];
        let mut parent = vec![usize::MAX; samples.len()];
        let mut component = Vec::new();
        let mut marked = Vec::new();
        let mut front = BinaryHeap::new();
        for (seed, &present) in self.detached.iter().enumerate() {
            if !present || visited[seed] {
                continue;
            }
            visited[seed] = true;
            component.clear();
            component.push(seed);
            rules.extend(&mut component, &mut visited, &self.detached, true, SIDES.len());
            // A prescribed component must stay solid. Constrain just its
            // bridge for this equilibrium, leaving the rest free to move.
            let terminal = component.iter().copied().find(|&i| prescribed[i]);
            front.clear();
            for &i in &component {
                if terminal.is_none() {
                    bridges.union(seed, i);
                }
                cost[i] = 0.0;
                parent[i] = i;
                marked.push(i);
                front.push(Reverse((total_order_key(0.0), 0usize, i)));
            }
            let mut end = 'route: loop {
                let Reverse((_, length, i)) = front.pop().expect("the initial material connects every design site");
                for &j in rules.neighbors[i].iter().flatten() {
                    if self.attached[j] {
                        break 'route i;
                    }
                    if !initial.material[j] || parent[j] != usize::MAX {
                        continue;
                    }
                    // A prescribed load path may move through a new span
                    // only after it carries material. The last connected
                    // field always supplies a route between the terminals.
                    if terminal.is_some() && !prior.is_empty() && !self.detached[j] && !super::solid(prior[j]) {
                        continue;
                    }
                    parent[j] = i;
                    marked.push(j);
                    let deficit = if self.detached[j] {
                        0.0
                    } else {
                        (INTERFACE - samples[j]) * system.volume(j)
                    };
                    cost[j] = cost[i] + deficit;
                    front.push(Reverse((total_order_key(cost[j]), length + 1, j)));
                }
            };
            while parent[end] != end {
                bridges.union(terminal.unwrap_or(seed), end);
                end = parent[end];
            }
            for i in marked.drain(..) {
                parent[i] = usize::MAX;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, design::solid, domain::Domain};

    #[test]
    fn disconnected_prescribed_ends_keep_their_density_and_use_the_lightest_bridge() {
        let (world, mut study) = crate::tests::bar();
        study.resolution = Resolution::Volume(1.0);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        let mut field: Vec<_> = (0..grid.count())
            .map(|i| {
                let [_, y, z] = grid.coordinates(i);
                if domain.required[i] {
                    1.0
                } else if y == 1 && z == 1 {
                    0.4
                } else {
                    0.1
                }
            })
            .collect();
        let gap = rules.gap(field.iter().copied().map(solid).collect()).unwrap();
        let mut bridges = DisjointSets::new(field.len());
        gap.link(&rules, &initial, &system, &field, &[], &mut bridges);
        rules
            .project_field(&system, &initial, &mut field, Some(&mut bridges))
            .unwrap();
        assert!(rules.gap(field.iter().copied().map(solid).collect()).is_none());
        for (i, &v) in field.iter().enumerate() {
            let [_, y, z] = grid.coordinates(i);
            assert_eq!(
                v,
                if domain.required[i] || (y == 1 && z == 1) {
                    1.0
                } else {
                    0.1
                }
            );
        }
    }

    #[test]
    fn an_island_and_its_gap_share_mass_and_the_adjoint() {
        let (world, mut study) = crate::tests::bar();
        study.resolution = Resolution::Volume(1.0);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        let island = grid.index([3, 1, 1]);
        let bridge = grid.index([2, 1, 1]);
        for (weak, strong, connected) in [(0.4, 0.8, true), (0.1, 0.6, false)] {
            let mut field: Vec<_> = (0..grid.count())
                .map(|i| {
                    let [x, y, z] = grid.coordinates(i);
                    if domain.required[i] || x == 1 || (y == 3 && z == 3) {
                        1.0
                    } else {
                        0.0
                    }
                })
                .collect();
            field[island] = strong;
            field[bridge] = weak;
            let classify = |values: &[f64]| rules.gap(values.iter().copied().map(solid).collect());
            let gap = classify(&field).unwrap();
            assert!(gap.detached[island] && !gap.detached[bridge]);
            let mut bridges = DisjointSets::new(field.len());
            gap.link(&rules, &initial, &system, &field, &[], &mut bridges);
            let pooled = rules
                .project_field(&system, &initial, &mut field, Some(&mut bridges))
                .unwrap();
            assert_eq!(field[bridge], field[island]);
            assert!((field[bridge] + field[island] - weak - strong).abs() < 1e-12);
            assert_eq!(solid(field[island]), connected);
            assert!(classify(&field).is_none());
            let mut gradient = vec![0.0; grid.count()];
            gradient[bridge] = 2.0;
            pooled.share(&system, &mut gradient);
            assert!((gradient[island] - 1.0).abs() < 1e-12);
            assert!((gradient[bridge] - 1.0).abs() < 1e-12);
        }
    }
}
