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
    /// No occupied site lies at any of the optional supports.
    unsupported: bool,
}

impl Rules {
    /// One prescribed site seeds the flood. A detached load pad needs
    /// a bridge even though its own density cannot be changed. Material
    /// that touches none of the optional supports needs one as well.
    pub(crate) fn gap(&self, mut solid: Vec<bool>) -> Option<Gap> {
        let attached = self.flood(vec![self.terminal()], &solid, true, SIDES.len());
        let unsupported = !self.anchored(&solid);
        if solid == attached && !unsupported {
            return None;
        }
        for (i, s) in solid.iter_mut().enumerate() {
            *s &= !attached[i];
        }
        Some(Gap {
            attached,
            detached: solid,
            unsupported,
        })
    }

    /// A site that stays solid in every design.
    fn terminal(&self) -> usize {
        self.groups
            .iter()
            .find(|g| !g.free)
            .expect("the loaded Faces of an accepted study are prescribed")
            .cells[0]
    }
}

/// Buffers of the shortest routes, reset after each one.
struct Paths {
    cost: Vec<f64>,
    parent: Vec<usize>,
    marked: Vec<usize>,
    front: BinaryHeap<Reverse<(i64, usize, usize)>>,
}

impl Paths {
    fn new(n: usize) -> Self {
        Self {
            cost: vec![0.0; n],
            parent: vec![usize::MAX; n],
            marked: Vec::new(),
            front: BinaryHeap::new(),
        }
    }

    fn reach(&mut self, i: usize, from: usize, cost: f64, length: usize) {
        self.cost[i] = cost;
        self.parent[i] = from;
        self.marked.push(i);
        self.front.push(Reverse((total_order_key(cost), length, i)));
    }

    /// The sites from the one next to an attached site back to a source.
    /// The volume deficit of a site is independent of the incoming side,
    /// so the first settled neighbour gives its cheapest predecessor.
    /// Equal costs prefer fewer sites and then the grid index.
    fn route(
        &mut self,
        rules: &Rules,
        attached: &[bool],
        sources: impl Iterator<Item = (usize, f64)>,
        deficit: impl Fn(usize) -> Option<f64>,
    ) -> Vec<usize> {
        self.front.clear();
        for (i, cost) in sources {
            self.reach(i, i, cost, 0);
        }
        let mut end = 'route: loop {
            let Reverse((_, length, i)) = self
                .front
                .pop()
                .expect("the initial material connects every design site");
            for &j in rules.neighbors[i].iter().flatten() {
                if attached[j] {
                    break 'route i;
                }
                if self.parent[j] == usize::MAX
                    && let Some(deficit) = deficit(j)
                {
                    self.reach(j, i, self.cost[i] + deficit, length + 1);
                }
            }
        };
        let mut path = vec![end];
        while self.parent[end] != end {
            end = self.parent[end];
            path.push(end);
        }
        for i in self.marked.drain(..) {
            self.parent[i] = usize::MAX;
        }
        path
    }
}

impl Gap {
    /// Join each free component to the intervening cells on one route.
    /// Without any supported material the cheapest route to an optional
    /// support becomes solid.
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
        let deficit = |j: usize| {
            initial.material[j].then(|| {
                if self.detached[j] {
                    0.0
                } else {
                    (INTERFACE - samples[j]) * system.volume(j)
                }
            })
        };
        let mut visited = vec![false; samples.len()];
        let mut component = Vec::new();
        let mut paths = Paths::new(samples.len());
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
            if terminal.is_none() {
                for &i in &component {
                    bridges.union(seed, i);
                }
            }
            let sources = component.iter().map(|&i| (i, 0.0));
            let path = paths.route(rules, &self.attached, sources, |j| {
                // A prescribed load path may move through a new span
                // only after it carries material. The last connected
                // field always supplies a route between the terminals.
                let bare = terminal.is_some() && !prior.is_empty() && !self.detached[j] && !super::solid(prior[j]);
                if bare { None } else { deficit(j) }
            });
            // The last site belongs to the component itself.
            for &i in &path[..path.len() - 1] {
                bridges.union(terminal.unwrap_or(seed), i);
            }
        }
        if self.unsupported {
            let sources = rules.anchors.iter().filter_map(|&i| Some((i, deficit(i)?)));
            for i in paths.route(rules, &self.attached, sources, deficit) {
                bridges.union(rules.terminal(), i);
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
    fn material_without_a_support_grows_the_lightest_route_to_one() {
        let (world, mut study) = crate::tests::bar();
        study.resolution = Resolution::Volume(1.0);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, mut initial) = Rules::new(&mut domain, &system).unwrap();
        assert!(!rules.anchors.is_empty());
        let grid = &domain.grid;
        let mut field: Vec<_> = (0..grid.count())
            .map(|i| match (domain.required[i], grid.coordinates(i)) {
                (true, _) => 1.0,
                (false, [_, 1, 2]) => 0.3,
                _ => 0.1,
            })
            .collect();
        let gap = rules.gap(field.iter().copied().map(solid).collect()).unwrap();
        assert!(gap.unsupported);
        let mut bridges = DisjointSets::new(field.len());
        gap.link(&rules, &initial, &system, &field, &[], &mut bridges);
        rules
            .project_field(&system, &initial, &mut field, Some(&mut bridges))
            .unwrap();
        assert!(rules.gap(field.iter().copied().map(solid).collect()).is_none());
        for (i, &v) in field.iter().enumerate() {
            let [_, y, z] = grid.coordinates(i);
            let expected = if domain.required[i] || (y == 1 && z == 2) {
                1.0
            } else {
                0.1
            };
            assert_eq!(v, expected);
        }
        // A design that has lost all optional supports is not connected.
        for g in &rules.groups {
            initial.set(grid, g, !g.free);
        }
        assert!(!rules.connected(&initial));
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
