//! Number only the nodes touched by the current structure. The element
//! indices and corner order stay unchanged for Galerkin transfer. A
//! transposed enumeration lets thin sections use whole parallel slabs.

use super::{Cell, Grid, Operator};
use crate::structure::sweep::{GRAIN, MIN_DEPTH, Sections};

/// At less than half occupancy compact numbering removes enough
/// zero entries to offset the extra index per node and per neighbor.
const SPARSE_FACTOR: usize = 2;

/// The inverse enumeration and the cumulative node counts of each
/// cross-section. Built once per operator from the occupied cells.
/// The original numbering remains authoritative for checking equilibrium.
pub(super) struct Packing {
    nodes: Vec<usize>,
    starts: Vec<usize>,
    pub(super) cells: Vec<Cell>,
    pub(super) mapping: Vec<usize>,
}

impl Packing {
    /// Select a longer axis when the natural ordering cannot split into
    /// two independent slabs. An angular seam uses the original ordering.
    ///
    /// # Preconditions
    /// The cell incidences refer to nodes of the given grid.
    ///
    /// # Cost
    /// One pass over all nodes. One copied incidence list per occupied
    /// element, one index per node plus one per occupied node.
    pub(super) fn new(grid: &Grid, cells: &[Cell]) -> Option<Self> {
        if grid.polar() || grid.node_count() < 2 * GRAIN || cells.is_empty() {
            return None;
        }
        let mut size = grid.n.map(|n| n + 1);
        let mut axis = 2;
        if size[2] < 2 * MIN_DEPTH {
            axis = (0..3).max_by_key(|&i| size[i]).expect("the grid has three axes");
        }
        if axis == 2 && cells.len() * SPARSE_FACTOR >= grid.count() {
            return None;
        }
        let mut stride = [1, size[0], size[0] * size[1]];
        size.swap(axis, 2);
        stride.swap(axis, 2);
        let mut mapping = vec![usize::MAX; grid.node_count()];
        for c in cells {
            for node in c.nodes {
                mapping[node] = 0;
            }
        }
        let mut nodes = Vec::with_capacity(cells.len());
        let mut starts = Vec::with_capacity(size[2] + 1);
        for k in 0..size[2] {
            starts.push(nodes.len());
            for j in 0..size[1] {
                let base = k * stride[2] + j * stride[1];
                for i in 0..size[0] {
                    let old = base + i * stride[0];
                    if mapping[old] != usize::MAX {
                        mapping[old] = nodes.len();
                        nodes.push(old);
                    }
                }
            }
        }
        starts.push(nodes.len());
        let cells = cells
            .iter()
            .map(|&c| Cell {
                nodes: c.nodes.map(|i| mapping[i]),
                ..c
            })
            .collect();
        Some(Self {
            nodes,
            starts,
            cells,
            mapping,
        })
    }

    /// The number of active nodes after removing unused rows.
    pub(super) fn len(&self) -> usize {
        self.nodes.len()
    }

    /// Slab boundaries in the compact ordering.
    pub(super) fn sections(&self) -> Sections<'_> {
        if self.nodes.len() == self.mapping.len() {
            Sections::Regular(self.starts[1])
        } else {
            Sections::Active(&self.starts)
        }
    }

    /// Apply the node ordering to the base grid. Additional local
    /// displacements after the base components retain their indices.
    pub(super) fn gather(&self, values: &[f64]) -> Vec<f64> {
        let triples = values.as_chunks::<3>().0;
        let mut compact: Vec<_> = self.nodes.iter().flat_map(|&node| triples[node]).collect();
        compact.extend_from_slice(&values[self.mapping.len() * 3..]);
        compact
    }

    /// Expand the packed base nodes, preserving appended displacements.
    pub(super) fn restore(&self, compact: &[f64]) -> Vec<f64> {
        let mut restored = vec![0.0; self.mapping.len() * 3];
        for (&node, u) in self.nodes.iter().zip(compact.as_chunks::<3>().0) {
            restored[3 * node..3 * node + 3].copy_from_slice(u);
        }
        restored.extend_from_slice(&compact[self.nodes.len() * 3..]);
        restored
    }

    /// Assemble the same element equations under the compact numbering,
    /// then restore all three components, including zero on unused nodes.
    ///
    /// # Preconditions
    /// The operator is the one used to construct the packing. Previous
    /// motion, if supplied, is in the original node order.
    ///
    /// # Errors
    /// Returns `Failure::Equilibrium` if the packed solve does not converge.
    pub(super) fn solve(
        &self,
        op: &Operator<'_>,
        previous: &[f64],
        relative: f64,
    ) -> Result<pm_numerics::CgSolution, super::Failure> {
        let fixed: Vec<_> = op
            .fixed
            .iter()
            .map(|&i| self.mapping[i])
            .filter(|&i| i != usize::MAX)
            .collect();
        let load = self.gather(op.load);
        let reduced = Operator {
            cells: &self.cells,
            load: &load,
            fixed: &fixed,
            ..*op
        };
        let initial = if previous.len() == op.load.len() {
            self.gather(previous)
        } else {
            Vec::new()
        };
        let mut solution = reduced.conjugate(&initial, relative, self.sections())?;
        solution.x = self.restore(&solution.x);
        Ok(solution)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, element::Brick, grid::Grid};
    use pm_numerics::EQUILIBRIUM_RESIDUAL;

    #[test]
    fn reordering_a_thin_design_preserves_the_full_system_and_warm_start() {
        let (world, study) = crate::tests::bar();
        let body = world.body(study.source);
        let mut grid = Grid::new(body, Resolution::Automatic(0), &[]).unwrap();
        grid.n = [108, 80, 4];
        let brick = Brick::new(grid.nodes(0).map(|id| grid.position(id)), study.material.law().unwrap()).unwrap();
        for sparse in [false, true] {
            let mut cells = Vec::new();
            for index in 0..grid.count() {
                let [x, y, _] = grid.coordinates(index);
                if sparse && (x > 62 || !(6..20).contains(&y) || ((14..24).contains(&x) && y > 16)) {
                    continue;
                }
                cells.push(Cell {
                    index,
                    nodes: grid.nodes(index),
                    template: 0,
                    scale: 1.0,
                });
            }
            let fixed: Vec<_> = (0..grid.node_count())
                .filter(|&i| grid.node_coordinates(i)[0] == 0)
                .collect();
            let mut load = vec![0.0; grid.node_count() * 3];
            let end = grid.nodes(grid.index([62, 12, 1]))[1];
            load[3 * end + 1] = 1.0;
            let op = Operator {
                grid: &grid,
                lines: None,
                cells: &cells,
                matrices: &[&brick.stiffness],
                load: &load,
                fixed: &fixed,
            };
            let packed = Packing::new(op.grid, op.cells).unwrap();
            assert_eq!(packed.starts.len(), grid.n[0] + 2);
            assert_eq!(packed.nodes.len() < grid.node_count(), sparse);
            let mut augmented = load.clone();
            augmented.extend([1., 2., 3.]);
            assert_eq!(packed.restore(&packed.gather(&augmented)), augmented);
            let direct = op
                .conjugate(&[], EQUILIBRIUM_RESIDUAL, Sections::natural(&grid))
                .unwrap();
            let cold = op.solve().unwrap();
            let warm = op.search(&cold.motion).unwrap();
            for solution in [&cold, &warm] {
                assert!((solution.compliance - direct.x[3 * end + 1]).abs() < 1e-8);
                assert!(solution.motion.iter().zip(&direct.x).all(|(a, b)| (a - b).abs() < 1e-7));
                if sparse {
                    assert_eq!(*solution.motion.last().unwrap(), 0.0);
                }
            }
        }
    }
}
