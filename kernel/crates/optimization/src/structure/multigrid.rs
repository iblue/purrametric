//! A geometric V-cycle on the active brick mesh. At each coarsening, trilinear
//! interpolation P has zero rows on fixtures. Every coarse element contains
//! the sum of Pᵀ K P of its children, including partially eroded and polar cells.
//! The correction changes only the search direction. Residuals always use the fine grid.

use super::{
    Cell,
    sweep::{Sections, Sweep},
};
use crate::element::{CORNERS, DOFS, Stiffness};
use crate::grid::Grid;
use pm_numerics::{Cholesky, SINGULAR_PIVOT, SymmetricEnvelope, largest_exact};
use std::array;

/// At most four nodes along each coordinate on a cubic terminal grid.
/// The dense factor then holds at most 192 rows.
const DIRECT_NODES: usize = 4 * 4 * 4;

use super::transfer::{Row, Transfer};

/// Ordered plane coordinates along each axis. Units cancel in the
/// interpolation weights. Retaining the outermost coordinate preserves
/// the last interval even when it has no sibling.
struct Planes([Vec<f64>; 3]);

impl Planes {
    /// A projected uniform grid stores the selected fine indices. A
    /// fitted grid supplies its actual nonuniform coordinates.
    fn new(grid: &Grid, lines: Option<&[Vec<usize>; 3]>) -> Self {
        Self(array::from_fn(|a| {
            (0..=grid.n[a])
                .map(|i| {
                    if let Some(lines) = lines {
                        lines[a][i] as f64
                    } else if grid.uniform() {
                        i as f64
                    } else {
                        grid.at(a, i)
                    }
                })
                .collect()
        }))
    }

    /// The common plane of two children is at its physical fraction of
    /// the parent. This transfers every affine displacement exactly on
    /// graded Cartesian grids, including infinitesimal rotations.
    fn coarsen(&self) -> (Self, [Vec<f64>; 3]) {
        let mut splits: [Vec<f64>; 3] = array::from_fn(|_| Vec::new());
        let parents = array::from_fn(|a| {
            let at = &self.0[a];
            let mut selected = vec![at[0]];
            for start in (0..at.len() - 1).step_by(2) {
                let end = (start + 2).min(at.len() - 1);
                splits[a].push((at[start + 1] - at[start]) / (at[end] - at[start]));
                selected.push(at[end]);
            }
            selected
        });
        (Self(parents), splits)
    }
}

/// Coarse-grid correction P B Pᵀ. Each level owns the residual and displacement
/// of the next smaller grid. Element matrices are only needed during setup.
#[derive(Debug)]
pub(super) struct Correction {
    transfer: Transfer,
    cycle: Cycle,
}

impl Correction {
    fn apply(&mut self, residual: &[f64], out: &mut [f64]) {
        self.transfer.restrict(residual);
        self.cycle.apply(&self.transfer.load, &mut self.transfer.motion);
        self.transfer.prolong(&self.transfer.motion, out);
    }
}

/// A terminal factor or a pair of symmetric triangular sweeps around a
/// coarse-grid correction. All storage is allocated before the first round.
#[derive(Debug)]
pub(super) enum Cycle {
    Direct(Cholesky),
    Smooth(Sweep, Option<Box<Correction>>),
}

impl Cycle {
    /// Assemble the smallest system directly. A small lift relative to the
    /// diagonal handles unused nodes and dependent columns of the interpolation.
    /// No lift is ever applied to the operator whose equilibrium is checked.
    fn factor(n: usize, cells: &[Cell], matrices: &[&Stiffness], fixed: &[bool]) -> Option<Cholesky> {
        let mut matrix = SymmetricEnvelope::zeros(vec![0; 3 * n]);
        for cell in cells {
            let k = &matrices[cell.template].0;
            for (i, &id) in cell.nodes.iter().enumerate() {
                if fixed[id] {
                    continue;
                }
                for (j, &other) in cell.nodes.iter().enumerate() {
                    if fixed[other] || other > id {
                        continue;
                    }
                    for a in 0..3 {
                        for b in 0..3 {
                            if id > other || a >= b {
                                matrix.add(3 * id + a, 3 * other + b, k[3 * i + a][3 * j + b] * cell.scale);
                            }
                        }
                    }
                }
            }
        }
        let max = largest_exact((0..3 * n).map(|i| matrix.at(i, i)), 0.0, "largest assembled diagonal");
        matrix.cholesky_raised(DIRECT_NODES as f64 * SINGULAR_PIVOT * max).ok()
    }

    /// Elements on the upper boundary can be left unpaired. The periodic seam
    /// and coincident nodes on a polar axis are shared on both grids.
    fn coarsen(
        grid: &Grid,
        cells: &[Cell],
        matrices: &[&Stiffness],
        fixed: &[bool],
        planes: &Planes,
    ) -> Option<Box<Correction>> {
        let mut parent = grid.clone();
        parent.n = grid.n.map(|n| n.div_ceil(2));
        if grid.n == parent.n {
            return None;
        }
        let (parent_planes, divisions) = planes.coarsen();
        let mut rows = vec![Row::default(); fixed.len()];
        let capacity = parent.count().min(cells.len());
        let mut coarse = Vec::with_capacity(capacity);
        let mut sums = Vec::with_capacity(capacity);
        let mut indices = vec![None; parent.count()];
        // A complete parent with eight free, equal children also has
        // the same stiffness as every translation of that parent.
        let common = Cell::common(cells, matrices.len());
        let mut counts = vec![0u8; parent.count()];
        if matrices.len() < cells.len() {
            for c in cells {
                if c.reference(common) && c.nodes.iter().all(|&id| !fixed[id]) {
                    let p = parent.index(grid.coordinates(c.index).map(|i| i / 2));
                    counts[p] += 1;
                }
            }
        }
        let mut complete = None;
        // On a Cartesian grid all complete, unconstrained child cells with the
        // same offset contribute identical matrices, even in a partial parent.
        let mut shared: Vec<Option<Stiffness>> = vec![None; CORNERS];
        for child in cells {
            let at = grid.coordinates(child.index);
            let start = at.map(|j| j / 2);
            let parent_index = parent.index(start);
            let parents = parent.nodes(parent_index);
            let offset = at.map(|j| j % 2);
            let splits = array::from_fn(|i| divisions[i][start[i]]);
            let local = array::from_fn(|i| {
                let node = child.nodes[i];
                if fixed[node] {
                    return Row::default();
                }
                let row = Row::local(offset, splits, i);
                if rows[node].len == 0 {
                    rows[node] = row.global(parents);
                }
                row
            });
            let halves = splits
                .iter()
                .all(|v| pm_numerics::equal_exact(v, &0.5, "identical halves share stiffness integrals"));
            let full = halves && counts[parent_index] as usize == CORNERS;
            let id = *indices[parent_index].get_or_insert_with(|| {
                let mut id = sums.len();
                if full {
                    let (_, shared_id) = *complete.get_or_insert((parent_index, id));
                    id = shared_id;
                }
                if id == sums.len() {
                    sums.push(Stiffness([[0.0; DOFS]; DOFS]));
                }
                coarse.push(Cell {
                    index: parent_index,
                    nodes: parents,
                    template: id,
                    scale: 1.0,
                });
                id
            });
            if full && complete.is_some_and(|(first, _)| first != parent_index) {
                continue;
            }
            let fine = matrices[child.template];
            if child.template == common && halves && local.iter().all(|r| r.len > 0) {
                let [x, y, z] = offset;
                let entry = shared[x | (y << 1) | (z << 2)].get_or_insert_with(|| {
                    let mut k = Stiffness([[0.0; DOFS]; DOFS]);
                    k.accumulate(fine, 1.0, &local);
                    k
                });
                sums[id].add_scaled(entry, child.scale);
            } else {
                sums[id].accumulate(fine, child.scale, &local);
            }
        }
        let packed = super::packing::Packing::new(&parent, &coarse);
        let (n, cells, sections) = if let Some(packing) = &packed {
            for row in &mut rows {
                row.renumber(&packing.mapping);
            }
            (packing.len(), &packing.cells, packing.sections())
        } else {
            (parent.node_count(), &coarse, Sections::natural(&parent))
        };
        let cycle = Self::assemble(
            &parent,
            cells,
            &sums.iter().collect::<Vec<_>>(),
            &vec![false; n],
            &parent_planes,
            sections,
        );
        Some(Box::new(Correction {
            transfer: Transfer::new(rows, n),
            cycle,
        }))
    }

    /// Build a hierarchy for exactly these cells and constraints. Coarse elements
    /// may have dependent columns even with a regular fine system. A level without
    /// a usable small factor can still apply the symmetric sweeps.
    ///
    /// # Cost
    /// Linear in the node and cell counts summed over all levels, plus a bounded
    /// dense factor. One temporary element stiffness per occupied parent.
    pub(super) fn new(
        grid: &Grid,
        cells: &[Cell],
        matrices: &[&Stiffness],
        fixed: &[bool],
        lines: Option<&[Vec<usize>; 3]>,
        sections: Sections<'_>,
    ) -> Self {
        Self::assemble(grid, cells, matrices, fixed, &Planes::new(grid, lines), sections)
    }

    fn assemble(
        grid: &Grid,
        cells: &[Cell],
        matrices: &[&Stiffness],
        fixed: &[bool],
        planes: &Planes,
        sections: Sections<'_>,
    ) -> Self {
        let n = fixed.len();
        if n <= DIRECT_NODES
            && let Some(l) = Self::factor(n, cells, matrices, fixed)
        {
            return Self::Direct(l);
        }
        let smooth = || Sweep::new(sections, cells, matrices, fixed);
        let coarsen = || Self::coarsen(grid, cells, matrices, fixed, planes);
        if n < super::ELEMENT_GRAIN || pm_trace::threads() == 1 {
            return Self::Smooth(smooth(), coarsen());
        }

        // Both assemblies read the same fine elements. The triangular
        // factors are independent of every matrix on the coarser levels.
        enum Setup<'a> {
            Smoother(&'a mut Option<Sweep>),
            Correction(&'a mut Option<Box<Correction>>),
        }
        let mut sweep = None;
        let mut correction = None;
        let jobs = [Setup::Smoother(&mut sweep), Setup::Correction(&mut correction)];
        super::batches(jobs.into_iter(), |_, job| match job {
            Setup::Smoother(slot) => *slot = Some(smooth()),
            Setup::Correction(slot) => *slot = coarsen(),
        });
        Self::Smooth(sweep.expect("each assembly runs once"), correction)
    }

    /// Approximate the fine-grid response to b. The two sweeps are adjoints
    /// and restriction is the transpose of interpolation, so this is symmetric.
    pub(super) fn apply(&mut self, b: &[f64], out: &mut [f64]) {
        match self {
            Self::Smooth(sweep, correction) => {
                sweep.apply(b, out, |r, z| {
                    if let Some(c) = correction {
                        c.apply(r, z);
                    }
                });
            }
            Self::Direct(l) => {
                out.copy_from_slice(b);
                l.solve_in_place(out);
            }
        }
    }
}

#[cfg(test)]
mod tests;
