//! Hierarchical finite-element refinement at disconnected material.
//! P interpolates the base grid and E injects independent fine-node
//! displacements. The free displacement is P c + E d. Both fields share
//! one variational solve including the off-diagonal stiffness Pᵀ K E.

use super::{Analysis, Arc, Cell, DOFS, Failure, Operator, Projection, Stiffness, Structure, Transfer};
use crate::element::CORNERS;
use crate::structure::{
    multigrid::Cycle,
    operator::Equilibrium,
    packing::Packing,
    sweep::{Sections, Sweep},
};
use pm_numerics::{EQUILIBRIUM_RESIDUAL, sqrt};

/// One child matrix contributing to an independent row.
/// Parent references follow the ordering in the base projection.
#[derive(Clone, Copy, Debug)]
struct Incidence {
    parent: usize,
    child: usize,
    corner: usize,
    template: usize,
}

/// Fine nodes in order of release, their incident cells and local K P products.
/// Each incident cell uses a single fixed node for all excluded corners.
#[derive(Debug)]
pub(super) struct Patch {
    pub(super) nodes: Vec<usize>,
    cells: Vec<Cell>,
    rows: Vec<Vec<Incidence>>,
    cross: Vec<Stiffness>,
}

impl Analysis {
    /// Release the free fine nodes absent from the base interpolation grid
    /// on the island boundary and the first layer of gap cells. Return true
    /// if new displacement rows were appended to the current space.
    ///
    /// # Preconditions
    /// Occupancy is the fixed design domain used to build the projection.
    /// Detached marks a subset of those sites in the same grid order.
    pub(crate) fn resolve(
        space: &mut Option<Arc<Self>>,
        system: &Structure,
        occupied: &[bool],
        detached: &[bool],
    ) -> bool {
        let Some(old) = space else {
            return false;
        };
        let mut selected = vec![false; system.grid.node_count()];
        for (i, &island) in detached.iter().enumerate() {
            if !island {
                continue;
            }
            for j in system.grid.neighbors(i).into_iter().flatten() {
                if occupied[j] && !detached[j] {
                    for cell in [i, j] {
                        for node in system.cells[cell].nodes {
                            selected[node] = true;
                        }
                    }
                }
            }
        }
        let mut nodes = old.patch.as_ref().map_or_else(Vec::new, |patch| patch.nodes.clone());
        let count = nodes.len();
        for &node in system.fixed.iter().chain(&nodes) {
            selected[node] = false;
        }
        nodes.extend(
            selected
                .into_iter()
                .enumerate()
                .filter_map(|(i, active)| (active && !old.anchor(system, i)).then_some(i)),
        );
        if nodes.len() == count {
            return false;
        }
        *old = Arc::new(Self {
            grid: old.grid.clone(),
            lines: old.lines.clone(),
            base: Arc::clone(&old.base),
            patch: Some(Patch::new(system, &old.base, nodes)),
        });
        true
    }

    /// The interpolating basis already spans every coarse node. Omit
    /// these locations from E so every enrichment vanishes at the anchors.
    fn anchor(&self, system: &Structure, node: usize) -> bool {
        let p = system.grid.node_coordinates(node);
        (0..3).all(|a| self.lines[a].binary_search(&p[a]).is_ok())
    }

    /// A newly inserted plane may have turned some local nodes into anchors.
    pub(super) fn retain_patch(&mut self, system: &Structure, nodes: &[usize]) {
        let retained: Vec<_> = nodes.iter().copied().filter(|&i| !self.anchor(system, i)).collect();
        if !retained.is_empty() {
            self.patch = Some(Patch::new(system, &self.base, retained));
        }
    }
}

impl Patch {
    /// Group the fine operator by released row. Only templates touching
    /// the enriched region need a K P product, independent of modulus.
    fn new(system: &Structure, base: &Projection, nodes: Vec<usize>) -> Self {
        let fixed = nodes.len();
        let mut index = vec![fixed; system.grid.node_count()];
        for (local, &node) in nodes.iter().enumerate() {
            index[node] = local;
        }
        let mut templates = vec![None; base.shape.len()];
        let mut cells = Vec::new();
        let mut rows = vec![Vec::new(); nodes.len()];
        let mut cross = Vec::new();
        for (parent, span) in base.offsets.windows(2).enumerate() {
            for entry in &base.entries[span[0]..span[1]] {
                let child = entry.child;
                let cell = system.cells[child];
                let local = cell.nodes.map(|node| index[node]);
                if local == [fixed; CORNERS] {
                    continue;
                }
                cells.push(Cell { nodes: local, ..cell });
                let template = *templates[entry.template].get_or_insert_with(|| {
                    let mut transfer = Transfer::new(base.basis[entry.template].to_vec(), CORNERS);
                    let mut product = Stiffness([[0.0; DOFS]; DOFS]);
                    for (dst, row) in product.0.iter_mut().zip(&system.bricks[cell.template].stiffness.0) {
                        transfer.restrict(row);
                        dst.copy_from_slice(&transfer.load);
                    }
                    cross.push(product);
                    cross.len() - 1
                });
                for (corner, &node) in local.iter().enumerate() {
                    if node != fixed {
                        rows[node].push(Incidence {
                            parent,
                            child,
                            corner,
                            template,
                        });
                    }
                }
            }
        }
        Self {
            nodes,
            cells,
            rows,
            cross,
        }
    }

    /// Add E d to the interpolated coarse displacement.
    pub(super) fn prolong(&self, d: &[f64], u: &mut [f64]) {
        for (&node, x) in self.nodes.iter().zip(d.as_chunks::<3>().0) {
            for a in 0..3 {
                u[3 * node + a] += x[a];
            }
        }
    }

    /// Assemble the scaled rows of Eᵀ K P in fine-node order.
    /// Each coarse column has a single three-by-three block per row.
    fn coupling(&self, op: &Operator<'_>, scale: &[f64]) -> Coupling {
        let mut offsets = vec![0];
        let mut blocks = Vec::<Block>::new();
        let mut index = vec![0; op.load.len() / 3];
        for row in &self.rows {
            let start = blocks.len();
            for term in row {
                let k = &self.cross[term.template].0[3 * term.corner..][..3];
                let weight = scale[term.child];
                for (j, node) in op.cells[term.parent].nodes.into_iter().enumerate() {
                    if index[node] <= start {
                        blocks.push(Block {
                            col: 3 * node,
                            data: [[0.0; 3]; 3],
                        });
                        index[node] = blocks.len();
                    }
                    let data = &mut blocks[index[node] - 1].data;
                    for (dst, src) in data.iter_mut().zip(k) {
                        for b in 0..3 {
                            dst[b] += weight * src[3 * j + b];
                        }
                    }
                }
            }
            offsets.push(blocks.len());
        }
        Coupling { offsets, blocks }
    }

    /// Solve the joint elastic equations. The base grid keeps its
    /// multigrid cycle. A symmetric relaxation preconditions the fine rows.
    pub(super) fn solve(
        &self,
        system: &Structure,
        scale: &[f64],
        op: &Operator<'_>,
        previous: &[f64],
    ) -> Result<Equilibrium, Failure> {
        let Some(packing) = Packing::new(op.grid, op.cells) else {
            return self.iterate(system, scale, op, previous, Sections::natural(op.grid));
        };
        let load = packing.gather(op.load);
        let initial = if previous.len() >= op.load.len() {
            packing.gather(previous)
        } else {
            Vec::new()
        };
        let reduced = Operator {
            load: &load,
            cells: &packing.cells,
            ..*op
        };
        let mut result = self.iterate(system, scale, &reduced, &initial, packing.sections())?;
        result.motion = packing.restore(&result.motion);
        Ok(result)
    }

    /// Work on the base numbering chosen for the multigrid slabs.
    fn iterate(
        &self,
        system: &Structure,
        scale: &[f64],
        op: &Operator<'_>,
        previous: &[f64],
        sections: Sections<'_>,
    ) -> Result<Equilibrium, Failure> {
        let mut load = op.load.to_vec();
        for &node in &self.nodes {
            load.extend_from_slice(&system.load[3 * node..][..3]);
        }
        load.extend([0.0; 3]);
        let cells: Vec<_> = self
            .cells
            .iter()
            .map(|&c| Cell {
                scale: scale[c.index],
                ..c
            })
            .collect();
        let fine: Vec<_> = system.bricks.iter().map(|b| &b.stiffness).collect();
        let fixed = self.nodes.len();
        let mut mask = vec![false; fixed + 1];
        mask[fixed] = true;
        let mut smooth = Sweep::new(Sections::Polar, &cells, &fine, &mask);
        let local = smooth.matrix.clone();
        let n = op.load.len();
        let mut cycle = Cycle::new(op.grid, op.cells, op.matrices, &vec![false; n / 3], op.lines, sections);
        let matrix = match &cycle {
            Cycle::Smooth(s, _) => Some(s.matrix.clone()),
            _ => None,
        };
        let coupling = self.coupling(op, scale);
        let apply = |x: &[f64], y: &mut [f64]| {
            let (c, d) = x.split_at(n);
            let (a, b) = y.split_at_mut(n);
            crate::structure::batches([a, b].into_iter(), |side, out| {
                if side == 0 {
                    if let Some(m) = &matrix {
                        m.product(c, out, &[]);
                    } else {
                        op.apply(c, out);
                    }
                    coupling.to_base(d, out, 1.0);
                } else {
                    local.product(d, out, &[fixed]);
                    coupling.to_patch(c, out, 1.0);
                }
            });
        };
        let relative = sqrt(EQUILIBRIUM_RESIDUAL);
        // New local rows are appended after all previous rows. Zero
        // coefficients reproduce the previous displacement exactly.
        let mut extended = Vec::new();
        let initial = if (n..load.len()).contains(&previous.len()) {
            extended.extend_from_slice(previous);
            extended.resize(load.len(), 0.0);
            &extended
        } else {
            previous
        };
        // Symmetric block relaxation. With B = Eᵀ K P and F the forward
        // patch triangle, solve y = F⁻¹ b, c = M(a − Bᵀ y) with the base
        // multigrid inverse M, then d = F⁻ᵀ((2/ω − 1)D y − B c).
        let mut rhs = vec![0.0; n];
        let solution = Operator::iterate_with(&load, initial, relative, apply, |r, z| {
            let (a, b) = r.split_at(n);
            let (c, d) = z.split_at_mut(n);
            smooth.coupled(b, d, |y, work| {
                rhs.copy_from_slice(a);
                coupling.to_base(y, &mut rhs, -1.0);
                cycle.apply(&rhs, c);
                coupling.to_patch(c, work, -1.0);
            });
        })?;
        let mut reaction = vec![0.0; load.len()];
        apply(&solution.x, &mut reaction);
        let compliance = Operator::work(&load, &solution.x, &reaction, relative)?;
        Ok(Equilibrium {
            motion: solution.x,
            rounds: solution.rounds,
            compliance,
        })
    }
}

/// One coarse node's contribution to a local row.
struct Block {
    col: usize,
    data: [[f64; 3]; 3],
}

/// Sparse block rows of the local-to-base stiffness.
struct Coupling {
    offsets: Vec<usize>,
    blocks: Vec<Block>,
}

impl Coupling {
    /// Add Bᵀ d to a product, or subtract it from a residual.
    #[inline]
    fn to_base(&self, d: &[f64], a: &mut [f64], sign: f64) {
        for (i, row) in self.offsets.windows(2).enumerate() {
            let x = &d[3 * i..][..3];
            for block in &self.blocks[row[0]..row[1]] {
                let s = &mut a[block.col..][..3];
                for (u, r) in x.iter().zip(&block.data) {
                    for l in 0..3 {
                        s[l] += sign * u * r[l];
                    }
                }
            }
        }
    }

    /// Add B c to a product, or subtract it from a residual.
    #[inline]
    fn to_patch(&self, c: &[f64], b: &mut [f64], sign: f64) {
        for (i, row) in self.offsets.windows(2).enumerate() {
            let mut r = [0.0; 3];
            for block in &self.blocks[row[0]..row[1]] {
                let y = &c[block.col..][..3];
                for (s, k) in r.iter_mut().zip(&block.data) {
                    *s += k[0] * y[0] + k[1] * y[1] + k[2] * y[2];
                }
            }
            for k in 0..3 {
                b[3 * i + k] += sign * r[k];
            }
        }
    }
}
