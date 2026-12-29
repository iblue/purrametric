//! Directionally adapted displacement spaces for the continuous design search.
//! Every fine brick still contributes its own integrated stiffness, and every
//! load its exact virtual work on the space. The coarse rows are selected planes
//! of the original grid. Splitting a span only adds displacement unknowns.

use pm_numerics::{Comparison, MEASURE_ACCURACY, Vec3, classify, total_order_key};
use std::{array, collections::BTreeMap, sync::Arc};

mod patch;
use patch::Patch;

use super::{
    Cell, Failure, Grid, Response, Structure,
    operator::Operator,
    transfer::{Row, Transfer},
};
use crate::element::{DOFS, Stiffness};
use crate::positive;

/// Each base level-set span has at least one analysis interval. Through
/// the depth of a sweep use at least four intervals for bending and torsion.
const THROUGH: usize = 4;
/// Restrict only on adequately sampled axes. The finest search spacing
/// is always the requested analysis spacing.
const PRIMARY: usize = crate::grid::AUTOMATIC[2];
/// A very long element is at most eight times as long as a fine interval.
/// This also bounds the number of local subelement integration templates.
const SPAN_LIMIT: usize = 8;
/// A regular cubic span of the coarse density field covers four design samples.
/// Preserve a displacement interval inside each span before residual marking.
const DESIGN_SPAN: usize = 4;
/// Bisect the intervals carrying half of the unresolved energy. The
/// unmarked background retains its current discretization.
const MARKED: f64 = 0.5;

/// The parent and a fine interval's affine coordinates inside it.
#[derive(Clone, Copy, Debug, Default)]
struct Interval {
    parent: usize,
    offset: usize,
    size: usize,
}

impl Interval {
    fn at(self, high: usize) -> f64 {
        (self.offset + high) as f64 / self.size as f64
    }
}

/// A fine brick contributes its local projected matrix to one parent.
#[derive(Clone, Copy, Debug, Default)]
struct Contribution {
    child: usize,
    template: usize,
}

/// The intervals of the Galerkin subspace, displacement transfer and
/// precomputed child integrals. Built for a fixed set of eligible cells.
#[derive(Debug)]
pub(crate) struct Analysis {
    lines: [Vec<usize>; 3],
    grid: Grid,
    base: Arc<Projection>,
    patch: Option<Patch>,
}

/// The weighted trilinear basis and all occupied cells that contribute
/// to it. Shared by successive refinements that add local displacements.
#[derive(Debug)]
struct Projection {
    cells: Vec<Cell>,
    basis: Vec<[Row; crate::element::CORNERS]>,
    shape: Vec<Stiffness>,
    entries: Vec<Contribution>,
    offsets: Vec<usize>,
    transfer: Transfer,
}

impl Analysis {
    /// Coarsening follows the sweep where present. Retain all nonuniform
    /// intervals fitted to prescribed geometry and every angular line.
    pub(crate) fn new(system: &Structure, occupied: &[bool], required: &[bool]) -> Option<Self> {
        let grid = &system.grid;
        if !grid.uniform() {
            return None;
        }
        let lines = array::from_fn(|a| {
            let n = grid.n[a];
            let intervals = if grid.polar() && a != 2 {
                n
            } else if grid.extrude && a == 2 {
                THROUGH
            } else {
                PRIMARY
            };
            let max_stride = if a == 2 && grid.extrude {
                SPAN_LIMIT
            } else {
                DESIGN_SPAN
            };
            let count = intervals.max(n.div_ceil(max_stride)).min(n);
            let mut plane: Vec<_> = (0..=count).map(|k| (k * n + count / 2) / count).collect();
            if count == n {
                return plane;
            }
            // Keep the prescribed interfaces and the next free layer
            // resolved. A single trilinear span must not straddle a
            // protected skin and a gap in its support.
            let mut selected = vec![false; n + 1];
            for i in 0..grid.count() {
                let Some(j) = grid.neighbors(i)[2 * a + 1] else {
                    continue;
                };
                if occupied[i] != occupied[j] || required[i] != required[j] {
                    let at = grid.coordinates(i)[a] + 1;
                    selected[at - 1..=at + 1].fill(true);
                }
            }
            plane.extend((0..=n).filter(|&i| selected[i]));
            if grid.mirror[a] {
                let opposite: Vec<_> = plane.iter().map(|&i| n - i).collect();
                plane.extend(opposite);
            }
            plane.sort_unstable();
            plane.dedup();
            plane
        });
        Self::assemble(system, occupied, lines)
    }

    /// The sum is Pᵀ K P with weights local to each fine brick. A constrained
    /// row is absent from both P and Pᵀ. A repeated template has identical
    /// displacement weights, the same material law and the same fixed corners.
    fn assemble(system: &Structure, occupied: &[bool], lines: [Vec<usize>; 3]) -> Option<Self> {
        let fine = &system.grid;
        let mut grid = fine.clone();
        grid.n = array::from_fn(|d| lines[d].len() - 1);
        if grid.n == fine.n {
            return None;
        }
        let intervals: [Vec<_>; 3] = array::from_fn(|a| {
            lines[a]
                .windows(2)
                .enumerate()
                .flat_map(|(parent, pair)| {
                    let size = pair[1] - pair[0];
                    (0..size).map(move |offset| Interval { parent, offset, size })
                })
                .collect()
        });
        let mut fixed = vec![false; fine.node_count()];
        for &i in &system.fixed {
            fixed[i] = true;
        }
        let mut rows = vec![Row::default(); fine.node_count()];
        let mut parents = vec![None; grid.count()];
        let mut cells = Vec::new();
        let mut entries = Vec::new();
        let mut offsets = Vec::new();
        let mut templates = BTreeMap::new();
        let mut shape = Vec::new();
        let mut interpolation = Vec::new();
        for cell in system.cells.iter().filter(|c| occupied[c.index]) {
            let coords = fine.coordinates(cell.index);
            let spans: [Interval; 3] = array::from_fn(|a| intervals[a][coords[a]]);
            let index = grid.index(spans.map(|s| s.parent));
            let parent = *parents[index].get_or_insert_with(|| {
                let next = cells.len();
                offsets.push(0usize);
                cells.push(Cell {
                    index,
                    nodes: grid.nodes(index),
                    template: next,
                    scale: 1.0,
                });
                next
            });
            let mask = cell.nodes.map(|i| fixed[i]);
            let key = (cell.template, spans.map(|s| (s.offset, s.size)), mask);
            let (template, basis) = templates.entry(key).or_insert_with(|| {
                let basis = array::from_fn(|i| {
                    if mask[i] {
                        return Row::default();
                    }
                    let p: [f64; 3] = array::from_fn(|a| spans[a].at((i >> a) & 1));
                    Row::at(Vec3::from(p))
                });
                let mut projected = Stiffness([[0.0; DOFS]; DOFS]);
                projected.accumulate(&system.bricks[cell.template].stiffness, 1.0, &basis);
                shape.push(projected);
                interpolation.push(basis);
                (shape.len() - 1, basis)
            });
            for (i, &node) in cell.nodes.iter().enumerate() {
                if rows[node].len == 0 && !mask[i] {
                    rows[node] = basis[i].global(cells[parent].nodes);
                }
            }
            entries.push((
                parent,
                Contribution {
                    child: cell.index,
                    template: *template,
                },
            ));
            offsets[parent] += 1;
        }
        // Bucket by parent, keeping fine index order inside a parent so
        // every weighted sum is independent of task partition and order.
        let mut end = 0;
        for offset in &mut offsets {
            end += *offset;
            *offset = end;
        }
        offsets.push(end);
        let mut ordered = vec![Contribution::default(); end];
        for (parent, entry) in entries.into_iter().rev() {
            offsets[parent] -= 1;
            ordered[offsets[parent]] = entry;
        }
        let mut transfer = Transfer::new(rows, grid.node_count());
        transfer.restrict(&system.load);
        Some(Self {
            lines,
            grid,
            patch: None,
            base: Arc::new(Projection {
                basis: interpolation,
                cells,
                shape,
                entries: ordered,
                offsets,
                transfer,
            }),
        })
    }

    /// Solve the projected problem and return the work-conjugate
    /// displacement on all material samples.
    pub(super) fn solve(
        &self,
        system: &Structure,
        occupied: &[bool],
        scale: &[f64],
        previous: &[f64],
    ) -> Result<(Response, Vec<f64>), Failure> {
        // Allocate and initialize each block on the worker that reduces its
        // children. Only matrix references are collected into a flat table.
        let base = &self.base;
        let tasks = base.entries.len().div_ceil(super::ELEMENT_GRAIN).max(1);
        let batch = base.cells.len().div_ceil(tasks).max(1);
        let spans: Vec<_> = (0..base.cells.len()).step_by(batch).collect();
        let sums = pm_trace::map_parallel(&spans, pm_trace::threads(), |_, &start| {
            let end = (start + batch).min(base.cells.len());
            (start..end)
                .map(|parent| {
                    let mut target = Stiffness([[0.0; DOFS]; DOFS]);
                    for entry in &base.entries[base.offsets[parent]..base.offsets[parent + 1]] {
                        target.add_scaled(&base.shape[entry.template], scale[entry.child]);
                    }
                    target
                })
                .collect::<Vec<_>>()
        });
        let matrices: Vec<_> = sums.iter().flatten().collect();
        let operator = Operator {
            grid: &self.grid,
            lines: Some(&self.lines),
            cells: &base.cells,
            matrices: &matrices,
            load: &base.transfer.load,
            fixed: &[],
        };
        let solution = match &self.patch {
            Some(patch) => patch.solve(system, scale, &operator, previous)?,
            None => operator.search(previous)?,
        };
        let mut u = vec![0.0; system.load.len()];
        base.transfer.prolong(&solution.motion, &mut u);
        if let Some(patch) = &self.patch {
            patch.prolong(&solution.motion[operator.load.len()..], &mut u);
        }
        Ok((
            system.response(occupied, Some(scale), &u, solution.rounds, solution.compliance)?,
            solution.motion,
        ))
    }
    /// The diagonal energy of the fine imbalance, accumulated independently
    /// on each candidate plane. A direction with no omitted plane needs no
    /// further refinement. The estimate can only affect the search mesh.
    pub(crate) fn refined(
        &self,
        system: &Structure,
        occupied: &[bool],
        scale: &[f64],
        response: &Response,
    ) -> Option<Self> {
        let grid = &system.grid;
        let active = system.scaled(occupied, scale);
        let matrices: Vec<_> = system.bricks.iter().map(|b| &b.stiffness).collect();
        let operator = system.operator(&active, &matrices);
        let mut applied = vec![0.0; system.load.len()];
        operator.apply(&Vec3::flatten(response.displacement.iter().copied()), &mut applied);
        let mut diagonal = vec![0.0; applied.len()];
        for cell in &active {
            let k = &matrices[cell.template].0;
            for (i, &node) in cell.nodes.iter().enumerate() {
                for a in 0..3 {
                    diagonal[3 * node + a] += cell.scale * k[3 * i + a][3 * i + a];
                }
            }
        }
        let mut indicators = grid.n.map(|n| vec![0.0; n + 1]);
        for i in 0..grid.node_count() {
            let mut work = 0.0;
            for j in 3 * i..3 * i + 3 {
                if positive(diagonal[j]) {
                    let residual = system.load[j] - applied[j];
                    work += residual * residual / diagonal[j];
                }
            }
            for (a, at) in grid.node_coordinates(i).into_iter().enumerate() {
                indicators[a][at] += work;
            }
        }
        let mut all = self.lines.clone();
        let mut ranking = Vec::new();
        for (a, spans) in self.lines.iter().enumerate() {
            for pair in spans.windows(2) {
                if pair[1] - pair[0] < 2 {
                    continue;
                }
                let energy = indicators[a][pair[0] + 1..pair[1]].iter().sum::<f64>();
                ranking.push((energy, a, (pair[0] + pair[1]) / 2));
            }
        }
        ranking.sort_by_key(|&(energy, a, i)| (std::cmp::Reverse(total_order_key(energy)), a, i));
        let total: f64 = ranking.iter().map(|e| e.0).sum();
        let mut remaining = MARKED * total;
        let tolerance = MEASURE_ACCURACY * response.compliance;
        for (e, a, i) in ranking {
            match classify(remaining, tolerance) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            all[a].push(i);
            if grid.mirror[a] {
                all[a].push(grid.n[a] - i);
            }
            remaining -= e;
        }
        for axis in &mut all {
            axis.sort_unstable();
            axis.dedup();
        }
        let mut refined = Self::assemble(system, occupied, all)?;
        if let Some(patch) = &self.patch {
            refined.retain_patch(system, &patch.nodes);
        }
        Some(refined)
    }
}

#[cfg(test)]
mod tests;
