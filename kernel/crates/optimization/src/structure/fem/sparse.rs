//! Compressed node adjacency. Scalar and elastic assembly use the same
//! slots, with the two factors of hanging-node interpolation already
//! included in each scatter weight.

use super::chunks::Chunks;
use super::{Basis, CORNERS, Cell, Element, Failure, array, positive};
use pm_numerics::{Comparison, EQUILIBRIUM_RESIDUAL, classify, sqrt};
use std::ops::Range;
use std::sync::Arc;

/// One row per independent node with strictly increasing columns.
#[derive(Clone, Debug)]
pub(super) struct Pattern {
    pub(super) rows: Vec<Range<usize>>,
    pub(super) diagonal: Vec<usize>,
    pub(super) columns: Vec<usize>,
    /// The rows that several threads can relax, once all rows are appended.
    pub(super) chunks: Chunks,
}

impl Pattern {
    pub(super) fn with_capacity(size: usize) -> Self {
        Self {
            rows: Vec::with_capacity(size),
            diagonal: Vec::with_capacity(size),
            columns: Vec::new(),
            chunks: Chunks::default(),
        }
    }

    pub(super) fn append(&mut self, columns: &mut Vec<usize>) {
        columns.sort_unstable();
        columns.dedup();
        let start = self.columns.len();
        let diagonal = columns
            .binary_search(&self.rows.len())
            .expect("each row meets its own node");
        self.diagonal.push(start + diagonal);
        self.columns.extend_from_slice(columns);
        self.rows.push(start..self.columns.len());
        columns.clear();
    }

    /// Build the union of each incident element's independent columns.
    fn build(basis: &Basis, cells: &[Cell]) -> Self {
        let n = basis.masters.len();
        let mut incident = vec![Vec::new(); n];
        for (e, cell) in cells.iter().enumerate() {
            for node in cell.nodes {
                for &(id, _) in basis.row(node) {
                    if incident[id].last() != Some(&e) {
                        incident[id].push(e);
                    }
                }
            }
        }
        let mut pattern = Self::with_capacity(n);
        let mut columns = Vec::new();
        for elements in incident {
            for e in elements {
                for node in cells[e].nodes {
                    columns.extend(basis.row(node).iter().map(|&(i, _)| i));
                }
            }
            pattern.append(&mut columns);
        }
        pattern.divide();
        pattern
    }

    /// Divide the rows among threads once all of them are appended.
    pub(super) fn divide(&mut self) {
        self.chunks = Chunks::new(&self.rows, &self.columns);
    }

    fn slot(&self, row: usize, column: usize) -> u32 {
        let range = self.rows[row].clone();
        let index = self.columns[range.clone()]
            .binary_search(&column)
            .expect("all independent neighbors occur in the pattern");
        (range.start + index) as u32
    }
}

/// Contributions involving at least one constrained corner.
#[derive(Clone, Debug)]
struct Weighted {
    slot: u32,
    row: u8,
    column: u8,
    weight: f32,
}

/// Direct assembly uses one slot per corner pair and no interpolation.
/// Indirect assembly reads the weighted terms of a hanging element.
#[derive(Clone, Debug)]
enum Scatter {
    Direct(usize),
    Hanging(Range<usize>),
}

/// Scalar operator with lumped mass. Its diagonal scaling lets the
/// residual be measured in the inverse-diagonal norm.
#[derive(Clone, Debug)]
pub(super) struct Assembly {
    pub(super) pattern: Pattern,
    scatter: Vec<Scatter>,
    direct: Vec<[[u32; CORNERS]; CORNERS]>,
    hanging: Vec<Weighted>,
    scalar: Vec<f32>,
    inverse: Vec<f32>,
}

/// Maximum number of diagonal-preconditioned filter rounds.
const FILTER_ROUNDS: usize = 200;
/// One tenth of the search residual, so filter error is small
/// relative to the uncertainty of the equilibrium solve.
const FILTER_RELATIVE: f64 = 0.1;

impl Assembly {
    /// `walls` holds the area of the open walls at each corner of a cell.
    pub(super) fn new(
        basis: &Basis,
        cells: &[Cell],
        elements: &[Element],
        walls: &[[f64; CORNERS]],
        radius: f64,
    ) -> Result<Self, Failure> {
        let pattern = Pattern::build(basis, cells);
        let mut result = Self {
            scalar: vec![0.0; pattern.columns.len()],
            inverse: Vec::with_capacity(pattern.rows.len()),
            pattern,
            scatter: Vec::with_capacity(cells.len()),
            direct: Vec::new(),
            hanging: Vec::new(),
        };
        // The variance of a box of width r is r² / 12.
        let diffusion = radius * radius / 12.0;
        // The outflow through a wall into a half space of air, where the field decays over the
        // length of the filter. A solid half space then has half its density at the wall.
        let outflow = sqrt(diffusion);
        for (cell, wall) in cells.iter().zip(walls) {
            let element = &elements[cell.template];
            let volume = element.volume / CORNERS as f64;
            let simple = cell.nodes.iter().all(|&node| basis.row(node).len() == 1);
            let mut slots = [[0; CORNERS]; CORNERS];
            let first = result.hanging.len();
            for (a, &i) in cell.nodes.iter().enumerate() {
                for &(r, wr) in basis.row(i) {
                    let mass = &mut result.scalar[result.pattern.diagonal[r]];
                    *mass = (f64::from(*mass) + (volume + outflow * wall[a]) * wr) as f32;
                    for (b, &j) in cell.nodes.iter().enumerate() {
                        for &(c, wc) in basis.row(j) {
                            let slot = result.pattern.slot(r, c);
                            let weight = wr * wc;
                            let v = &mut result.scalar[slot as usize];
                            *v = (f64::from(*v) + weight * diffusion * element.laplace[a][b]) as f32;
                            if simple {
                                slots[a][b] = slot;
                            } else {
                                result.hanging.push(Weighted {
                                    slot,
                                    row: a as u8,
                                    column: b as u8,
                                    weight: weight as f32,
                                });
                            }
                        }
                    }
                }
            }
            if simple {
                result.scatter.push(Scatter::Direct(result.direct.len()));
                result.direct.push(slots);
            } else {
                result.scatter.push(Scatter::Hanging(first..result.hanging.len()));
            }
        }
        for &i in &result.pattern.diagonal {
            let d = f64::from(result.scalar[i]);
            if !positive(d) {
                return Err(Failure::Resolution);
            }
            result.inverse.push((1.0 / d) as f32);
        }
        Ok(result)
    }

    /// The adjoint of the corner mean sends each integrated cell
    /// value equally to its eight corner nodes, then folds hanging rows.
    pub(super) fn solve(
        &self,
        basis: &Basis,
        cells: &[Cell],
        integrals: &[f64],
        warm: &mut Arc<[f32]>,
    ) -> Result<(), Failure> {
        let n = self.inverse.len();
        if warm.is_empty() {
            *warm = vec![0.0; n].into();
        }
        assert_eq!(warm.len(), n, "one scalar per independent node");
        let mut rhs = vec![0.0; n];
        for (cell, &integral) in cells.iter().zip(integrals) {
            for node in cell.nodes {
                for &(i, w) in basis.row(node) {
                    rhs[i] += w * integral / CORNERS as f64;
                }
            }
        }
        let x = Arc::make_mut(warm);
        let mut r = vec![0.0; n];
        let mut p = vec![0.0; n];
        let mut q = vec![0.0; n];
        let mut bb = 0.0;
        let mut rz = 0.0;
        // Jacobi-preconditioned CG stores fields in single precision
        // and accumulates the inner products in double precision.
        for (i, row) in self.pattern.rows.iter().enumerate() {
            let b = rhs[i] as f32;
            let mut s = b;
            for k in row.clone() {
                s -= self.scalar[k] * x[self.pattern.columns[k]];
            }
            r[i] = s;
            p[i] = s * self.inverse[i];
            rz += f64::from(s) * f64::from(p[i]);
            bb += f64::from(b) * f64::from(b) * f64::from(self.inverse[i]);
        }
        if !bb.is_finite() {
            return Err(Failure::Equilibrium);
        }
        if !positive(bb) {
            x.fill(0.0);
            return Ok(());
        }
        let tol = f64::from((FILTER_RELATIVE * sqrt(EQUILIBRIUM_RESIDUAL)) as f32);
        let target = tol * tol * bb;
        for _ in 0..FILTER_ROUNDS {
            if !rz.is_finite() {
                return Err(Failure::Equilibrium);
            }
            match classify(rz, target) {
                Comparison::Less => return Err(Failure::Equilibrium),
                Comparison::Within => break,
                Comparison::Greater => {}
            }
            let mut pq = 0.0;
            for (i, row) in self.pattern.rows.iter().enumerate() {
                let mut s = 0.0;
                for k in row.clone() {
                    s += self.scalar[k] * p[self.pattern.columns[k]];
                }
                q[i] = s;
                pq += f64::from(s) * f64::from(p[i]);
            }
            if !positive(pq) {
                return Err(Failure::Equilibrium);
            }
            let step = (rz / pq) as f32;
            let mut next = 0.0;
            for i in 0..n {
                x[i] += step * p[i];
                r[i] -= step * q[i];
                next += f64::from(r[i]) * f64::from(r[i]) * f64::from(self.inverse[i]);
            }
            let beta = (next / rz) as f32;
            rz = next;
            for i in 0..n {
                p[i] = r[i] * self.inverse[i] + beta * p[i];
            }
        }
        if !x.iter().all(|v| v.is_finite()) {
            return Err(Failure::Equilibrium);
        }
        Ok(())
    }

    /// Assemble the mixed-precision block operator used by the V-cycle.
    pub(super) fn stiffness(&self, cells: &[Cell], elements: &[Element]) -> Vec<Block> {
        let mut result = vec![Block::default(); self.pattern.columns.len()];
        for (cell, scatter) in cells.iter().zip(&self.scatter) {
            let k = &elements[cell.template].stiffness.0;
            let scale = cell.scale as f32;
            let mut add = |slot: u32, i: usize, j: usize, s: f32| {
                let entry = &mut result[slot as usize].0;
                for r in 0..3 {
                    for c in 0..3 {
                        entry[3 * r + c] += k[3 * i + r][3 * j + c] as f32 * s;
                    }
                }
            };
            match scatter {
                Scatter::Direct(index) => {
                    for (a, row) in self.direct[*index].iter().enumerate() {
                        for (b, &slot) in row.iter().enumerate() {
                            add(slot, a, b, scale);
                        }
                    }
                }
                Scatter::Hanging(range) => {
                    for term in &self.hanging[range.clone()] {
                        add(term.slot, term.row as usize, term.column as usize, term.weight * scale);
                    }
                }
            }
        }
        result
    }
}

/// Row-major displacement block on the mixed-precision hierarchy.
#[derive(Clone, Copy, Default, Debug)]
pub(super) struct Block(pub(super) [f32; 9]);

impl Block {
    #[inline]
    pub(super) fn times(self, v: [f32; 3]) -> [f32; 3] {
        array::from_fn(|a| self.0[3 * a] * v[0] + self.0[3 * a + 1] * v[1] + self.0[3 * a + 2] * v[2])
    }

    pub(super) fn matrix(self) -> pm_numerics::Mat3 {
        pm_numerics::Mat3 {
            values: self.0.map(f64::from),
        }
    }
}
