//! Trilinear prolongation P, its transpose and local Galerkin products.
//! The search mesh and the multigrid hierarchy use the same operators.

use crate::element::{Brick, CORNERS, DOFS, Stiffness};
use pm_numerics::Vec3;
use std::array;

/// One row of prolongation. Active weights are positive and sum to unity.
/// An omitted row fixes the displacement of its node to zero.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Row {
    indices: [usize; CORNERS],
    weights: [f64; CORNERS],
    pub(super) len: usize,
}

impl Row {
    /// Each coordinate selects a parent end or its internal plane. A
    /// parent with one child has its internal plane at the high end.
    pub(super) fn local(offset: [usize; 3], splits: [f64; 3], corner: usize) -> Self {
        let coords: [f64; 3] = array::from_fn(|a| match offset[a] + ((corner >> a) & 1) {
            0 => 0.0,
            1 => splits[a],
            _ => 1.0,
        });
        Self::at(Vec3::from(coords))
    }

    /// The nonzero weights in the element's local corner order.
    pub(super) fn at(p: Vec3) -> Self {
        let mut row = Self::default();
        for (i, w) in Brick::weights(p).into_iter().enumerate() {
            if crate::positive(w) {
                row.indices[row.len] = i;
                row.weights[row.len] = w;
                row.len += 1;
            }
        }
        row
    }

    pub(super) fn global(self, parents: [usize; CORNERS]) -> Self {
        Self {
            indices: self.indices.map(|j| parents[j]),
            ..self
        }
    }

    /// Map the nonzero columns to the occupied nodes of a coarser level.
    pub(super) fn renumber(&mut self, mapping: &[usize]) {
        for node in &mut self.indices[..self.len] {
            *node = mapping[*node];
        }
    }

    fn terms(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
        (0..self.len).map(|i| (self.indices[i], self.weights[i]))
    }
}

/// A trilinear interpolation on 128k nodes is several milliseconds of work.
/// Smaller levels use a single pass in the same order as restriction.
const INTERPOLATION_GRAIN: usize = 128 * 1024;

/// Nonempty rows of P in fine node order. Each pair holds the node and
/// the exclusive end of its terms. A row of the dyadic hierarchy needs
/// 3.375 terms on average in the interior, at most eight on any grid.
#[derive(Debug)]
pub(super) struct Transfer {
    rows: Vec<(usize, usize)>,
    terms: Vec<(usize, f64)>,
    pub(super) load: Vec<f64>,
    pub(super) motion: Vec<f64>,
}

impl Transfer {
    pub(super) fn new(rows: Vec<Row>, n: usize) -> Self {
        let mut terms = Vec::with_capacity(rows.iter().map(|r| r.len).sum());
        let mut ends = Vec::with_capacity(rows.iter().filter(|r| r.len != 0).count());
        for (i, row) in rows.iter().enumerate() {
            if row.len != 0 {
                terms.extend(row.terms());
                ends.push((i, terms.len()));
            }
        }
        Self {
            rows: ends,
            terms,
            load: vec![0.0; 3 * n],
            motion: vec![0.0; 3 * n],
        }
    }

    /// Apply Pᵀ to the fine residual, skipping rows of fixed or absent nodes.
    pub(super) fn restrict(&mut self, residual: &[f64]) {
        self.load.fill(0.0);
        let mut start = 0;
        for &(i, end) in &self.rows {
            let at = 3 * i;
            for &(id, w) in &self.terms[start..end] {
                let dst = &mut self.load[3 * id..][..3];
                for j in 0..3 {
                    dst[j] += residual[at + j] * w;
                }
            }
            start = end;
        }
    }

    /// Apply P to the coarse motion. The caller zeros the omitted rows in advance.
    pub(super) fn prolong(&self, motion: &[f64], out: &mut [f64]) {
        super::batches(out.chunks_mut(3 * INTERPOLATION_GRAIN), |batch, out| {
            let base = batch * INTERPOLATION_GRAIN;
            let first = self.rows.partition_point(|&(i, _)| i < base);
            let mut start = if first == 0 { 0 } else { self.rows[first - 1].1 };
            for &(i, end) in &self.rows[first..] {
                let at = 3 * (i - base);
                if at >= out.len() {
                    break;
                }
                let mut u = [0.0; 3];
                for &(id, w) in &self.terms[start..end] {
                    let src = &motion[3 * id..][..3];
                    for j in 0..3 {
                        u[j] += src[j] * w;
                    }
                }
                out[at..at + 3].copy_from_slice(&u);
                start = end;
            }
        });
    }
}

impl Stiffness {
    /// Adds the local Galerkin product. A fixed corner has an empty row.
    pub(super) fn accumulate(&mut self, fine: &Self, scale: f64, rows: &[Row; CORNERS]) {
        let mut left = [[0.0; DOFS]; DOFS];
        for (corner, r) in rows.iter().enumerate() {
            if r.len == 0 {
                continue;
            }
            for (id, w) in r.terms() {
                let weight = scale * w;
                for a in 0..3 {
                    let entries = &fine.0[3 * corner + a];
                    let dst = &mut left[3 * id + a];
                    for j in 0..DOFS {
                        dst[j] += entries[j] * weight;
                    }
                }
            }
        }
        for (corner, r) in rows.iter().enumerate() {
            if r.len == 0 {
                continue;
            }
            for (id, weight) in r.terms() {
                for a in 0..3 {
                    let dst = &mut self.0[3 * id + a];
                    for (v, col) in dst.iter_mut().zip(&left) {
                        *v += col[3 * corner + a] * weight;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disjoint_batches_interpolate_the_same_columns_used_by_restriction() {
        let n = 2 * INTERPOLATION_GRAIN + 2;
        let mut rows = vec![Row::default(); n];
        let first = INTERPOLATION_GRAIN - 1;
        let last = n - 1;
        rows[first] = Row::at(Vec3::new(0.25, 0.0, 0.0));
        rows[first + 1] = Row::at(Vec3::new(0.0, 1.0, 0.0));
        rows[last] = Row::at(Vec3::new(1.0, 0.0, 0.0));
        let mut t = Transfer::new(rows, CORNERS);
        let mut u = vec![0.0; 3 * n];
        let coarse = array::from_fn::<_, DOFS, _>(|i| (i / 3) as f64 * 4.0);
        t.prolong(&coarse, &mut u);
        assert_eq!(&u[3 * first..3 * first + 6], &[1.0, 1.0, 1.0, 8.0, 8.0, 8.0]);
        assert_eq!(&u[3 * (last - 1)..], &[0.0, 0.0, 0.0, 4.0, 4.0, 4.0]);
        t.restrict(&u);
        assert_eq!(&t.load[..3], &[0.75; 3]);
        assert_eq!(&t.load[3..6], &[4.25; 3]);
        assert_eq!(&t.load[6..9], &[8.0; 3]);
    }
}
