//! Geometric multigrid on successive truncations of the octree.
//! Each level combines two adjoint block sweeps and the Galerkin
//! correction obtained with trilinear interpolation at independent nodes.

use super::sparse::{Block, Pattern};
use super::{Basis, Cube, Failure, Structure, array};
use pm_numerics::{Cholesky, MEASURE_ACCURACY, Mat3, SymmetricEnvelope, largest_exact};

/// A full root mesh of eight by eight by one cubes has 162 nodes.
/// Keep the same direct solve budget for other aspect ratios.
const DIRECT: usize = 9 * 9 * 2;
type Triple = [f32; 3];

/// Both directions of the same sparse transfer. Fine and coarse
/// indices are independent node indices on their respective levels.
#[derive(Clone, Debug)]
pub(super) struct Link {
    p: Vec<Vec<(usize, f64)>>,
    transpose: Vec<Vec<(usize, f64)>>,
    pattern: Pattern,
    fixed: Vec<usize>,
}

impl Link {
    /// Interpolation uses the physical CAD grid even when the last
    /// root interval is shorter than its siblings.
    pub(super) fn hierarchy(system: &Structure, cubes: &[Cube], basis: &Basis, pattern: &Pattern) -> Vec<Self> {
        let grid = &system.grid;
        let mut masters = basis.masters.clone();
        let mut levels: Vec<Self> = Vec::new();
        let mut fixed = vec![false; grid.node_count()];
        for &i in &system.fixed {
            fixed[i] = true;
        }
        let mut size = cubes.iter().map(|c| c.size).min().unwrap_or(1);
        let mut parents = cubes.to_vec();
        let longest = grid.n.into_iter().max().expect("three coordinates");
        while masters.len() > DIRECT && size < longest {
            size *= 2;
            for c in &mut parents {
                *c = c.parent(size);
            }
            parents.sort_unstable();
            parents.dedup();
            let coarse = Basis::new(grid, &parents);
            let mut transpose = vec![Vec::new(); coarse.masters.len()];
            let mut p = Vec::with_capacity(masters.len());
            let mut terms = Vec::new();
            for (i, &node) in masters.iter().enumerate() {
                // Prolong only into free rows. Interior supports need
                // not coincide with a coarse corner. Their zero motion
                // must still contribute to the Galerkin strain energy.
                terms.clear();
                if !fixed[node] {
                    coarse.terms(grid, &parents, node, &mut terms);
                }
                for &(j, w) in &terms {
                    transpose[j].push((i, w));
                }
                p.push(terms.clone());
            }
            let fine = levels.last().map_or(pattern, |t| &t.pattern);
            let mut output = Pattern::with_capacity(transpose.len());
            let mut marker = vec![usize::MAX; transpose.len()];
            let mut columns = Vec::new();
            for (i, row) in transpose.iter().enumerate() {
                columns.push(i);
                marker[i] = i;
                for &(j, _) in row {
                    for &q in &fine.columns[fine.rows[j].clone()] {
                        for &(k, _) in &p[q] {
                            if marker[k] != i {
                                columns.push(k);
                                marker[k] = i;
                            }
                        }
                    }
                }
                output.append(&mut columns);
            }
            masters = coarse.masters;
            let locked: Vec<_> = masters
                .iter()
                .enumerate()
                .filter_map(|(i, &node)| (fixed[node] || transpose[i].is_empty()).then_some(i))
                .collect();
            for &i in &locked {
                fixed[masters[i]] = true;
            }
            levels.push(Self {
                p,
                transpose,
                pattern: output,
                fixed: locked,
            });
        }
        levels
    }

    /// The two sparse products are taken one row at a time. Temporary
    /// accumulators are cleared only at columns touched by this row.
    fn aggregate(&self, fine: &Pattern, matrix: &[Block]) -> Vec<Block> {
        let mut work = vec![Mat3::ZERO; fine.rows.len()];
        let mut sums = vec![Mat3::ZERO; self.transpose.len()];
        let mut stamp = vec![usize::MAX; fine.rows.len()];
        let mut touched = Vec::new();
        let mut values = Vec::with_capacity(self.pattern.columns.len());
        for (i, row) in self.transpose.iter().enumerate() {
            for &(j, w) in row {
                for k in fine.rows[j].clone() {
                    let col = fine.columns[k];
                    if stamp[col] != i {
                        stamp[col] = i;
                        touched.push(col);
                    }
                    work[col] = work[col] + matrix[k].matrix() * w;
                }
            }
            for j in touched.drain(..) {
                for &(k, w) in &self.p[j] {
                    sums[k] = sums[k] + work[j] * w;
                }
                work[j] = Mat3::ZERO;
            }
            for &k in &self.pattern.columns[self.pattern.rows[i].clone()] {
                values.push(Block(sums[k].values.map(|x| x as f32)));
                sums[k] = Mat3::ZERO;
            }
        }
        values
    }
}

/// One forward sweep, restricted residual and coarse solution are
/// allocated once for all search directions of an equilibrium solve.
pub(super) enum Cycle<'a> {
    Root(Cholesky, Vec<f64>),
    Level(Box<Sweeps<'a>>),
}

pub(super) struct Sweeps<'a> {
    pattern: &'a Pattern,
    blocks: Vec<Block>,
    inverse: Vec<Block>,
    link: &'a Link,
    rhs: Vec<Triple>,
    update: Vec<Triple>,
    coarse: Cycle<'a>,
}

impl<'a> Cycle<'a> {
    pub(super) fn new(
        pattern: &'a Pattern,
        mut blocks: Vec<Block>,
        fixed: &[usize],
        links: &'a [Link],
    ) -> Result<Self, Failure> {
        let n = pattern.rows.len();
        let next = links.first().map(|link| link.aggregate(pattern, &blocks));
        let mut locked = vec![false; n];
        for &i in fixed {
            locked[i] = true;
        }
        for (i, row) in pattern.rows.iter().enumerate() {
            for k in row.clone() {
                let j = pattern.columns[k];
                if locked[i] || locked[j] {
                    blocks[k] = if i == j {
                        Block(Mat3::IDENTITY.values.map(|x| x as f32))
                    } else {
                        Block::default()
                    };
                }
            }
        }
        let Some((link, tail)) = links.split_first() else {
            let mut root = SymmetricEnvelope::zeros(vec![0; 3 * n]);
            for (i, row) in pattern.rows.iter().enumerate() {
                let range = row.start..=pattern.diagonal[i];
                for (&j, block) in pattern.columns[range.clone()].iter().zip(&blocks[range]) {
                    for a in 0..3 {
                        for b in 0..3 {
                            if j < i || b <= a {
                                root.add(3 * i + a, 3 * j + b, f64::from(block.0[3 * a + b]));
                            }
                        }
                    }
                }
            }
            let maximum = largest_exact(
                (0..3 * n).map(|i| root.at(i, i)),
                0.0,
                "largest root stiffness on the diagonal",
            );
            // Single-precision aggregation may leave small negative
            // pivots on coarse rigid modes. Raise only the preconditioner.
            let factor = root
                .cholesky_raised(maximum * MEASURE_ACCURACY)
                .or_else(|_| root.cholesky_raised(maximum * f64::from(f32::EPSILON)))
                .map_err(|_| Failure::Equilibrium)?;
            return Ok(Self::Root(factor, vec![0.0; 3 * n]));
        };
        let mut inverse = Vec::with_capacity(n);
        for &d in &pattern.diagonal {
            let inv = blocks[d].matrix().inverse().ok_or(Failure::Equilibrium)?;
            inverse.push(Block(inv.values.map(|x| x as f32)));
        }
        let coarse = Self::new(&link.pattern, next.expect("one aggregate per link"), &link.fixed, tail)?;
        let rhs = vec![[0.0; 3]; link.transpose.len()];
        Ok(Self::Level(Box::new(Sweeps {
            pattern,
            blocks,
            inverse,
            link,
            update: rhs.clone(),
            rhs,
            coarse,
        })))
    }

    pub(super) fn apply(&mut self, b: &[Triple], x: &mut [Triple]) {
        match self {
            Self::Root(l, work) => {
                for (p, &v) in work.iter_mut().zip(b.as_flattened()) {
                    *p = f64::from(v);
                }
                l.solve_in_place(work);
                for (u, &v) in x.as_flattened_mut().iter_mut().zip(work.iter()) {
                    *u = v as f32;
                }
            }
            Self::Level(s) => s.apply(b, x),
        }
    }
}

impl Sweeps<'_> {
    #[inline]
    fn subtract(&self, k: usize, x: &[Triple], out: Triple) -> Triple {
        let v = self.blocks[k].times(x[self.pattern.columns[k]]);
        array::from_fn(|a| out[a] - v[a])
    }

    fn apply(&mut self, b: &[Triple], x: &mut [Triple]) {
        let pattern = self.pattern;
        for (i, row) in pattern.rows.iter().enumerate() {
            let mut v = b[i];
            for k in row.start..pattern.diagonal[i] {
                v = self.subtract(k, x, v);
            }
            x[i] = self.inverse[i].times(v);
        }
        self.rhs.fill([0.0; 3]);
        for (i, row) in pattern.rows.iter().enumerate() {
            let mut r = [0.0; 3];
            for k in pattern.diagonal[i] + 1..row.end {
                r = self.subtract(k, x, r);
            }
            for &(j, w) in &self.link.p[i] {
                self.rhs[j] = array::from_fn(|a| self.rhs[j][a] + w as f32 * r[a]);
            }
        }
        for &i in &self.link.fixed {
            self.rhs[i] = [0.0; 3];
        }
        self.coarse.apply(&self.rhs, &mut self.update);
        for (v, p) in x.iter_mut().zip(&self.link.p) {
            for &(j, w) in p {
                *v = array::from_fn(|a| v[a] + w as f32 * self.update[j][a]);
            }
        }
        for (i, row) in pattern.rows.iter().enumerate().rev() {
            let mut v = b[i];
            for k in row.clone() {
                if k != pattern.diagonal[i] {
                    v = self.subtract(k, x, v);
                }
            }
            x[i] = self.inverse[i].times(v);
        }
    }
}
