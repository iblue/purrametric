//! Geometric multigrid on successive truncations of the octree.
//! Each level combines two adjoint block sweeps, in the rounding of a single thread, and the Galerkin
//! correction obtained with trilinear interpolation at independent nodes.

use super::sparse::{Block, Pattern};
use super::{Basis, Cube, Failure, Structure, array};
use crate::shared::Triples;
use pm_numerics::{Cholesky, MEASURE_ACCURACY, Mat3, SymmetricEnvelope, largest_exact};
use pm_trace::{Marks, Member};
use std::ops::Range;
use std::sync::{Mutex, PoisonError};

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
            let threads = super::threads(masters.len());
            let p = super::joined(&super::parts(masters.len(), threads), threads, |range| {
                let mut terms = Vec::new();
                let row = |&node: &usize| {
                    // Prolong only into free rows. Interior supports need
                    // not coincide with a coarse corner. Their zero motion
                    // must still contribute to the Galerkin strain energy.
                    terms.clear();
                    if !fixed[node] {
                        coarse.terms(grid, &parents, node, &mut terms);
                    }
                    terms.clone()
                };
                masters[range.clone()].iter().map(row).collect()
            });
            for (i, row) in p.iter().enumerate() {
                for &(j, w) in row {
                    transpose[j].push((i, w));
                }
            }
            let fine = levels.last().map_or(pattern, |t| &t.pattern);
            let output = Pattern::new(transpose.len(), |range, rows| {
                let mut marker = vec![usize::MAX; transpose.len()];
                for i in range {
                    rows.add([i]);
                    marker[i] = i;
                    for &(j, _) in &transpose[i] {
                        for &q in &fine.columns[fine.rows[j].clone()] {
                            for &(k, _) in &p[q] {
                                if marker[k] != i {
                                    rows.add([k]);
                                    marker[k] = i;
                                }
                            }
                        }
                    }
                    rows.finish();
                }
            });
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

    #[cfg(test)]
    pub(super) fn rows(&self) -> usize {
        self.transpose.len()
    }

    #[cfg(test)]
    pub(super) fn pattern(&self) -> &Pattern {
        &self.pattern
    }

    /// The Galerkin blocks of the coarse level, its rows divided among threads.
    pub(super) fn aggregate(&self, fine: &Pattern, matrix: &[Block]) -> Vec<Block> {
        let threads = super::threads(fine.rows.len());
        let rows = super::parts(self.transpose.len(), threads);
        super::joined(&rows, threads, |rows| self.reduce(fine, matrix, rows.clone()))
    }

    /// The two sparse products are taken one row at a time. Temporary
    /// accumulators are cleared only at columns touched by this row.
    pub(super) fn reduce(&self, fine: &Pattern, matrix: &[Block], rows: Range<usize>) -> Vec<Block> {
        let mut work = vec![Mat3::ZERO; fine.rows.len()];
        let mut sums = vec![Mat3::ZERO; self.transpose.len()];
        let mut stamp = vec![usize::MAX; fine.rows.len()];
        let mut touched = Vec::new();
        let mut values = Vec::new();
        for i in rows {
            for &(j, w) in &self.transpose[i] {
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

/// Fewer rows are not worth the exchange between threads. One member takes them.
const SMALL: usize = 2048;

/// One V-cycle. The vectors of the coarse levels are allocated once for all search
/// directions of an equilibrium solve. The members of a team share it.
pub(super) enum Cycle<'a> {
    Root(Cholesky, Mutex<Vec<f64>>),
    Level(Box<Sweeps<'a>>),
}

pub(super) struct Sweeps<'a> {
    pattern: &'a Pattern,
    blocks: Vec<Block>,
    inverse: Vec<Block>,
    link: &'a Link,
    /// The chunks of rows done in a sweep.
    marks: Marks,
    /// Residual of the forward sweep.
    residual: Triples<f32>,
    /// Restricted residual and correction on the next level.
    rhs: Triples<f32>,
    update: Triples<f32>,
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
            return Ok(Self::Root(factor, Mutex::new(vec![0.0; 3 * n])));
        };
        let mut inverse = Vec::with_capacity(n);
        for &d in &pattern.diagonal {
            let inv = blocks[d].matrix().inverse().ok_or(Failure::Equilibrium)?;
            inverse.push(Block(inv.values.map(|x| x as f32)));
        }
        let coarse = Self::new(&link.pattern, next.expect("one aggregate per link"), &link.fixed, tail)?;
        Ok(Self::Level(Box::new(Sweeps {
            pattern,
            blocks,
            inverse,
            link,
            marks: Marks::new(pattern.chunks.count()),
            residual: Triples::new(n),
            rhs: Triples::new(link.transpose.len()),
            update: Triples::new(link.transpose.len()),
            coarse,
        })))
    }

    /// Steps that approximate the solution `x` for the load `b`. The linear map is symmetric.
    pub(super) fn apply(&self, member: &Member<'_>, b: &Triples<f32>, x: &Triples<f32>) {
        match self {
            Self::Root(l, work) => member.once(|| {
                let mut work = work.lock().unwrap_or_else(PoisonError::into_inner);
                for (i, p) in work.as_chunks_mut::<3>().0.iter_mut().enumerate() {
                    *p = b.get(i).map(f64::from);
                }
                l.solve_in_place(&mut work);
                for (i, p) in work.as_chunks::<3>().0.iter().enumerate() {
                    x.set(i, p.map(|v| v as f32));
                }
            }),
            Self::Level(s) if b.len() < SMALL => member.once(|| s.apply(&Member::alone(), b, x)),
            Self::Level(s) => s.apply(member, b, x),
        }
    }
}

impl Sweeps<'_> {
    /// Subtract the products of a range of blocks from a triple.
    #[inline]
    fn subtract(&self, range: Range<usize>, x: &Triples<f32>, from: Triple) -> Triple {
        let columns = &self.pattern.columns[range.clone()];
        self.blocks[range].iter().zip(columns).fold(from, |out, (block, &j)| {
            let v = block.times(x.get(j));
            array::from_fn(|a| out[a] - v[a])
        })
    }

    fn apply(&self, member: &Member<'_>, b: &Triples<f32>, x: &Triples<f32>) {
        let Pattern {
            rows, diagonal, chunks, ..
        } = self.pattern;
        chunks.ascend(member, &self.marks, |i| {
            let v = self.subtract(rows[i].start..diagonal[i], x, b.get(i));
            x.set(i, self.inverse[i].times(v));
        });
        // The rows before a row are in balance, those after it have changed since.
        self.residual
            .fill(member, |i| self.subtract(diagonal[i] + 1..rows[i].end, x, [0.0; 3]));
        self.rhs.fill(member, |j| {
            self.link.transpose[j].iter().fold([0.0; 3], |sum, &(i, w)| {
                let r = self.residual.get(i);
                array::from_fn(|a| sum[a] + w as f32 * r[a])
            })
        });
        member.once(|| self.link.fixed.iter().for_each(|&j| self.rhs.set(j, [0.0; 3])));
        self.coarse.apply(member, &self.rhs, &self.update);
        x.fill(member, |i| {
            self.link.p[i].iter().fold(x.get(i), |sum, &(j, w)| {
                let u = self.update.get(j);
                array::from_fn(|a| sum[a] + w as f32 * u[a])
            })
        });
        chunks.descend(member, &self.marks, |i| {
            let v = self.subtract(rows[i].start..diagonal[i], x, b.get(i));
            let v = self.subtract(diagonal[i] + 1..rows[i].end, x, v);
            x.set(i, self.inverse[i].times(v));
        });
    }
}
