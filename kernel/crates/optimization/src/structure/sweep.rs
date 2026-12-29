//! Symmetric successive over-relaxation on the free displacement components.
//! A forward sweep and its transpose use the same assembled lower triangle.
//! Three consecutive components share each neighbour lookup.

use pm_numerics::{Comparison, SINGULAR_PIVOT, classify, largest_exact};

use super::{Cell, Grid};
use crate::element::{CORNERS, Stiffness};

/// With ω = 4/3 the diagonal left in the symmetric pair is D/2.
/// The entire interval 0 < ω < 2 gives a positive pair for positive D.
const OMEGA: f64 = 4.0 / 3.0;
/// Each of the eight incident Cartesian cells is either present or absent.
const PATTERNS: usize = 1 << CORNERS;

/// Coupling to the three components of one earlier node.
type Block = [[f64; 3]; 3];

/// A reusable stiffness pattern. Each neighbor is identified by the
/// corner of its incident element at this node and the corner at the
/// neighbor. The block order is fixed by the first occurrence.
struct Pattern {
    stencil: usize,
    first: usize,
    neighbors: Vec<(usize, usize)>,
}

/// One node in a slab. The positions of earlier nodes use a separate
/// list from the stiffness blocks. A packed row reuses the blocks even
/// when its neighbors have different offsets after compaction.
#[derive(Debug)]
struct Row {
    index: usize,
    stencil: usize,
    first: usize,
}

/// Three rows of the lower triangle. The diagonal block includes couplings
/// among the three components at this node. Its scaled reciprocal diagonal
/// vanishes on an unused coarse component.
#[derive(Debug, Default)]
struct Stencil {
    blocks: std::ops::Range<usize>,
    diagonal: [[f64; 3]; 3],
    inverse: [f64; 3],
}

impl Stencil {
    /// Forward substitution inside a node.
    #[inline]
    fn solve(&self, x: [f64; 3]) -> [f64; 3] {
        let k = &self.diagonal;
        let a = x[0] * self.inverse[0];
        let b = (x[1] - k[1][0] * a) * self.inverse[1];
        let c = (x[2] - k[2][0] * a - k[2][1] * b) * self.inverse[2];
        [a, b, c]
    }

    /// Back substitution with the transposed block.
    #[inline]
    fn solve_t(&self, x: [f64; 3]) -> [f64; 3] {
        let k = &self.diagonal;
        let c = x[2] * self.inverse[2];
        let b = (x[1] - k[2][1] * c) * self.inverse[1];
        let a = (x[0] - k[1][0] * b - k[2][0] * c) * self.inverse[0];
        [a, b, c]
    }

    /// Subtract earlier nodes' contributions from this node.
    #[inline]
    fn lower(&self, blocks: &[Block], offsets: &[isize], i: usize, x: &[f64], mut v: [f64; 3]) -> [f64; 3] {
        for (block, &offset) in blocks[self.blocks.clone()].iter().zip(offsets) {
            let at = i.wrapping_add_signed(offset);
            let xyz = &x[at..at + 3];
            for (p, e) in v.iter_mut().zip(block) {
                *p -= e[0] * xyz[0] + e[1] * xyz[1] + e[2] * xyz[2];
            }
        }
        v
    }

    /// Subtract the transposed contributions from the earlier nodes.
    #[inline]
    fn upper(&self, blocks: &[Block], offsets: &[isize], i: usize, x: [f64; 3], out: &mut [f64]) {
        for (block, &offset) in blocks[self.blocks.clone()].iter().zip(offsets) {
            let at = i.wrapping_add_signed(offset);
            let xyz = &mut out[at..at + 3];
            let e = block;
            for a in 0..3 {
                xyz[a] -= e[0][a] * x[0] + e[1][a] * x[1] + e[2][a] * x[2];
            }
        }
    }
}

/// A plane between neighbouring slabs follows both in the relaxation
/// order. Its neighbours on either side can be processed independently.
#[derive(Clone, Copy)]
enum Position {
    Inner,
    AfterPlane,
    Plane,
}

/// Three thousand nodes process about three megabytes of assembled
/// blocks and amortize starting a worker on a projected design grid.
pub(super) const GRAIN: usize = 3 * 1024;
/// Limit the fraction of separator rows to one in six.
pub(super) const MIN_DEPTH: usize = 6;

/// First node of each cross-section, including the end sentinel.
/// A regular Cartesian grid has a constant stride. Active rows alone
/// can have varying widths. A polar grid retains its axial connectivity.
#[derive(Clone, Copy)]
pub(super) enum Sections<'a> {
    Regular(usize),
    Active(&'a [usize]),
    Polar,
}

impl Sections<'_> {
    /// Natural displacement order, with z as the outer coordinate.
    pub(super) fn natural(grid: &Grid) -> Self {
        if grid.polar() {
            Self::Polar
        } else {
            Self::Regular((grid.n[0] + 1) * (grid.n[1] + 1))
        }
    }

    fn count(self, nodes: usize) -> usize {
        match self {
            Self::Regular(stride) => nodes / stride,
            Self::Active(starts) => starts.len() - 1,
            Self::Polar => 1,
        }
    }

    fn start(self, plane: usize, nodes: usize) -> usize {
        match self {
            Self::Regular(stride) => plane * stride,
            Self::Active(starts) => starts[plane],
            Self::Polar => plane * nodes,
        }
    }
}

/// The rows belonging to one slab. Components are numbered relative to
/// the first plane in the slab. The interval includes its upper separator.
#[derive(Debug)]
struct Slab {
    start: usize,
    end: usize,
    first_end: usize,
    last_start: usize,
    rows: Vec<Row>,
}

/// One symmetric matrix, stored by lower triangular blocks in sweep order.
/// Every interaction between slabs has a row in `planes`. For a given
/// mesh the order does not depend on the machine or the number of threads.
#[derive(Debug)]
pub(super) struct Matrix {
    stencils: Vec<Stencil>,
    blocks: Vec<Block>,
    offsets: Vec<isize>,
    slabs: Vec<Slab>,
    planes: Vec<Row>,
}

impl Matrix {
    /// Split the disjoint pieces of the two vectors. A worker holds only
    /// the pair of slices belonging to its slab. The last, serial part
    /// sees all components, including all earlier updates.
    fn apply_rows(
        &self,
        first: &mut [f64],
        second: &mut [f64],
        backward: bool,
        apply: impl Fn(usize, &[Row], &mut [f64], &mut [f64]) + Sync,
    ) {
        if backward {
            apply(0, &self.planes, first, second);
        }
        let mut a = &mut *first;
        let second_present = !second.is_empty();
        let mut b = &mut *second;
        let pairs = self.slabs.iter().map(|slab| {
            let size = slab.end - slab.start;
            let (left, rest) = std::mem::take(&mut a).split_at_mut(size);
            a = rest;
            let (right, rest) = std::mem::take(&mut b).split_at_mut(if second_present { size } else { 0 });
            b = rest;
            (left, right)
        });
        super::batches(pairs, |i, (left, right)| {
            let slab = &self.slabs[i];
            apply(slab.start, &slab.rows, left, right);
        });
        if !backward {
            apply(0, &self.planes, first, second);
        }
    }

    /// The assembled action on a free displacement. Accumulate both
    /// triangles in one pass, then drop reactions on the fixtures.
    pub(super) fn product(&self, x: &[f64], out: &mut [f64], fixed: &[usize]) {
        out.fill(0.0);
        self.apply_rows(out, &mut [], false, |start, rows, out, _| {
            for &Row {
                index: j,
                stencil: id,
                first,
            } in rows
            {
                let i = start + j;
                let k = &self.stencils[id];
                let d = &k.diagonal;
                let neg = [-x[i], -x[i + 1], -x[i + 2]];
                let diagonal = std::array::from_fn(|a| d[a][0] * neg[0] + d[a][1] * neg[1] + d[a][2] * neg[2]);
                let v = k.lower(&self.blocks, &self.offsets[first..], i, x, diagonal);
                out[j] = -v[0];
                out[j + 1] = -v[1];
                out[j + 2] = -v[2];
                k.upper(&self.blocks, &self.offsets[first..], j, neg, out);
            }
        });
        for &node in fixed {
            out[3 * node..3 * node + 3].fill(0.0);
        }
    }
}

/// A shared assembled triangle and the two work vectors of the sweeps.
#[derive(Debug)]
pub(super) struct Sweep {
    pub(super) matrix: std::sync::Arc<Matrix>,
    y: Vec<f64>,
    work: Vec<f64>,
}

impl Sweep {
    /// Each corner links to the next active element incident on its node.
    /// The lower triangle is assembled in element order with repeated nodes
    /// on the axis contributing once per corner.
    ///
    /// # Cost
    /// Linear in cells and nodes. Three indices per row, nine scalars per
    /// distinct lower block and two three-component vectors per node. A
    /// regular grid shares offsets with each block. A packed row owns one
    /// offset per earlier neighbor.
    pub(super) fn new(sections: Sections<'_>, cells: &[Cell], matrices: &[&Stiffness], fixed: &[bool]) -> Self {
        let n = fixed.len();
        let depth = sections.count(n);
        let count = (n / GRAIN).min(depth / MIN_DEPTH).max(1);
        Self::partition(sections, count, cells, matrices, fixed)
    }

    /// The slabs contain complete planes. A separator is adjacent only to
    /// interior planes of the two neighboring slabs. Polar grids use a
    /// single slab, since all angular sectors share the nodes on the axis.
    fn partition(
        sections: Sections<'_>,
        count: usize,
        cells: &[Cell],
        matrices: &[&Stiffness],
        fixed: &[bool],
    ) -> Self {
        let n = fixed.len();
        let mut patterns = vec![0u8; n];
        // Only a node whose entire support has the reference stiffness
        // can share the stencil for its incident octants. A cut at the
        // exterior leaves all interior stencils available for reuse.
        let common = Cell::common(cells, matrices.len());
        let mut shared = vec![!matches!(sections, Sections::Polar); n];
        let mut incident = vec![usize::MAX; n];
        let mut next = vec![usize::MAX; cells.len() * CORNERS];
        for (c, cell) in cells.iter().enumerate().rev() {
            let reference = cell.reference(common);
            for (at, &id) in cell.nodes.iter().enumerate() {
                shared[id] &= reference;
                patterns[id] |= 1 << at;
                let key = c * CORNERS + at;
                next[key] = incident[id];
                incident[id] = key;
            }
        }
        let mut stencils = Vec::new();
        let mut blocks = Vec::<Block>::new();
        let mut offsets = Vec::new();
        let mut ids: Vec<Option<Pattern>> = (0..3 * PATTERNS).map(|_| None).collect();
        // One-based block indices. A value up to the start of this stencil
        // belongs to an earlier one, so the table needs no clearing per row.
        let mut indices = vec![0usize; n];
        let depth = sections.count(n);
        let mut slabs: Vec<_> = (0..count)
            .map(|i| {
                let first = i * depth / count;
                let end = (i + 1) * depth / count;
                Slab {
                    start: 3 * sections.start(first, n),
                    end: 3 * sections.start(end, n),
                    first_end: sections.start(first + 1, n),
                    last_start: sections.start(end - 1, n),
                    rows: Vec::new(),
                }
            })
            .collect();
        let mut planes = Vec::new();
        let mut slab = 0;
        for (id, p) in patterns.into_iter().enumerate() {
            if p == 0 || fixed[id] {
                continue;
            }
            while 3 * id >= slabs[slab].end {
                slab += 1;
            }
            let slab_start = slabs[slab].start / 3;
            let end = slabs[slab].end / 3;
            let position = if slab + 1 < count && id >= slabs[slab].last_start {
                Position::Plane
            } else if slab > 0 && id < slabs[slab].first_end {
                Position::AfterPlane
            } else {
                Position::Inner
            };
            let (rows, index) = match position {
                Position::Plane => (&mut planes, 3 * id),
                Position::Inner | Position::AfterPlane => (&mut slabs[slab].rows, 3 * (id - slab_start)),
            };
            let cached = &mut ids[position as usize * PATTERNS + p as usize];
            if shared[id]
                && let Some(pattern) = cached
            {
                let first = if matches!(sections, Sections::Active(_)) {
                    let mut star = [0; CORNERS];
                    let mut key = incident[id];
                    while key != usize::MAX {
                        star[key % CORNERS] = key / CORNERS;
                        key = next[key];
                    }
                    let first = offsets.len();
                    for &(a, b) in &pattern.neighbors {
                        let other = cells[star[a]].nodes[b];
                        offsets.push(3 * (other as isize - id as isize));
                    }
                    first
                } else {
                    pattern.first
                };
                rows.push(Row {
                    index,
                    stencil: pattern.stencil,
                    first,
                });
                continue;
            }
            let first = offsets.len();
            let stencil = stencils.len();
            rows.push(Row { index, stencil, first });
            let mut neighbors = Vec::new();
            let mut k = Stencil::default();
            let start = blocks.len();
            let mut key = incident[id];
            while key != usize::MAX {
                let cell = &cells[key / CORNERS];
                let a = key % CORNERS;
                let matrix = &matrices[cell.template].0;
                for (b, &other) in cell.nodes.iter().enumerate() {
                    let after = match position {
                        Position::Plane => other > id && other < end,
                        Position::AfterPlane => other > id || other < slab_start,
                        Position::Inner => other > id,
                    };
                    if after {
                        continue;
                    }
                    let dst = if other == id {
                        &mut k.diagonal
                    } else {
                        if indices[other] <= start {
                            blocks.push(Block::default());
                            offsets.push(3 * (other as isize - id as isize));
                            if shared[id] && matches!(sections, Sections::Active(_)) {
                                neighbors.push((a, b));
                            }
                            indices[other] = blocks.len();
                        }
                        &mut blocks[indices[other] - 1]
                    };
                    for x in 0..3 {
                        for y in 0..3 {
                            dst[x][y] += matrix[3 * a + x][3 * b + y] * cell.scale;
                        }
                    }
                }
                key = next[key];
            }
            k.blocks = start..blocks.len();
            let scale = largest_exact(
                (0..3).map(|i| k.diagonal[i][i].abs()),
                0.0,
                "largest diagonal in the nodal block",
            );
            let pivot = SINGULAR_PIVOT * scale;
            k.inverse = std::array::from_fn(|i| match classify(k.diagonal[i][i], pivot) {
                Comparison::Greater => OMEGA / k.diagonal[i][i],
                Comparison::Less | Comparison::Within => 0.0,
            });
            stencils.push(k);
            if shared[id] {
                *cached = Some(Pattern {
                    stencil,
                    first,
                    neighbors,
                });
            }
        }
        Self {
            matrix: std::sync::Arc::new(Matrix {
                stencils,
                blocks,
                offsets,
                slabs,
                planes,
            }),
            y: vec![0.0; 3 * n],
            work: vec![0.0; 3 * n],
        }
    }

    /// For A = L + D + Lᵀ and F = L + D/ω, solve F y = b and scatter the residual
    /// (F − A)y. Given its coarse correction z, the backward step from y + z solves
    /// Fᵀ x = (2/ω − 1)D y + (F − A)ᵀ z. The right side needs z only at this and
    /// earlier nodes, so x can overwrite z in descending order.
    ///
    /// # Preconditions
    /// The right side and the correction are zero at fixed and unused nodes.
    /// Only the free entries of the residual are used in the correction.
    pub(super) fn apply(&mut self, b: &[f64], out: &mut [f64], correct: impl FnOnce(&[f64], &mut [f64])) {
        self.pair::<true>(b, out, |_, work, out| {
            correct(work, out);
            work.fill(0.0);
        });
    }

    /// The complementary displacement rows have no entries on this block.
    /// After the forward solve F y = b, transfer y to their residual.
    /// The returned load is added to (2/ω − 1)D y before back substitution.
    ///
    /// # Preconditions
    /// The callback writes a zero load on fixed and unused rows.
    pub(super) fn coupled(&mut self, b: &[f64], out: &mut [f64], correct: impl FnOnce(&[f64], &mut [f64])) {
        self.pair::<false>(b, out, |y, work, _| correct(y, work));
    }

    /// The two sweeps share a work vector. An embedded correction uses
    /// the local residual. A disjoint block receives only the forward motion.
    fn pair<const EMBEDDED: bool>(
        &mut self,
        b: &[f64],
        out: &mut [f64],
        correct: impl FnOnce(&[f64], &mut [f64], &mut [f64]),
    ) {
        self.work.fill(0.0);
        let matrix = &self.matrix;
        matrix.apply_rows(&mut self.y, &mut self.work, false, |start, rows, displacement, work| {
            for &Row {
                index: i,
                stencil: id,
                first,
            } in rows
            {
                let k = &matrix.stencils[id];
                let j = start + i;
                let t = k.lower(
                    &matrix.blocks,
                    &matrix.offsets[first..],
                    i,
                    displacement,
                    [b[j], b[j + 1], b[j + 2]],
                );
                let y = k.solve(t);
                displacement[i..i + 3].copy_from_slice(&y);
                if !EMBEDDED {
                    continue;
                }
                k.upper(&matrix.blocks, &matrix.offsets[first..], i, y, work);
                for (j, value) in y.into_iter().enumerate() {
                    work[i + j] += (1.0 / OMEGA - 1.0) * k.diagonal[j][j] * value;
                }
                work[i] -= k.diagonal[1][0] * y[1] + k.diagonal[2][0] * y[2];
                work[i + 1] -= k.diagonal[2][1] * y[2];
            }
        });
        out.fill(0.0);
        correct(&self.y, &mut self.work, out);
        matrix.apply_rows(out, &mut self.work, true, |start, rows, out, work| {
            for &Row {
                index: i,
                stencil: id,
                first,
            } in rows.iter().rev()
            {
                let k = &matrix.stencils[id];
                let mut t = k.lower(
                    &matrix.blocks,
                    &matrix.offsets[first..],
                    i,
                    out,
                    std::array::from_fn(|a| {
                        work[i + a]
                            + k.diagonal[a][a]
                                * ((2.0 / OMEGA - 1.0) * self.y[start + i + a] + (1.0 / OMEGA - 1.0) * out[i + a])
                    }),
                );
                t[1] -= k.diagonal[1][0] * out[i];
                t[2] -= k.diagonal[2][0] * out[i] + k.diagonal[2][1] * out[i + 1];
                let v = k.solve_t(t);
                out[i..i + 3].copy_from_slice(&v);
                k.upper(&matrix.blocks, &matrix.offsets[first..], i, v, work);
            }
        });
    }
}

#[cfg(test)]
mod tests;
