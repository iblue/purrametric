//! Compressed node adjacency. Scalar and elastic assembly use the same
//! slots, with the two factors of hanging-node interpolation already
//! included in each scatter weight.

use super::chunks::Chunks;
use super::incidence::Incidence;
use super::shared::{Scalars, Sums};
use super::{Basis, CORNERS, Cell, Element, Failure, array, positive};
use pm_numerics::{Comparison, EQUILIBRIUM_RESIDUAL, classify, sqrt};
use pm_trace::Member;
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
    /// The pattern of `n` rows. `columns` appends the columns of the rows of a range, in any
    /// order and with repetitions. It is called for separate ranges on several threads.
    ///
    /// # Preconditions
    /// Each row meets its own node. The pattern is symmetric.
    pub(super) fn new(n: usize, columns: impl Fn(Range<usize>, &mut Rows) + Sync) -> Self {
        let threads = super::threads(n);
        let lists = pm_trace::map_parallel(&super::parts(n, threads), threads, |_, range| {
            let mut rows = Rows {
                next: range.start,
                ..Rows::default()
            };
            columns(range.clone(), &mut rows);
            assert_eq!(rows.next, range.end, "one list of columns per row");
            rows
        });
        let mut result = Self {
            rows: Vec::with_capacity(n),
            diagonal: Vec::with_capacity(n),
            columns: Vec::with_capacity(lists.iter().map(|part| part.columns.len()).sum()),
            chunks: Chunks::default(),
        };
        for part in lists {
            let first = result.columns.len();
            let mut start = first;
            for (end, diagonal) in part.ends {
                result.rows.push(start..first + end);
                result.diagonal.push(first + diagonal);
                start = first + end;
            }
            result.columns.extend(part.columns);
        }
        result.chunks = Chunks::new(&result.rows, &result.columns);
        result
    }

    /// Build the union of each incident element's independent columns.
    fn build(basis: &Basis, incidence: &Incidence, cells: &[Cell]) -> Self {
        Self::new(basis.masters.len(), |range, rows| {
            for i in range {
                let mut last = None;
                for &(corner, _) in incidence.of(i) {
                    let e = corner as usize / CORNERS;
                    if last.replace(e) != Some(e) {
                        for node in cells[e].nodes {
                            rows.add(basis.row(node).iter().map(|&(j, _)| j));
                        }
                    }
                }
                rows.finish();
            }
        })
    }

    fn slot(&self, row: usize, column: usize) -> u32 {
        let range = self.rows[row].clone();
        let index = self.columns[range.clone()]
            .binary_search(&column)
            .expect("all independent neighbors occur in the pattern");
        (range.start + index) as u32
    }
}

/// Some consecutive rows of a pattern under construction.
#[derive(Default)]
pub(super) struct Rows {
    /// The row that the next columns belong to.
    next: usize,
    /// The columns of the row under construction.
    open: Vec<usize>,
    columns: Vec<usize>,
    /// The end and the diagonal of each finished row in `columns`.
    ends: Vec<(usize, usize)>,
}

impl Rows {
    /// Add columns to the present row.
    pub(super) fn add(&mut self, columns: impl IntoIterator<Item = usize>) {
        self.open.extend(columns);
    }

    /// End the present row.
    pub(super) fn finish(&mut self) {
        self.open.sort_unstable();
        self.open.dedup();
        let diagonal = self
            .open
            .binary_search(&self.next)
            .expect("each row meets its own node");
        let start = self.columns.len();
        self.columns.append(&mut self.open);
        self.ends.push((self.columns.len(), start + diagonal));
        self.next += 1;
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

/// The slot of each corner pair, by the row and then the column.
type Slots = [[u32; CORNERS]; CORNERS];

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
    shares: Vec<Share>,
    scatter: Vec<Scatter>,
    direct: Vec<Slots>,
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
        incidence: &Incidence,
        cells: &[Cell],
        elements: &[Element],
        walls: &[[f64; CORNERS]],
        radius: f64,
    ) -> Result<Self, Failure> {
        let pattern = Pattern::build(basis, incidence, cells);
        let threads = super::threads(pattern.rows.len());
        let mut result = Self {
            scalar: Vec::new(),
            inverse: Vec::with_capacity(pattern.rows.len()),
            shares: Share::all(&pattern, incidence, threads),
            pattern,
            scatter: Vec::with_capacity(cells.len()),
            direct: Vec::new(),
            hanging: Vec::new(),
        };
        let lists = pm_trace::map_parallel(&super::parts(cells.len(), threads), threads, |_, range| {
            result.scatter(basis, &cells[range.clone()])
        });
        for (scatter, direct, hanging) in lists {
            let (simple, weighted) = (result.direct.len(), result.hanging.len());
            result.scatter.extend(scatter.into_iter().map(|entry| match entry {
                Scatter::Direct(index) => Scatter::Direct(simple + index),
                Scatter::Hanging(range) => Scatter::Hanging(weighted + range.start..weighted + range.end),
            }));
            result.direct.extend(direct);
            result.hanging.extend(hanging);
        }
        result.scalar = super::joined(&result.shares, threads, |share| {
            result.helmholtz(share, basis, (cells, elements, walls), radius)
        });
        for &i in &result.pattern.diagonal {
            let d = f64::from(result.scalar[i]);
            if !positive(d) {
                return Err(Failure::Resolution);
            }
            result.inverse.push((1.0 / d) as f32);
        }
        Ok(result)
    }

    /// The slots of some consecutive elements. The entries of the first list refer to the
    /// other two.
    fn scatter(&self, basis: &Basis, cells: &[Cell]) -> (Vec<Scatter>, Vec<Slots>, Vec<Weighted>) {
        let mut scatter = Vec::with_capacity(cells.len());
        let mut direct = Vec::new();
        let mut hanging = Vec::new();
        for cell in cells {
            let rows = cell.nodes.map(|node| basis.row(node));
            if rows.iter().all(|row| row.len() == 1) {
                scatter.push(Scatter::Direct(direct.len()));
                direct.push(rows.map(|r| rows.map(|c| self.pattern.slot(r[0].0, c[0].0))));
                continue;
            }
            let first = hanging.len();
            for (a, row) in rows.iter().enumerate() {
                for &(r, wr) in *row {
                    for (b, column) in rows.iter().enumerate() {
                        hanging.extend(column.iter().map(|&(c, wc)| Weighted {
                            slot: self.pattern.slot(r, c),
                            row: a as u8,
                            column: b as u8,
                            weight: (wr * wc) as f32,
                        }));
                    }
                }
            }
            scatter.push(Scatter::Hanging(first..hanging.len()));
        }
        (scatter, direct, hanging)
    }

    /// The scalar operator in the slots of one share, added in the order of the elements.
    fn helmholtz(
        &self,
        share: &Share,
        basis: &Basis,
        (cells, elements, walls): (&[Cell], &[Element], &[[f64; CORNERS]]),
        radius: f64,
    ) -> Vec<f32> {
        // The variance of a box of width r is r² / 12.
        let diffusion = radius * radius / 12.0;
        // The outflow through a wall into a half space of air, where the field decays over the
        // length of the filter. A solid half space then has half its density at the wall.
        let outflow = sqrt(diffusion);
        let mut result = vec![0.0_f32; share.slots.len()];
        let mut add = |slot: usize, x: f64| {
            let v = &mut result[slot - share.slots.start];
            *v = (f64::from(*v) + x) as f32;
        };
        for &e in &share.elements {
            let (cell, wall) = (&cells[e as usize], &walls[e as usize]);
            let element = &elements[cell.template];
            let volume = element.volume / CORNERS as f64;
            // The slots in the order of the loops below.
            let slots = |k: usize| match &self.scatter[e as usize] {
                Scatter::Direct(index) => self.direct[*index][k / CORNERS][k % CORNERS],
                Scatter::Hanging(range) => self.hanging[range.start + k].slot,
            };
            let width: usize = cell.nodes.iter().map(|&j| basis.row(j).len()).sum();
            let mut first = 0;
            for (a, &i) in cell.nodes.iter().enumerate() {
                for &(r, wr) in basis.row(i) {
                    if share.rows.contains(&r) {
                        add(self.pattern.diagonal[r], (volume + outflow * wall[a]) * wr);
                        let mut k = first;
                        for (b, &j) in cell.nodes.iter().enumerate() {
                            for &(_, wc) in basis.row(j) {
                                let weight = wr * wc;
                                add(slots(k) as usize, weight * diffusion * element.laplace[a][b]);
                                k += 1;
                            }
                        }
                    }
                    first += width;
                }
            }
        }
        result
    }

    /// The adjoint of the corner mean sends each integrated cell
    /// value equally to its eight corner nodes, then folds hanging rows.
    /// The result does not depend on the number of threads.
    pub(super) fn solve(
        &self,
        incidence: &Incidence,
        integrals: &[f64],
        warm: &mut Arc<[f32]>,
        threads: usize,
    ) -> Result<(), Failure> {
        let n = self.inverse.len();
        if warm.is_empty() {
            *warm = vec![0.0; n].into();
        }
        assert_eq!(warm.len(), n, "one scalar per independent node");
        let work = Filter {
            x: Scalars::new(n),
            b: Scalars::new(n),
            r: Scalars::new(n),
            p: Scalars::new(n),
            q: Scalars::new(n),
            sums: Sums::default(),
        };
        pm_trace::team(threads, |member| {
            work.x.fill(member, |i| [warm[i]]);
            work.b.fill(member, |i| {
                let terms = incidence.of(i).iter();
                let sum = terms.fold(0.0, |sum, &(corner, w)| {
                    sum + w * integrals[corner as usize / CORNERS] / CORNERS as f64
                });
                [sum as f32]
            });
            self.descend(member, &work)
        })?;
        for (i, v) in Arc::make_mut(warm).iter_mut().enumerate() {
            [*v] = work.x.get(i);
        }
        Ok(())
    }

    /// The program of one thread of [`Self::solve`]. It starts at `x` and leaves the solution
    /// there. Jacobi-preconditioned conjugate gradients store fields in single precision and
    /// accumulate the inner products in double precision, in the order of the nodes.
    fn descend(&self, member: &Member<'_>, work: &Filter) -> Result<(), Failure> {
        let Filter { x, b, r, p, q, sums } = work;
        let n = self.inverse.len();
        // Weighted by the inverse diagonal, as the norm of the residual.
        let square = |v: &Scalars<f32>| {
            (0..n).fold(0.0, |sum, i| {
                let [v] = v.get(i).map(f64::from);
                sum + v * v * f64::from(self.inverse[i])
            })
        };
        let product = |a: &Scalars<f32>, b: &Scalars<f32>| {
            (0..n).fold(0.0, |sum, i| {
                let ([a], [b]) = (a.get(i), b.get(i));
                sum + f64::from(a) * f64::from(b)
            })
        };
        let row = |i: usize| {
            self.pattern.rows[i]
                .clone()
                .map(|k| (self.scalar[k], self.pattern.columns[k]))
        };
        r.fill(member, |i| {
            let [b] = b.get(i);
            [row(i).fold(b, |s, (k, j)| s - k * x.get(j)[0])]
        });
        p.fill(member, |i| [r.get(i)[0] * self.inverse[i]]);
        let [mut rz, bb] = sums.of(member, [&|| product(r, p), &|| square(b)]);
        if !bb.is_finite() {
            return Err(Failure::Equilibrium);
        }
        if !positive(bb) {
            x.fill(member, |_| [0.0]);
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
            q.fill(member, |i| [row(i).fold(0.0, |s, (k, j)| s + k * p.get(j)[0])]);
            let [pq] = sums.of(member, [&|| product(q, p)]);
            if !positive(pq) {
                return Err(Failure::Equilibrium);
            }
            let step = (rz / pq) as f32;
            x.fill(member, |i| [x.get(i)[0] + step * p.get(i)[0]]);
            r.fill(member, |i| [r.get(i)[0] - step * q.get(i)[0]]);
            let [next] = sums.of(member, [&|| square(r)]);
            let beta = (next / rz) as f32;
            rz = next;
            p.fill(member, |i| [r.get(i)[0] * self.inverse[i] + beta * p.get(i)[0]]);
        }
        if !(0..n).all(|i| x.get(i)[0].is_finite()) {
            return Err(Failure::Equilibrium);
        }
        Ok(())
    }

    /// Assemble the mixed-precision block operator used by the V-cycle. Each thread adds the
    /// rows of its parts in the order of the elements.
    pub(super) fn stiffness(&self, cells: &[Cell], elements: &[Element], threads: usize) -> Vec<Block> {
        super::joined(&self.shares, threads, |share| self.partial(share, cells, elements))
    }

    /// The blocks in the slots of one share.
    fn partial(&self, share: &Share, cells: &[Cell], elements: &[Element]) -> Vec<Block> {
        let mut result = vec![Block::default(); share.slots.len()];
        for &e in &share.elements {
            let (cell, scatter) = (&cells[e as usize], &self.scatter[e as usize]);
            let k = &elements[cell.template].stiffness.0;
            let scale = cell.scale as f32;
            let mut add = |slot: u32, i: usize, j: usize, s: f32| {
                let Some(entry) = (slot as usize)
                    .checked_sub(share.slots.start)
                    .and_then(|at| result.get_mut(at))
                else {
                    return;
                };
                for r in 0..3 {
                    for c in 0..3 {
                        entry.0[3 * r + c] += k[3 * i + r][3 * j + c] as f32 * s;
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

/// The vectors of a filter solve.
struct Filter {
    x: Scalars<f32>,
    b: Scalars<f32>,
    r: Scalars<f32>,
    p: Scalars<f32>,
    q: Scalars<f32>,
    sums: Sums,
}

/// Consecutive rows of the operator, their slots and the elements that add to them, in ascending order.
#[derive(Clone, Debug)]
struct Share {
    rows: Range<usize>,
    slots: Range<usize>,
    elements: Vec<u32>,
}

impl Share {
    /// Divide the rows for the given number of threads.
    fn all(pattern: &Pattern, incidence: &Incidence, threads: usize) -> Vec<Self> {
        super::parts(pattern.rows.len(), threads)
            .into_iter()
            .map(|rows| {
                let mut elements: Vec<_> = rows
                    .clone()
                    .flat_map(|i| incidence.of(i).iter().map(|&(corner, _)| corner / CORNERS as u32))
                    .collect();
                elements.sort_unstable();
                elements.dedup();
                let start = |row: usize| pattern.rows.get(row).map_or(pattern.columns.len(), |r| r.start);
                Self {
                    slots: start(rows.start)..start(rows.end),
                    rows,
                    elements,
                }
            })
            .collect()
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
