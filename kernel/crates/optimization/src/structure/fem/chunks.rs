//! Rows that several threads relax in the rounding of a single one. A row of a Gauss–Seidel
//! sweep reads the new values of the coupled rows before it. Chunks of consecutive rows wait
//! for the chunks that hold them, so each row sees the same values as in a sweep over all rows
//! one after the other.

use pm_trace::{Marks, Member};
use std::ops::Range;

/// The chunks of one direction and what each of them waits for.
#[derive(Clone, Debug, Default)]
struct Schedule {
    /// All chunks, each one after those it waits for.
    order: Vec<u32>,
    /// The end of the entries of each chunk in `waits`.
    ends: Vec<usize>,
    waits: Vec<u32>,
}

impl Schedule {
    /// Order the chunks by the earliest time at which enough threads could start them.
    /// `sequence` holds all chunks in the order of a sweep on one thread, `reads` the chunks
    /// that each one reads and `work` the effort for each one.
    fn new(sequence: impl Iterator<Item = usize>, reads: &[Vec<u32>], work: &[usize]) -> Self {
        let mut start = vec![0; reads.len()];
        for chunk in sequence {
            let ready = reads[chunk].iter().map(|&k| start[k as usize] + work[k as usize]);
            start[chunk] = ready.max().unwrap_or(0);
        }
        let mut order: Vec<_> = (0..reads.len() as u32).collect();
        order.sort_by_key(|&chunk| start[chunk as usize]);
        let mut result = Self {
            order,
            ..Self::default()
        };
        for near in reads {
            // A chunk that another one of them waits for is done when that one is.
            let implied = |k: &u32| near.iter().any(|&other| reads[other as usize].contains(k));
            result.waits.extend(near.iter().filter(|k| !implied(k)));
            result.ends.push(result.waits.len());
        }
        result
    }

    fn waits(&self, chunk: usize) -> &[u32] {
        let start = if chunk == 0 { 0 } else { self.ends[chunk - 1] };
        &self.waits[start..self.ends[chunk]]
    }
}

/// A partition of the rows of a symmetric pattern into chunks of consecutive rows.
///
/// Invariant: a chunk waits in each direction, directly or through others, for all chunks
/// that hold a coupled row earlier in that direction. Established by [`Self::new`].
#[derive(Clone, Debug, Default)]
pub(super) struct Chunks {
    /// The end of the rows of each chunk.
    ends: Vec<usize>,
    forward: Schedule,
    backward: Schedule,
}

impl Chunks {
    /// End a chunk before each row that is not coupled to its predecessor. The rows within a
    /// chunk depend on one another and gain nothing from a second thread.
    ///
    /// # Preconditions
    /// The columns of each row ascend. The pattern is symmetric.
    ///
    /// # Cost
    /// One pass over the pattern and a sort of the chunks.
    pub(super) fn new(rows: &[Range<usize>], columns: &[usize]) -> Self {
        let mut of = Vec::with_capacity(rows.len());
        let mut ends: Vec<usize> = Vec::new();
        let mut work: Vec<usize> = Vec::new();
        for (i, row) in rows.iter().enumerate() {
            let coupled = i > 0 && columns[row.clone()].binary_search(&(i - 1)).is_ok();
            if !coupled {
                ends.push(i);
                work.push(0);
            }
            let chunk = ends.len() - 1;
            ends[chunk] = i + 1;
            work[chunk] += row.len();
            of.push(chunk);
        }
        let mut before = vec![Vec::new(); ends.len()];
        let mut after = before.clone();
        for (row, &chunk) in rows.iter().zip(&of) {
            for &j in &columns[row.clone()] {
                match of[j].cmp(&chunk) {
                    std::cmp::Ordering::Less => before[chunk].push(of[j] as u32),
                    std::cmp::Ordering::Equal => {}
                    std::cmp::Ordering::Greater => after[chunk].push(of[j] as u32),
                }
            }
        }
        for near in before.iter_mut().chain(&mut after) {
            near.sort_unstable();
            near.dedup();
        }
        Self {
            forward: Schedule::new(0..ends.len(), &before, &work),
            backward: Schedule::new((0..ends.len()).rev(), &after, &work),
            ends,
        }
    }

    /// Number of chunks.
    pub(super) fn count(&self) -> usize {
        self.ends.len()
    }

    fn rows(&self, chunk: usize) -> Range<usize> {
        let start = if chunk == 0 { 0 } else { self.ends[chunk - 1] };
        start..self.ends[chunk]
    }

    /// One step that runs `work` on every row with the result of ascending rows.
    ///
    /// # Preconditions
    /// `marks` has one mark per chunk. `work` writes only values of its row and reads only
    /// those of coupled rows.
    pub(super) fn ascend(&self, member: &Member<'_>, marks: &Marks, work: impl Fn(usize)) {
        if member.is_alone() {
            return (0..self.ends.last().copied().unwrap_or(0)).for_each(work);
        }
        member.ordered(
            marks,
            &self.forward.order,
            |k| self.forward.waits(k),
            |k| {
                self.rows(k).for_each(&work);
            },
        );
    }

    /// As [`Self::ascend`] with the result of descending rows.
    pub(super) fn descend(&self, member: &Member<'_>, marks: &Marks, work: impl Fn(usize)) {
        if member.is_alone() {
            return (0..self.ends.last().copied().unwrap_or(0)).rev().for_each(work);
        }
        member.ordered(
            marks,
            &self.backward.order,
            |k| self.backward.waits(k),
            |k| {
                self.rows(k).rev().for_each(&work);
            },
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// The couplings of a lattice of `n`³ nodes with all 26 neighbors.
    fn lattice(n: usize) -> (Vec<Range<usize>>, Vec<usize>) {
        let (mut rows, mut columns) = (Vec::new(), Vec::new());
        for i in 0..n * n * n {
            let at = [i % n, i / n % n, i / n / n];
            let start = columns.len();
            columns.extend((0..n * n * n).filter(|j| {
                let other = [j % n, j / n % n, j / n / n];
                at.iter().zip(other).all(|(a, b)| a.abs_diff(b) <= 1)
            }));
            rows.push(start..columns.len());
        }
        (rows, columns)
    }

    #[test]
    fn both_sweeps_have_the_bits_of_a_single_thread() {
        let (rows, columns) = lattice(9);
        let chunks = Chunks::new(&rows, &columns);
        assert_eq!(chunks.count(), 81, "one chunk per line of the lattice");
        let sweep = |participants| {
            let x: Vec<_> = (0..rows.len())
                .map(|i| AtomicU64::new((1.0 / (i + 1) as f64).to_bits()))
                .collect();
            let marks = Marks::new(chunks.count());
            pm_trace::team(participants, |member| {
                let relax = |i: usize| {
                    let sum: f64 = columns[rows[i].clone()]
                        .iter()
                        .map(|&j| f64::from_bits(x[j].load(Ordering::Relaxed)))
                        .sum();
                    x[i].store((0.3 * sum / rows[i].len() as f64 + 0.1).to_bits(), Ordering::Relaxed);
                };
                for _ in 0..20 {
                    chunks.ascend(member, &marks, relax);
                    chunks.descend(member, &marks, relax);
                }
            });
            x.into_iter().map(AtomicU64::into_inner).collect::<Vec<_>>()
        };
        let single = sweep(1);
        for participants in [2, 5, 16] {
            assert_eq!(sweep(participants), single, "{participants}");
        }
    }

    #[test]
    fn uncoupled_rows_wait_for_nothing_and_a_chain_is_one_chunk() {
        let free = Chunks::new(&[0..1, 1..2, 2..3], &[0, 1, 2]);
        assert_eq!(free.count(), 3);
        assert!(free.forward.waits.is_empty() && free.backward.waits.is_empty());
        let chain = Chunks::new(&[0..2, 2..5, 5..7], &[0, 1, 0, 1, 2, 1, 2]);
        assert_eq!((chain.count(), chain.rows(0)), (1, 0..3));
        let marks = Marks::new(0);
        Chunks::new(&[], &[]).ascend(&Member::alone(), &marks, |_| panic!("no rows"));
    }
}
