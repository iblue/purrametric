//! Vectors with one entry per node that all members of a team read and write. Within a step
//! no two of them write the same entry and none reads what another one writes, so plain
//! loads and stores suffice.

use pm_trace::Member;
use std::array;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

/// Entries that a member takes at a time in a pass over a vector. A copy of them takes about a
/// microsecond.
const PART: usize = 1024;

/// A number with a cell that threads share.
pub(crate) trait Real: Copy + Default {
    type Cell: Default + Send + Sync;

    fn load(cell: &Self::Cell) -> Self;

    fn store(self, cell: &Self::Cell);
}

impl Real for f32 {
    type Cell = AtomicU32;

    #[inline]
    fn load(cell: &AtomicU32) -> f32 {
        f32::from_bits(cell.load(Ordering::Relaxed))
    }

    #[inline]
    fn store(self, cell: &AtomicU32) {
        cell.store(self.to_bits(), Ordering::Relaxed);
    }
}

impl Real for f64 {
    type Cell = AtomicU64;

    #[inline]
    fn load(cell: &AtomicU64) -> f64 {
        f64::from_bits(cell.load(Ordering::Relaxed))
    }

    #[inline]
    fn store(self, cell: &AtomicU64) {
        cell.store(self.to_bits(), Ordering::Relaxed);
    }
}

/// One entry of `N` components per node, zero at first.
pub(crate) struct Shared<T: Real, const N: usize>(Vec<[T::Cell; N]>);

/// A displacement or a force per node.
pub(crate) type Triples<T> = Shared<T, 3>;
/// A number per node.
pub(crate) type Scalars<T> = Shared<T, 1>;

impl<T: Real, const N: usize> Shared<T, N> {
    pub(crate) fn new(nodes: usize) -> Self {
        Self((0..nodes).map(|_| array::from_fn(|_| T::Cell::default())).collect())
    }

    pub(crate) fn len(&self) -> usize {
        self.0.len()
    }

    #[inline]
    pub(crate) fn get(&self, i: usize) -> [T; N] {
        let cells = &self.0[i];
        array::from_fn(|a| T::load(&cells[a]))
    }

    #[inline]
    pub(crate) fn set(&self, i: usize, value: [T; N]) {
        for (cell, v) in self.0[i].iter().zip(value) {
            v.store(cell);
        }
    }

    /// One step that sets every entry to the value at its index.
    pub(crate) fn fill(&self, member: &Member<'_>, value: impl Fn(usize) -> [T; N]) {
        member.each(self.len(), PART, |range| {
            for i in range {
                self.set(i, value(i));
            }
        });
    }
}

/// The scalar product of two vectors, added in the order of the components.
pub(crate) fn dot(a: &Triples<f64>, b: &Triples<f64>) -> f64 {
    (0..a.len())
        .flat_map(|i| {
            let (a, b) = (a.get(i), b.get(i));
            array::from_fn::<_, 3, _>(|k| a[k] * b[k])
        })
        .sum()
}

/// Up to two sums at a time, equal on every member. One member adds each of them, so the
/// rounding is that of a single thread.
#[derive(Default)]
pub(crate) struct Sums([AtomicU64; 2]);

impl Sums {
    /// Steps that compute each term on one member.
    pub(crate) fn of<const N: usize>(&self, member: &Member<'_>, terms: [&dyn Fn() -> f64; N]) -> [f64; N] {
        const { assert!(N <= 2, "one cell per sum") };
        member.each(N, 1, |range| {
            for k in range {
                terms[k]().store(&self.0[k]);
            }
        });
        let result = array::from_fn(|k| f64::load(&self.0[k]));
        // All members have read the sums before one of them can write the next ones.
        member.each(0, 1, |_| {});
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scalar_products_have_the_bits_of_a_plain_sum_on_any_number_of_threads() {
        let n = 3 * PART + 17;
        let first = |i: usize| [1.0 / (i + 1) as f64, 0.1, i as f64];
        let second = |i: usize| [1.0, -0.3 * i as f64, 1.0e-3];
        let flat = |f: &dyn Fn(usize) -> [f64; 3]| (0..n).flat_map(f).collect::<Vec<_>>();
        let plain = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>().to_bits();
        let (x, y) = (flat(&first), flat(&second));
        for participants in [1, 2, 5, 16] {
            let (a, b, sums) = (Triples::new(n), Triples::new(n), Sums::default());
            let [ab, bb] = pm_trace::team(participants, |member| {
                a.fill(member, first);
                b.fill(member, second);
                sums.of(member, [&|| dot(&a, &b), &|| dot(&b, &b)])
            });
            assert_eq!([ab.to_bits(), bb.to_bits()], [plain(&x, &y), plain(&y, &y)]);
        }
    }

    #[test]
    fn a_triple_keeps_its_bits_in_both_precisions() {
        let (single, double) = (Triples::new(2), Triples::new(2));
        single.set(1, [0.1f32, -0.0, f32::MIN_POSITIVE]);
        double.set(1, [0.1f64, -0.0, f64::MAX]);
        assert_eq!(
            single.get(1).map(f32::to_bits),
            [0.1f32, -0.0, f32::MIN_POSITIVE].map(f32::to_bits)
        );
        assert_eq!(
            double.get(1).map(f64::to_bits),
            [0.1f64, -0.0, f64::MAX].map(f64::to_bits)
        );
        assert_eq!((single.get(0), double.len()), ([0.0; 3], 2));
    }
}
