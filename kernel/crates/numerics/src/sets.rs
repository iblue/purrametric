//! Disjoint sets (union-find) over the indices 0..n, with the smallest member as the representative of every set and,
//! for whoever needs it, the orientation of every member relative to its representative (e.g. curves lying on each
//! other in the same or the opposite direction).

/// Disjoint sets over 0..n.
///
/// Invariants, kept by every method: `parent[i]` ≤ i, so following parents ends at the smallest member of the set;
/// `flipped[i]` tells whether `i` runs against `parent[i]`.
///
/// # Cost
/// 9 bytes per member (an index and a flag), two allocations. `find` and `union` are O(α(n)) amortized by path
/// halving; uniting by the smaller index instead of by size keeps the representative deterministic and costs at
/// most O(log n) per operation for the inputs of the kernel.
#[derive(Clone, Debug)]
pub struct DisjointSets {
    parent: Vec<usize>,
    flipped: Vec<bool>,
}

impl DisjointSets {
    /// `n` sets of one member each.
    pub fn new(n: usize) -> DisjointSets {
        DisjointSets {
            parent: (0..n).collect(),
            flipped: vec![false; n],
        }
    }

    /// The representative of the set of `i`: its smallest member.
    ///
    /// # Preconditions
    /// `i` < n.
    pub fn find(&mut self, i: usize) -> usize {
        self.find_oriented(i).0
    }

    /// The representative of the set of `i` and whether `i` runs against it.
    ///
    /// # Preconditions
    /// `i` < n.
    pub fn find_oriented(&mut self, mut i: usize) -> (usize, bool) {
        let mut flipped = false;
        while self.parent[i] != i {
            let p = self.parent[i];
            // Path halving: `i` skips its parent, its orientation then relative to the grandparent.
            self.flipped[i] ^= self.flipped[p];
            self.parent[i] = self.parent[p];
            flipped ^= self.flipped[i];
            i = self.parent[i];
        }
        (i, flipped)
    }

    /// Joins the sets of `a` and `b`.
    ///
    /// # Preconditions
    /// `a`, `b` < n.
    pub fn union(&mut self, a: usize, b: usize) {
        self.union_oriented(a, b, true);
    }

    /// Joins the sets of `a` and `b`, `b` running in the direction of `a` if `same`. If both are in one set already,
    /// nothing changes, also not their orientation.
    ///
    /// # Preconditions
    /// `a`, `b` < n.
    pub fn union_oriented(&mut self, a: usize, b: usize, same: bool) {
        let ((ra, fa), (rb, fb)) = (self.find_oriented(a), self.find_oriented(b));
        if ra == rb {
            return;
        }
        let (keep, join) = (ra.min(rb), ra.max(rb));
        self.parent[join] = keep;
        self.flipped[join] = fa ^ fb ^ !same;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_smallest_member_represents_its_set() {
        let mut s = DisjointSets::new(6);
        s.union(4, 2);
        s.union(5, 4);
        s.union(1, 3);
        assert_eq!((0..6).map(|i| s.find(i)).collect::<Vec<_>>(), vec![0, 1, 2, 1, 2, 2]);
        s.union(3, 5);
        assert_eq!((0..6).map(|i| s.find(i)).collect::<Vec<_>>(), vec![0, 1, 1, 1, 1, 1]);
    }

    #[test]
    fn orientations_compose_along_the_chain() {
        let mut s = DisjointSets::new(5);
        s.union_oriented(0, 1, false);
        s.union_oriented(1, 2, false);
        s.union_oriented(3, 2, true);
        s.union_oriented(4, 3, false);
        let found: Vec<_> = (0..5).map(|i| s.find_oriented(i)).collect();
        assert_eq!(found, vec![(0, false), (0, true), (0, false), (0, false), (0, true)]);
        // Path halving keeps the orientations.
        assert_eq!((0..5).map(|i| s.find_oriented(i)).collect::<Vec<_>>(), found);
    }

    #[test]
    fn a_union_within_one_set_changes_nothing() {
        let mut s = DisjointSets::new(2);
        s.union_oriented(0, 1, false);
        s.union_oriented(1, 0, true);
        assert_eq!(s.find_oriented(1), (0, true));
    }

    #[test]
    fn union_is_the_oriented_union_in_the_same_direction() {
        let (mut plain, mut oriented) = (DisjointSets::new(4), DisjointSets::new(4));
        for (a, b) in [(3, 1), (2, 3), (0, 2)] {
            plain.union(a, b);
            oriented.union_oriented(a, b, true);
        }
        for i in 0..4 {
            assert_eq!(oriented.find_oriented(i), (plain.find(i), false));
        }
    }
}
