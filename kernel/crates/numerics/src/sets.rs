//! Disjoint sets (union-find) over the indices 0..n, with the smallest member as the representative of every set and,
//! for whoever needs it, the orientation of every member relative to its representative (e.g. curves lying on each
//! other in the same or the opposite direction). And the union of members whose balls meet, e.g. points that are the
//! same within their tolerances.

use crate::box_tree::BoxTree;
use crate::boxes::Box3;
use crate::vector::Vec3;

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

    /// Unites every two members whose balls meet: member i is the ball with the centre and the radius `ball(i)`, and
    /// two members are united if the distance of their centres is at most the sum of their radii, e.g. points whose
    /// spheres of tolerance meet. Unions made before stay; the sets do not depend on the order of the members, because
    /// the smallest member represents each set. Candidate pairs come from a box tree over the boxes of the balls.
    ///
    /// # Preconditions
    /// Every centre is finite and every radius finite and ≥ 0.
    ///
    /// # Cost
    /// O(n log n) for the tree and its queries plus O(k · α(n)) for the k pairs of overlapping boxes; the balls, the
    /// boxes and the tree, one allocation each, and one per query.
    pub fn unite_touching(&mut self, ball: impl Fn(usize) -> (Vec3, f64)) {
        let balls: Vec<(Vec3, f64)> = (0..self.parent.len()).map(ball).collect();
        let boxes: Vec<Box3> = balls
            .iter()
            .map(|&(center, radius)| Box3::from_point(center).expanded(radius))
            .collect();
        let tree = BoxTree::new(boxes.clone());
        for (i, b) in boxes.iter().enumerate() {
            for j in tree.query(b) {
                let ((a, ra), (c, rc)) = (balls[i], balls[j]);
                if j > i && a.dist(c) <= ra + rc {
                    self.union(i, j);
                }
            }
        }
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
    fn members_whose_balls_meet_are_united() {
        let centers = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(1.5, 0.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(10.0, 2.0, 0.0),
        ];
        let radii = [1.0, 0.5, 0.5, 0.9, 1.5];
        let mut s = DisjointSets::new(centers.len());
        s.unite_touching(|i| (centers[i], radii[i]));
        // 0 and 2 touch exactly (1.5 = 1.0 + 0.5), 2 and 3 do not (1.5 > 0.5 + 0.9), 1 and 4 touch (2 = 0.5 + 1.5).
        assert_eq!((0..5).map(|i| s.find(i)).collect::<Vec<_>>(), vec![0, 1, 0, 3, 1]);
        // Against the general case: every pair by its distance, chained.
        let mut all = DisjointSets::new(centers.len());
        for i in 0..centers.len() {
            for j in 0..i {
                if centers[i].dist(centers[j]) <= radii[i] + radii[j] {
                    all.union(i, j);
                }
            }
        }
        assert_eq!(
            (0..5).map(|i| all.find(i)).collect::<Vec<_>>(),
            (0..5).map(|i| s.find(i)).collect::<Vec<_>>()
        );
    }

    #[test]
    fn uniting_touching_members_keeps_earlier_unions() {
        let mut s = DisjointSets::new(3);
        s.union(0, 2);
        s.unite_touching(|i| (Vec3::new(10.0 * i as f64, 0.0, 0.0), 1.0));
        assert_eq!((0..3).map(|i| s.find(i)).collect::<Vec<_>>(), vec![0, 1, 0]);
        let mut empty = DisjointSets::new(0);
        empty.unite_touching(|_| unreachable!("no members"));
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
