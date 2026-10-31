//! Disjoint sets (union-find) over the indices 0..n, with the smallest member as the representative of every set and,
//! for whoever needs it, the orientation of every member relative to its representative (e.g. curves lying on each
//! other in the same or the opposite direction). And the union of members whose balls meet, e.g. points that are the
//! same within their tolerances.
//!
//! Comparisons with operators: the distance of two balls against the sum of their radii, the definition of the touching
//! by which groups are formed.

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

    /// For every member the index of its set, the sets counted by their smallest member: the set of member 0 is 0, the
    /// next member that is not in a set counted before opens set 1, and so on.
    ///
    /// # Cost
    /// O(n α(n)), one allocation.
    pub fn labels(&mut self) -> Vec<usize> {
        let mut labels: Vec<usize> = Vec::with_capacity(self.parent.len());
        let mut count = 0;
        for i in 0..self.parent.len() {
            let root = self.find(i);
            if root == i {
                labels.push(count);
                count += 1;
            } else {
                // The root is the smallest member, so it was labelled before `i`.
                labels.push(labels[root]);
            }
        }
        labels
    }

    /// The sets: the members of a set ascending, the sets by their smallest member (the order of
    /// [`DisjointSets::labels`]).
    ///
    /// # Cost
    /// O(n α(n)), one allocation per set.
    pub fn groups(&mut self) -> Vec<Vec<usize>> {
        let labels = self.labels();
        let mut groups: Vec<Vec<usize>> = Vec::new();
        for (member, &label) in labels.iter().enumerate() {
            if label == groups.len() {
                groups.push(Vec::new());
            }
            groups[label].push(member);
        }
        groups
    }

    /// [`DisjointSets::groups`] with every member replaced by `items[member]`.
    ///
    /// # Preconditions
    /// One item per member.
    ///
    /// # Cost
    /// As [`DisjointSets::groups`].
    pub fn groups_of<T: Copy>(&mut self, items: &[T]) -> Vec<Vec<T>> {
        assert_eq!(
            items.len(),
            self.parent.len(),
            "groups_of needs one item per member of the sets"
        );
        self.groups()
            .into_iter()
            .map(|group| group.into_iter().map(|member| items[member]).collect())
            .collect()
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
    fn groups_ascend_by_their_smallest_member() {
        let mut s = DisjointSets::new(7);
        s.union(4, 2);
        s.union(6, 4);
        s.union(5, 1);
        assert_eq!(s.groups(), vec![vec![0], vec![1, 5], vec![2, 4, 6], vec![3]]);
        assert_eq!(s.labels(), vec![0, 1, 2, 3, 2, 1, 2]);
        // Against the general case: members grouped by their representative.
        let roots: Vec<usize> = (0..7).map(|i| s.find(i)).collect();
        let by_root: Vec<Vec<usize>> = (0..7)
            .filter(|&i| roots[i] == i)
            .map(|root| (0..7).filter(|&i| roots[i] == root).collect())
            .collect();
        assert_eq!(s.groups(), by_root);
    }

    #[test]
    fn no_members_and_single_members_have_their_own_groups() {
        assert!(DisjointSets::new(0).groups().is_empty());
        assert!(DisjointSets::new(0).labels().is_empty());
        assert_eq!(DisjointSets::new(3).groups(), vec![vec![0], vec![1], vec![2]]);
    }

    #[test]
    fn groups_of_maps_the_members_to_their_items() {
        let mut s = DisjointSets::new(4);
        s.union(3, 1);
        assert_eq!(
            s.groups_of(&['a', 'b', 'c', 'd']),
            vec![vec!['a'], vec!['b', 'd'], vec!['c']]
        );
    }

    #[test]
    #[should_panic(expected = "one item per member")]
    fn groups_of_needs_one_item_per_member() {
        DisjointSets::new(2).groups_of(&[1]);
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
