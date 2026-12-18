//! A spatial index over boxes (bounding volume hierarchy), e.g. over the faces of a body.
//!
//! Comparisons with operators: the extents of a box for the axis of a split and total orders of keys. Conservative
//! boxes decide only what to visit, and the order of equal keys is fixed by the index.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use crate::boxes::Box3;
use crate::vector::Vec3;

/// Most boxes in a leaf of a [`BoxTree`]. Testing a box in a leaf directly costs about as much as visiting a node;
/// larger leaves save nodes but test more boxes in vain. A common value, to be measured on real bodies.
pub const BOX_TREE_LEAF: usize = 4;

/// Capacity of the stack of pending nodes during a query. Every split halves the boxes of a node, so the depth of a
/// tree over at most 2³² boxes is at most 32, and a depth-first walk keeps at most one pending sibling per level plus
/// the node it is on.
const QUERY_STACK: usize = u32::BITS as usize + 1;

/// A node: its bounds and either a range of `order` (a leaf) or two children.
#[derive(Clone, Debug)]
struct Node {
    bounds: Box3,
    kind: NodeKind,
}

#[derive(Clone, Copy, Debug)]
enum NodeKind {
    Leaf { start: u32, count: u32 },
    Inner { left: u32, right: u32 },
}

/// A spatial index over boxes. Deterministic: the structure depends only on the boxes and their order, and every query
/// returns indices in ascending order, independent of the path through the tree.
///
/// Invariant: the bounds of every node contain the boxes below it; every index of the input appears in exactly one
/// leaf. Established by [`BoxTree::new`]; the tree is immutable afterwards.
///
/// # Cost
/// For n boxes: the boxes (48 bytes each), one `u32` per box for the order of the leaves, and about 2n /
/// [`BOX_TREE_LEAF`] nodes of 64 bytes. Three allocations.
#[derive(Clone, Debug)]
pub struct BoxTree {
    boxes: Vec<Box3>,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

impl BoxTree {
    /// Builds the index. Splits recursively along the longest axis of the hull (x before y before z on ties) at the
    /// median of the centres, centres equal on that axis ordered by index, until a node has at most [`BOX_TREE_LEAF`]
    /// boxes.
    ///
    /// # Preconditions
    /// Every box is non-empty and finite; at most `u32::MAX` boxes.
    ///
    /// # Cost
    /// O(n log n) time.
    pub fn new(boxes: Vec<Box3>) -> BoxTree {
        let count = u32::try_from(boxes.len()).unwrap_or_else(|_| panic!("a box tree indexes at most u32::MAX boxes"));
        for (i, b) in boxes.iter().enumerate() {
            assert!(
                !b.is_empty() && b.is_finite(),
                "box {i} of a box tree must be non-empty and finite, got {b:?}"
            );
        }
        let centers: Vec<Vec3> = boxes.iter().map(Box3::center).collect();
        let mut tree = BoxTree {
            order: (0..count).collect(),
            nodes: Vec::new(),
            boxes,
        };
        if count > 0 {
            tree.build(&centers, 0, count);
        }
        tree
    }

    /// Builds the node over `order[start..start + count]` and returns its index.
    fn build(&mut self, centers: &[Vec3], start: u32, count: u32) -> u32 {
        let range = start as usize..(start + count) as usize;
        let bounds = self.order[range.clone()]
            .iter()
            .fold(Box3::empty(), |b, &i| b.union(&self.boxes[i as usize]));
        let index = self.nodes.len() as u32;
        self.nodes.push(Node {
            bounds,
            kind: NodeKind::Leaf { start, count },
        });
        if count as usize <= BOX_TREE_LEAF {
            return index;
        }
        let extent = bounds.max - bounds.min;
        let axis = if extent.x >= extent.y && extent.x >= extent.z {
            0
        } else if extent.y >= extent.z {
            1
        } else {
            2
        };
        let half = count / 2;
        self.order[range].select_nth_unstable_by(half as usize, |&a, &b| {
            let (ca, cb) = (centers[a as usize].component(axis), centers[b as usize].component(axis));
            ca.total_cmp(&cb).then(a.cmp(&b))
        });
        let left = self.build(centers, start, half);
        let right = self.build(centers, start + half, count - half);
        self.nodes[index as usize].kind = NodeKind::Inner { left, right };
        index
    }

    /// The number of boxes.
    pub fn len(&self) -> usize {
        self.boxes.len()
    }

    /// True if the tree has no boxes.
    pub fn is_empty(&self) -> bool {
        self.boxes.is_empty()
    }

    /// Indices of all boxes that intersect `region` (boundaries included), ascending.
    ///
    /// # Cost
    /// O(log n + k log k) for k hits; one allocation for the result.
    pub fn query(&self, region: &Box3) -> Vec<usize> {
        let mut found = Vec::new();
        self.query_into(region, &mut found);
        found
    }

    /// Replace `found` by the ascending indices of all boxes that
    /// intersect `region`, including contacts at the boundary.
    ///
    /// # Preconditions
    /// As for [`Self::query`].
    ///
    /// # Cost
    /// As for [`Self::query`], reusing the result buffer across searches.
    /// No allocation once its capacity covers all hits.
    ///
    /// # Examples
    /// ```
    /// # use pm_numerics::{Box3, BoxTree, Vec3};
    /// let bounds = Box3::from_points([Vec3::ZERO, Vec3::X]);
    /// let tree = BoxTree::new(vec![bounds]);
    /// let mut hits = vec![1];
    /// tree.query_into(&bounds, &mut hits);
    /// assert_eq!(hits, [0]);
    /// ```
    pub fn query_into(&self, region: &Box3, found: &mut Vec<usize>) {
        self.collect(|b| b.intersects(region), found);
    }

    /// Indices of all boxes the segment from `a` to `b` touches, ascending.
    ///
    /// # Cost
    /// As [`BoxTree::query`].
    pub fn query_segment(&self, a: Vec3, b: Vec3) -> Vec<usize> {
        let mut found = Vec::new();
        self.collect(|bx| bx.intersects_segment(a, b), &mut found);
        found
    }

    /// The box with this index in the input, e.g. to stop a search over [`BoxTree::nearest_first`] once the next box
    /// lies too far.
    ///
    /// # Preconditions
    /// `index` is below the number of boxes.
    ///
    /// # Cost
    /// O(1).
    pub fn bounds_of(&self, index: usize) -> &Box3 {
        &self.boxes[index]
    }

    /// Visits the boxes within a reach of `p` that shrinks as the visits find nearer answers: every box whose distance
    /// from `p` ([`Box3::distance_to`]) is at most the current reach, which starts at `reach` and is what the last
    /// visit returned. A depth-first walk that enters the nearer child of a node first (the left one on equal
    /// distances) and leaves out every node beyond the current reach, so that a search for the nearest of something
    /// held by the boxes finds a near answer early and visits few boxes after it. Each box is visited at most once;
    /// which boxes are visited depends on the answers, the order on the tree alone.
    ///
    /// # Preconditions
    /// `reach` is not NaN; `visit` returns no NaN.
    ///
    /// # Cost
    /// O(log n) per box visited while the boxes within the reach lie in few leaves; no allocation.
    pub fn visit_near(&self, p: Vec3, reach: f64, mut visit: impl FnMut(usize) -> f64) {
        assert!(!reach.is_nan(), "the reach of a walk is a number");
        if self.nodes.is_empty() {
            return;
        }
        let mut reach = reach;
        let mut stack = [0u32; QUERY_STACK];
        let mut pending = 1;
        while pending > 0 {
            pending -= 1;
            let node = &self.nodes[stack[pending] as usize];
            if node.bounds.distance_to(p) > reach {
                continue;
            }
            match node.kind {
                NodeKind::Leaf { start, count } => {
                    for &i in &self.order[start as usize..(start + count) as usize] {
                        if self.boxes[i as usize].distance_to(p) <= reach {
                            reach = visit(i as usize);
                            assert!(!reach.is_nan(), "the reach of a walk is a number");
                        }
                    }
                }
                NodeKind::Inner { left, right } => {
                    let near = |n: u32| self.nodes[n as usize].bounds.distance_to(p);
                    // The nearer child last on the stack, entered first; the left one on a tie.
                    let (first, second) = if near(right) < near(left) {
                        (right, left)
                    } else {
                        (left, right)
                    };
                    stack[pending] = second;
                    stack[pending + 1] = first;
                    pending += 2;
                }
            }
        }
    }

    /// The indices of all boxes in the order of their distance from `p` ([`Box3::distance_to`]), on equal distances
    /// ascending, produced lazily: a best-first walk that opens a node only when no box waits that is nearer than
    /// it. A search that stops at the first box that answers (e.g. the face nearest to a point that decides whether
    /// it lies in a body) opens only the nodes on the way to it.
    ///
    /// # Cost
    /// O(log n) per box taken while the nearest boxes lie in few leaves, at worst O(n log n) for all; one allocation
    /// for the queue of the walk.
    pub fn nearest_first(&self, p: Vec3) -> NearestFirst<'_> {
        let mut queue = BinaryHeap::new();
        if let Some(root) = self.nodes.first() {
            queue.push(Reverse(Pending {
                distance: root.bounds.distance_to(p),
                item: Item::Node(0),
            }));
        }
        NearestFirst { tree: self, p, queue }
    }

    /// Indices of all boxes for which `hit` holds, visiting only nodes whose bounds `hit` holds for, ascending.
    fn collect(&self, hit: impl Fn(&Box3) -> bool, found: &mut Vec<usize>) {
        found.clear();
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = [0u32; QUERY_STACK];
        let mut pending = 1;
        while pending > 0 {
            pending -= 1;
            let node = &self.nodes[stack[pending] as usize];
            if !hit(&node.bounds) {
                continue;
            }
            match node.kind {
                NodeKind::Leaf { start, count } => {
                    for &i in &self.order[start as usize..(start + count) as usize] {
                        if hit(&self.boxes[i as usize]) {
                            found.push(i as usize);
                        }
                    }
                }
                NodeKind::Inner { left, right } => {
                    stack[pending] = right;
                    stack[pending + 1] = left;
                    pending += 2;
                }
            }
        }
        found.sort_unstable();
    }
}

/// The iterator of [`BoxTree::nearest_first`].
///
/// Invariant: the queue holds the nodes not yet opened and the boxes of opened leaves not yet given out, each with
/// its distance from `p`; every box is given out at most once. Established by [`BoxTree::nearest_first`].
pub struct NearestFirst<'t> {
    tree: &'t BoxTree,
    p: Vec3,
    queue: BinaryHeap<Reverse<Pending>>,
}

/// A node or a box waiting in the walk of [`NearestFirst`], with its distance.
#[derive(Clone, Copy, Debug)]
struct Pending {
    distance: f64,
    item: Item,
}

/// What waits: a node to open (its index), or a box to give out (its index in the input).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Item {
    /// Before every box, so that a node at the distance of a box is opened first and boxes of equal distance come
    /// out by index.
    Node(u32),
    Box(u32),
}

impl PartialEq for Pending {
    fn eq(&self, other: &Pending) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for Pending {}

impl PartialOrd for Pending {
    fn partial_cmp(&self, other: &Pending) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Pending {
    fn cmp(&self, other: &Pending) -> Ordering {
        self.distance
            .total_cmp(&other.distance)
            .then(self.item.cmp(&other.item))
    }
}

impl Iterator for NearestFirst<'_> {
    type Item = usize;

    fn next(&mut self) -> Option<usize> {
        let tree = self.tree;
        while let Some(Reverse(pending)) = self.queue.pop() {
            match pending.item {
                Item::Box(i) => return Some(i as usize),
                Item::Node(n) => match tree.nodes[n as usize].kind {
                    NodeKind::Leaf { start, count } => {
                        for &i in &tree.order[start as usize..(start + count) as usize] {
                            self.queue.push(Reverse(Pending {
                                distance: tree.boxes[i as usize].distance_to(self.p),
                                item: Item::Box(i),
                            }));
                        }
                    }
                    NodeKind::Inner { left, right } => {
                        for child in [left, right] {
                            self.queue.push(Reverse(Pending {
                                distance: tree.nodes[child as usize].bounds.distance_to(self.p),
                                item: Item::Node(child),
                            }));
                        }
                    }
                },
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A deterministic pseudo-random sequence in [0, 1) (a linear congruential generator), for test data.
    fn sequence(n: usize) -> Vec<f64> {
        const MULTIPLIER: u64 = 6364136223846793005;
        const INCREMENT: u64 = 1442695040888963407;
        const FRACTION_BITS: u32 = 53;
        let mut state: u64 = 1;
        (0..n)
            .map(|_| {
                state = state.wrapping_mul(MULTIPLIER).wrapping_add(INCREMENT);
                (state >> (u64::BITS - FRACTION_BITS)) as f64 / (1u64 << FRACTION_BITS) as f64
            })
            .collect()
    }

    fn random_boxes(n: usize) -> Vec<Box3> {
        let r = sequence(6 * n);
        (0..n)
            .map(|i| {
                let p = Vec3::new(r[6 * i], r[6 * i + 1], r[6 * i + 2]) * 100.0;
                let s = Vec3::new(r[6 * i + 3], r[6 * i + 4], r[6 * i + 5]) * 5.0;
                Box3::new(p, p + s)
            })
            .collect()
    }

    #[test]
    fn query_matches_the_brute_force() {
        let boxes = random_boxes(500);
        let tree = BoxTree::new(boxes.clone());
        let mut hits = Vec::with_capacity(boxes.len());
        let storage = hits.as_ptr();
        for region in random_boxes(50) {
            let region = region.expanded(3.0);
            let expected: Vec<usize> = (0..boxes.len()).filter(|&i| boxes[i].intersects(&region)).collect();
            assert_eq!(tree.query(&region), expected);
            tree.query_into(&region, &mut hits);
            assert_eq!(hits, expected);
            assert_eq!(hits.as_ptr(), storage);
        }
        hits.push(0);
        BoxTree::new(Vec::new()).query_into(&boxes[0], &mut hits);
        assert!(hits.is_empty());
    }

    #[test]
    fn query_segment_matches_the_brute_force() {
        let boxes = random_boxes(300);
        let tree = BoxTree::new(boxes.clone());
        let ends = random_boxes(40);
        for pair in ends.chunks(2) {
            let (a, b) = (pair[0].min, pair[1].max);
            let expected: Vec<usize> = (0..boxes.len())
                .filter(|&i| boxes[i].intersects_segment(a, b))
                .collect();
            assert_eq!(tree.query_segment(a, b), expected);
        }
    }

    #[test]
    fn nearest_first_matches_sorting_by_distance_and_index() {
        let boxes = random_boxes(500);
        let tree = BoxTree::new(boxes.clone());
        for q in random_boxes(30) {
            let p = q.min * 1.2 - Vec3::new(10.0, 10.0, 10.0);
            let mut expected: Vec<usize> = (0..boxes.len()).collect();
            expected.sort_by(|&a, &b| {
                boxes[a]
                    .distance_to(p)
                    .total_cmp(&boxes[b].distance_to(p))
                    .then(a.cmp(&b))
            });
            assert_eq!(tree.nearest_first(p).collect::<Vec<_>>(), expected);
        }
        // Equal distances (a point inside many boxes) come out by index.
        let same = BoxTree::new(vec![Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)); 20]);
        let inside = Vec3::new(0.5, 0.5, 0.5);
        assert_eq!(
            same.nearest_first(inside).collect::<Vec<_>>(),
            (0..20).collect::<Vec<_>>()
        );
        assert_eq!(BoxTree::new(Vec::new()).nearest_first(inside).next(), None);
    }

    #[test]
    fn a_walk_with_a_shrinking_reach_finds_the_nearest_box_and_visits_every_box_within_a_fixed_reach() {
        // The special case against the general one: the nearest box of a walk that shrinks its reach to the nearest
        // distance found against the first of the best-first walk; a walk with a fixed reach against the query.
        let boxes = random_boxes(500);
        let tree = BoxTree::new(boxes.clone());
        for q in random_boxes(30) {
            let p = q.min * 1.2 - Vec3::new(10.0, 10.0, 10.0);
            let mut nearest = f64::INFINITY;
            let mut visits = 0;
            tree.visit_near(p, f64::INFINITY, |k| {
                visits += 1;
                nearest = nearest.min(boxes[k].distance_to(p));
                nearest
            });
            let first = tree.nearest_first(p).next().expect("boxes");
            assert_eq!(nearest, boxes[first].distance_to(p));
            assert!(visits < boxes.len() / 4, "{visits} visits");
            let reach = 20.0;
            let mut seen = Vec::new();
            tree.visit_near(p, reach, |k| {
                seen.push(k);
                reach
            });
            seen.sort_unstable();
            let expected: Vec<usize> = (0..boxes.len()).filter(|&i| boxes[i].distance_to(p) <= reach).collect();
            assert_eq!(seen, expected);
        }
        BoxTree::new(Vec::new()).visit_near(Vec3::ZERO, 1.0, |_| panic!("no box to visit"));
    }

    #[test]
    fn equal_centres_split_by_index() {
        let boxes = vec![Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)); 20];
        let tree = BoxTree::new(boxes);
        assert_eq!(
            tree.query(&Box3::from_point(Vec3::new(0.5, 0.5, 0.5))),
            (0..20).collect::<Vec<_>>()
        );
    }

    #[test]
    fn empty_tree_finds_nothing() {
        let tree = BoxTree::new(Vec::new());
        assert!(tree.is_empty());
        assert!(tree.query(&Box3::from_point(Vec3::ZERO)).is_empty());
        assert!(tree.query_segment(Vec3::ZERO, Vec3::X).is_empty());
    }

    #[test]
    fn small_trees_are_one_leaf() {
        let tree = BoxTree::new(random_boxes(BOX_TREE_LEAF));
        assert_eq!(tree.nodes.len(), 1);
        assert_eq!(tree.len(), BOX_TREE_LEAF);
    }

    #[test]
    fn a_box_is_found_by_its_index_in_the_input() {
        let boxes = random_boxes(40);
        let tree = BoxTree::new(boxes.clone());
        for (i, b) in boxes.iter().enumerate() {
            assert_eq!(tree.bounds_of(i), b);
        }
    }

    #[test]
    #[should_panic(expected = "non-empty and finite")]
    fn empty_box_is_a_bug() {
        BoxTree::new(vec![Box3::empty()]);
    }
}
