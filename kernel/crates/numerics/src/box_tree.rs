//! A spatial index over boxes (bounding volume hierarchy), e.g. over the faces of a body.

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
            let finite = [b.min, b.max]
                .iter()
                .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite());
            assert!(
                !b.is_empty() && finite,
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
        self.collect(|b| b.intersects(region))
    }

    /// Indices of all boxes the segment from `a` to `b` touches, ascending.
    ///
    /// # Cost
    /// As [`BoxTree::query`].
    pub fn query_segment(&self, a: Vec3, b: Vec3) -> Vec<usize> {
        self.collect(|bx| bx.intersects_segment(a, b))
    }

    /// Indices of all boxes for which `hit` holds, visiting only nodes whose bounds `hit` holds for, ascending.
    fn collect(&self, hit: impl Fn(&Box3) -> bool) -> Vec<usize> {
        let mut found = Vec::new();
        if self.nodes.is_empty() {
            return found;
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
        found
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
        for region in random_boxes(50) {
            let region = region.expanded(3.0);
            let expected: Vec<usize> = (0..boxes.len()).filter(|&i| boxes[i].intersects(&region)).collect();
            assert_eq!(tree.query(&region), expected);
        }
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
    #[should_panic(expected = "non-empty and finite")]
    fn empty_box_is_a_bug() {
        BoxTree::new(vec![Box3::empty()]);
    }
}
