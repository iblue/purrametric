//! The radii of a strip by place ([`super::Strip`]): the smallest radius among the samples whose points lie within a
//! reach of a place, found without visiting every sample.
//!
//! A strip about a long curve has thousands of samples and the subdivision asks for every pair of pieces near it, so a
//! pass over all samples per question dominates the search. The samples are the leaves of a binary tree over their
//! order along the curve; a node keeps the box of the points of its samples and their smallest radius, so that a place
//! skips what lies beyond its reach and takes a node that lies within it as a whole.

use std::cmp::Ordering;

use pm_numerics::{Box3, Vec3, compare_exact, smaller_exact};

/// The most samples a leaf of the tree holds: 8. Fewer make a deeper tree whose nodes cost more than the points they
/// spare; more leave a leaf near a place to be searched point by point.
const LEAF_SAMPLES: usize = 8;

/// A node: the samples `from..to` and, where it is no leaf, the index of its right child (the left one follows it).
#[derive(Clone, Debug)]
struct Node {
    /// The box of the points of the samples of the node.
    bounds: Box3,
    /// The smallest radius of the samples of the node.
    radius: f64,
    from: usize,
    to: usize,
    /// The index of the right child, 0 for a leaf (no node has the root as a child).
    right: usize,
}

/// The tree over the samples of a strip, in pre-order: the root first, the left child directly after its parent.
///
/// Invariant: node 0 covers all samples; a node with a right child covers the samples of its two children, split at the
/// middle; every other node covers at most [`LEAF_SAMPLES`]. Established by [`RadiusTree::new`].
///
/// # Cost
/// About 2 · n / [`LEAF_SAMPLES`] nodes of 80 bytes for n samples; built in O(n).
#[derive(Clone, Debug)]
pub(super) struct RadiusTree {
    nodes: Vec<Node>,
}

impl RadiusTree {
    /// The tree over the points `points` with the radii `radii` of their samples, in the order of the samples.
    ///
    /// # Preconditions
    /// `points` and `radii` are not empty and have the same length; every radius is not NaN.
    pub(super) fn new(points: &[Vec3], radii: &[f64]) -> RadiusTree {
        assert!(
            !points.is_empty() && points.len() == radii.len(),
            "a tree of radii needs a radius per point, got {} points and {} radii",
            points.len(),
            radii.len()
        );
        let mut nodes = Vec::with_capacity(2 * points.len().div_ceil(LEAF_SAMPLES));
        Self::build(&mut nodes, points, radii, 0, points.len());
        RadiusTree { nodes }
    }

    /// Appends the node over the samples `from..to` and its descendants.
    fn build(nodes: &mut Vec<Node>, points: &[Vec3], radii: &[f64], from: usize, to: usize) {
        let index = nodes.len();
        nodes.push(Node {
            bounds: Box3::from_points(points[from..to].iter().copied()),
            radius: radii[from..to].iter().fold(f64::INFINITY, |all, &r| {
                smaller_exact(
                    all,
                    r,
                    "radii of a strip, the smallest of which bounds a node; a tie changes nothing",
                )
            }),
            from,
            to,
            right: 0,
        });
        if to - from > LEAF_SAMPLES {
            let middle = from + (to - from) / 2;
            Self::build(nodes, points, radii, from, middle);
            nodes[index].right = nodes.len();
            Self::build(nodes, points, radii, middle, to);
        }
    }

    /// The smallest of `smallest` and the radii of the samples whose points lie within `reach` of `at`: `points` and
    /// `radii` are those of [`RadiusTree::new`].
    ///
    /// # Cost
    /// O(log n) nodes for a reach that holds few samples; a node whose points all lie within the reach counts as one.
    pub(super) fn smallest_within(
        &self,
        (points, radii): (&[Vec3], &[f64]),
        at: Vec3,
        reach: f64,
        smallest: f64,
    ) -> f64 {
        let mut smallest = smallest;
        self.visit(0, (points, radii), at, reach, &mut smallest);
        smallest
    }

    fn visit(&self, i: usize, (points, radii): (&[Vec3], &[f64]), at: Vec3, reach: f64, smallest: &mut f64) {
        let node = &self.nodes[i];
        // Nothing in the node can narrow what is gathered.
        if compare_exact(
            node.radius,
            *smallest,
            "radii of a strip: a node whose smallest radius is not below the smallest so far narrows nothing",
        ) != Ordering::Less
        {
            return;
        }
        // Beyond the reach: every point of the node lies in the box, so at least as far as the box.
        if compare_exact(
            node.bounds.distance_to(at),
            reach,
            "the distance of a place from the box of a node against the reach: beyond it no point of the node lies \
             within, and a point at it is gathered, which can only narrow the strip",
        ) == Ordering::Greater
        {
            return;
        }
        // Within the reach: the ball about the centre of the box that holds the box lies within it.
        if compare_exact(
            node.bounds.center().dist(at) + node.bounds.diagonal() / 2.0,
            reach,
            "the ball about a node against the reach: a node within it has every point within, and a point at it is \
             gathered, which can only narrow the strip",
        ) != Ordering::Greater
        {
            *smallest = node.radius;
            return;
        }
        if node.right == 0 {
            for k in node.from..node.to {
                if compare_exact(
                    points[k].dist(at),
                    reach,
                    "a distance against the reach of the box, which gathers the radii that bound the strip: one at it \
                     is gathered, which can only narrow the strip",
                ) != Ordering::Greater
                {
                    *smallest = smaller_exact(
                        *smallest,
                        radii[k],
                        "radii of a strip, the smallest of which bounds it; a tie changes nothing",
                    );
                }
            }
            return;
        }
        self.visit(i + 1, (points, radii), at, reach, smallest);
        self.visit(node.right, (points, radii), at, reach, smallest);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A spiral of `n` points with radii that rise and fall, so that every part of it has its own smallest.
    fn spiral(n: usize) -> (Vec<Vec3>, Vec<f64>) {
        let points = (0..n)
            .map(|k| {
                let t = k as f64 * 0.37;
                let (sine, cosine) = pm_numerics::sin_cos(t);
                Vec3::new(cosine * (1.0 + t * 0.05), sine * (1.0 + t * 0.05), t * 0.01)
            })
            .collect();
        let radii = (0..n).map(|k| 0.1 + ((k * 7919) % 101) as f64 * 0.01).collect();
        (points, radii)
    }

    #[test]
    fn the_smallest_radius_within_a_reach_is_that_of_a_pass_over_every_sample() {
        for n in [1, 2, 7, 8, 9, 16, 17, 100, 333] {
            let (points, radii) = spiral(n);
            let tree = RadiusTree::new(&points, &radii);
            for k in 0..40 {
                let at = Vec3::new(
                    f64::from(k % 7) * 0.3 - 1.0,
                    f64::from(k % 5) * 0.4 - 0.8,
                    f64::from(k % 3) * 0.02,
                );
                for reach in [0.0, 0.05, 0.3, 1.0, 5.0] {
                    let general = points
                        .iter()
                        .zip(&radii)
                        .filter(|&(p, _)| p.dist(at) <= reach)
                        .fold(f64::INFINITY, |all, (_, &r)| all.min(r));
                    assert_eq!(
                        tree.smallest_within((&points, &radii), at, reach, f64::INFINITY),
                        general,
                        "{n} samples, a reach of {reach} about {at:?}"
                    );
                    // Gathered onto a smaller radius from before.
                    assert_eq!(
                        tree.smallest_within((&points, &radii), at, reach, 0.15),
                        general.min(0.15)
                    );
                }
            }
        }
    }

    #[test]
    fn a_tree_holds_every_sample_once_in_leaves_of_at_most_the_limit() {
        let (points, radii) = spiral(100);
        let tree = RadiusTree::new(&points, &radii);
        let mut covered = vec![0; points.len()];
        for node in tree.nodes.iter().filter(|n| n.right == 0) {
            assert!(node.to - node.from <= LEAF_SAMPLES);
            for count in &mut covered[node.from..node.to] {
                *count += 1;
            }
        }
        assert!(covered.iter().all(|&c| c == 1));
    }
}
