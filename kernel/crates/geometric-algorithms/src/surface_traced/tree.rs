//! The bounding volume hierarchy of the general way of the search for start points (see the parent module): per
//! surface a tree over its parameter range, whose nodes are pieces of it, each enclosed once, after Li et al. (2026).
//! The search walks pairs of nodes of both trees; a node lies in many pairs (one per node of the other surface it is
//! paired with), and its enclosures are computed when it is first visited and kept with it.

use std::cell::OnceCell;
use std::cmp::Ordering;

use pm_geometry::{NormalCone, Surface, SurfaceEval};
use pm_numerics::{Box2, Box3, OrientedBox, Vec2, compare_exact};

use crate::surface_distance::OntoSurface;

/// The ratio of the lengths in space of the sides of a node beyond which it is halved across its longer direction
/// only instead of quartered: two. The quarters of a node whose sides are within twice of each other are so again,
/// and halving one that is longer brings it towards that range; a pure quadtree over a long, narrow piece (a blend,
/// long along its spine and a few millimetres across) would quarter the narrow direction down with the long one and
/// make as many more nodes as the ratio. Depends on nothing else.
const SPLIT_ASPECT: f64 = 2.0;

/// What is known of the image of a node, its enclosures: computed once per node ([`Tree::bounds`]).
///
/// Invariant: every enclosure surely contains what it encloses over the piece of its node: the box and the oriented
/// box its image, the cone its normals, the bounds the lengths of its first derivatives. Established by
/// [`NodeBounds::of`], from the enclosures of the surface itself.
///
/// # Cost
/// About 250 bytes per node.
#[derive(Clone, Copy, Debug)]
pub(super) struct NodeBounds {
    /// The axis-aligned box of the image ([`SurfaceEval::bounding_box`]).
    pub(super) space: Box3,
    /// The oriented box of the image ([`SurfaceEval::oriented_box`]).
    pub(super) oriented: OrientedBox,
    /// The cone of the normals ([`SurfaceEval::normal_cone`]).
    pub(super) cone: NormalCone,
    /// Bounds of |S_u| and |S_v| ([`SurfaceEval::derivative_bounds`]), empty where the surface proves none; their
    /// length is the Lipschitz constant of the piece ([`SurfaceEval::lipschitz`]). They choose how the node is split
    /// ([`Tree::children`]).
    pub(super) derivatives: Option<Vec2>,
}

impl NodeBounds {
    /// The enclosures of `surface` over `piece`: the one place where a node is enclosed, so that their source can
    /// change for all of them at once (e.g. an approximation of the piece with certified bounds instead of the exact
    /// surface).
    ///
    /// # Preconditions
    /// `piece` is finite, not empty and lies in the domain of `surface`.
    ///
    /// # Cost
    /// The box, the oriented box (four evaluations and the extents along three directions), the cone and the
    /// derivative bounds of the surface over the piece: for a NURBS or a blend surface a few passes over the patches
    /// of the spans the piece covers.
    fn of(surface: &Surface, piece: Box2) -> NodeBounds {
        NodeBounds {
            space: surface.bounding_box(piece),
            oriented: surface.oriented_box(piece),
            cone: surface.normal_cone(piece),
            derivatives: surface.derivative_bounds(piece),
        }
    }
}

/// A node of a [`Tree`]: a piece of the parameter range of its surface, its enclosures once it was visited, and its
/// children once it was split. What the search knows of a piece lives here, made on demand.
///
/// Invariant: `children` is empty or the indices of two or four nodes whose pieces split `piece` without overlap
/// ([`Tree::children`]); `bounds` is empty or the enclosures of the surface over `piece`. Established by [`Tree`].
struct Node {
    piece: Box2,
    bounds: OnceCell<NodeBounds>,
    children: Option<(usize, usize)>,
}

impl Node {
    /// The node of `piece`, nothing known of it yet.
    fn new(piece: Box2) -> Node {
        Node {
            piece,
            bounds: OnceCell::new(),
            children: None,
        }
    }
}

/// The tree of one surface over its parameter range: its root is the whole range, and every node is split into its
/// quarters, or its halves across the longer direction where it is long and narrow ([`SPLIT_ASPECT`]), when the search
/// first asks for its children. Nodes are kept in one list and named by their index.
///
/// # Cost
/// Per node its piece, its enclosures once visited and the indices of its children: about 300 bytes; no node is
/// enclosed twice. Once per tree the prepared projection.
pub(super) struct Tree<'s> {
    surface: &'s Surface,
    nodes: Vec<Node>,
    /// The surface over the range of the root prepared for projections, made on first use ([`Tree::projection`]).
    onto: OnceCell<OntoSurface<'s>>,
}

impl<'s> Tree<'s> {
    /// The index of the root of every tree.
    pub(super) const ROOT: usize = 0;

    /// The tree of `surface` over `range`, only its root yet.
    ///
    /// # Preconditions
    /// `range` is finite, not empty and lies in the domain of `surface`.
    pub(super) fn new(surface: &'s Surface, range: Box2) -> Tree<'s> {
        assert!(
            range.is_finite() && !range.is_empty(),
            "a tree of the pieces of a surface needs a finite range, got {range:?}"
        );
        Tree {
            surface,
            nodes: vec![Node::new(range)],
            onto: OnceCell::new(),
        }
    }

    /// The piece of the node `i`.
    pub(super) fn piece(&self, i: usize) -> Box2 {
        self.nodes[i].piece
    }

    /// The enclosures of the node `i`, computed on the first call ([`NodeBounds::of`]).
    ///
    /// # Cost
    /// Those of [`NodeBounds::of`] once per node, then O(1).
    pub(super) fn bounds(&self, i: usize) -> &NodeBounds {
        let node = &self.nodes[i];
        node.bounds.get_or_init(|| NodeBounds::of(self.surface, node.piece))
    }

    /// The surface over the range of the root prepared for projections ([`OntoSurface`]), made on the first call:
    /// the rims of the other surface intersected with pieces of this one measure their distance from it, and share
    /// the points of the general projection evaluated for any of them.
    ///
    /// # Cost
    /// The preparation once per tree (for a NURBS, a sweep or a loft surface the spans and a box per span area), then
    /// O(1).
    pub(super) fn projection(&self) -> &OntoSurface<'s> {
        self.onto
            .get_or_init(|| OntoSurface::new(self.surface, self.nodes[Tree::ROOT].piece))
    }

    /// The indices of the children of the node `i`, made on the first call: its quarters, first along u, unless the
    /// length of one side in space exceeds [`SPLIT_ASPECT`] times that of the other, then its halves across the
    /// longer one. The lengths are bounds of the extents of the image along each direction, |S_u| · Δu and |S_v| · Δv
    /// with the derivative bounds of the node, or with the first derivatives at the middle of the piece where those
    /// bounds are not finite.
    ///
    /// # Cost
    /// The derivative bounds of the node (see [`Tree::bounds`]), on the first call an allocation for the children.
    pub(super) fn children(&mut self, i: usize) -> std::ops::Range<usize> {
        if let Some((first, count)) = self.nodes[i].children {
            return first..first + count;
        }
        let piece = self.nodes[i].piece;
        let size = piece.max - piece.min;
        let rates = match self.bounds(i).derivatives {
            Some(b) if b.is_finite() => b,
            _ => {
                let m = piece.center();
                let d = self.surface.derivatives(m.x, m.y, 1);
                Vec2::new(d.at(1, 0).length(), d.at(0, 1).length())
            }
        };
        let (lu, lv) = (rates.x * size.x, rates.y * size.y);
        let longer = |a: f64, b: f64| {
            compare_exact(
                a,
                SPLIT_ASPECT * b,
                "bounds of the lengths of the sides of a node against the ratio at which it is halved, a bound of the \
                 shape of the pieces: the bound is the decision",
            ) == Ordering::Greater
        };
        let pieces: Vec<Box2> = if longer(lu, lv) {
            let (x, y) = piece.split(0, piece.center().x);
            vec![x, y]
        } else if longer(lv, lu) {
            let (x, y) = piece.split(1, piece.center().y);
            vec![x, y]
        } else {
            piece.quarters().to_vec()
        };
        let first = self.nodes.len();
        self.nodes.extend(pieces.into_iter().map(Node::new));
        let count = self.nodes.len() - first;
        self.nodes[i].children = Some((first, count));
        first..first + count
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Frame, KnotVector, NurbsSurface, Plane};
    use pm_numerics::Vec3;

    use super::*;

    fn plane() -> Surface {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ))
    }

    #[test]
    fn a_node_is_quartered_where_its_sides_are_alike_and_halved_where_one_is_much_longer() {
        let s = plane();
        let mut square = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 3.0)));
        let kids = square.children(Tree::ROOT);
        assert_eq!(kids.len(), 4);
        let quarters = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 3.0)).quarters();
        for (k, q) in kids.clone().zip(quarters) {
            assert_eq!(square.piece(k), q);
        }
        assert_eq!(square.children(Tree::ROOT), kids, "made once");
        let mut long = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 1.0)));
        let kids: Vec<Box2> = long.children(Tree::ROOT).map(|k| long.piece(k)).collect();
        assert_eq!(
            kids,
            vec![
                Box2::new(Vec2::new(0.0, 0.0), Vec2::new(5.0, 1.0)),
                Box2::new(Vec2::new(5.0, 0.0), Vec2::new(10.0, 1.0)),
            ]
        );
        let mut tall = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 10.0)));
        let kids: Vec<Box2> = tall.children(Tree::ROOT).map(|k| tall.piece(k)).collect();
        assert_eq!(kids.len(), 2);
        assert_eq!(kids[0], Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 5.0)));
    }

    #[test]
    fn the_bounds_of_a_node_are_those_of_the_surface_over_its_piece() {
        let bilinear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 1.0),
            Vec3::new(4.0, 0.0, 1.0),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        let s = Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&bilinear), bilinear, points, Vec::new()).expect("a twisted patch"),
        ));
        let mut tree = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
        assert_eq!(tree.projection().uv(), tree.piece(Tree::ROOT));
        let kids = tree.children(Tree::ROOT);
        for k in kids {
            let piece = tree.piece(k);
            let b = tree.bounds(k);
            assert_eq!(b.space, s.bounding_box(piece));
            assert_eq!(b.oriented, s.oriented_box(piece));
            assert_eq!(b.cone, s.normal_cone(piece));
            assert_eq!(b.derivatives, s.derivative_bounds(piece));
        }
    }
}
