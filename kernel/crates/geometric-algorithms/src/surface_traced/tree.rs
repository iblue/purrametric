//! The bounding volume hierarchy of the general way of the search for start points (see the parent module): per
//! surface a tree over its parameter range, whose nodes are pieces of it, each enclosed once, after Li et al. (2026).
//! The search walks pairs of nodes of both trees; a node lies in many pairs (one per node of the other surface it is
//! paired with), and its enclosures are computed when it is first visited and kept with it, with the patch they come
//! from: the approximation of the surface over the piece with certified bounds of its deviation
//! ([`Surface::approximate`]), whose enclosures widened by those bounds hold the exact surface, so that the search
//! decides on polynomials and evaluates the exact surfaces only where a start point is pulled onto them.

use std::cell::OnceCell;
use std::cmp::Ordering;

use pm_geometry::{Approximation, NormalCone, Surface, SurfaceEval};
use pm_numerics::{Box2, Box3, OrientedBox, Vec2, compare_exact, larger_exact};

use crate::surface_distance::OntoSurface;

/// The ratio of the lengths in space of the sides of a node beyond which it is halved across its longer direction
/// only instead of quartered: two. The quarters of a node whose sides are within twice of each other are so again,
/// and halving one that is longer brings it towards that range; a pure quadtree over a long, narrow piece (a blend,
/// long along its spine and a few millimetres across) would quarter the narrow direction down with the long one and
/// make as many more nodes as the ratio. Depends on nothing else.
const SPLIT_ASPECT: f64 = 2.0;

/// The share of the diagonal of the box of a node up to which the deviation δ of its patch from the surface may grow
/// before the node is split rather than made a leaf (see [`NodeBounds::is_coarse`]). The rims of a leaf are intersected
/// with the patch of the other node with δ₁ + δ₂ + the tolerance as their reach, and the places within it are the start
/// values of Newton on the exact surfaces: a reach that is a large share of the node makes runs of places so long that
/// two crossings of a rim fall into one run, and start values far from the exact crossing. δ of a Taylor patch falls
/// with the fourth power of the size of the node, its ratio to the size with the third, so one split more lowers the
/// ratio about eightfold, and the share is reached within a level or two of where it was missed.
///
/// The value 1/64, the order the plan of the search names, measured against 1/16 and 1/256 on the fillets of the bug
/// reports 2026-11-08-223803, -224052 and -224626 and all part tests: the same branches everywhere; 1/16 and 1/64 the
/// same counters within 1 %; 1/256 12 % more Newton solves and 7 % more evaluations of the surfaces on the fillet of
/// 223803, for leaves whose patches were already fine enough. Within this range the share is no lever of the cost.
pub(super) const NODE_APPROXIMATION_SHARE: f64 = 1.0 / 64.0;

/// What is known of the image of a node, its enclosures: computed once per node ([`Tree::bounds`]), from the
/// approximation of the surface over its piece where it has one ([`Surface::approximate`]), otherwise from the exact
/// surface.
///
/// Invariant: every enclosure surely contains what it encloses over the piece of its node: `space`, and `oriented`
/// grown by `deviation`, the image, `cone` the normals, the bounds the lengths of the first derivatives; `core_space`
/// and `core_cone` those of the patch alone (the same as the widened ones where the source is the exact surface).
/// Established by [`NodeBounds::of`].
///
/// # Cost
/// About 400 bytes per node.
#[derive(Clone, Copy, Debug)]
pub(super) struct NodeBounds {
    /// The axis-aligned box of the image: of the control points of the patch grown by its deviation, or
    /// [`SurfaceEval::bounding_box`].
    pub(super) space: Box3,
    /// The box of the control points of the patch alone; `space` where the source is the exact surface.
    pub(super) core_space: Box3,
    /// The oriented box of the patch ([`pm_geometry::Patch::oriented_box`]), which holds the image grown by
    /// `deviation`; [`SurfaceEval::oriented_box`] where the source is the exact surface.
    pub(super) oriented: OrientedBox,
    /// The cone of the normals: of the patch grown by the angle of the deviation of the normals
    /// ([`pm_geometry::Approximation::normal_cone`]), or [`SurfaceEval::normal_cone`].
    pub(super) cone: NormalCone,
    /// The cone of the normals of the patch alone; `cone` where the source is the exact surface.
    pub(super) core_cone: NormalCone,
    /// Bounds of |S_u| and |S_v|: those of the patch plus the deviations of its derivatives, or
    /// [`SurfaceEval::derivative_bounds`], empty where the surface proves none; their length is the Lipschitz constant
    /// of the piece. They choose how the node is split ([`Tree::children`]).
    pub(super) derivatives: Option<Vec2>,
    /// The deviation δ of the patch from the surface in position; 0 where the source is the exact surface.
    pub(super) deviation: f64,
    /// The bound of the angle between the normals of the patch and of the surface; 0 where the source is the exact
    /// surface.
    pub(super) angle: f64,
}

impl NodeBounds {
    /// The enclosures of `surface` over `piece`, with the approximation they come from: the one place where a node is
    /// enclosed. Where the surface has an approximation over the piece ([`Surface::approximate`]), the enclosures of
    /// its patch (the box of its control points, its oriented box after Li et al. 2026, the cone of its normals, the
    /// bounds of its derivatives) widened by the certified deviations, so that they contain the exact surface;
    /// otherwise those of the exact surface, the second source: for the analytic types that the general way meets (a
    /// spindle torus), a loft, an extrusion or a sweep of a curve without bounds of its higher derivatives, a part of
    /// a blend beyond its fit, and a node that straddles a place where the surface is only C1 or its bounds fail (a
    /// joint of the chain of a guide, a join of the pieces of a NURBS spine, a knot of a rational NURBS surface),
    /// until the tree splits it there ([`Tree::children`]). The exact source is as correct and slower: its boxes
    /// and cones come from interval arithmetic on the procedural surface, and the rims of its leaves are intersected
    /// with the exact surface.
    ///
    /// Decision: the patch replaces the exact enclosures wherever it exists, also where its deviation is large (at the
    /// root of a large surface): the widened enclosures are valid at any deviation, and a coarse node is split before
    /// it becomes a leaf ([`NodeBounds::is_coarse`]). Rejected: taking the tighter of both sources per node, which
    /// pays the exact enclosures on every node to gain only on the first levels.
    ///
    /// # Preconditions
    /// `piece` is finite, not empty and lies in the domain of `surface`.
    ///
    /// # Cost
    /// One approximation of the surface over the piece (5 to 130 µs measured, see [`Surface::approximate`]) and
    /// O(16) arithmetic per enclosure on a bicubic patch; or the exact enclosures: the box, the oriented box (four
    /// evaluations and the extents along three directions), the cone and the derivative bounds of the surface.
    fn of(surface: &Surface, piece: Box2) -> (NodeBounds, Option<Box<Approximation>>) {
        let Some(a) = surface.approximate(piece) else {
            let (space, cone) = (surface.bounding_box(piece), surface.normal_cone(piece));
            let bounds = NodeBounds {
                space,
                core_space: space,
                oriented: surface.oriented_box(piece),
                cone,
                core_cone: cone,
                derivatives: surface.derivative_bounds(piece),
                deviation: 0.0,
                angle: 0.0,
            };
            return (bounds, None);
        };
        let d = a.deviation;
        let core_space = Box3::from_points(a.patch.hull());
        let core_cone = if a.normal_cone.is_all() {
            NormalCone::all()
        } else {
            NormalCone::new(
                a.normal_cone.axis(),
                larger_exact(
                    a.normal_cone.half_angle() - d.normal_angle,
                    0.0,
                    "a half angle less the angle it was grown by, at least none; a tie changes nothing",
                ),
            )
        };
        let bounds = NodeBounds {
            space: core_space.expanded(d.position),
            core_space,
            oriented: a.patch.oriented_box(),
            cone: a.normal_cone,
            core_cone,
            derivatives: Some(a.patch.derivative_bounds() + Vec2::new(d.u_derivative, d.v_derivative)),
            deviation: d.position,
            angle: d.normal_angle,
        };
        (bounds, Some(Box::new(a)))
    }

    /// True if the deviation of the patch exceeds [`NODE_APPROXIMATION_SHARE`] of the diagonal of its box: the node is
    /// split before it may become a leaf. Never for the exact source.
    pub(super) fn is_coarse(&self) -> bool {
        compare_exact(
            self.deviation,
            NODE_APPROXIMATION_SHARE * self.core_space.diagonal(),
            "a certified bound against a share of the size of the node, a choice of the search: the bound is the \
             decision",
        ) == Ordering::Greater
    }
}

/// A node of a [`Tree`]: a piece of the parameter range of its surface, its enclosures once it was visited, and its
/// children once it was split. What the search knows of a piece lives here, made on demand.
///
/// Invariant: `children` is empty or the indices of two or four nodes whose pieces split `piece` without overlap
/// ([`Tree::children`]); `bounds` is empty or the enclosures of the surface over `piece`, set together with
/// `approximation`, the approximation they come from. Established by [`Tree`].
struct Node {
    piece: Box2,
    bounds: OnceCell<NodeBounds>,
    approximation: OnceCell<Option<Box<Approximation>>>,
    children: Option<(usize, usize)>,
}

impl Node {
    /// The node of `piece`, nothing known of it yet.
    fn new(piece: Box2) -> Node {
        Node {
            piece,
            bounds: OnceCell::new(),
            approximation: OnceCell::new(),
            children: None,
        }
    }
}

/// The tree of one surface over its parameter range: its root is the whole range, and every node is split into its
/// quarters, or its halves across the longer direction where it is long and narrow ([`SPLIT_ASPECT`]), when the search
/// first asks for its children. Nodes are kept in one list and named by their index.
///
/// # Cost
/// Per node its piece, its enclosures once visited and the indices of its children: about 500 bytes, and its patch
/// where it has one, about 4.7 KB on the heap; no node is enclosed twice. Once per tree, where a leaf needs it, the
/// prepared projection.
pub(super) struct Tree<'s> {
    surface: &'s Surface,
    nodes: Vec<Node>,
    /// The surface over the range of the root prepared for projections, made on first use ([`Tree::projection`]); only
    /// for the leaves whose rims are intersected with the exact surface.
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
        node.bounds.get_or_init(|| {
            let (bounds, approximation) = NodeBounds::of(self.surface, node.piece);
            node.approximation
                .set(approximation)
                .expect("the approximation is set with the bounds, once");
            bounds
        })
    }

    /// The approximation of the surface over the piece of the node `i` that its enclosures come from, empty where they
    /// come from the exact surface ([`NodeBounds::of`]); made with the enclosures on the first call.
    ///
    /// # Cost
    /// Those of [`Tree::bounds`].
    pub(super) fn approximation(&self, i: usize) -> Option<&Approximation> {
        self.bounds(i);
        self.nodes[i]
            .approximation
            .get()
            .expect("the approximation is set with the bounds")
            .as_deref()
    }

    /// The surface over the range of the root prepared for projections ([`OntoSurface`]), made on the first call:
    /// the rims of the other surface intersected with pieces of this one where a node of their leaf has no patch (the
    /// second source, see [`NodeBounds::of`]) measure their distance from it, and share the points of the general
    /// projection evaluated for any of them.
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
    /// The lines at which a node without an approximation ([`Tree::approximation`]) or with a coarse one
    /// ([`NodeBounds::is_coarse`]) is split are moved to the boundary of the spans of the surface
    /// ([`SurfaceEval::spans`]) nearest the middle, where one lies in the middle half of the piece. The surface has no
    /// patch over a piece that straddles a place where it is only C1 or where its bounds fail (a joint of the chain of
    /// a guide, a join of the pieces of a NURBS spine, a knot of a rational NURBS surface), and those places are
    /// boundaries of its spans; across the boundaries of the spans where its third derivatives jump (a knot of a NURBS,
    /// a node of a loft) its patch is a Taylor polynomial of degree 2, whose deviation falls only with the third power
    /// of the size, and within one span of a NURBS its patch is exact. So the first levels are split at those places
    /// where they lie near the middle, and the nodes below come to lie within one piece, where the patches are exact or
    /// fall with the fourth power; a boundary near an end of a piece is the middle of a child some levels down.
    ///
    /// Decision: at the spans the surface already reports, not at a list of the places of each kind; the split moved
    /// to them, not made a halving at them. Rejected: a method per type for the places where its approximation fails,
    /// a second description of what [`SurfaceEval::spans`] divides; splitting at the middle also there, which took a
    /// pair of NURBS surfaces of 3 × 3 spans that was a leaf at its roots with the exact enclosures to 593 pairs before
    /// the patches of the nodes were fine enough; halving at the boundary nearest the middle in one direction only,
    /// which on a blend of many pieces of its fit split one direction level after level and doubled the pairs of
    /// fillets on spindles.
    ///
    /// # Cost
    /// The derivative bounds of the node (see [`Tree::bounds`]), on the first call an allocation for the children;
    /// for a node without an approximation or with a coarse one the spans of the surface over its piece.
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
        let (mut at_u, mut at_v) = (piece.center().x, piece.center().y);
        if self.approximation(i).is_none() || self.bounds(i).is_coarse() {
            let [u, v] = self.breaks(piece);
            at_u = u.unwrap_or(at_u);
            at_v = v.unwrap_or(at_v);
        }
        let pieces: Vec<Box2> = if longer(lu, lv) {
            let (x, y) = piece.split(0, at_u);
            vec![x, y]
        } else if longer(lv, lu) {
            let (x, y) = piece.split(1, at_v);
            vec![x, y]
        } else {
            let (low, high) = piece.split(0, at_u);
            let (a, b) = low.split(1, at_v);
            let (c, d) = high.split(1, at_v);
            vec![a, c, b, d]
        };
        let first = self.nodes.len();
        self.nodes.extend(pieces.into_iter().map(Node::new));
        let count = self.nodes.len() - first;
        self.nodes[i].children = Some((first, count));
        first..first + count
    }

    /// Per direction (u, v) the boundary of the spans of the surface ([`SurfaceEval::spans`]) in the middle half of
    /// `piece` that lies nearest its middle, none where there is none.
    fn breaks(&self, piece: Box2) -> [Option<f64>; 2] {
        let (us, vs) = self.surface.spans(piece);
        let nearest = |bounds: &[f64], lo: f64, hi: f64| {
            let middle = (lo + hi) / 2.0;
            let (from, to) = (lo + (hi - lo) / 4.0, hi - (hi - lo) / 4.0);
            bounds
                .iter()
                .copied()
                .filter(|&x| {
                    compare_exact(
                        from,
                        x,
                        "a boundary of the spans against the middle half of the piece, a choice",
                    ) != Ordering::Greater
                        && compare_exact(
                            x,
                            to,
                            "a boundary of the spans against the middle half of the piece, a choice",
                        ) != Ordering::Greater
                })
                .min_by(|&x, &y| {
                    compare_exact(
                        (x - middle).abs(),
                        (y - middle).abs(),
                        "distances of boundaries from the middle, the nearest of which is taken; on a tie the first",
                    )
                })
        };
        [
            nearest(&us, piece.min.x, piece.max.x),
            nearest(&vs, piece.min.y, piece.max.y),
        ]
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use pm_geometry::{
        ChainPiece, Circle, Curve, CurveChain, Frame, GuidedLoftSurface, KnotVector, Line, LoftAnchor, LoftBlend,
        LoftGuidance, LoftGuide, LoftSection, LoftSurface, NurbsSurface, Plane, SectionMap,
    };
    use pm_numerics::{LINEAR_RESOLUTION, Vec3};

    use super::*;
    use crate::surface_test_support::box_blend;

    fn plane() -> Surface {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ))
    }

    /// The pieces of the nodes `nodes` of `tree`.
    fn pieces(tree: &Tree<'_>, nodes: std::ops::Range<usize>) -> Vec<Box2> {
        nodes.map(|k| tree.piece(k)).collect()
    }

    #[test]
    fn a_node_is_quartered_where_its_sides_are_alike_and_halved_where_one_is_much_longer() {
        let s = plane();
        let mut square = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 3.0)));
        let kids = square.children(Tree::ROOT);
        assert_eq!(kids.len(), 4);
        let quarters = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 3.0)).quarters();
        assert_eq!(pieces(&square, kids.clone()), quarters.to_vec());
        assert_eq!(square.children(Tree::ROOT), kids, "made once");
        let mut long = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 1.0)));
        let kids = long.children(Tree::ROOT);
        assert_eq!(
            pieces(&long, kids),
            vec![
                Box2::new(Vec2::new(0.0, 0.0), Vec2::new(5.0, 1.0)),
                Box2::new(Vec2::new(5.0, 0.0), Vec2::new(10.0, 1.0)),
            ]
        );
        let mut tall = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 10.0)));
        let kids = tall.children(Tree::ROOT);
        let kids = pieces(&tall, kids);
        assert_eq!(kids.len(), 2);
        assert_eq!(kids[0], Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 5.0)));
    }

    /// The bilinear NURBS patch through the corners (0, 0, 0), (0, 3, 1), (4, 0, 1), (4, 3, 0), twisted.
    fn twisted() -> Surface {
        let bilinear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 3.0, 1.0),
            Vec3::new(4.0, 0.0, 1.0),
            Vec3::new(4.0, 3.0, 0.0),
        ];
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&bilinear), bilinear, points, Vec::new()).expect("a twisted patch"),
        ))
    }

    #[test]
    fn the_bounds_of_a_node_with_an_exact_patch_are_those_of_the_patch() {
        let s = twisted();
        let mut tree = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
        for k in tree.children(Tree::ROOT) {
            let piece = tree.piece(k);
            let b = *tree.bounds(k);
            let a = tree
                .approximation(k)
                .expect("a NURBS within one piece has its exact patch");
            assert_eq!(a.patch.region(), piece);
            assert_eq!(b.deviation, 0.0);
            assert_eq!(b.space, b.core_space);
            assert_eq!(
                b.space,
                Box3::from_points(a.patch.hull()),
                "the box of the control points of the piece"
            );
            let exact = s.bounding_box(piece);
            assert!(
                exact.contains(b.space.min) && exact.contains(b.space.max),
                "within that of the surface"
            );
            assert_eq!(b.oriented, a.patch.oriented_box());
            assert_eq!(b.cone, s.normal_cone(piece));
            assert!(!b.is_coarse());
        }
    }

    /// Samples of `piece` on a grid, the corners and the middle included.
    fn grid(piece: Box2) -> impl Iterator<Item = Vec2> {
        const SAMPLES: usize = 8;
        (0..=SAMPLES).flat_map(move |i| {
            (0..=SAMPLES).map(move |j| {
                let (a, b) = (i as f64 / SAMPLES as f64, j as f64 / SAMPLES as f64);
                piece.min + Vec2::new((piece.max.x - piece.min.x) * a, (piece.max.y - piece.min.y) * b)
            })
        })
    }

    #[test]
    fn the_bounds_of_a_node_with_a_taylor_patch_are_those_of_the_patch_widened_by_its_deviation() {
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        let mut tree = Tree::new(&s, range);
        let mut nodes: Vec<usize> = tree.children(Tree::ROOT).collect();
        let grandchildren: Vec<usize> = nodes.clone().into_iter().flat_map(|k| tree.children(k)).collect();
        nodes.extend(grandchildren);
        for k in nodes {
            let piece = tree.piece(k);
            let b = *tree.bounds(k);
            let a = tree.approximation(k).expect("a blend has Taylor patches");
            assert!(b.deviation > 0.0, "a Taylor patch deviates");
            assert_eq!(b.core_space, Box3::from_points(a.patch.hull()));
            assert_eq!(b.space, b.core_space.expanded(b.deviation));
            assert_eq!(b.oriented, a.patch.oriented_box());
            assert_eq!(b.cone, a.normal_cone);
            for uv in grid(piece) {
                let p = s.eval(uv.x, uv.y);
                assert!(b.space.contains(p), "{p:?} at {uv:?} outside {:?}", b.space);
                for (axis, range) in b.oriented.axes().into_iter().zip(b.oriented.ranges()) {
                    let x = axis.dot(p);
                    assert!(
                        x >= range.lo() - b.deviation && x <= range.hi() + b.deviation,
                        "{p:?} at {uv:?} outside the oriented box grown by the deviation"
                    );
                }
                assert!(b.cone.contains(s.normal(uv.x, uv.y)), "the normal at {uv:?}");
            }
        }
    }

    #[test]
    fn a_surface_without_a_patch_is_enclosed_exactly() {
        let s = plane();
        let mut tree = Tree::new(&s, Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(3.0, 1.0)));
        for k in tree.children(Tree::ROOT) {
            let piece = tree.piece(k);
            assert!(tree.approximation(k).is_none(), "an analytic surface has no patch");
            let b = *tree.bounds(k);
            assert_eq!(b.space, s.bounding_box(piece));
            assert_eq!(b.core_space, b.space);
            assert_eq!(b.oriented, s.oriented_box(piece));
            assert_eq!(b.cone, s.normal_cone(piece));
            assert_eq!(b.derivatives, s.derivative_bounds(piece));
            assert_eq!((b.deviation, b.angle), (0.0, 0.0));
        }
    }

    #[test]
    fn a_node_across_a_knot_of_a_rational_surface_is_split_at_the_knot() {
        // A rational cubic in u over two pieces with the knot at 0.4, linear in v: no patch across the knot.
        let u = Arc::new(
            KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let mut points = Vec::new();
        let mut weights = Vec::new();
        for (i, w) in [1.0, 0.8, 0.9, 0.7, 1.0].into_iter().enumerate() {
            for j in 0..2 {
                points.push(Vec3::new(i as f64, j as f64, (i % 2) as f64 * 0.5));
                weights.push(w);
            }
        }
        let s = Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")));
        let mut tree = Tree::new(&s, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)));
        assert!(tree.approximation(Tree::ROOT).is_none(), "no patch across the knot");
        let kids = tree.children(Tree::ROOT);
        let cut: Vec<f64> = pieces(&tree, kids.clone()).iter().map(|p| p.max.x).collect();
        assert!(
            cut.contains(&0.4),
            "split at the knot: {:?}",
            pieces(&tree, kids.clone())
        );
        for k in kids {
            assert!(tree.approximation(k).is_some(), "within one piece: {:?}", tree.piece(k));
        }
    }

    /// The segment from (0, 0, z) to (2, 0, z), u along it.
    fn segment(z: f64) -> LoftSection {
        LoftSection::new(
            Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0,
            },
        )
    }

    /// The segment at z = 0 and one at z = 4, its start guided along a chain up the z axis to height 1, on along a
    /// circle of radius 3 over 60° and on along its tangent up to height 4: the curvature of the guide jumps at both
    /// joints, where the surface is only C1.
    fn chained() -> GuidedLoftSurface {
        let frame = |origin: Vec3, z: Vec3, x: Vec3| Frame::new(origin, z, x).expect("not parallel");
        let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 1.0, false);
        let circle = Circle::new(frame(Vec3::new(-3.0, 0.0, 1.0), -Vec3::Y, Vec3::X), 3.0);
        let turn = FRAC_PI_2 * 2.0 / 3.0;
        let arc = ChainPiece::new(Curve::Circle(circle), 0.0, turn, false);
        let from = arc.end();
        let along = arc.tangent_at(turn).normalized().expect("regular");
        let out = ChainPiece::new(
            Curve::Line(Line::new(from, along)),
            0.0,
            (4.0 - from.z) / along.z,
            false,
        );
        let chain = CurveChain::new(vec![up, arc, out], false);
        let (start, end) = chain.range();
        let top = chain.eval(end);
        let last = LoftSection::new(
            Curve::Line(Line::new(top, Vec3::X)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0 - top.x,
            },
        );
        let loft = LoftSurface::new(vec![segment(0.0), last], LoftBlend::new(&[0.0, 4.0]));
        let guide = LoftGuide {
            chain,
            parameters: vec![start, end],
            alone: None,
        };
        let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 4.0)]);
        GuidedLoftSurface::new(
            loft,
            LoftGuidance::Span {
                anchors: vec![LoftAnchor::Guide(guide), kept],
                normals: vec![Vec3::Z; 2],
                between: [0, 1],
                fractions: [0.0, 1.0],
            },
        )
    }

    #[test]
    fn a_node_across_a_joint_of_a_guide_is_split_at_the_joint() {
        let guided = chained();
        let joints = guided.guidance().joints(guided.loft().blend(), &[LINEAR_RESOLUTION]);
        assert_eq!(joints.len(), 2);
        let s = Surface::GuidedLoft(Arc::new(guided));
        let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 4.0));
        let mut tree = Tree::new(&s, range);
        assert!(tree.approximation(Tree::ROOT).is_none(), "no patch across a joint");
        // Down the tree every node that straddles a joint has no patch and is split at a boundary of the spans in the
        // middle half of its piece, the joints among them, until every node lies between joints and has its patch.
        let mut open = vec![Tree::ROOT];
        let mut levels = 0;
        while !open.is_empty() {
            levels += 1;
            assert!(levels <= 6, "the joints are split off within a few levels");
            let mut next = Vec::new();
            for k in open {
                let piece = tree.piece(k);
                let inside: Vec<f64> = joints
                    .iter()
                    .copied()
                    .filter(|&v| v > piece.min.y && v < piece.max.y)
                    .collect();
                if inside.is_empty() {
                    assert!(tree.approximation(k).is_some(), "between the joints: {piece:?}");
                    continue;
                }
                assert!(tree.approximation(k).is_none(), "across a joint: {piece:?}");
                next.extend(tree.children(k));
            }
            open = next;
        }
    }
}
