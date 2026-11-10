//! The bounding volume hierarchy of a surface for the intersections by subdivision: a tree over its parameter range,
//! whose nodes are pieces of it, each enclosed once, after Li et al. (2026). The general way of the intersection of two
//! surfaces walks pairs of nodes of both trees (the module `surface_traced`), the intersection of a curve with a
//! surface pieces of the curve against nodes of the tree (the module `curve_surface`); a node lies in many pairs (one
//! per node or piece it is paired with), and its enclosures are computed when it is first visited and kept with it:
//! those of the exact surface, met with those of its patch where the node is likely to carry one, the approximation of
//! the surface over the piece with certified bounds of its deviation ([`Surface::approximate`]), whose enclosures
//! widened by those bounds hold the exact surface. A leaf or a piece of a curve is intersected with the patches, so
//! that the search decides on polynomials and evaluates the exact surfaces only where a point is pulled onto them.

use std::cell::OnceCell;
use std::cmp::Ordering;

use pm_geometry::{Approximation, FirstOrderEnclosures, NormalCone, Surface, SurfaceEval};
use pm_numerics::{Box2, Box3, OrientedBox, Range, UpperBound, Vec2, Vec3, compare_exact, larger_exact, smaller_exact};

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
pub(crate) const NODE_APPROXIMATION_SHARE: f64 = 1.0 / 64.0;

/// The factor by which the deviation of a Taylor patch is expected to fall from a node to its children: sixteen. The
/// remainder of the patch falls with the fourth power of the size of its region, and a child is half as large as its
/// node in at least one direction. Only a prediction, which decides whether a node is worth a patch
/// ([`NodeBounds::of`]); the patch, once built, is certified by its own bounds. Follows from the order of the
/// remainder.
const DEVIATION_FALL_PER_SPLIT: f64 = 16.0;

/// The share of the diagonal of a piece of a curve (a piece of an edge against a surface) below which the places where
/// it comes near the patch of a node of a surface need not be told apart: 1/8. A place is a start value of Newton, and
/// the places that follow each other along the piece form one run with one solve. Where the piece crosses the patch,
/// the clip converges to the band of the crossing whatever this share is, so it bounds only the places where the clip
/// does not converge: a piece that runs within the reach of the patch for a long way, whose places along the piece and
/// across the patch number about the square of the inverse share. Two crossings closer than this lie in one run only
/// where the piece stays within the reach between them, and the band about the point of the first then explains the
/// second as well (see the search of the points of a curve and a surface). Measured: 1/64 made some 500 places per rim
/// of the leaves at the bottom of a mitre of two rounds (library part 00537991), about a thousand pairs of pieces each;
/// 1/8 makes at most about 64 and found the same points. For the rims of the leaves of two surfaces see
/// [`LEAF_RIM_PLACE_SHARE`].
pub(crate) const RIM_PLACE_SHARE: f64 = 1.0 / 8.0;

/// [`RIM_PLACE_SHARE`] for the rims of the leaves of two surfaces, each searched against the patch of the other node of
/// its leaf (see the search of the start points of two surfaces on patches): 1/4. A run of places has one solve, and
/// the places beyond the band about its point form runs of their own, so a coarser place loses no crossing. Decision:
/// coarser than for the pieces of a curve, whose intersections with a surface are points of the result and not start
/// points of tracing. Measured in instructions of whole parts against 1/8: the mitre of two rounds (library part
/// 00537991), whose rims run within the reach of the other patch for long stretches, 14.5 · 10⁹ against 21.2 · 10⁹
/// (1/8 made 6.6 places and 18 pairs of pieces per rim, 48 ms for the rims of one intersection); the fillet of bug
/// report 224052 11.9 · 10⁹ against 12.7 · 10⁹. Rejected: 1/2, 12.4 · 10⁹ on the mitre but 13.3 · 10⁹ on that fillet.
pub(crate) const LEAF_RIM_PLACE_SHARE: f64 = 1.0 / 4.0;

/// The factor on the width of the band about a crossing of a rim with the other surface in which the rim stays within
/// the reach of it, reach / (|S_t| · sin θ) to first order: two, for the second order of both surfaces across the band,
/// which bends the rim away from the other surface or towards it by at most as much again where the band is small
/// against the curvature. A place beyond the band is searched again; a band too wide by this factor only skips a place
/// that the band of its own crossing would have explained as well. Depends on nothing else.
pub(crate) const RIM_BAND_FACTOR: f64 = 2.0;

/// What is known of the image of a node, its enclosures: computed once per node ([`Tree::bounds`]), from the exact
/// surface and, where the node is worth one, from the approximation of the surface over its piece
/// ([`Surface::approximate`]); where both are known, the meet of both.
///
/// Invariant: every enclosure surely contains what it encloses over the piece of its node: `space` and `exact` the
/// image, `oriented` grown by `deviation` the image, `cone` the normals, the bounds the lengths of the first
/// derivatives; `core_space` and `core_cone` are those of the patch alone (the same as `space` and `cone` without a
/// patch), `oriented` the box of the patch (`exact` without one). Established by [`NodeBounds::of`].
///
/// # Cost
/// About 520 bytes per node.
#[derive(Clone, Copy, Debug)]
pub(crate) struct NodeBounds {
    /// The axis-aligned box of the image: [`SurfaceEval::bounding_box`], met with the box of the control points of the
    /// patch grown by its deviation where there is a patch.
    pub(crate) space: Box3,
    /// The box of the control points of the patch alone; `space` without a patch.
    pub(crate) core_space: Box3,
    /// The oriented box of the exact surface ([`SurfaceEval::oriented_box`]).
    pub(crate) exact: OrientedBox,
    /// The oriented box of the patch ([`pm_geometry::Patch::oriented_box`]), which holds the image grown by
    /// `deviation`; `exact` without a patch.
    pub(crate) oriented: OrientedBox,
    /// The cone of the normals: the narrower of [`SurfaceEval::normal_cone`] and that of the patch grown by the angle
    /// of the deviation of the normals ([`pm_geometry::Approximation::normal_cone`]); both hold every normal.
    pub(crate) cone: NormalCone,
    /// The cone of the normals of the patch alone; `cone` without a patch.
    pub(crate) core_cone: NormalCone,
    /// Bounds of |S_u| and |S_v|: those of the patch plus the deviations of its derivatives, or
    /// [`SurfaceEval::derivative_bounds`] without a patch; empty where the surface proves none. Their length is the
    /// Lipschitz constant of the piece. They choose how the node is split ([`Tree::children`]). Decision: the bounds of
    /// one source, not the smaller per direction: they shape the split, and bounds of the exact surface in one
    /// direction against those of the patch in the other halved the nodes of a blend along one direction level after
    /// level, beyond the limit of the pairs (the way along the cross sections against the general way).
    pub(crate) derivatives: Option<Vec2>,
    /// The deviation δ of the patch from the surface in position; 0 without a patch.
    pub(crate) deviation: f64,
    /// The bound of the angle between the normals of the patch and of the surface; 0 without a patch.
    pub(crate) angle: f64,
    /// True if the node has a patch.
    pub(crate) patched: bool,
}

/// What a node knows of its patch.
#[derive(Debug)]
enum PatchState {
    /// Not built: the node was not worth one ([`NodeBounds::of`]), or its surface has conic parameter lines, whose
    /// closed forms enclose it ([`Tree::patched`]).
    Skipped,
    /// Asked for, and the surface has none over the piece ([`Surface::approximate`]).
    Missing,
    /// The approximation of the surface over the piece.
    Built(Box<Approximation>),
    /// The approximation of the parent cut to the piece ([`Approximation::restricted`]), with the bounds of the
    /// parent: in a tree enclosed by its patches ([`Tree::patched`]).
    Inherited(Box<Approximation>),
}

/// How a tree encloses its nodes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Sources {
    /// The exact enclosures on every node, met with those of its patch where it is worth one ([`NodeBounds::of`]).
    Meet,
    /// The patch alone where there is one, cut from the parent where it has one ([`Tree::patched`]), each node halved
    /// (`halves`) or quartered like the nodes of [`Tree::new`].
    Patches { halves: bool },
}

impl NodeBounds {
    /// The enclosures of `surface` over `piece`, with what the node knows of its patch: the one place where a node is
    /// enclosed. Always the exact enclosures of the surface, of the first order (box, oriented box, normal cone, bounds
    /// of the derivatives). The patch, the approximation of the surface over the piece ([`Surface::approximate`]), is
    /// built where `patch` asks for it, or where the deviation `predicted` for it is unknown or at most
    /// [`NODE_APPROXIMATION_SHARE`] of the diagonal of the box of the piece; then every enclosure is the meet of both
    /// (the box the intersection, the cone the narrower), each holding what it encloses, so their meet does, and the
    /// oriented boxes of both are kept for the test of parting.
    ///
    /// The exact source alone stays for the analytic types without a patch, a loft, an extrusion or a sweep of a curve
    /// without bounds of its higher derivatives, a part of a blend beyond its fit, and a node that straddles a place
    /// where the surface is only C1 or its bounds fail (a joint of the chain of a guide, a join of the pieces of a
    /// NURBS spine, a knot of a rational NURBS surface), until the tree splits it there ([`Tree::children`]); the rims
    /// of the leaves of such a node are intersected with the exact surface.
    ///
    /// Decision: the exact enclosures on every node, the patch only where it is likely to carry. The bounds of the
    /// higher derivatives that certify a patch cost more than the enclosures of the first order (a guided loft 21 to
    /// 132 µs a patch), and over a coarse node its deviation exceeds the node (a guided loft over 1 mm: 0.1 mm), so
    /// that its widened enclosures decide nothing there; once fine, the patch is tighter than interval arithmetic and
    /// carries the rims. The deviation of a node is predicted from that of its parent ([`DEVIATION_FALL_PER_SPLIT`]),
    /// and a leaf gets its patch on demand ([`Tree::with_patch`]). Rejected: the patch on every node, the state
    /// before, whose construction on the coarse nodes of fillets on guided lofts cost more than it decided; the exact
    /// enclosures only on coarse nodes and the patch alone below, which drops the tighter first-order bounds where a
    /// patch is just fine enough.
    ///
    /// # Preconditions
    /// `piece` is finite, not empty and lies in the domain of `surface`.
    ///
    /// # Cost
    /// The exact enclosures: the box, the oriented box (four evaluations and the extents along three directions), the
    /// cone and the derivative bounds of the surface, in one call ([`SurfaceEval::first_order_enclosures`]); where
    /// built, one approximation (5 to 130 µs, see [`Surface::approximate`]) and O(16) arithmetic per enclosure on a
    /// bicubic patch.
    fn of(surface: &Surface, piece: Box2, predicted: Option<f64>, patch: bool) -> (NodeBounds, PatchState) {
        let exact = NodeBounds::exact_of(surface, piece);
        let space = exact.space;
        let worth = patch
            || predicted.is_none_or(|d| {
                compare_exact(
                    d,
                    NODE_APPROXIMATION_SHARE * space.diagonal(),
                    "a predicted deviation against a share of the size of the node, a choice of the search",
                ) != Ordering::Greater
            });
        if !worth {
            return (exact, PatchState::Skipped);
        }
        let Some(a) = surface.approximate(piece) else {
            return (exact, PatchState::Missing);
        };
        let alone = NodeBounds::of_patch(&a);
        let narrower = |x: NormalCone, y: NormalCone| match compare_exact(
            x.half_angle(),
            y.half_angle(),
            "half angles of two cones that both hold every normal, the narrower of which is kept; on a tie the first",
        ) {
            Ordering::Greater => y,
            Ordering::Less | Ordering::Equal => x,
        };
        let bounds = NodeBounds {
            space: space.intersection(&alone.space),
            exact: exact.exact,
            cone: narrower(exact.cone, alone.cone),
            ..alone
        };
        (bounds, PatchState::Built(Box::new(a)))
    }

    /// The exact enclosures of `surface` over `piece` alone, of the first order: the box, the oriented box, the cone
    /// of the normals and the bounds of the derivatives of the surface; no patch.
    ///
    /// # Preconditions
    /// `piece` is finite, not empty and lies in the domain of `surface`.
    ///
    /// # Cost
    /// The box, the oriented box (four evaluations and the extents along three directions), the cone and the derivative
    /// bounds of the surface, in one call ([`SurfaceEval::first_order_enclosures`]).
    fn exact_of(surface: &Surface, piece: Box2) -> NodeBounds {
        let FirstOrderEnclosures {
            space,
            oriented,
            cone,
            derivatives,
        } = surface.first_order_enclosures(piece);
        NodeBounds {
            space,
            core_space: space,
            exact: oriented,
            oriented,
            cone,
            core_cone: cone,
            derivatives,
            deviation: 0.0,
            angle: 0.0,
            patched: false,
        }
    }

    /// The exact box and cone of the normals of `surface` over `piece`, the enclosures a tree enclosed by its patches
    /// reads where a node has no patch ([`Tree::patched`]): the oriented box is the box along the axes of space, and
    /// there are no bounds of the derivatives (it halves by the speeds at the middle).
    ///
    /// Decision: not [`NodeBounds::exact_of`], whose oriented box and bounds of the derivatives that search never
    /// reads cost four evaluations and a pass over the parts of the surface per node.
    ///
    /// # Preconditions
    /// `piece` is finite, not empty and lies in the domain of `surface`.
    ///
    /// # Cost
    /// The box and the cone of the surface.
    fn box_and_cone(surface: &Surface, piece: Box2) -> NodeBounds {
        let (space, cone) = (surface.bounding_box(piece), surface.normal_cone(piece));
        let along = [Vec3::X, Vec3::Y, Vec3::Z];
        let oriented = OrientedBox::new(
            along,
            [0, 1, 2].map(|k| Range::new(space.min.component(k), space.max.component(k))),
        );
        NodeBounds {
            space,
            core_space: space,
            exact: oriented,
            oriented,
            cone,
            core_cone: cone,
            derivatives: None,
            deviation: 0.0,
            angle: 0.0,
            patched: false,
        }
    }

    /// The enclosures of the approximation `a` alone: the box of its control points grown by its deviation, its
    /// oriented box and that box grown by the deviation (the box that holds the image), its cone of the normals, and
    /// the bounds of its derivatives plus the deviations of them. Each holds what it encloses over the region of the
    /// patch, as every enclosure of a patch widened by the bound of its deviation does. For a tree whose nodes are
    /// enclosed by their patches alone ([`Tree::patched`]), and the part of the patch in the meet of
    /// [`NodeBounds::of`].
    ///
    /// # Cost
    /// O(16) arithmetic per enclosure on a bicubic patch, no evaluation of the surface.
    fn of_patch(a: &Approximation) -> NodeBounds {
        let d = a.deviation;
        let core_space = Box3::from_points(a.patch.hull());
        let core_cone = if a.normal_cone.is_all() {
            NormalCone::all()
        } else {
            NormalCone::new(
                a.normal_cone.axis(),
                larger_exact(
                    a.normal_cone.half_angle() - d.normal_angle.value(),
                    0.0,
                    "a half angle less the angle it was grown by, at least none; a tie changes nothing",
                ),
            )
        };
        let oriented = a.patch.oriented_box();
        let grown = Range::new(-d.position.value(), d.position.value());
        // The box of the coefficients grown by the deviation, rounded outward.
        let [x, y, z] =
            [0, 1, 2].map(|k| Range::new(core_space.min.component(k), core_space.max.component(k)).plus(grown));
        let first = a.patch.derivative_bounds();
        NodeBounds {
            space: Box3::new(Vec3::new(x.lo(), y.lo(), z.lo()), Vec3::new(x.hi(), y.hi(), z.hi())),
            core_space,
            exact: OrientedBox::new(oriented.axes(), oriented.ranges().map(|r| r.plus(grown))),
            oriented,
            cone: a.normal_cone,
            core_cone,
            derivatives: Some(Vec2::new(
                (UpperBound::new(first.x) + d.u_derivative).value(),
                (UpperBound::new(first.y) + d.v_derivative).value(),
            )),
            deviation: d.position.value(),
            angle: d.normal_angle.value(),
            patched: true,
        }
    }

    /// True if the image of this node and that of `other` part by more than `tol`: their exact oriented boxes, or an
    /// oriented box of a patch grown by its deviation against the other's (exact or of its patch), part along a
    /// separating axis ([`OrientedBox::parts_from`]). Every box holds its image, so any of them parting decides.
    ///
    /// # Cost
    /// Up to four tests of fifteen directions.
    pub(crate) fn parts_from(&self, other: &NodeBounds, tol: f64) -> bool {
        if self.exact.parts_from(&other.exact, tol) {
            return true;
        }
        let (a, b) = (self.patched, other.patched);
        (a && b
            && self
                .oriented
                .parts_from(&other.oriented, tol + self.deviation + other.deviation))
            || (a && self.oriented.parts_from(&other.exact, tol + self.deviation))
            || (b && self.exact.parts_from(&other.oriented, tol + other.deviation))
    }

    /// The deviation predicted for a child of this node, the node of the prediction `predicted`: its own over
    /// [`DEVIATION_FALL_PER_SPLIT`] where it has a patch, its prediction over it where it has none; unknown where
    /// neither is known.
    fn child_prediction(&self, predicted: Option<f64>) -> Option<f64> {
        let base = if self.patched { Some(self.deviation) } else { predicted };
        base.map(|d| d / DEVIATION_FALL_PER_SPLIT)
    }

    /// The size of the node, which the subdivision compares with its minimum size: the diagonal of the box of its patch,
    /// or of its exact box where that is smaller (a patch met with the exact box about a place where the surface
    /// degenerates, see [`Tree::patched`]); both hold the node. The one measure of both ways of the search.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn size(&self) -> f64 {
        smaller_exact(
            self.core_space.diagonal(),
            self.space.diagonal(),
            "two boxes that both hold the node, the smaller of which measures it; a tie changes nothing",
        )
    }

    /// True if the node has a patch whose deviation exceeds the diagonal of the box of the patch: the widened
    /// enclosures are more deviation than node, and no test decides on them that would not decide on a box of the
    /// deviation about a point. Never without a patch.
    pub(crate) fn deviation_exceeds_node(&self) -> bool {
        self.patched
            && compare_exact(
                self.deviation,
                self.core_space.diagonal(),
                "a certified bound against the size of the node, a choice of the search: the bound is the decision",
            ) == Ordering::Greater
    }

    /// True if the node has a patch whose deviation exceeds [`NODE_APPROXIMATION_SHARE`] of the diagonal of its box:
    /// the node is split before it may become a leaf. Never without a patch.
    pub(crate) fn is_coarse(&self) -> bool {
        self.patched
            && compare_exact(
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
/// ([`Tree::children`]); `bounds` is empty or the enclosures of the surface over `piece`, set together with `patch`,
/// what the node knows of its patch. Established by [`Tree`].
struct Node {
    piece: Box2,
    /// The parent, none for the root.
    parent: Option<usize>,
    /// The deviation predicted for the patch of the node from its parent ([`NodeBounds::child_prediction`]).
    predicted: Option<f64>,
    bounds: OnceCell<NodeBounds>,
    patch: OnceCell<PatchState>,
    children: Option<(usize, usize)>,
}

impl Node {
    /// The node of `piece` below `parent` with the predicted deviation `predicted`, nothing known of it yet.
    fn new(piece: Box2, parent: Option<usize>, predicted: Option<f64>) -> Node {
        Node {
            piece,
            parent,
            predicted,
            bounds: OnceCell::new(),
            patch: OnceCell::new(),
            children: None,
        }
    }
}

/// The tree of one surface over its parameter range: its root is the whole range, and every node is split into its
/// quarters, or its halves across the longer direction where it is long and narrow ([`SPLIT_ASPECT`]), when the search
/// first asks for its children. Nodes are kept in one list and named by their index.
///
/// # Cost
/// Per node its piece, its enclosures once visited and the indices of its children: about 600 bytes, and its patch
/// where it has one, about 4.7 KB on the heap; no node is enclosed twice. Once per tree, where a leaf needs it, the
/// prepared projection.
pub(crate) struct Tree<'s> {
    surface: &'s Surface,
    sources: Sources,
    nodes: Vec<Node>,
    /// The surface over the range of the root prepared for projections, made on first use ([`Tree::projection`]); only
    /// for the leaves whose rims are intersected with the exact surface.
    onto: OnceCell<OntoSurface<'s>>,
}

impl<'s> Tree<'s> {
    /// The index of the root of every tree.
    pub(crate) const ROOT: usize = 0;

    /// The tree of `surface` over `range`, only its root yet.
    ///
    /// # Preconditions
    /// `range` is finite, not empty and lies in the domain of `surface`.
    pub(crate) fn new(surface: &'s Surface, range: Box2) -> Tree<'s> {
        Tree::with_sources(surface, range, Sources::Meet)
    }

    /// The tree of `surface` over `range` whose nodes are enclosed by their patches alone: a node whose parent has an
    /// approximation takes it cut to its piece ([`Approximation::restricted`]), with the bounds of the parent; the
    /// root, and a node whose parent has none, asks the surface for its own ([`Surface::approximate`]); a node for
    /// which the surface has none, and every node of a surface whose parameter lines are lines and conics
    /// ([`Surface::has_conic_parameter_lines`]: the analytic types, an extrusion of a conic), whose closed forms are
    /// tighter than a patch and cost no more, is enclosed exactly. A node's own approximation, tighter by about
    /// [`DEVIATION_FALL_PER_SPLIT`] per level it lies below the one it inherited, is built on demand
    /// ([`Tree::refresh`]) where a test is undecided because of the deviations. Every node is halved across its longer
    /// direction, not quartered.
    ///
    /// Decision: for a search in one tree against a signed distance (the implicit way of the intersection of two
    /// surfaces), whose tests read only the box, the extent along a direction and the cone of the normals of a node.
    /// The exact enclosures of a procedural surface come from interval arithmetic, which grows with the curvature of
    /// its guides and sections: on the rounds of guided lofts the exact cone of a node of 8 mm had a half angle of 0.5
    /// to 1.1 rad where the cone of its patch had 0.01 to 0.2, so the subdivision went on for levels after the patches
    /// had separated, at some 25 µs per node for the exact box, cone and extent; a cut patch costs about a
    /// microsecond. Rejected: the meet of [`Tree::new`] for that search, the exact enclosures on every node; a new
    /// approximation on every node (about 20 µs on a guided loft), whose smaller deviation the tests mostly do not
    /// need.
    ///
    /// Decision: halves, as that search halved its pieces before. One tree judges its nodes alone, so a half that
    /// falls away costs one node where its two quarters cost two; and the candidates of the suspicious leaves, the
    /// starts of the critical points about a degenerate place (a plane through the end line of a twisted ruled loft),
    /// lie as before, where the classification of the singular points depends on them. Rejected: the quarters of the
    /// general way, whose pairs split one node at a time anyway.
    ///
    /// # Preconditions
    /// As for [`Tree::new`].
    pub(crate) fn patched(surface: &'s Surface, range: Box2) -> Tree<'s> {
        Tree::with_sources(surface, range, Sources::Patches { halves: true })
    }

    /// [`Tree::patched`] with its nodes quartered (or halved where long and narrow) as those of [`Tree::new`]: for the
    /// pairs of two trees, which split one node at a time, where a half of a node splits the other node of its pair as
    /// often as a quarter would. Measured with blends enclosed by their patches: the halves made about a third more
    /// pairs on the blend bands of the intersection tests.
    ///
    /// # Preconditions
    /// As for [`Tree::new`].
    pub(crate) fn patched_in_quarters(surface: &'s Surface, range: Box2) -> Tree<'s> {
        Tree::with_sources(surface, range, Sources::Patches { halves: false })
    }

    /// The tree of `surface` over `range` enclosed from `sources`, only its root yet.
    fn with_sources(surface: &'s Surface, range: Box2, sources: Sources) -> Tree<'s> {
        assert!(
            range.is_finite() && !range.is_empty(),
            "a tree of the pieces of a surface needs a finite range, got {range:?}"
        );
        Tree {
            surface,
            sources,
            nodes: vec![Node::new(range, None, None)],
            onto: OnceCell::new(),
        }
    }

    /// The piece of the node `i`.
    pub(crate) fn piece(&self, i: usize) -> Box2 {
        self.nodes[i].piece
    }

    /// The enclosures of the node `i`, computed on the first call ([`NodeBounds::of`]).
    ///
    /// # Cost
    /// Those of [`NodeBounds::of`] once per node, then O(1).
    pub(crate) fn bounds(&self, i: usize) -> &NodeBounds {
        let node = &self.nodes[i];
        node.bounds.get_or_init(|| {
            let (bounds, patch) = match self.sources {
                Sources::Meet => NodeBounds::of(self.surface, node.piece, node.predicted, false),
                Sources::Patches { .. } => self.of_patches(node),
            };
            node.patch.set(patch).expect("the patch is set with the bounds, once");
            bounds
        })
    }

    /// The enclosures of `node` in a tree enclosed by its patches ([`Tree::patched`]): from the approximation of the
    /// parent cut to the piece where the parent has one, otherwise from its own approximation, or the exact ones where
    /// the surface has none over the piece.
    ///
    /// # Cost
    /// A cut patch ([`Approximation::restricted`]), or one approximation of the surface, or the exact enclosures.
    fn of_patches(&self, node: &Node) -> (NodeBounds, PatchState) {
        let from_parent = node.parent.and_then(|p| match self.nodes[p].patch.get() {
            Some(PatchState::Built(a) | PatchState::Inherited(a)) => Some(a.restricted(node.piece)),
            Some(PatchState::Skipped | PatchState::Missing) | None => None,
        });
        if let Some(a) = from_parent {
            return (self.of_patch(&a, node.piece, false), PatchState::Inherited(Box::new(a)));
        }
        if self.surface.has_conic_parameter_lines() {
            return (NodeBounds::box_and_cone(self.surface, node.piece), PatchState::Skipped);
        }
        match self.surface.approximate(node.piece) {
            Some(a) => (self.of_patch(&a, node.piece, true), PatchState::Built(Box::new(a))),
            None => (NodeBounds::box_and_cone(self.surface, node.piece), PatchState::Missing),
        }
    }

    /// [`NodeBounds::of_patch`] of the approximation `a` over `piece`, with the exact cone of the normals of the
    /// surface ([`SurfaceEval::normal_cone`]) where that of the patch makes no statement: the coefficients of the
    /// normal of a patch spread over every direction where the normal of the surface vanishes at a point of the piece
    /// (a ruled loft whose rule degenerates, a pole), which the cone of the type knows. Where `a` is the node's own
    /// (`own`, no refresh can tighten it) and its deviation exceeds the node ([`NodeBounds::deviation_exceeds_node`]),
    /// met with the exact box and cone ([`NodeBounds::box_and_cone`]): where the bounds of the higher derivatives blow
    /// up (a blend about the place where its cross section degenerates gave 4·10⁶ mm over a piece of 3 µm), the patch
    /// alone decides nothing down to the minimum size, and the subdivision about such a place exceeded its limit.
    fn of_patch(&self, a: &Approximation, piece: Box2, own: bool) -> NodeBounds {
        let bounds = NodeBounds::of_patch(a);
        if own && bounds.deviation_exceeds_node() {
            let exact = NodeBounds::box_and_cone(self.surface, piece);
            let narrower = match compare_exact(
                exact.cone.half_angle(),
                bounds.cone.half_angle(),
                "half angles of two cones that both hold every normal, the narrower of which is kept; on a tie the \
                 exact one",
            ) {
                Ordering::Less | Ordering::Equal => exact.cone,
                Ordering::Greater => bounds.cone,
            };
            return NodeBounds {
                space: exact.space.intersection(&bounds.space),
                cone: narrower,
                core_cone: narrower,
                ..bounds
            };
        }
        if !bounds.cone.is_all() {
            return bounds;
        }
        let cone = self.surface.normal_cone(piece);
        NodeBounds {
            cone,
            core_cone: cone,
            ..bounds
        }
    }

    /// True if the node `i` inherited its approximation ([`Tree::patched`]) and the surface gives one of its own over
    /// its piece ([`Surface::approximate`]), which then replaces it with its enclosures: for a node whose test is
    /// undecided because of the deviations of the inherited one. False otherwise, the node unchanged.
    ///
    /// Decision: the node's own bounds of the higher derivatives. Rejected: a first step with the bounds the inherited
    /// patch was certified by (over the region of the ancestor), an evaluation of the third derivatives only, then its
    /// own bounds where that still left the node undecided: measured on the rounds of radius 49 on guided lofts, it
    /// refreshed 62,000 times for 36,000 nodes and took 15 % longer than one step (34,600 refreshes), the bounds of the
    /// ancestor too loose to decide most nodes once the guided loft evaluated its bounds faster.
    ///
    /// # Cost
    /// One approximation of the surface where the node inherited one.
    pub(crate) fn refresh(&mut self, i: usize) -> bool {
        if !self.inherited(i) {
            return false;
        }
        let piece = self.nodes[i].piece;
        let Some(a) = self.surface.approximate(piece) else {
            return false;
        };
        let bounds = self.of_patch(&a, piece, true);
        let node = &mut self.nodes[i];
        node.bounds = OnceCell::from(bounds);
        node.patch = OnceCell::from(PatchState::Built(Box::new(a)));
        true
    }

    /// True if the node `i` of a tree enclosed by its patches ([`Tree::patched`]) had no approximation of its own and
    /// now has one: where it inherited one ([`Tree::refresh`]), or where the tree enclosed it by the closed forms of a
    /// surface with conic parameter lines and the surface gives one ([`Surface::approximate`]), whose patch then
    /// encloses the node. False otherwise, the node unchanged: where it has its own already, or the surface has none
    /// over its piece. For a search that needs the patches of nodes the subdivision left without one of their own,
    /// e.g. the bounds of the range of the other side of the implicit way against the leaves.
    ///
    /// # Preconditions
    /// The tree is enclosed by its patches ([`Tree::patched`], [`Tree::patched_in_quarters`]).
    ///
    /// # Cost
    /// One approximation of the surface where the node has none of its own.
    pub(crate) fn own_approximation(&mut self, i: usize) -> bool {
        assert!(
            matches!(self.sources, Sources::Patches { .. }),
            "only a tree enclosed by its patches builds a node's own approximation on demand"
        );
        self.bounds(i);
        match self.nodes[i].patch.get() {
            Some(PatchState::Inherited(_)) => self.refresh(i),
            Some(PatchState::Skipped) => {
                let piece = self.nodes[i].piece;
                let Some(a) = self.surface.approximate(piece) else {
                    return false;
                };
                let bounds = self.of_patch(&a, piece, true);
                let node = &mut self.nodes[i];
                node.bounds = OnceCell::from(bounds);
                node.patch = OnceCell::from(PatchState::Built(Box::new(a)));
                true
            }
            Some(PatchState::Built(_) | PatchState::Missing) | None => false,
        }
    }

    /// True if an approximation of the node `i` of its own is predicted to be fine for it: its predicted deviation
    /// (that of the node whose patch it inherited over [`DEVIATION_FALL_PER_SPLIT`] per level below it) at most
    /// [`NODE_APPROXIMATION_SHARE`] of the diagonal of its box, or unknown. For a node whose inherited patch is coarse
    /// ([`NodeBounds::is_coarse`]): one of its own decides more only where it is fine, and otherwise its children,
    /// smaller, are the better place for it.
    ///
    /// # Cost
    /// Those of [`Tree::bounds`].
    pub(crate) fn fine_on_refresh(&self, i: usize) -> bool {
        let diagonal = self.bounds(i).core_space.diagonal();
        self.nodes[i].predicted.is_none_or(|d| {
            compare_exact(
                d,
                NODE_APPROXIMATION_SHARE * diagonal,
                "a predicted deviation against a share of the size of the node, a choice of the search",
            ) != Ordering::Greater
        })
    }

    /// True if the node `i` inherited its approximation from its parent ([`Tree::patched`]).
    ///
    /// # Cost
    /// Those of [`Tree::bounds`].
    pub(crate) fn inherited(&self, i: usize) -> bool {
        self.bounds(i);
        matches!(self.nodes[i].patch.get(), Some(PatchState::Inherited(_)))
    }

    /// The enclosures of the node `i` with its patch built where it was skipped ([`NodeBounds::of`]): for a node that
    /// is to become a leaf, whose rims are intersected on the patches.
    ///
    /// # Cost
    /// Those of [`NodeBounds::of`] where the patch was skipped, once; then O(1).
    pub(crate) fn with_patch(&mut self, i: usize) -> &NodeBounds {
        self.bounds(i);
        let node = &mut self.nodes[i];
        if matches!(node.patch.get(), Some(PatchState::Skipped)) {
            let (bounds, patch) = NodeBounds::of(self.surface, node.piece, node.predicted, true);
            node.bounds = OnceCell::from(bounds);
            node.patch = OnceCell::from(patch);
        }
        self.bounds(i)
    }

    /// The approximation of the surface over the piece of the node `i`, empty where the node has none (skipped or
    /// missing, see [`NodeBounds::of`]).
    ///
    /// # Cost
    /// Those of [`Tree::bounds`].
    pub(crate) fn approximation(&self, i: usize) -> Option<&Approximation> {
        self.bounds(i);
        match self.nodes[i].patch.get() {
            Some(PatchState::Built(a) | PatchState::Inherited(a)) => Some(a),
            Some(PatchState::Skipped | PatchState::Missing) | None => None,
        }
    }

    /// The surface over the range of the root prepared for projections ([`OntoSurface`]), made on the first call:
    /// the rims of the other surface intersected with pieces of this one where a node of their leaf has no patch (the
    /// second source, see [`NodeBounds::of`]) measure their distance from it, and share the points of the general
    /// projection evaluated for any of them.
    ///
    /// # Cost
    /// The preparation once per tree (for a NURBS, a sweep or a loft surface the spans and a box per span area), then
    /// O(1).
    pub(crate) fn projection(&self) -> &OntoSurface<'s> {
        self.onto
            .get_or_init(|| OntoSurface::new(self.surface, self.nodes[Tree::ROOT].piece))
    }

    /// The indices of the children of the node `i`, made on the first call: its quarters, first along u, unless the
    /// length of one side in space exceeds [`SPLIT_ASPECT`] times that of the other, then its halves across the
    /// longer one. The lengths are bounds of the extents of the image along each direction, |S_u| · Δu and |S_v| · Δv
    /// with the derivative bounds of the node, or with the first derivatives at the middle of the piece where those
    /// bounds are not finite.
    ///
    /// The lines at which a node without a patch ([`Tree::approximation`]) or with a coarse one
    /// ([`NodeBounds::is_coarse`]) is split are moved to the line of a jump of the surface in the middle half of its
    /// piece nearest the middle ([`Tree::jumps`]: a joint across which a derivative up to the third may jump, a knot of
    /// a NURBS, a join of the pieces of a fit, a node of a loft, a joint of a guide or a spine, as the surface names
    /// them), else to the boundary of the spans of the surface
    /// ([`SurfaceEval::spans`]) nearest the middle, where one lies in the middle half of the piece. The surface has no
    /// patch over a piece that straddles a place where it is only C1 or where its bounds fail (a joint of the chain of
    /// a guide, a join of the pieces of a NURBS spine, a knot of a rational NURBS surface), and those places are
    /// boundaries of its spans; across the boundaries of the spans where its third derivatives jump (a knot of a NURBS,
    /// a node of a loft) its patch is a Taylor polynomial of degree 2, whose deviation falls only with the third power
    /// of the size, and within one span of a NURBS its patch is exact. So the first levels are split at those places
    /// where they lie near the middle, and the nodes below come to lie within one piece, where the patches are exact or
    /// fall with the fourth power; a boundary near an end of a piece is the middle of a child some levels down.
    ///
    /// Decision: at the lines of a jump the surface names ([`SurfaceEval::singularities`]), the one source of them, and
    /// otherwise at its spans; the split moved to them, not made a halving at them; only where the patch of the node is
    /// missing or coarse, where the line decides what its children can have. Rejected: splitting at the middle also
    /// there, which took a pair of NURBS surfaces of 3 × 3 spans that was a leaf at its roots with the exact enclosures
    /// to 593 pairs before the patches of the nodes were fine enough; halving at the boundary nearest the middle in one
    /// direction only, which on a blend of many pieces of its fit split one direction level after level and doubled
    /// the pairs of fillets on spindles; moving every split to a line of a jump in the middle half, whatever the patch
    /// of the node: a node across a knot with a patch of degree 2 fine for it decides as well as its children, and the
    /// lines of the guides of a guided loft cost the search for their places in v at every split (the fillet of bug
    /// report 224626 3.8 times the evaluations of curves and 1.6 times the Newton solves, the mitre of two blend bands
    /// 20 % more pairs).
    ///
    /// # Cost
    /// The derivative bounds of the node (see [`Tree::bounds`]), on the first call an allocation for the children;
    /// for a node without an approximation or with a coarse one the singular lines and the spans of the surface over
    /// its piece.
    pub(crate) fn children(&mut self, i: usize) -> std::ops::Range<usize> {
        if let Some((first, count)) = self.nodes[i].children {
            return first..first + count;
        }
        let piece = self.nodes[i].piece;
        let size = piece.max - piece.min;
        let m = piece.center();
        let at_middle = || {
            let d = self.surface.derivatives(m.x, m.y, 1);
            Vec2::new(d.at(1, 0).length(), d.at(0, 1).length())
        };
        // A tree enclosed by its patches halves by the bounds of the speeds of its patch where that fits the node, and
        // by the speeds of the surface at the middle where it has none, as its search halved its pieces before.
        let rates = if matches!(self.sources, Sources::Patches { .. }) {
            match self.approximation(i) {
                Some(_) if !self.bounds(i).deviation_exceeds_node() => self
                    .bounds(i)
                    .derivatives
                    .filter(|b| b.is_finite())
                    .unwrap_or_else(at_middle),
                Some(_) | None => at_middle(),
            }
        } else {
            match self.bounds(i).derivatives {
                Some(b) if b.is_finite() => b,
                _ => at_middle(),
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
        // A tree enclosed by its patches moves the split only where a node has no patch on a surface that may have one:
        // a coarse patch of such a tree is refreshed or inherited, not avoided, and a surface of conic parameter lines
        // has no patch anywhere. Moved at a coarse node, the halves ran along the spans of the fit of a blend into the
        // place where its cross section degenerates, beyond the limit of the nodes.
        let patches = matches!(self.sources, Sources::Patches { .. });
        let missing = self.approximation(i).is_none();
        let moved = if patches {
            missing && !self.surface.has_conic_parameter_lines()
        } else {
            missing || self.bounds(i).is_coarse()
        };
        // A line of a jump in the middle half is where such a node is split, before any other boundary of the spans:
        // the lines of a jump become rims of nodes.
        if moved {
            let [jump_u, jump_v] = self.jumps(piece);
            let [break_u, break_v] = self.breaks(piece);
            at_u = jump_u.or(break_u).unwrap_or(at_u);
            at_v = jump_v.or(break_v).unwrap_or(at_v);
        }
        // A tree enclosed by its patches halves its nodes across the longer direction (see [`Tree::patched`]).
        let halved_along_u = (self.sources == Sources::Patches { halves: true }).then(|| {
            compare_exact(
                lu,
                lv,
                "bounds of the lengths of the sides of a node, the longer of which is halved; on a tie u",
            ) != Ordering::Less
        });
        let pieces: Vec<Box2> = if let Some(along_u) = halved_along_u {
            let (x, y) = if along_u {
                piece.split(0, at_u)
            } else {
                piece.split(1, at_v)
            };
            vec![x, y]
        } else if longer(lu, lv) {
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
        // An inherited patch carries the deviation of the node it was built for; the prediction of a node of its own
        // falls level by level below that.
        let predicted = if self.inherited(i) {
            self.nodes[i].predicted.map(|d| d / DEVIATION_FALL_PER_SPLIT)
        } else {
            self.bounds(i).child_prediction(self.nodes[i].predicted)
        };
        let first = self.nodes.len();
        self.nodes
            .extend(pieces.into_iter().map(|p| Node::new(p, Some(i), predicted)));
        let count = self.nodes.len() - first;
        self.nodes[i].children = Some((first, count));
        first..first + count
    }

    /// Per direction (u, v) the line of a jump in the middle half of `piece` nearest its middle, none where there is
    /// none. A line of a jump is a joint of the surface across which a derivative up to the third may jump
    /// ([`pm_geometry::Singularity::limits_patches`]), named by the surface ([`SurfaceEval::singularities`]): the one
    /// source of these lines.
    ///
    /// # Cost
    /// The singular lines of the surface over `piece` (see each type), one allocation.
    fn jumps(&self, piece: Box2) -> [Option<f64>; 2] {
        let middle = piece.center();
        let mut nearest: [Option<f64>; 2] = [None, None];
        // Asked over the piece, as its spans are, and kept in its middle half.
        for line in self.surface.singularities(piece) {
            let k = line.across();
            let (lo, hi) = (piece.min.component(k), piece.max.component(k));
            let (from, to) = (lo + (hi - lo) / 4.0, hi - (hi - lo) / 4.0);
            let in_half = compare_exact(
                from,
                line.at,
                "a line of a jump against the middle half of the piece, a choice",
            ) != Ordering::Greater
                && compare_exact(
                    line.at,
                    to,
                    "a line of a jump against the middle half of the piece, a choice",
                ) != Ordering::Greater;
            if !line.limits_patches() || !in_half {
                continue;
            }
            let closer = nearest[k].is_none_or(|best| {
                compare_exact(
                    (line.at - middle.component(k)).abs(),
                    (best - middle.component(k)).abs(),
                    "distances of lines of a jump from the middle, the nearest of which is taken; on a tie the first",
                ) == Ordering::Less
            });
            if closer {
                nearest[k] = Some(line.at);
            }
        }
        nearest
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
            let b = *tree.with_patch(k);
            let a = tree
                .approximation(k)
                .expect("a NURBS within one piece has its exact patch");
            assert_eq!(a.patch.region(), piece);
            assert_eq!(b.deviation, 0.0);
            assert_eq!(
                b.core_space,
                Box3::from_points(a.patch.hull()),
                "the box of the control points of the piece"
            );
            assert_eq!(
                b.space,
                s.bounding_box(piece).intersection(&b.core_space),
                "the meet of both"
            );
            assert_eq!(b.oriented, a.patch.oriented_box());
            assert_eq!(b.exact, s.oriented_box(piece));
            assert_eq!(b.cone, s.normal_cone(piece));
            assert!(b.patched && !b.is_coarse());
            // The size of the node: the smaller diagonal of both boxes that hold it, here the meet.
            assert_eq!(b.size(), b.space.diagonal().min(b.core_space.diagonal()));
            assert!(b.size() <= s.bounding_box(piece).diagonal());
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
    fn the_bounds_of_a_node_with_a_taylor_patch_are_the_meet_of_both_sources() {
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        let mut tree = Tree::new(&s, range);
        let mut nodes: Vec<usize> = tree.children(Tree::ROOT).collect();
        let grandchildren: Vec<usize> = nodes.clone().into_iter().flat_map(|k| tree.children(k)).collect();
        nodes.extend(grandchildren);
        for k in nodes {
            let piece = tree.piece(k);
            let b = *tree.with_patch(k);
            let a = tree.approximation(k).expect("a blend has Taylor patches");
            assert!(b.deviation > 0.0, "a Taylor patch deviates");
            assert_eq!(b.core_space, Box3::from_points(a.patch.hull()));
            assert_eq!(
                b.space,
                s.bounding_box(piece).intersection(&b.core_space.expanded(b.deviation))
            );
            assert_eq!(b.oriented, a.patch.oriented_box());
            let exact = s.normal_cone(piece);
            let narrower = if a.normal_cone.half_angle() < exact.half_angle() {
                a.normal_cone
            } else {
                exact
            };
            assert_eq!(b.cone, narrower);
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
    fn a_node_gets_its_patch_where_its_predicted_deviation_is_fine_or_on_demand() {
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        let mut tree = Tree::new(&s, range);
        // The root has no prediction: its patch is built, and coarse.
        let root = *tree.bounds(Tree::ROOT);
        assert!(root.patched && root.is_coarse(), "{root:?}");
        // Its children inherit a sixteenth of its deviation, too coarse still: the exact enclosures alone.
        let kids: Vec<usize> = tree.children(Tree::ROOT).collect();
        for &k in &kids {
            let predicted = root.deviation / DEVIATION_FALL_PER_SPLIT;
            assert_eq!(tree.nodes[k].predicted, Some(predicted));
            let fine = predicted <= NODE_APPROXIMATION_SHARE * s.bounding_box(tree.piece(k)).diagonal();
            assert_eq!(tree.bounds(k).patched, fine);
            if !fine {
                assert!(tree.approximation(k).is_none());
                assert_eq!(tree.bounds(k).space, s.bounding_box(tree.piece(k)));
                // On demand the patch is built, and the enclosures are those of both.
                assert!(tree.with_patch(k).patched);
                assert!(tree.approximation(k).is_some());
            }
        }
    }

    #[test]
    fn a_surface_without_a_patch_is_enclosed_exactly() {
        let s = plane();
        let mut tree = Tree::new(&s, Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(3.0, 1.0)));
        for k in tree.children(Tree::ROOT) {
            let piece = tree.piece(k);
            let b = *tree.with_patch(k);
            assert!(tree.approximation(k).is_none(), "an analytic surface has no patch");
            assert_eq!(b.space, s.bounding_box(piece));
            assert_eq!(b.core_space, b.space);
            assert_eq!(b.oriented, s.oriented_box(piece));
            assert_eq!(b.cone, s.normal_cone(piece));
            assert_eq!(b.derivatives, s.derivative_bounds(piece));
            assert_eq!((b.deviation, b.angle, b.patched), (0.0, 0.0, false));
        }
    }

    #[test]
    fn a_node_across_a_knot_of_a_rational_surface_is_split_at_the_knot() {
        // A rational cubic in u over two pieces with the knot at 0.4, linear in v: across the knot a Taylor patch of
        // degree 2 (the third derivatives may jump there), coarse, split at the knot into the exact pieces.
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
        let root = tree.approximation(Tree::ROOT).expect("a Taylor patch across the knot");
        assert!(
            !root.patch.is_rational() && root.deviation.position.value() > 0.0,
            "{:?}",
            root.deviation
        );
        let kids = tree.children(Tree::ROOT);
        let cut: Vec<f64> = pieces(&tree, kids.clone()).iter().map(|p| p.max.x).collect();
        assert!(
            cut.contains(&0.4),
            "split at the knot: {:?}",
            pieces(&tree, kids.clone())
        );
        for k in kids {
            tree.with_patch(k);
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
                tree.with_patch(k);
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
    #[test]
    fn a_patched_tree_inherits_cut_patches_and_refreshes_them_with_their_own() {
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        let mut tree = Tree::patched(&s, range);
        let root = *tree.bounds(Tree::ROOT);
        assert!(root.patched && !tree.inherited(Tree::ROOT) && !tree.refresh(Tree::ROOT));
        let kids: Vec<usize> = tree.children(Tree::ROOT).collect();
        assert_eq!(kids.len(), 2, "halved");
        for &k in &kids {
            // The patch of the root cut to the piece, with its deviation.
            let piece = tree.piece(k);
            assert!(tree.inherited(k));
            let inherited = *tree.bounds(k);
            assert_eq!(inherited.deviation, root.deviation);
            let a = *tree.approximation(k).expect("cut from the root");
            assert_eq!(a.patch.region(), piece);
            for uv in grid(piece) {
                let p = s.eval(uv.x, uv.y);
                assert!(inherited.space.contains(p), "{p:?} at {uv:?}");
                assert!(inherited.cone.contains(s.normal(uv.x, uv.y)), "the normal at {uv:?}");
            }
            // Its own Taylor patch, once.
            assert!(tree.refresh(k));
            assert!(!tree.inherited(k) && !tree.refresh(k));
            let own = *tree.bounds(k);
            assert!(own.deviation < inherited.deviation, "{own:?} against {inherited:?}");
            // The general case: its own approximation from scratch.
            let fresh = s.approximate(piece).expect("a Taylor patch");
            assert_eq!(own.deviation, fresh.deviation.position.value());
        }
    }

    #[test]
    fn a_node_takes_its_own_approximation_on_demand_where_it_inherited_one_or_was_enclosed_by_closed_forms() {
        // Inherited: the same as a refresh, then nothing more to build.
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        let mut tree = Tree::patched(&s, range);
        assert!(!tree.own_approximation(Tree::ROOT), "the root has its own");
        let kid = tree.children(Tree::ROOT).start;
        assert!(tree.inherited(kid));
        assert!(tree.own_approximation(kid));
        assert!(!tree.inherited(kid) && !tree.own_approximation(kid));
        let own = s.approximate(tree.piece(kid)).expect("a Taylor patch");
        assert_eq!(tree.bounds(kid).deviation, own.deviation.position.value());
        // An extrusion of a circle has conic parameter lines: enclosed by its closed forms, its patch built on demand.
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let extrusion = Surface::Extrusion(Arc::new(pm_geometry::ExtrusionSurface::new(circle, Vec3::Z)));
        assert!(extrusion.has_conic_parameter_lines());
        let piece = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        let mut tree = Tree::patched(&extrusion, piece);
        assert!(tree.approximation(Tree::ROOT).is_none() && !tree.bounds(Tree::ROOT).patched);
        assert!(tree.own_approximation(Tree::ROOT));
        let built = *tree.approximation(Tree::ROOT).expect("built on demand");
        assert_eq!(built.patch.region(), piece);
        assert!(tree.bounds(Tree::ROOT).patched && !tree.own_approximation(Tree::ROOT));
        // A plane has no patch: nothing to build.
        let p = plane();
        let mut tree = Tree::patched(&p, piece);
        assert!(!tree.own_approximation(Tree::ROOT) && tree.approximation(Tree::ROOT).is_none());
    }

    #[test]
    fn a_tree_patched_in_quarters_quarters_its_nodes_where_a_tree_of_halves_halves_them() {
        let s = box_blend();
        let range = s.domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0))).range;
        // A square of the parameters within the range.
        let side = (range.max.x - range.min.x).min(range.max.y - range.min.y);
        let range = Box2::new(range.min, range.min + Vec2::new(side, side));
        let mut halves = Tree::patched(&s, range);
        assert_eq!(halves.children(Tree::ROOT).len(), 2);
        let mut tree = Tree::patched_in_quarters(&s, range);
        assert!(tree.bounds(Tree::ROOT).patched);
        let kids = tree.children(Tree::ROOT);
        let mid = range.center();
        let quarters = [
            Box2::new(range.min, mid),
            Box2::new(Vec2::new(mid.x, range.min.y), Vec2::new(range.max.x, mid.y)),
            Box2::new(Vec2::new(range.min.x, mid.y), Vec2::new(mid.x, range.max.y)),
            Box2::new(mid, range.max),
        ];
        assert_eq!(pieces(&tree, kids.clone()), quarters);
        let kids: Vec<usize> = kids.collect();
        for &k in &kids {
            // Cut from the patch of the root, refreshed with its own, as in a tree of halves.
            assert!(tree.inherited(k) && tree.approximation(k).is_some());
            assert!(tree.refresh(k) && !tree.inherited(k));
        }
    }

    #[test]
    fn a_patched_tree_encloses_a_surface_of_conic_lines_exactly() {
        let s = plane();
        let piece = Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(3.0, 1.0));
        let mut tree = Tree::patched(&s, piece);
        let root = *tree.bounds(Tree::ROOT);
        assert!(!root.patched && tree.approximation(Tree::ROOT).is_none());
        assert_eq!(root.space, s.bounding_box(piece));
        assert_eq!(root.cone, s.normal_cone(piece));
        assert!(!tree.refresh(Tree::ROOT));
        // Halved at the middle across the longer side.
        let kids = tree.children(Tree::ROOT);
        let kids = pieces(&tree, kids);
        assert_eq!(
            kids,
            vec![
                Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(1.0, 1.0)),
                Box2::new(Vec2::new(1.0, -2.0), Vec2::new(3.0, 1.0)),
            ]
        );
    }
}
