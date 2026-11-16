//! The search for start points of a pair in which one side enters by its signed distance d, the implicit way (see the
//! deviations of the module above): only the other side P is subdivided, in a tree enclosed by its patches
//! ([`crate::patch_tree::Tree::patched`]), and the start points are the zeros of f = d ∘ S_P along the rims of the
//! leaves of P: in closed form where a rim line has one against the implicit surface, otherwise in the zones where the
//! boundary of the patch of the leaf comes within its deviation of the implicit surface, each resolved on the exact
//! line ([`Search::patch_rim_roots`]), or isolated along the exact line by a Lipschitz constant where a leaf has no
//! patch. The bounds of the range of the implicit side are searched on the patches of the leaves near them and of
//! their descendants ([`Search::range_starts`]). The helper for a rim on a patch, also for the way along the cross
//! sections: [`PatchRim`] and [`Search::patch_rim_roots`], or per line [`Search::line_rim_starts`].
//!
//! The search intersects no curve with the exact surface P, and projects onto P nowhere: the signed distance of the
//! implicit side is in closed form, P is evaluated along the exact lines of the rims and at the points that Newton
//! pulls onto both surfaces. Two exceptions remain, each with its reason at its place: where P is analytic (it has no
//! patches), the bounds of the implicit range are intersected with it in closed form ([`Search::range_starts`]); and
//! where a rim may run along the implicit surface within the tolerance (the whole line, or a stretch the isolation
//! cannot resolve), the general intersection of the line decides that run of the band as a whole
//! ([`Search::line_rim_starts`]). Where P has no patch and its line no bound, the rim is an undecided region with the
//! reason [`crate::UncertainReason::NoBound`].

use pm_geometry::{
    Approach, ApproachBuffers, Approximation, Curve, CurveEval, DISTANCE_LIPSCHITZ, Implicit, NormalCone,
    ParameterAxis, Segment, Surface, SurfaceEval, SurfaceSide,
};
use std::cmp::Ordering;

use crate::march::{GuidePoint, Side};

use pm_numerics::{
    Box2, Box3, Comparison, Enclosure, Isolated, Lipschitz, Range, Roots, SolveError, Vec2, Vec3, classify,
    compare_exact, is_sliver, larger_exact, largest_exact, parameter_resolution_at, smaller_exact, smallest_exact,
};

use super::{
    Candidate, FoundTouches, KnownTouch, PieceOutcome, Rim, RimLine, RimPiece, RimWay, SUBDIVISION_MAX_PAIRS,
    SUBDIVISION_MAX_WITH_TOUCHES, Search, TANGENCY_ASK_SHRINK, TANGENCY_CANDIDATE_ANGLE, below_minimum_size,
    patch_rims_on, rims_on, swapped,
};
use crate::curve_surface::closed_form;
use crate::patch_tree::{NODE_APPROXIMATION_SHARE, NodeBounds, Tree};
use crate::surface_surface::Raw;
use crate::{Contact, Hints, IntersectionError, PROJECTION_TARGET, UncertainReason, surface_distance};

/// A signed distance d by which a side enters the search for start points: a function of space that vanishes on the
/// surface of the side and changes by at most [`DISTANCE_LIPSCHITZ`] times as much as the point moves, with its
/// gradient and a cone of its gradients over a box. The signed distance of an implicit surface
/// ([`Surface::implicit`]) is one; the way along the cross sections takes another (see the module [`super::sections`]).
pub(crate) trait Level: Copy {
    /// d at `p` and its gradient there, a unit vector.
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3);

    /// A cone that surely contains the gradient of d at every point of `bounds`; every direction where it makes no
    /// statement.
    ///
    /// # Preconditions
    /// `bounds` is finite and not empty.
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone;

    /// A range that surely holds d over the convex hull of `points`, where d has a shape that gives one cheaply;
    /// empty otherwise (the default).
    ///
    /// # Preconditions
    /// `points` is not empty.
    fn hull_range(&self, points: impl Iterator<Item = Vec3> + Clone) -> Option<Range> {
        let _ = points;
        None
    }
}

impl Level for Implicit<'_> {
    /// [`Implicit::signed_distance`].
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        Implicit::signed_distance(self, p)
    }

    /// [`Implicit::gradient_cone`].
    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        Implicit::gradient_cone(self, bounds)
    }

    /// Where s · d is convex ([`Implicit::convex_sign`], a plane, a cylinder, a sphere): s · d lies above its tangent
    /// plane at the centroid c of the points, s · d(c) + s · ∇d(c) · (x − c), whose least value over the hull is that
    /// at one of the points, and below the largest of its values at the points, the largest of a convex function over
    /// a convex hull. Empty for a cone and a torus.
    ///
    /// Decision: besides the distance at the centre of a box less half its diagonal and the first order along the
    /// cone of the gradients ([`Search::beyond_extent`]), for the pieces of P against the most common implicit
    /// surfaces: on one side it needs no slack for the turn of the gradients, and on the other none for the size of
    /// the piece. On the rounds of radius 49 on guided lofts, half of the pieces of the implicit way fell away, the
    /// most of them only below a third of their distance from the cylinder.
    ///
    /// # Cost
    /// One signed distance per point and one at the centroid.
    fn hull_range(&self, points: impl Iterator<Item = Vec3> + Clone) -> Option<Range> {
        let sign = self.convex_sign()?;
        let count = points.clone().count();
        let centre = points.clone().fold(Vec3::ZERO, |sum, p| sum + p) * (1.0 / count as f64);
        let (at_centre, gradient) = Implicit::signed_distance(self, centre);
        let tangent = smallest_exact(
            points.clone().map(|p| sign * (at_centre + gradient.dot(p - centre))),
            f64::INFINITY,
            "values of a tangent plane at points, the least of which bounds it over their hull; a tie changes nothing",
        );
        let largest = largest_exact(
            points.map(|p| sign * Implicit::signed_distance(self, p).0),
            f64::NEG_INFINITY,
            "values of a convex function at points, the largest of which bounds it over their hull; a tie changes \
             nothing",
        );
        Some(Range::spanning(sign * tangent, sign * largest))
    }
}

impl Search<'_> {
    /// The start points of the implicit way with the side `implicit`, the candidates for singular points from its
    /// suspicious leaves, and the touches along rims to `touches`, see the module. The nodes of a tree of the other
    /// side P enclosed by its patches ([`Tree::patched`]) are visited from its root in the order of a list (level by
    /// level); per node, with its enclosures ([`Search::judge`]):
    ///
    /// - it falls away where its box, grown by the tolerance, misses the space of the region, or where the box lies
    ///   farther than the tolerance from the implicit surface over its range: D(centre) > h + tol, with D the distance
    ///   from that part of the surface (its projection in closed form) and h half the diagonal of the box
    ///   ([`Lipschitz::excludes`] with [`DISTANCE_LIPSCHITZ`] and the tolerance as the accuracy), since every point
    ///   within the tolerance of the box lies within h + tol of its centre; or where d stays beyond the tolerance by
    ///   its first order along the gradients over the box ([`Search::beyond_tolerance`]). These replace the overlap of
    ///   the boxes of the general way and the separation of their oriented boxes.
    /// - It falls away where its box lies in one of the zones `zones` (see [`KnownTouch`]): every point at which P
    ///   meets the implicit surface over the node lies in the box, and in a strip the surfaces meet only on its known
    ///   curve, in a ball only along the half branches of its crossing, which the crossing traces itself, in a capsule
    ///   only in the touch about its point. The box of P alone decides, because the implicit side has no piece. So
    ///   does it in the strip about one of the touches `found`.
    /// - It is a leaf where its normal cone is separated from the cone of the gradients of d over its box
    ///   ([`Implicit::gradient_cone`]). ∇f = (∇d · S_u, ∇d · S_v) vanishes exactly where the normal of P is parallel to
    ///   the gradient of d at its point, so f has no critical point over a leaf: no closed branch, which would enclose
    ///   an extremum of f, and no singular point, where ∇f = 0 on f = 0; every branch over the leaf crosses its rim.
    ///   This is the guarantee of Sederberg and Meyers with the gradients of d over the box as the normal cone of the
    ///   other side. Likewise where f is monotone along u or along v over the node: one component of ∇f keeps its sign
    ///   ([`keeps_sign`] over the coefficients of the derivative of the patch, widened by the deviation of the
    ///   derivative). Decision: the monotonicity besides the cones, as the way along the cross sections takes it along
    ///   v: it holds over nodes whose normals turn too far for separated cones while the branch runs across one
    ///   direction; on the rounds of guided lofts it took a fifth of the nodes. Rejected: the cones alone.
    /// - Where none of these holds with the enclosures widened by the deviations of an inherited patch but one holds
    ///   without the widening, the node takes an approximation of its own ([`Tree::refresh`]) and is judged again: the
    ///   test is undecided only because of the deviations, which its own patch lowers by about the factor of the
    ///   levels it lies below the one it inherited.
    /// - It is a suspicious leaf where its box is below the minimum size: its candidate as in the general way
    ///   ([`Search::suspicious`]), from the centre of its box and the foot of that on the implicit side, and classified
    ///   at once where it is a touch along a curve ([`Search::bottom_touch`]).
    /// - Otherwise it is split ([`Tree::children`]), its children at the end of the list. At [`SUBDIVISION_MAX_PAIRS`]
    ///   nodes the touches the geometry knows are looked for ([`Search::search_known_touches`]); with one, the strips
    ///   about them take away what lies along them, and the search goes on up to [`SUBDIVISION_MAX_WITH_TOUCHES`]. A
    ///   long touch spends the breadth long before a node reaches the minimum size, and a fitted blend, whose curvature
    ///   along its contact curve is noise of 10⁻⁸, does not show its touch flat across the region at the bottom
    ///   either: a round against a plane that lies on its support, along a circle of 840 mm. Rejected: looking for
    ///   them before every subdivision, which every pair without a touch would pay for.
    ///
    /// Then the rims of the leaves are searched per line ([`Search::rim_starts`]): on the patch of the leaf where it
    /// has one, otherwise along the exact line; and the bounds of the range of the implicit side where leaves reach
    /// them ([`Search::range_starts`]).
    ///
    /// Decision: the nodes of P are enclosed by their patches, cut from the patch of the parent, and the rims are
    /// searched on the boundaries of the patches, the exact surface evaluated only in the zones the patches leave.
    /// Measured on the rounds of radius 49 on guided lofts (bug report 2026-11-09-021225): with the exact enclosures
    /// (interval arithmetic of the guided loft, about 25 µs per piece) the cones of pieces of 8 mm had half angles of
    /// 0.5 to 1.1 rad where those of their patches had 0.01 to 0.2, so the subdivision went 3,600 to 6,000 pieces deep
    /// (90 to 150 ms) before the exact cones separated, and the isolation along the exact lines evaluated the guided
    /// loft some hundred times per rim (up to 1.6 s per intersection). Rejected: the exact enclosures with the patches
    /// as a second source where they decide (the meet of the general way), which pays the exact ones on every node;
    /// the exact enclosures alone, the state before. An earlier measurement against the patches (on the part tests in
    /// sum, with a new patch per piece and the extent along the gradient from the oriented box of the patch) found
    /// no gain; per call the exact enclosures were the cost.
    ///
    /// # Errors
    /// Those of a candidate at the bottom ([`Search::bottom_touch`]) and of the general intersection of a line
    /// ([`Search::line_starts`]); beyond the limits of the nodes above the open pieces, and where a root along a rim
    /// is not found its piece of the rim, are undecided regions.
    ///
    /// # Cost Per node a cut patch (about a microsecond: de Casteljau and the cone of the normal of a bicubic patch)
    /// and a projection onto the implicit side in closed form, for those near it a signed distance and a cone; an
    /// approximation of P (about 20 µs on a guided loft) at the root and where a node's own one decides; about
    /// log₂(size / leaf) levels in one parameter plane where the general way takes 2 · log₂ in two. Then per rim the
    /// search of its patch (see [`Search::rim_starts`]), and at most four general intersections for the bounds of the
    /// implicit range.
    pub(super) fn implicit_start_points(
        &self,
        implicit: Side,
        zones: &[KnownTouch],
        hints: &Hints,
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        let side = implicit.other();
        let surface = self.pair.surface(side);
        let distance = self
            .pair
            .surface(implicit)
            .implicit()
            .expect("the implicit side of a search has a signed distance");
        let min_size = self.min_size();
        let mut tree = Tree::patched(surface, self.uv(side));
        let mut nodes = vec![Tree::ROOT];
        // Per node of the tree the size of the last of its ancestors (or itself) that asked for a crest, none where
        // none did: it asks again only once it is smaller by [`TANGENCY_ASK_SHRINK`].
        let mut asked: Vec<Option<f64>> = vec![None];
        let mut leaves: Vec<usize> = Vec::new();
        // The leaves and the suspicious leaves: where P comes near the implicit surface.
        let mut near: Vec<usize> = Vec::new();
        let mut candidates = Vec::new();
        let mut next = 0;
        let recording = pm_trace::Trace::records_steps();
        let mut log: Vec<(u32, PieceOutcome, Box2)> = Vec::new();
        let mut level_ends: Vec<Option<u64>> = Vec::new();
        let (mut level, mut level_end) = (0u32, 1usize);
        while next < nodes.len() {
            if next == level_end {
                if recording {
                    level_ends.push(pm_trace::Trace::now());
                }
                level += 1;
                level_end = nodes.len();
            }
            let i = nodes[next];
            next += 1;
            let piece = tree.piece(i);
            pm_trace::Trace::count(pm_trace::Counter::SubdivisionPairs, 1);
            let mut note = |outcome: PieceOutcome| {
                if recording {
                    log.push((level, outcome, piece));
                }
            };
            let judged = loop {
                let bounds = *tree.bounds(i);
                // A patch of the node's own whose deviation exceeds the node is met with the exact box and cone
                // ([`Tree::patched`]); the extent along the gradients is then that of the exact surface too.
                let useless = bounds.deviation_exceeds_node() && !tree.inherited(i);
                let patch = tree.approximation(i).filter(|_| !useless);
                let judge = |widened| self.judge(distance, implicit, piece, &bounds, patch, widened, zones, found);
                if let Some(outcome) = judge(true) {
                    break Some(outcome);
                }
                // Decided without the widening only; or undecided with an inherited patch that is coarse for the
                // node where its own is predicted fine, or whose deviation exceeds the node: its own patch may
                // decide, and its children inherit that one.
                if !tree.inherited(i) {
                    break None;
                }
                let coarse = (bounds.is_coarse() && tree.fine_on_refresh(i)) || bounds.deviation_exceeds_node();
                if !(coarse || judge(false).is_some()) || !tree.refresh(i) {
                    break None;
                }
            };
            let bounds = *tree.bounds(i);
            match judged {
                Some(PieceOutcome::Leaf) => {
                    note(PieceOutcome::Leaf);
                    leaves.push(i);
                    near.push(i);
                    continue;
                }
                Some(outcome) => {
                    note(outcome);
                    continue;
                }
                None => {}
            }
            // A piece that is nearly flat and comes near the other surface without a test deciding it may lie on a
            // touch: a crest of the gap through it, where there is one, decides the ribbon about itself, and with it
            // this piece where it lies in the ribbon.
            let narrow = |cone: &NormalCone| {
                !cone.is_all()
                    && compare_exact(
                        cone.half_angle(),
                        TANGENCY_CANDIDATE_ANGLE,
                        "a half angle of a cone against the bound of a candidate of a touch, a choice of the search: \
                         the bound is the decision",
                    ) != Ordering::Greater
            };
            // Both sides nearly flat there: the piece, and the other surface over its box (not about an apex or an
            // axis, where the gradients of its distance turn all the way round).
            let flat = narrow(&bounds.cone) && narrow(&distance.gradient_cone(&bounds.space));
            let due = asked[i].is_none_or(|last| {
                compare_exact(
                    piece.diagonal(),
                    TANGENCY_ASK_SHRINK * last,
                    "the size of a piece against that of the one that last asked, a choice of the search: the bound \
                     is the decision",
                ) != Ordering::Greater
            });
            if flat && due {
                asked[i] = Some(piece.diagonal());
                if self.seek_crest(side, piece, None) && self.in_crest(side, piece) {
                    note(PieceOutcome::Away);
                    continue;
                }
            }
            // A piece no crest explains may lie on the other surface, at the rim of where it does, or apart from it as
            // a whole ([`Search::seek_flat`]).
            // Asked of a nearly flat piece, and of any piece whose middle lies within a few tolerances of the other
            // surface: one that lies on it as a whole is found at its size, not piece by piece once its normals are
            // narrow.
            let middle = piece.center();
            let near_middle = compare_exact(
                distance.signed_distance(surface.eval(middle.x, middle.y)).0.abs(),
                super::REGION_ASK * self.tol,
                "the distance of the middle of a piece against the tolerance, a choice of when to ask",
            ) != Ordering::Greater;
            if (flat || near_middle) && self.seek_flat(side, piece) != super::Flat::Open {
                note(PieceOutcome::Away);
                continue;
            }
            if below_minimum_size(bounds.size(), min_size) {
                note(PieceOutcome::Suspicious);
                // The search for the critical point starts from the centre of the exact box, as in the general way: at
                // a degenerate corner (a plane through the end line of a twisted ruled loft) the classification of the
                // candidates depends on where they start, and the box of the patch is no image of the piece.
                let centre = surface.bounding_box(piece).center();
                let foot = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).0;
                let start = GuidePoint {
                    position: centre,
                    uv_a: piece.center(),
                    uv_b: foot,
                };
                if let Some(c) = self.suspicious(if side == Side::A { start } else { swapped(start) }) {
                    self.bottom_touch(&c.point, hints, zones, touches, found)?;
                    candidates.push(c);
                }
                near.push(i);
                continue;
            }
            let children = tree.children(i);
            if nodes.len() + children.len() > SUBDIVISION_MAX_PAIRS {
                self.search_known_touches(touches, found)?;
                if found.strips.is_empty() || nodes.len() + children.len() > SUBDIVISION_MAX_WITH_TOUCHES {
                    // The pieces still open, this one and those after it in the list, are undecided regions, each with
                    // the whole range of the implicit side.
                    let whole = self.uv(implicit);
                    let open = std::iter::once(i).chain(nodes[next..].iter().copied());
                    self.undecided_pieces(open.map(|k| match side {
                        Side::A => [tree.piece(k), whole],
                        Side::B => [whole, tree.piece(k)],
                    }));
                    break;
                }
            }
            note(PieceOutcome::Split);
            asked.resize(asked.len().max(children.end), None);
            for child in children.clone() {
                asked[child] = asked[i];
            }
            nodes.extend(children);
        }
        if recording {
            level_ends.push(pm_trace::Trace::now());
        }
        self.trace_subdivision(side, &log, &level_ends);
        let other = self.uv(implicit);
        // A leaf inside an undecided region gives only start points there, which start nothing.
        let inside = |piece: Box2| match side {
            Side::A => self.inside_undecided(piece, other),
            Side::B => self.inside_undecided(other, piece),
        };
        leaves.retain(|&i| !inside(tree.piece(i)));
        // A leaf whose inherited patch deviates by more than the leaf (its cones decided it, see
        // [`Search::judge`]) takes its own before its rims are searched on it: the deviation of the inherited one says
        // nothing about the rims, and each zone of a rim would cover it.
        for &i in &leaves {
            if tree.inherited(i) && tree.bounds(i).deviation_exceeds_node() {
                tree.refresh(i);
            }
        }
        let mut exact: Vec<Rim> = Vec::new();
        let mut patched: Vec<PatchRim<'_>> = Vec::new();
        for &i in &leaves {
            let piece = tree.piece(i);
            // A leaf whose patch still deviates by more than the leaf (its own, met with the exact enclosures, see
            // [`Tree::patched`]) is searched along the exact lines: its patch says nothing about its rims.
            let useless = tree.bounds(i).deviation_exceeds_node();
            match tree.approximation(i).filter(|_| !useless) {
                Some(approximation) => patched.extend(patch_rims_on(side, piece, other).map(|(rim, at)| PatchRim {
                    rim,
                    at,
                    approximation,
                })),
                None => exact.extend(rims_on(side, piece, other)),
            }
        }
        let mut starts = self.rim_starts(distance, exact, patched, touches)?;
        self.range_starts(implicit, &mut [(tree, near)], &mut starts, touches)?;
        Ok((starts, candidates))
    }

    /// What the tests of the implicit way decide for a node of P over `piece` with the enclosures `bounds` and its
    /// approximation `patch` where it has one (see [`Search::implicit_start_points`]): [`PieceOutcome::Away`] or
    /// [`PieceOutcome::Leaf`], none where neither holds. With `widened`, the enclosures that hold the exact surface
    /// (the box and the cone grown by the deviations of the patch); without, those of the patch alone, which decide
    /// only whether a patch of the node's own may. Away by the box against the region, the distance at its centre, the
    /// range of a convex d over the hull of the patch ([`Level::hull_range`]) and the first order along the gradients
    /// ([`Search::beyond_extent`]), or by a zone; a leaf by separated cones or a monotone f along u or v.
    ///
    /// # Cost
    /// A projection onto the implicit side in closed form; for a node near it a signed distance, the cone of the
    /// gradients and the extent along their axis (over the coefficients of the patch, or of the exact surface where
    /// the node has no patch).
    #[allow(clippy::too_many_arguments)]
    fn judge(
        &self,
        distance: Implicit<'_>,
        implicit: Side,
        piece: Box2,
        bounds: &NodeBounds,
        patch: Option<&Approximation>,
        widened: bool,
        zones: &[KnownTouch],
        found: &FoundTouches,
    ) -> Option<PieceOutcome> {
        let (space, cone, deviation) = if widened {
            (bounds.space, bounds.cone, bounds.deviation)
        } else {
            (bounds.core_space, bounds.core_cone, 0.0)
        };
        // In the part of a ribbon a crest explains, the band of the crest is all the surfaces hold.
        if self.in_crest(implicit.other(), piece) {
            return Some(PieceOutcome::Away);
        }
        let half = space.diagonal() / 2.0;
        let centre = space.center();
        let from_range = surface_distance::project(self.pair.surface(implicit), centre, self.uv(implicit)).1;
        if !space.expanded(self.tol).intersects(&self.region.space)
            || Lipschitz::excludes(from_range, DISTANCE_LIPSCHITZ, half, self.tol)
        {
            return Some(PieceOutcome::Away);
        }
        // The range of d over the hull of the patch, widened by its deviation (d is 1-Lipschitz), beyond the tolerance
        // on one side.
        if let Some(along) = patch.and_then(|a| distance.hull_range(a.patch.hull()))
            && (classify(along.lo() - deviation, self.tol) == Comparison::Greater
                || classify(along.hi() + deviation, self.tol) == Comparison::Less)
        {
            return Some(PieceOutcome::Away);
        }
        let at_centre = distance.signed_distance(centre).0;
        let gradients = distance.gradient_cone(&space);
        if !gradients.is_all() {
            let g = gradients.axis();
            let (lo, hi) = match patch {
                Some(a) => {
                    let along = Range::hull(a.patch.hull().map(|p| g.dot(p))).expect("a patch has coefficients");
                    (along.lo() - deviation, along.hi() + deviation)
                }
                None => self.pair.surface(implicit.other()).extent_along(piece, g),
            };
            if self.beyond_extent(&space, at_centre, &gradients, (lo, hi)) {
                return Some(PieceOutcome::Away);
            }
        }
        if zones.iter().any(|z| z.holds(&space)) || found.holds(&[space]) {
            return Some(PieceOutcome::Away);
        }
        // f has no critical point where the normals part from the gradients, or where f is monotone along u or v.
        let monotone = |along_u: bool| {
            patch.is_some_and(|a| {
                let slope = if !widened {
                    0.0
                } else if along_u {
                    a.deviation.u_derivative.value()
                } else {
                    a.deviation.v_derivative.value()
                };
                !a.patch.is_rational() && keeps_sign(&gradients, a.patch.partial_coefficients(along_u), slope)
            })
        };
        (cone.is_separated(&gradients) || monotone(true) || monotone(false)).then_some(PieceOutcome::Leaf)
    }

    /// True if the signed distance d stays beyond the tolerance over the piece `piece` of P (with its box `space`, d
    /// at the centre of the box `at_centre`, and the cone `gradients` of the gradients of d over the box): with the
    /// extent of the exact surface along the axis of the cone ([`SurfaceEval::extent_along`]), see
    /// [`Search::beyond_extent`]. False where the cone makes no statement.
    ///
    /// # Cost
    /// The extent of the piece along one direction, as much as its box.
    pub(super) fn beyond_tolerance(
        &self,
        surface: &Surface,
        piece: Box2,
        space: &Box3,
        at_centre: f64,
        gradients: &NormalCone,
    ) -> bool {
        !gradients.is_all()
            && self.beyond_extent(
                space,
                at_centre,
                gradients,
                surface.extent_along(piece, gradients.axis()),
            )
    }

    /// True if the signed distance d stays beyond the tolerance over a piece of P with the box `space`, d at the centre
    /// of the box `at_centre`, the cone `gradients` of the gradients of d over the box (axis g and half angle γ) and
    /// the extent (lo, hi) of the piece along g: d(p) − d(c) = ∫ ∇d · (p − c) along the segment from the centre c to
    /// p, which lies in the box, and ∇d differs from g by at most the chord 2 · sin(γ / 2) ≤ γ there, so d(p) lies
    /// within γ · h (h half the diagonal of the box) of d(c) + g · (p − c), whose range over the piece is its extent
    /// along g less g · c.
    ///
    /// Decision: besides the distance at the centre less half the diagonal, not instead of it. Two surfaces side by
    /// side, with parallel normals a little farther apart than the tolerance (a swept circle along the crescent it
    /// touches), part by the distance at the centre only for pieces smaller than their gap, which along the whole
    /// curve where they come near costs more pieces than [`SUBDIVISION_MAX_PAIRS`]; along the gradient a flat piece
    /// is thin long before, as the general way parts its pairs along their normals. Rejected: that test of the
    /// general way on the boxes of both sides, where the implicit side has no piece.
    ///
    /// # Preconditions
    /// `gradients` makes a statement (not every direction).
    ///
    /// # Cost
    /// O(1).
    fn beyond_extent(&self, space: &Box3, at_centre: f64, gradients: &NormalCone, (lo, hi): (f64, f64)) -> bool {
        let base = gradients.axis().dot(space.center());
        let slack = gradients.half_angle() * space.diagonal() / 2.0;
        // The bounds of the distance over the piece beyond the tolerance on one side; within it the piece may meet
        // the implicit surface, and it stays.
        classify(at_centre + (hi - base) + slack, self.tol) == Comparison::Less
            || classify(at_centre + (lo - base) - slack, self.tol) == Comparison::Greater
    }

    /// The start points on the rims of the leaves of P, the rims `exact` searched along the exact lines and `patched`
    /// on the boundaries of the patches of their leaves, in the order of their lines: per line
    /// [`Search::line_rim_starts`].
    ///
    /// # Errors
    /// Those of [`Search::line_rim_starts`].
    ///
    /// # Cost
    /// A sort of the rims, then [`Search::line_rim_starts`] per line.
    fn rim_starts(
        &self,
        distance: impl Level,
        mut exact: Vec<Rim>,
        mut patched: Vec<PatchRim<'_>>,
        touches: &mut Vec<Raw>,
    ) -> Result<Vec<GuidePoint>, IntersectionError> {
        let order = |x: &Rim, y: &Rim| {
            x.line.key().cmp(&y.line.key()).then(compare_exact(
                x.t0,
                y.t0,
                "the starts of rims on one line, ends of pieces of one subdivision, sorted exactly",
            ))
        };
        exact.sort_by(order);
        patched.sort_by(|x, y| order(&x.rim, &y.rim));
        // A rim that two leaves of one size share is searched once.
        patched.dedup_by(|x, y| {
            x.rim.line.key() == y.rim.line.key()
                && compare_exact(x.rim.t0, y.rim.t0, "ends of pieces of one subdivision") == Ordering::Equal
                && compare_exact(x.rim.t1, y.rim.t1, "ends of pieces of one subdivision") == Ordering::Equal
        });
        let shown: Vec<Rim> = exact.iter().copied().chain(patched.iter().map(|r| r.rim)).collect();
        let mut starts = Vec::new();
        let (mut e, mut p) = (0, 0);
        while e < exact.len() || p < patched.len() {
            let key = match (exact.get(e), patched.get(p)) {
                (Some(x), Some(y)) => x.line.key().min(y.rim.line.key()),
                (Some(x), None) => x.line.key(),
                (None, Some(y)) => y.rim.line.key(),
                (None, None) => unreachable!("the loop runs while a rim is left"),
            };
            let e_end = e + exact[e..].iter().take_while(|r| r.line.key() == key).count();
            let p_end = p + patched[p..].iter().take_while(|r| r.rim.line.key() == key).count();
            self.line_rim_starts(distance, &exact[e..e_end], &patched[p..p_end], &mut starts, touches)?;
            (e, p) = (e_end, p_end);
        }
        if let Some(r) = shown.first() {
            self.trace_rims(r.line.side, &shown, &starts);
        }
        Ok(starts)
    }

    /// The start points on the rims `rims` of leaves of P, which lie on one parameter line C of P, ascending, searched
    /// along the exact line: [`Search::line_rim_starts`] without patches. For the way along the cross sections.
    ///
    /// # Preconditions
    /// `rims` is not empty, lies on one line of P, and is sorted by its start.
    ///
    /// # Errors
    /// Those of [`Search::line_rim_starts`].
    pub(super) fn isolated_starts(
        &self,
        distance: impl Level,
        rims: &[Rim],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        self.line_rim_starts(distance, rims, &[], starts, touches)
    }

    /// The start points on the rims of leaves of P that lie on one parameter line C of P: `exact`, searched along the
    /// exact line, and `patched`, searched on the boundaries of the patches of their leaves.
    ///
    /// The general way of the line ([`Search::line_starts`]) for the whole line where it may lie on the implicit
    /// surface (f = d ∘ C within the tolerance at both ends of the range of P along it and at its middle), because
    /// only a section, which the general way decides over the whole line, yields a touch along the rim.
    ///
    /// Otherwise, of `exact`, the intervals merged (a rim that two leaves share, or that continues along the line, is
    /// searched once), and over each interval the zeros of f: by the closed form of C against the implicit surface or
    /// the roots of a polynomial where there is one ([`Search::closed_rim_roots`]), otherwise isolated by
    /// [`Lipschitz::isolate_monotone`] ([`isolated_roots`]), span by span of C with the bound of the speed of C over the
    /// span as the Lipschitz constant (d is 1-Lipschitz in space, [`isolation_spans`]) and, on a line of a blend
    /// surface, the proof that f is monotone over a part ([`Search::rim_monotone`]). Of `patched`, the closed form or the
    /// polynomial likewise, otherwise the zones of each rim on its patch, each resolved on the exact line
    /// ([`Search::patch_rim_roots`]). A root is a start point ([`Search::push_start`]); a place where f may touch zero
    /// gives those of [`touch_crossings`].
    ///
    /// The leaves of the isolation are at most the minimum size long in space: their width in t is the minimum size
    /// over the bound of the speed. Decision: from that bound, not from the lengths of a unit step of the surface
    /// ([`SurfaceEval::parameter_scales`], sampled, not a bound) or from its spans (no relation to space); two zeros
    /// closer than that within one leaf are a cut below the minimum size, which [`touch_crossings`] still finds where
    /// f changes its sign twice.
    ///
    /// An interval of `exact` over which the speed of C has no finite bound, or over which the leaves would fall below
    /// the parameter resolution, is an undecided region with the reason [`UncertainReason::NoBound`]: the leaf has
    /// neither a patch nor a proof along its exact line. The general way of the line also for an interval over which
    /// the isolation gives up ([`pm_numerics::ISOLATION_MAX_PARTS`] parts: C runs along the implicit surface within the
    /// tolerance over a stretch of millions of leaves, which only the general way decides as a whole) or a refinement
    /// fails, and for a zone of a patch that stays long below the minimum size ([`Search::patch_rim_roots`]).
    ///
    /// Decision: the general way of the line where C may run along the implicit surface within the tolerance (the
    /// whole line, a stretch on which the isolation gives up, a zone that stays long), and only there. Such a run of a
    /// rim belongs to the band, where the surfaces lie within the tolerance of each other, whose result is a section
    /// of the line: a touch along it, or a branch that runs along it; no patch decides that, and the general intersection of the line is today the one way that reports a
    /// section. Everywhere else the exact surface is evaluated only along the line, by the isolation and the
    /// refinements of its roots.
    ///
    /// # Preconditions
    /// The rims lie on one line of P, at least one of them, each list sorted by its start.
    ///
    /// # Errors
    /// Those of [`Search::line_starts`] and of the closed form.
    ///
    /// # Cost
    /// Three evaluations of f; per interval of `exact` the closed form, O(1), or the evaluations of the isolation,
    /// about log₂(length / minimum size) per zero; per rim of `patched` those of [`Search::patch_rim_roots`]; a
    /// projection onto the implicit side per start point.
    pub(super) fn line_rim_starts(
        &self,
        distance: impl Level,
        exact: &[Rim],
        patched: &[PatchRim<'_>],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let first = exact.first().copied().or_else(|| patched.first().map(|r| r.rim));
        let Some(first) = first else {
            return Ok(());
        };
        let line = first.line;
        let Some(curve) = self.pair.surface(line.side).parameter_line(line.axis, line.at) else {
            return Ok(());
        };
        let implicit = (self.pair.surface(line.side.other()), self.uv(line.side.other()));
        let own = self.uv(line.side);
        let axis = line.axis.index();
        let (t0, t1) = (own.min.component(axis), own.max.component(axis));
        let (f, bend) = distance_along(&curve, distance);
        if [t0, (t0 + t1) / 2.0, t1]
            .iter()
            .all(|&t| classify(f(t).0, self.tol) == Comparison::Within)
        {
            let all: Vec<Rim> = exact.iter().copied().chain(patched.iter().map(|r| r.rim)).collect();
            return self.line_starts(line, &all, self.uv(line.side.other()), starts, touches);
        }
        let min_size = self.min_size();
        let mut general: Vec<Rim> = Vec::new();
        let other = self.uv(line.side.other());
        for (lo, hi) in merged(exact) {
            if let Some(roots) = self.closed_rim_roots(&curve, line, implicit, (lo, hi), (&f, &bend)) {
                // Where the zeros of the closed form cannot be joined, the interval is undecided.
                let Ok(roots) = roots else {
                    self.undecided_rim(line, &curve, (lo, hi), other, UncertainReason::Tracing);
                    continue;
                };
                self.step_rim(&curve, line, (lo, hi), &f, RimWay::ClosedForm, Some(&roots));
                for t in roots {
                    self.push_start(&curve, first, t, starts);
                }
                continue;
            }
            // Without a bound of the speed of the line (or with leaves below the parameter resolution) the leaf has
            // neither a patch nor a proof along its exact line: undecided, not intersected with the exact surface.
            let Some(spans) = isolation_spans(&curve, (lo, hi), min_size) else {
                self.undecided_rim(line, &curve, (lo, hi), other, UncertainReason::NoBound);
                continue;
            };
            let constant = largest_exact(
                spans.iter().map(|s| s.constant),
                0.0,
                "bounds of the spans, the largest of which is shown for the whole rim; a tie changes nothing",
            );
            let way = RimWay::Lipschitz {
                constant,
                width: min_size / constant,
            };
            self.step_rim(&curve, line, (lo, hi), &f, way, None);
            // Where the isolation gives up (f near zero along a stretch, [`pm_numerics::ISOLATION_MAX_PARTS`]) or a
            // refinement fails, the interval takes the general way, which decides a stretch along the surface as a
            // whole.
            let monotone = self.rim_monotone(line, &curve, distance, (lo, hi));
            let Ok(roots) = pm_trace::Trace::detail(|| isolated_roots(&f, &bend, (&spans, &monotone), self.tol)) else {
                general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..first
                });
                continue;
            };
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.rim-done", || {
                let at: Vec<String> = roots.iter().map(|t| format!("{t:.6}")).collect();
                (format!("zeros at t = [{}]", at.join(", ")), Vec::new())
            });
            for t in roots {
                self.push_start(&curve, first, t, starts);
            }
        }
        if !patched.is_empty() {
            let mut roots = Vec::new();
            let rims: Vec<Rim> = patched.iter().map(|r| r.rim).collect();
            for (lo, hi) in merged(&rims) {
                if let Some(closed) = self.closed_rim_roots(&curve, line, implicit, (lo, hi), (&f, &bend)) {
                    let Ok(closed) = closed else {
                        self.undecided_rim(line, &curve, (lo, hi), other, UncertainReason::Tracing);
                        continue;
                    };
                    self.step_rim(&curve, line, (lo, hi), &f, RimWay::ClosedForm, Some(&closed));
                    roots.extend(closed);
                    continue;
                }
                // The rims of the merged interval, each on its own patch.
                let inside = |r: &&PatchRim<'_>| {
                    compare_exact(lo, r.rim.t0, "ends of pieces of one subdivision") != Ordering::Greater
                        && compare_exact(r.rim.t1, hi, "ends of pieces of one subdivision") != Ordering::Greater
                };
                for r in patched.iter().filter(inside) {
                    self.patch_rim_roots(distance, &curve, (&f, &bend), r, &mut roots, &mut general)?;
                }
            }
            roots.sort_by(|x, y| compare_exact(*x, *y, "zeros along one line, sorted exactly"));
            // Where the zeros on the patches cannot be joined, the rims on them are undecided.
            match joined(&roots, &f, &bend, self.tol) {
                Ok(roots) => {
                    for t in roots {
                        self.push_start(&curve, first, t, starts);
                    }
                }
                Err(_) => {
                    for (lo, hi) in merged(&rims) {
                        self.undecided_rim(line, &curve, (lo, hi), other, UncertainReason::Tracing);
                    }
                }
            }
        }
        // The intervals the isolation leaves are intersected generally over themselves, not over the whole line: a
        // touch along the rim is the case of the whole line above, and a stretch of millions of leaves or a speed
        // without a bound is decided over its interval.
        general.sort_by(|x, y| compare_exact(x.t0, y.t0, "ends of zones along one line, sorted exactly"));
        for (t0, t1) in merged(&general) {
            let rim = Rim { t0, t1, other, ..first };
            self.curve_starts(&curve, rim, None, &[rim], starts, touches)?;
        }
        Ok(())
    }

    /// The proof for [`Lipschitz::isolate_monotone`] that f = d ∘ C is strictly monotone over a part [t0, t1] of
    /// [lo, hi] of the rim line `line` (the curve `curve`) of a blend surface: f′ = ∇d(C) · C′ keeps its sign where
    /// the cone of the gradients of d over a box that holds C over the part ([`Level::gradient_cone`]) keeps the sign
    /// of its scalar product with every C′ there ([`keeps_sign`]). On a line of constant v the quintic piece of the
    /// span that holds the part ([`pm_geometry::BlendSurface::line_pieces`], the line exactly as the surface evaluates
    /// it), cut to the part: its control points hold C and those of its hodograph C′ ([`monotone`]). On a cross
    /// section, a circle, the point and the derivative at the middle m of the part with the bounds L₁ of |C′| and L₂ of
    /// |C″| over it ([`CurveEval::derivative_bounds_to_fourth`]): C within L₁ · h of C(m) and C′ within L₂ · h of C′(m),
    /// h half the width. No proof on a part across two spans, and none on the lines of other surfaces.
    ///
    /// Decision: the proof for the lines of a blend surface, whose rims the way along the cross sections searches
    /// against a distance without a polynomial level (the tube of another blend, a torus). Where they cross that
    /// surface at a shallow angle, the Lipschitz rule visits about L / s parts per level down to the leaves (s the slope
    /// of f): on the rounds r = 29 and r = 11 of a partly revolved region about 1000 evaluations of the tube distance
    /// per line for one crossing, 22,000 per pair, three quarters of its time. The cone of the gradients over a part
    /// narrows with its size, so the halving ends at the width where the cones are narrower than that angle, some
    /// levels above the leaves. Rejected: the proof for the lines of every surface, which the implicit way searches on
    /// its patches; a bound of f″ ([`Lipschitz::isolate_curved`]), which the tube distance of a blend does not have
    /// where two centres are nearest to a point.
    ///
    /// # Cost
    /// Per line of constant v its pieces over [lo, hi] (an allocation); per part a cut of a piece or an evaluation of
    /// the circle with its bounds, and the cone of the gradients over a box.
    fn rim_monotone<'c>(
        &self,
        line: RimLine,
        curve: &'c Curve,
        distance: impl Level + 'c,
        (lo, hi): (f64, f64),
    ) -> impl Fn(f64, f64) -> bool + 'c {
        let surface = self.pair.surface(line.side);
        let pieces = match (surface, line.axis) {
            (Surface::Blend(blend), ParameterAxis::U) => blend.line_pieces(line.at, lo, hi),
            (_, ParameterAxis::U | ParameterAxis::V) => Vec::new(),
        };
        let circle = matches!((surface, line.axis), (Surface::Blend(_), ParameterAxis::V));
        move |t0: f64, t1: f64| {
            if circle {
                let Some([speed, bend, ..]) = curve.derivative_bounds_to_fourth(t0, t1) else {
                    return false;
                };
                let middle = t0 + (t1 - t0) / 2.0;
                let h = Range::new(t0, t1).reach_from(middle);
                let d = curve.derivatives(middle, 1);
                let cone = distance.gradient_cone(&Box3::from_point(d.at(0)).expanded((speed * h).value()));
                return keeps_sign(&cone, std::iter::once(d.at(1)), (bend * h).value());
            }
            // The piece whose span holds the part: the first that ends after its start.
            let order = |a: f64, b: f64| compare_exact(a, b, "a part of a halving against the spans it was cut from");
            let k = pieces.partition_point(|piece| order(piece.1, t0) != Ordering::Greater);
            match pieces.get(k) {
                Some((a, b, points)) if order(*a, t0) != Ordering::Greater && order(t1, *b) != Ordering::Greater => {
                    monotone(
                        distance,
                        &Segment::polynomial(*a, *b, points).subdivided(t0, t1),
                        0.0,
                        0.0,
                    )
                }
                Some(_) | None => false,
            }
        }
    }

    /// The zeros of f = d ∘ C over [lo, hi] of the line `line` (the curve `curve`) without an isolation: by the
    /// closed form of the line against the implicit surface (`implicit`, [`closed_roots`]), otherwise by the roots of
    /// the level of the implicit surface along the pieces of a line of a blend surface ([`Search::level_roots`]),
    /// joined as the closed form joins its points ([`joined`]). Empty where neither applies: the isolation or the
    /// patch decides.
    ///
    /// Decision: one place for both lists of rims of [`Search::line_rim_starts`], the exact rims and those on a patch,
    /// so that a line with an exact answer never takes a zone of a patch; the lines of a blend are rims on a patch.
    ///
    /// # Errors
    /// Those of [`closed_roots`]; [`IntersectionError::NotConverged`] where the join of the roots of the level fails,
    /// which the caller makes an undecided region of the rim.
    ///
    /// # Cost
    /// That of [`closed_roots`], else of [`Search::level_roots`] and two evaluations of f per pair of roots.
    fn closed_rim_roots(
        &self,
        curve: &Curve,
        line: RimLine,
        implicit: (&Surface, Box2),
        (lo, hi): (f64, f64),
        (f, bend): (&impl Fn(f64) -> (f64, f64), &impl Fn(f64) -> f64),
    ) -> Option<Result<Vec<f64>, IntersectionError>> {
        closed_roots(curve, implicit, (lo, hi), f, bend, self.tol).or_else(|| {
            self.level_roots(line, (lo, hi), f).map(|points| {
                joined(&points, f, bend, self.tol).map_err(|_| IntersectionError::NotConverged(curve.eval(lo)))
            })
        })
    }

    /// The zeros of f = d ∘ C on the rim `r` of a leaf with a patch, to `roots` (unsorted), with what `f` gives (value
    /// and slope) and `bend` (the slope of the slope, approximately); the intervals the patches cannot resolve to
    /// `general`, for the general way of the line. Every exact zero lies where the boundary B of the patch, within δ
    /// of C at equal parameters, has |d(B)| ≤ δ, d being 1-Lipschitz; those zones are found on B alone
    /// ([`patch_zones`]), and each is resolved on the exact line `curve`:
    ///
    /// - where f is monotone over the zone ([`monotone`], from the hodograph of B and the cone of the gradients of d
    ///   over the zone), it has at most one zero there: the root between the ends where f changes its sign over the
    ///   zone, refined on C ([`Roots::find_in`]), or an end where f lies within the target;
    /// - otherwise the zone takes an approximation of its own ([`Surface::approximate`] over the band of the leaf along
    ///   the zone, its width across in proportion; per span of the line within the zone, a zone longer than
    ///   [`ZONE_ISOLATION_LEAVES`] leaves of the minimum size in halves where it lies within one span), whose deviation
    ///   falls with the fourth power of the size, and its zones are resolved alike: a long zone until it is short or
    ///   the deviation falls below the minimum size, unless f lies within the tolerance at both its ends and its middle
    ///   (it may run along the implicit surface); every zone at most [`ZONE_REFINEMENTS`] times otherwise;
    /// - a zone still undecided then is isolated on the exact line ([`isolated_roots`]) where it is short, a touch or a
    ///   crossing too flat for the patches; a long one, which may run along the implicit surface or has a deviation
    ///   below the minimum size, is a stretch within the tolerance, the case of the band, which goes to `general`, as
    ///   an interval where the isolation fails does.
    ///
    /// Decision: the exact surface only in the zones, and there by the monotonicity first. The isolation along the
    /// exact line visits about L / s parts per level near every zero (L the bound of the speed, s the slope of f) and
    /// evaluates the procedural surface at each (some 5 µs on a guided loft); on the patch the same search costs
    /// polynomials, and a monotone zone needs one Newton solve. Rejected: the exact isolation over the zones alone,
    /// which still halves each zone down to the minimum size; Newton from the middle of a zone without the proof of
    /// monotonicity, which can miss a second zero in it.
    ///
    /// Decision: a long zone in halves. A zone that covers a whole span of the line gave the band of that span back
    /// as its approximation, with the same zone, at every refinement; on the rims of guided lofts and twisted sweeps
    /// whole rims of 5 to 100 mm stayed zones with deviations of millimetres while f changed its sign or stayed tens of
    /// millimetres from the implicit surface, and went to the general way of the line (870 of them over the part
    /// tests). Rejected: halving every zone, which the short ones about a touch, narrow already, do not need.
    ///
    /// # Errors
    /// None in fact: where the refinement of a root fails, the zone is an undecided region of the rim.
    ///
    /// # Cost
    /// Per zone of the patch a few hundred evaluations of a cubic and of d (the cover, [`patch_zones`]), the cone of
    /// the gradients over it, two evaluations of f at its ends and the refinement of a root; per zone without a proof
    /// an approximation of the surface (about 20 µs on a guided loft).
    pub(super) fn patch_rim_roots(
        &self,
        distance: impl Level,
        curve: &Curve,
        (f, bend): (&impl Fn(f64) -> (f64, f64), &impl Fn(f64) -> f64),
        r: &PatchRim<'_>,
        roots: &mut Vec<f64>,
        general: &mut Vec<Rim>,
    ) -> Result<(), IntersectionError> {
        let line = r.rim.line;
        let axis = line.axis.index();
        let min_size = self.min_size();
        let surface = self.pair.surface(line.side);
        let leaf = r.approximation.patch.region();
        let mut refined: Vec<Approximation> = vec![*r.approximation];
        let mut open: Vec<(f64, f64, usize, usize)> =
            patch_zones(distance, &refined[0], r.at, (r.rim.t0, r.rim.t1), min_size)
                .into_iter()
                .map(|(lo, hi)| (lo, hi, 0, 0))
                .collect();
        let zones = open.len();
        // A zero on an end of a zone inside the rim, where the zones of two spans meet: one where f changes its sign
        // across it within a leaf of the isolation; otherwise f only touches zero there, which is no crossing (see
        // [`touch_crossings`]), though each zone alone ends on a zero. An end of the rim keeps its zero.
        let crossing_at = |t: f64| {
            let rim_end = [r.rim.t0, r.rim.t1]
                .iter()
                .any(|&e| compare_exact(t, e, "an end of a zone against an end of its rim") == Ordering::Equal);
            let leaf = min_size / curve.derivative_bound(r.rim.t0, r.rim.t1).unwrap_or(f64::INFINITY);
            rim_end || Roots::brackets(f(t - leaf).0, f(t + leaf).0)
        };
        let on_end = |t: f64, lo: f64, hi: f64| {
            [lo, hi].iter().any(|&e| {
                compare_exact(t, e, "a zero against an end of its zone, both of one search") == Ordering::Equal
            })
        };
        while let Some((lo, hi, k, depth)) = open.pop() {
            let a = &refined[k];
            let segment = a.patch.boundary(r.at).subdivided(lo, hi);
            let d = a.deviation;
            let slope = if axis == 0 { d.u_derivative } else { d.v_derivative }.value();
            if monotone(distance, &segment, d.position.value(), slope) {
                let (v0, v1) = (f(lo).0, f(hi).0);
                if Roots::brackets(v0, v1) {
                    // A zero bracketed whose refinement fails: the zone is undecided.
                    match Roots::find_in(f, lo, hi, PROJECTION_TARGET) {
                        Ok(t) => roots.push(t),
                        Err(_) => {
                            self.undecided_rim(
                                line,
                                curve,
                                (lo, hi),
                                self.uv(line.side.other()),
                                UncertainReason::Tracing,
                            );
                        }
                    }
                } else {
                    // Values against the target of the refinement: within it the end is a zero ([`crossing_at`]).
                    for (t, v) in [(lo, v0), (hi, v1)] {
                        if classify(v, PROJECTION_TARGET) == Comparison::Within && crossing_at(t) {
                            roots.push(t);
                        }
                    }
                }
                continue;
            }
            // A rational piece is exact (a NURBS surface within a piece): no approximation is finer, and its zones
            // are those of the exact line, isolated whatever their length, as the exact way does.
            let rational = segment.is_rational();
            // A new approximation narrows the zone only while the deviation exceeds the minimum size.
            let deviating = compare_exact(
                d.position.value(),
                min_size,
                "a certified bound against the minimum size, a choice of the search: the bound is the decision",
            ) == Ordering::Greater;
            let length = segment.derivative_bound(Vec3::length) * (hi - lo);
            let long = !rational
                && compare_exact(
                    length,
                    ZONE_ISOLATION_LEAVES * min_size,
                    "a bound of the length of a zone against a multiple of the minimum size, a choice of the way: the \
                     bound is the decision",
                ) == Ordering::Greater;
            // A long zone over which f lies within the tolerance at both ends and the middle may run along the implicit
            // surface, as the whole line in [`Search::line_rim_starts`]: halved, its parts would be isolated along a
            // stretch of f near zero, whose touches give roots of the rounding; it is a run of the band.
            let along = long
                && [lo, (lo + hi) / 2.0, hi]
                    .iter()
                    .all(|&t| classify(f(t).0, self.tol) == Comparison::Within);
            let halved = long && !along;
            if !rational && deviating && (halved || depth < ZONE_REFINEMENTS) && !is_sliver(lo, hi) {
                // Per span of the line within the zone, so that the approximations of the bands lie within one piece of
                // the surface, where it is smooth (exact on a NURBS surface); a long zone within one span in halves,
                // whose bands are smaller in both directions, so that the zones narrow where the band of the whole
                // span would only give itself back.
                let mut bounds = curve.spans(lo, hi);
                if halved && bounds.len() <= 2 {
                    bounds = vec![lo, (lo + hi) / 2.0, hi];
                }
                let finer: Option<Vec<Approximation>> = bounds
                    .windows(2)
                    .filter(|w| compare_exact(w[0], w[1], "boundaries of spans, ascending") == Ordering::Less)
                    .map(|w| surface.approximate(zone_band(leaf, r.at, axis, (w[0], w[1]))))
                    .collect();
                if let Some(finer) = finer.filter(|f| !f.is_empty()) {
                    for a in finer {
                        let region = a.patch.region();
                        let span = (region.min.component(axis), region.max.component(axis));
                        refined.push(a);
                        let k = refined.len() - 1;
                        open.extend(
                            patch_zones(distance, &refined[k], r.at, span, min_size)
                                .into_iter()
                                .map(|(lo, hi)| (lo, hi, k, depth + 1)),
                        );
                    }
                    continue;
                }
            }
            // A zone still undecided that is longer than the isolation affords runs along the implicit surface within
            // the deviations, which no longer fall (below the minimum size) or no longer have a patch: a stretch within
            // the tolerance is the case of the band, whose general way of the interval decides it as a whole (a
            // rational one, exact, is isolated whatever its length). A shorter one is isolated on the exact line, a
            // touch or a crossing too flat for the patches; where that gives up, likewise the general way.
            match (!long, isolation_spans(curve, (lo, hi), min_size)) {
                (true, Some(spans)) => match isolated_roots(f, bend, (&spans, &|_, _| false), self.tol) {
                    Ok(found) => roots.extend(found.into_iter().filter(|&t| !on_end(t, lo, hi) || crossing_at(t))),
                    Err(_) => general.push(Rim {
                        t0: lo,
                        t1: hi,
                        ..r.rim
                    }),
                },
                _ => general.push(Rim {
                    t0: lo,
                    t1: hi,
                    ..r.rim
                }),
            }
        }
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.rim-zones", || {
            (
                format!(
                    "rim over [{:.6}, {:.6}] on its patch, deviation {:e}: {zones} zones, {} approximations of zones",
                    r.rim.t0,
                    r.rim.t1,
                    r.approximation.deviation.position.value(),
                    refined.len() - 1
                ),
                Vec::new(),
            )
        });
        Ok(())
    }

    /// The point at t of the rim line `curve` of `rim` as a start point: its parameters on P from the line, those on
    /// the implicit side from its foot there over the range of the region, if that foot lies within the tolerance (and
    /// the target of the refinement) of the point. That is the test that the point lies in the range of the implicit
    /// side, as [`Search::line_starts`] keeps only the points whose foot lies in the range of the other surface; the
    /// test against the piece of the other side in the leaf, which the general way also makes, falls away, because the
    /// implicit side has no piece.
    ///
    /// # Cost
    /// An evaluation of the line and a projection onto the implicit side, in closed form.
    fn push_start(&self, curve: &Curve, rim: Rim, t: f64, starts: &mut Vec<GuidePoint>) {
        let line = rim.line;
        let position = curve.eval(t);
        let implicit = self.pair.surface(line.side.other());
        let (foot, apart) = surface_distance::project(implicit, position, self.uv(line.side.other()));
        // A distance against the tolerance and the target of the projection that measured it.
        if classify(apart, self.tol + PROJECTION_TARGET) == Comparison::Greater {
            return;
        }
        let own = Vec2::ZERO
            .with_component(line.axis.index(), t)
            .with_component(line.axis.other().index(), line.at);
        let start = GuidePoint {
            position,
            uv_a: own,
            uv_b: foot,
        };
        starts.push(if line.side == Side::A { start } else { swapped(start) });
    }

    /// The bounds of the range of the side `level` that bound a branch ([`Search::range_rims`]), each with its
    /// parameter line, the range of the line along the bound and the box of the line over it grown by the tolerance:
    /// a piece of the other side in which a branch crosses the bound comes within that box. None for a line the surface
    /// does not have (beyond its domain).
    ///
    /// # Cost
    /// Per bound, at most four, the parameter line and its box.
    pub(super) fn range_bounds(&self, level: Side) -> Vec<(RimLine, Curve, (f64, f64), Box3)> {
        let range = self.uv(level);
        let surface = self.pair.surface(level);
        self.range_rims(level)
            .filter_map(|line| {
                let axis = line.axis.index();
                let (t0, t1) = (range.min.component(axis), range.max.component(axis));
                let curve = surface.parameter_line(line.axis, line.at)?;
                let reach = curve.bounding_box(t0, t1).expanded(self.tol);
                Some((line, curve, (t0, t1), reach))
            })
            .collect()
    }

    /// The start points where branches cross the bounds of the range of the side `level`, which enters by its signed
    /// distance, over the nodes `near` of trees of the other side P (per tree the nodes where P comes near the surface
    /// of `level`: the leaves and the suspicious leaves of the implicit way, or the cells near X of the way along the
    /// cross sections, each the root of a tree of its own). Every point where a branch crosses such a bound lies in one
    /// of those nodes. Each parameter line C of `level` at a bound ([`Search::range_rims`]) is met with the nodes whose
    /// boxes it comes within the tolerance of:
    ///
    /// - Where P is analytic ([`Surface::is_analytic`]: it has no patches, and the implicit way encloses it by its
    ///   closed forms), C, a line or a conic, is intersected with P over the smallest range that holds those nodes
    ///   ([`Search::line_starts`]): the closed form of the pair, or its monotone pieces with the projections onto P in
    ///   closed form.
    /// - Otherwise C is cut into pieces whose cubic Taylor pieces ([`Curve::approximate`], exact for a line) deviate by
    ///   at most [`NODE_APPROXIMATION_SHARE`] of their size, and each piece is met with the nodes whose boxes it comes
    ///   within its deviation and the tolerance of, each searched by [`Search::range_piece_starts`]: on the patch of
    ///   the node where it has one that does not deviate by more than the node, otherwise on those of its descendants.
    ///   A piece of C without a Taylor piece (no bounds of its higher derivatives) is an undecided region with the
    ///   reason [`UncertainReason::NoBound`] against the pieces of the nodes the line meets.
    ///
    /// Decision: the patches of the nodes and their descendants, not the general intersection of the line with P over
    /// the nodes near it. That intersection probes the exact surface along the line (some 5 µs per evaluation of a
    /// guided loft): on the rounds of radius 49 on guided lofts it took up to 200 ms for one bound of a cylinder, more
    /// than the whole search of the nodes; the patches decide where the line comes near with polynomials, and the
    /// exact surfaces are evaluated only for the points. Rejected: the isolation of d along the line on P, which has
    /// no signed distance.
    ///
    /// # Errors
    /// Those of [`Search::line_starts`] where P is analytic.
    ///
    /// # Cost
    /// Per bound a few Taylor pieces of an analytic curve, and per piece and node whose boxes meet those of
    /// [`Search::range_piece_starts`]. Where P is analytic, at most four closed forms.
    pub(super) fn range_starts(
        &self,
        level: Side,
        near: &mut [(Tree<'_>, Vec<usize>)],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let analytic = self.pair.surface(level.other()).is_analytic();
        let mut buffers = ApproachBuffers::default();
        for (line, curve, (t0, t1), reach) in self.range_bounds(level) {
            // The nodes the line comes near, by their tree and index.
            let mut meeting: Vec<(usize, usize)> = Vec::new();
            for (k, (tree, nodes)) in near.iter().enumerate() {
                meeting.extend(
                    nodes
                        .iter()
                        .filter(|&&i| tree.bounds(i).space.intersects(&reach))
                        .map(|&i| (k, i)),
                );
            }
            let against = meeting
                .iter()
                .fold(Box2::empty(), |all, &(k, i)| all.union(&near[k].0.piece(i)));
            if against.is_empty() {
                continue;
            }
            let whole = Rim {
                line,
                t0,
                t1,
                other: against,
            };
            if analytic {
                self.line_starts(line, &[whole], against, starts, touches)?;
                continue;
            }
            let mut open = vec![(t0, t1)];
            while let Some((s0, s1)) = open.pop() {
                let Some(piece) = curve.approximate(s0, s1) else {
                    self.undecided_rim(line, &curve, (s0, s1), against, UncertainReason::NoBound);
                    continue;
                };
                let hull = Box3::from_points(piece.segment.hull());
                let extent = hull.diagonal();
                let around = hull.expanded(piece.deviation + self.tol);
                if !meeting
                    .iter()
                    .any(|&(k, i)| near[k].0.bounds(i).space.intersects(&around))
                {
                    continue;
                }
                let coarse = compare_exact(
                    piece.deviation,
                    NODE_APPROXIMATION_SHARE * extent,
                    "a certified bound against a share of the size of the piece, a choice of the search: the bound is \
                     the decision",
                ) == Ordering::Greater;
                if coarse && !is_sliver(s0, s1) {
                    let middle = (s0 + s1) / 2.0;
                    open.extend([(middle, s1), (s0, middle)]);
                    continue;
                }
                let rim_piece = RimPiece {
                    segment: piece.segment,
                    deviation: piece.deviation,
                    extent,
                };
                let rim = Rim {
                    t0: s0,
                    t1: s1,
                    ..whole
                };
                // The places of the piece on all nodes it meets, one list along the piece: the places of neighbouring
                // nodes about a crossing on their common rim form one run, which one solve resolves.
                let (mut places, mut reach) = (Vec::new(), 0.0);
                for &(k, i) in &meeting {
                    let tree = &mut near[k].0;
                    self.range_piece_places(
                        tree,
                        i,
                        (rim, &rim_piece, around),
                        &mut buffers,
                        (&mut places, &mut reach),
                    );
                }
                places.sort_by(|x, y| {
                    compare_exact(
                        x.t0,
                        y.t0,
                        "starts of places, ends of pieces of subdivisions, sorted exactly",
                    )
                    .then(compare_exact(
                        x.t1,
                        y.t1,
                        "ends of places, ends of pieces of subdivisions, sorted exactly",
                    ))
                });
                self.place_starts(rim, &rim_piece.segment, (&places, reach), starts);
            }
        }
        Ok(())
    }

    /// The places where the piece `rim_piece` of a bound of the range of the side that enters by its signed distance
    /// (its piece of the line in `rim`, its box grown by its deviation and the tolerance `around`) comes near the node
    /// `node` of the tree `tree` of P or its descendants, see [`Search::range_starts`], to `places` with the largest
    /// reach of theirs in `reach`. A node whose box misses `around` falls away. A node with a fine patch (not coarse,
    /// [`NodeBounds::is_coarse`]), or at the minimum size of a node ([`Search::min_size`]) with one that does not
    /// deviate by more than the node ([`NodeBounds::deviation_exceeds_node`]), gives the places where the piece comes
    /// within the reach of both deviations and the tolerance of its patch, as the rims of the general way do
    /// ([`Search::rim_places`]). Any other node takes an approximation of its own ([`Tree::own_approximation`]) where it
    /// inherited one or was enclosed by closed forms, and is judged again; otherwise it is split ([`Tree::children`])
    /// and its children are judged alike, down to the minimum size, where it is an undecided region with the reason
    /// [`UncertainReason::NoBound`] over the piece of the line and the piece of the node.
    ///
    /// Decision: a node whose patch is coarse is split, neither searched on that patch nor intersected with the exact
    /// surface, as the general way splits a coarse node before its pair becomes a leaf. The places on a patch are no
    /// finer than the reach of its deviation, and the band about a crossing that explains the places beside it grows
    /// with that reach: where the reach is a large share of the node, one place covers the rim, one solve finds one
    /// crossing, and the others fall away (a plane crossing the line of a split of a NURBS patch three times against a
    /// leaf whose patch claimed a deviation of 2.3 · 10² mm over 10 mm, and its children of 5 mm over 9 mm), so that the
    /// start points depended on the accuracy of the patch. The leaves of the implicit way have such patches where the
    /// cones of an inherited one decide them (a twisted sweep, whose patch over its whole range deviates by 10¹³³ mm
    /// while the cone of its normals stays narrow); two or three levels of halving bring them below the share. Rejected:
    /// the general intersection of the line over such nodes (the state before), which evaluates the exact surface along
    /// the whole line; the patches of nodes whose deviation does not exceed the node, which lost two of three crossings
    /// in the case above, the reach of 5 mm merging the places of neighbouring nodes into one run.
    ///
    /// # Cost
    /// Per node visited its enclosures and a box test; per node without a fine patch an approximation (about 20 µs on a
    /// guided loft) or a split; per node with one the search of places on the polynomials.
    fn range_piece_places(
        &self,
        tree: &mut Tree<'_>,
        node: usize,
        (rim, rim_piece, around): (Rim, &RimPiece, Box3),
        buffers: &mut ApproachBuffers,
        (places, reach): (&mut Vec<Approach>, &mut f64),
    ) {
        let min_size = self.min_size();
        let mut stack = vec![node];
        while let Some(i) = stack.pop() {
            let bounds = *tree.bounds(i);
            if !bounds.space.intersects(&around) {
                continue;
            }
            // A fine patch, or at the bottom one that does not deviate by more than the node: no finer than the
            // minimum size, and below it the search decides nothing anyway.
            let bottom = below_minimum_size(bounds.size(), min_size);
            if let Some(approximation) = tree.approximation(i)
                && (!bounds.is_coarse() || (bottom && !bounds.deviation_exceeds_node()))
            {
                let (found, its) = self.rim_places(rim_piece, approximation, buffers);
                places.extend(found);
                *reach = larger_exact(*reach, its, "reaches of places, the largest of which holds for all");
                continue;
            }
            if tree.own_approximation(i) {
                stack.push(i);
                continue;
            }
            if bottom {
                let own = rim.line.piece(rim.t0, rim.t1);
                let (uv_a, uv_b) = match rim.line.side {
                    Side::A => (own, tree.piece(i)),
                    Side::B => (tree.piece(i), own),
                };
                self.undecided(uv_a, uv_b, around.intersection(&bounds.space), UncertainReason::NoBound);
                continue;
            }
            stack.extend(tree.children(i));
        }
    }
}

/// A rim of a leaf of P with the approximation of its leaf, whose boundary at `at` approximates it: for the search of
/// its zeros on the patch ([`Search::patch_rim_roots`]).
///
/// Invariant: the region of `approximation` is the piece of the leaf, and `rim` lies on its side `at`. Established by
/// its creators from [`super::patch_rims_on`].
#[derive(Clone, Copy, Debug)]
pub(super) struct PatchRim<'a> {
    /// The rim.
    pub(super) rim: Rim,
    /// The side of the piece of the leaf that the rim bounds.
    pub(super) at: SurfaceSide,
    /// The approximation of P over the piece of the leaf.
    pub(super) approximation: &'a Approximation,
}

/// How many times a zone of a rim that its patch leaves undecided (f not proven monotone over it) and that the
/// isolation on the exact line affords ([`ZONE_ISOLATION_LEAVES`]) takes an approximation of its own over the band of
/// the leaf along it ([`Search::patch_rim_roots`]): four; a longer zone is halved until it is short, whatever the
/// count, unless f lies within the tolerance at its ends and its middle. The deviation of an
/// approximation falls with the fourth power of the size of its region, and a zone about a simple crossing is some δ /
/// s wide (s the slope of f), so one level brings a zone from a leaf of millimetres to micrometres, where its patch
/// decides. Once the deviation is below the minimum size, the zone is as narrow as the leaves of its search make it,
/// and a new approximation narrows it no further: about a touch, where f is never monotone, the zone stays some √(2 · m
/// / κ) wide (m the minimum size, κ the curvature of f). Depends on the order of the approximations.
const ZONE_REFINEMENTS: usize = 4;

/// The length of a zone, in leaves of the minimum size, up to which a zone the patches leave undecided is isolated on
/// the exact line, and beyond which it is halved ([`Search::patch_rim_roots`]) or, with a deviation below the minimum
/// size, takes the general way of the interval: 4,096. A zone about a touch of a rim with the implicit surface is
/// √(8 · m / κ) long (m the minimum size, κ the curvature of f), some 1,300 leaves at a curvature of 0.5 / mm, which
/// the isolation resolves in a few hundred evaluations, the leaves about a double zero shrinking like the square root
/// of their width; the value takes curvatures down to 0.05 / mm. A longer zone runs along the implicit surface within
/// the deviations of the patches, or crosses it too flatly for the leaves (the isolation of such a zone on a round of
/// radius 49 on a guided loft took 1.3 s).
const ZONE_ISOLATION_LEAVES: f64 = 4096.0;

/// The zones of [lo, hi] (within the range of the boundary at `at` of the patch of `approximation`) where the boundary
/// B may come within its deviation δ (and [`PROJECTION_TARGET`]) of the surface of `distance`: the cover
/// ([`Lipschitz::cover`]) of |d(B)| − δ, with the bound of the speed of B over [lo, hi] (its hodograph, d being
/// 1-Lipschitz) as the constant and leaves of at most δ plus `min_size` in space. Every t with |d(C(t))| ≤ the target,
/// C within δ of B, lies in a zone. The whole interval where the leaves would fall below the parameter resolution.
///
/// # Preconditions
/// [lo, hi] lies in the range of the boundary and lo < hi; `min_size` > 0.
///
/// # Cost
/// About log₂((hi − lo) / leaf) evaluations of a cubic and of d per zone, with a factor of the overestimate of the
/// speed; one allocation for the stack and one for the zones.
fn patch_zones(
    distance: impl Level,
    approximation: &Approximation,
    at: SurfaceSide,
    (lo, hi): (f64, f64),
    min_size: f64,
) -> Vec<(f64, f64)> {
    let segment = approximation.patch.boundary(at).subdivided(lo, hi);
    let deviation = approximation.deviation.position.value();
    let constant = DISTANCE_LIPSCHITZ * segment.derivative_bound(Vec3::length);
    let width = (deviation + min_size) / constant;
    let magnitude = larger_exact(
        lo.abs(),
        hi.abs(),
        "magnitudes of the ends of an interval, the larger of which sets its resolution; a tie changes nothing",
    );
    // A width of the cover, a parameter: within the parameter resolution it covers nothing, and the whole interval
    // is one zone; so where the speed has no finite bound.
    match classify(width, parameter_resolution_at(magnitude)) {
        Comparison::Greater if constant.is_finite() => {}
        Comparison::Less | Comparison::Within | Comparison::Greater => return vec![(lo, hi)],
    }
    Lipschitz::cover(
        |t| distance.signed_distance(segment.value(t)).0.abs() - deviation,
        lo,
        hi,
        constant,
        width,
        PROJECTION_TARGET,
    )
}

/// True if f = d ∘ C is proven strictly monotone over the range of `segment`, a piece of the boundary B of a patch
/// with C within `deviation` of B and C′ within `slope_deviation` of B′ at equal parameters: f′ = ∇d(C) · C′, where
/// C lies in the box of the control points of B grown by the deviation, so that ∇d(C) lies in the cone of the
/// gradients over that box, and C′ lies within the slope deviation of the convex hull of the hodograph of B
/// ([`keeps_sign`]). False for a rational segment, whose hodograph is no polynomial.
///
/// # Cost
/// The cone of the gradients over a box and O(degree) arithmetic, no allocation.
pub(crate) fn monotone(distance: impl Level, segment: &Segment<Vec3>, deviation: f64, slope_deviation: f64) -> bool {
    if segment.is_rational() {
        return false;
    }
    let cone = distance.gradient_cone(&Box3::from_points(segment.hull()).expanded(deviation));
    keeps_sign(&cone, segment.hodograph().hull(), slope_deviation)
}

/// True if n · v keeps its sign, n any direction of the cone `cone` (axis g, half angle γ) and v any vector within
/// `slope_deviation` of the convex hull of `coefficients` h_k: with v = h + e, n · v = g · h + (n − g) · h + n · e,
/// where |n − g| is at most the chord 2 · sin(γ / 2) ≤ γ and |e| at most the slope deviation, so n · v lies within γ ·
/// max |h_k| plus the slope deviation of g · h, which lies between the least and the largest g · h_k. For a derivative
/// of f = d ∘ S along a direction, n the gradient of d and v the derivative of S: where it keeps its sign over a piece,
/// f is monotone along that direction there. False where the cone makes no statement or there are no coefficients.
///
/// # Cost
/// O(1) per coefficient, no allocation.
fn keeps_sign(cone: &NormalCone, coefficients: impl Iterator<Item = Vec3> + Clone, slope_deviation: f64) -> bool {
    if cone.is_all() {
        return false;
    }
    let g = cone.axis();
    let Some(along) = Range::hull(coefficients.clone().map(|h| g.dot(h))) else {
        return false;
    };
    let speed = largest_exact(
        coefficients.map(Vec3::length),
        0.0,
        "lengths of coefficients, the largest of which bounds the vector; a tie changes nothing",
    );
    let slack = cone.half_angle() * speed + slope_deviation;
    compare_exact(
        along.lo() - slack,
        0.0,
        "a certified bound of the slope against zero: the bound is the decision",
    ) == Ordering::Greater
        || compare_exact(
            along.hi() + slack,
            0.0,
            "a certified bound of the slope against zero: the bound is the decision",
        ) == Ordering::Less
}

/// The band of the piece `leaf` along its side `at` over [lo, hi] of the parameter along it (of index `axis`), with a
/// width across in the proportion of [lo, hi] to the length of the side: the region of an approximation of a zone of a
/// rim ([`Search::patch_rim_roots`]), small in both directions, so that its deviation falls with the zone.
///
/// # Preconditions
/// [lo, hi] lies within the side; `axis` is the direction along the side.
fn zone_band(leaf: Box2, at: SurfaceSide, axis: usize, (lo, hi): (f64, f64)) -> Box2 {
    let across = 1 - axis;
    let (a0, a1) = (leaf.min.component(across), leaf.max.component(across));
    let share = (hi - lo) / (leaf.max.component(axis) - leaf.min.component(axis));
    let width = (a1 - a0) * share;
    let (c0, c1) = match at {
        SurfaceSide::UMin | SurfaceSide::VMin => (a0, smaller_exact(a0 + width, a1, "a band within its piece")),
        SurfaceSide::UMax | SurfaceSide::VMax => (larger_exact(a1 - width, a0, "a band within its piece"), a1),
    };
    Box2::new(
        Vec2::ZERO.with_component(axis, lo).with_component(across, c0),
        Vec2::ZERO.with_component(axis, hi).with_component(across, c1),
    )
}

/// f(t) = d(C(t)) along the curve `curve` C for the signed distance `distance` d, with its slope ∇d · C′; and its bend
/// ∇d · C″, the slope of the slope without the curvature of d, which the refinements of an extremum need only
/// approximately ([`Roots::find_in`] is safeguarded).
pub(crate) fn distance_along<'c, D: Level + 'c>(
    curve: &'c Curve,
    distance: D,
) -> (impl Fn(f64) -> (f64, f64) + 'c, impl Fn(f64) -> f64 + 'c) {
    let f = move |t: f64| {
        let d = curve.derivatives(t, 1);
        let (value, gradient) = distance.signed_distance(d.at(0));
        (value, gradient.dot(d.at(1)))
    };
    let bend = move |t: f64| {
        let d = curve.derivatives(t, 2);
        distance.signed_distance(d.at(0)).1.dot(d.at(2))
    };
    (f, bend)
}

/// A span of a rim line with what [`Lipschitz::isolate`] needs over it.
///
/// Invariants ([`isolation_spans`] establishes them): lo < hi; `constant` bounds the speed of the line over the span
/// and is finite; `width` lies above the parameter resolution at the ends of the span.
#[derive(Clone, Copy, Debug)]
struct IsolationSpan {
    /// The start of the span.
    lo: f64,
    /// The end of the span.
    hi: f64,
    /// The bound of |f′| over the span: the speed of the line, as the distance to a surface is 1-Lipschitz in space.
    constant: f64,
    /// The width of the leaves in the parameter of the line.
    width: f64,
}

/// How far the bounds of the speed of neighbouring spans of a rim line may differ for them to be isolated as one: a
/// factor of the evaluations that a shared bound may cost, against the additional decisions at each boundary between
/// isolations, where a zero or a touch is found from both sides. Two: the same number of evaluations within a factor of
/// two, so that a circle or a spline of even speed stays one isolation, and only a stretch much faster than the rest of
/// the line stands apart. Depends on nothing else.
const ISOLATION_BOUND_RATIO: f64 = 2.0;

/// The parts of `curve` over `range`, neighbouring spans whose bounds of the speed lie within [`ISOLATION_BOUND_RATIO`]
/// of each other as one, each with its own bound of the speed and with leaves at most `min_size` long in space. `None`
/// where the interval is empty, a span has no finite bound, or its leaves would fall below the parameter resolution:
/// the isolation has no hold there.
///
/// Decision: a bound per span, not one over the interval. The speed of a curve can peak in one short stretch: along a
/// parameter line of a round whose contact curve passes near the axis of a hole the foot on the rim turns about a
/// hundred times faster there than elsewhere. A single bound judged the whole line by that peak, and where the line
/// runs close to the other surface (the isolation halves a part until its reach falls below |f| / L) that took millions
/// of evaluations per line, seconds for one intersection. Rejected: passing a bound of f″ to
/// [`Lipschitz::isolate_curved`], which no curve here offers and which grows by the same peak.
///
/// # Preconditions
/// `range` is finite and ascending or empty; `min_size` > 0.
///
/// # Cost
/// A bound of the speed per span.
fn isolation_spans(curve: &Curve, (lo, hi): (f64, f64), min_size: f64) -> Option<Vec<IsolationSpan>> {
    if compare_exact(lo, hi, "the ends of merged rims, ascending; equal where empty") != Ordering::Less {
        return None;
    }
    let magnitude = larger_exact(
        lo.abs(),
        hi.abs(),
        "magnitudes of the ends of an interval, the larger of which sets its resolution; a tie changes nothing",
    );
    let resolution = parameter_resolution_at(magnitude);
    let mut parts: Vec<IsolationSpan> = Vec::new();
    for w in curve.spans(lo, hi).windows(2) {
        if compare_exact(w[0], w[1], "boundaries of spans, ascending; equal is no span") != Ordering::Less {
            continue;
        }
        let constant = curve.derivative_bound(w[0], w[1]).filter(|b| b.is_finite())?;
        // Exact: the ratio only decides how the line is cut into isolations; every cut holds its bound.
        let joins = |bound: f64| {
            compare_exact(
                larger_exact(
                    bound,
                    constant,
                    "two bounds, the larger of which holds for both; a tie the same",
                ),
                ISOLATION_BOUND_RATIO
                    * smaller_exact(
                        bound,
                        constant,
                        "two bounds, of which the ratio is taken; a tie the same",
                    ),
                "the ratio of two bounds, which only decides how the line is cut into isolations",
            ) != Ordering::Greater
        };
        match parts.last_mut() {
            Some(part) if joins(part.constant) => {
                part.hi = w[1];
                part.constant = larger_exact(part.constant, constant, "the bound of both spans; a tie the same");
            }
            _ => parts.push(IsolationSpan {
                lo: w[0],
                hi: w[1],
                constant,
                width: 0.0,
            }),
        }
    }
    for part in &mut parts {
        part.width = min_size / part.constant;
        // A width of the isolation, a parameter: within the parameter resolution it isolates nothing.
        match classify(part.width, resolution) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
    }
    (!parts.is_empty()).then_some(parts)
}

/// The zeros of f (with its slope; `bend` the slope of the slope or an approximation of it) over the spans `spans`,
/// ascending, each isolated by [`Lipschitz::isolate_monotone`] with its own constant and leaves and the proof
/// `monotone` that f is strictly monotone over a part (false where there is none): the roots, and a place where f
/// may touch zero those of [`touch_crossings`], then those between which f stays within `tol` joined ([`joined`]), as
/// a zero on the boundary of two spans, which both report. The general way of [`Search::isolated_starts`].
///
/// # Preconditions
/// The spans ascend and hold the invariants of [`IsolationSpan`] for f; `monotone` holds only where f is strictly
/// monotone.
///
/// # Errors
/// [`SolveError`] if the isolation or a refinement fails.
///
/// # Cost
/// The evaluations of the isolation, about log₂((hi − lo) / width) per zero, and the refinements; a proof per part
/// that would be halved, and a part it proves ends its halving.
fn isolated_roots(
    f: &impl Fn(f64) -> (f64, f64),
    bend: &impl Fn(f64) -> f64,
    (spans, monotone): (&[IsolationSpan], &dyn Fn(f64, f64) -> bool),
    tol: f64,
) -> Result<Vec<f64>, SolveError> {
    let mut points = Vec::new();
    for s in spans {
        for place in Lipschitz::isolate_monotone(f, s.lo, s.hi, (s.constant, s.width, PROJECTION_TARGET), monotone)? {
            match place {
                Isolated::Root { t, .. } => points.push(t),
                Isolated::Touch(e) => {
                    let crossings = touch_crossings(f, bend, &e)?;
                    pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.touch", || {
                        (
                            format!(
                                "touch over [{:.6}, {:.6}], f {:.3e} .. {:.3e}: {} crossings",
                                e.t0,
                                e.t1,
                                e.f0,
                                e.f1,
                                crossings.len()
                            ),
                            vec![pm_trace::Tagged::value(
                                "plot.root",
                                pm_numerics::TracedPoints::new(
                                    crossings.iter().map(|&t| pm_numerics::Vec3::new(t, 0.0, 0.0)).collect(),
                                ),
                            )],
                        )
                    });
                    points.extend(crossings);
                }
            }
        }
    }
    let result = joined(&points, f, bend, tol)?;
    if result.len() != points.len() {
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.joined", || {
            (
                format!(
                    "{} zeros joined into {}: f stays within the tolerance between them",
                    points.len(),
                    result.len()
                ),
                Vec::new(),
            )
        });
    }
    Ok(result)
}

/// The zeros of f = d ∘ C over [lo, hi] as [`isolated_roots`] gives them, from the closed form of the line `curve`
/// against the implicit surface over its range (`implicit`, see [`closed_form`]): its points, all crossings, joined as
/// the isolated roots are ([`joined`]). Empty where the pair has no closed form in its position, and where the closed
/// form reports a touch (a point `Tangential`) or a section: the special case of [`isolated_roots`].
///
/// Decision: the isolation decides a touch and a section. The closed forms decide by depth, a curve that cuts the
/// surface less deeply than the tolerance touches it once where it comes closest, whether or not it reaches it, while
/// the isolation keeps a start only where f changes its sign ([`touch_crossings`]); the side of zero on which the
/// extremum lies needs the second order of d along the curve, which the closed forms do not give. A section, where f
/// stays within the tolerance over the interval, is rarer still. Both are what the isolation is for; the crossings
/// are what a rim of a leaf has almost always. Rejected: taking the touch as a start point, the start of a branch
/// that grazes the rim (see [`touch_crossings`]); and the sign of the extremum from `bend`, which lacks the curvature
/// of the implicit surface (a line touching a cylinder has none).
///
/// Decision: per interval of the rims, not over the whole line as the general way of a line
/// ([`Search::line_starts`]), so that its roots are those of the isolation over the same interval, and its points
/// pass the same tests ([`Search::push_start`]). Rejected: [`Search::line_starts`] for every line with a closed form,
/// which reports the touches as start points.
///
/// # Errors
/// Those of the closed form; [`IntersectionError::NotConverged`] where the refinement of an extremum between two
/// points fails ([`joined`]).
///
/// # Cost
/// The closed form, O(1) (a curve × curve intersection for a cross section or a profile), and two evaluations of f
/// per pair of neighbouring points.
fn closed_roots(
    curve: &Curve,
    (surface, uv): (&Surface, Box2),
    (lo, hi): (f64, f64),
    f: &impl Fn(f64) -> (f64, f64),
    bend: &impl Fn(f64) -> f64,
    tol: f64,
) -> Option<Result<Vec<f64>, IntersectionError>> {
    let x = match closed_form(curve, surface, lo, hi, uv, tol)? {
        Ok(x) => x,
        Err(e) => return Some(Err(e)),
    };
    if !x.sections.is_empty() || x.points.iter().any(|p| p.contact == Contact::Tangential) {
        return None;
    }
    let points: Vec<f64> = x.points.iter().map(|p| p.t).collect();
    Some(joined(&points, f, bend, tol).map_err(|_| IntersectionError::NotConverged(curve.eval(lo))))
}

/// The intervals of `rims`, sorted by their start, with those that overlap or meet merged: for the isolation along
/// the rims of the implicit way and the local intersections of the rims of the general way.
pub(super) fn merged(rims: &[Rim]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for r in rims {
        match out.last_mut() {
            Some(last)
                if compare_exact(
                    r.t0,
                    last.1,
                    "ends of rims on one line, ends of pieces of one subdivision: rims that meet share an end",
                ) != Ordering::Greater =>
            {
                last.1 = larger_exact(
                    last.1,
                    r.t1,
                    "ends of rims on one line, the farther of which; a tie changes nothing",
                )
            }
            _ => out.push((r.t0, r.t1)),
        }
    }
    out
}

/// The points `points` (ascending parameters) with those between which f stays within `tol` joined into one in the
/// middle of their chain, as the general way of a curve against a surface joins a cut shallower than the tolerance
/// into one touch: the curve passes the surface there within the tolerance, and the start point belongs to the
/// touch, not to two piercings. Between two neighbours f is checked at its extremum (the root of the slope, refined
/// with `bend`, where the slope changes sign between them; otherwise at their middle).
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f per pair of neighbours, and the refinement of the extremum between them.
fn joined(
    points: &[f64],
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    tol: f64,
) -> Result<Vec<f64>, SolveError> {
    let within = |a: f64, b: f64| -> Result<bool, SolveError> {
        if compare_exact(a, b, "zeros in the order of their isolation") != Ordering::Less {
            return Ok(true);
        }
        let (sa, sb) = (f(a).1, f(b).1);
        let m = if Roots::brackets(sa, sb) {
            Roots::find_in(|t| (f(t).1, bend(t)), a, b, 0.0)?
        } else {
            (a + b) / 2.0
        };
        Ok(classify(f(m).0, tol) == Comparison::Within)
    };
    let mut out = Vec::with_capacity(points.len());
    let mut chain: Option<(f64, f64)> = None;
    for &t in points {
        chain = match chain {
            Some((first, last)) if within(last, t)? => Some((first, t)),
            Some((first, last)) => {
                out.push((first + last) / 2.0);
                Some((t, t))
            }
            None => Some((t, t)),
        };
    }
    out.extend(chain.map(|(first, last)| (first + last) / 2.0));
    Ok(out)
}

/// The crossings at a place where f may vanish without a change of sign (an [`Isolated::Touch`] over the enclosure
/// `e`; `f` returns value and slope, `bend` the slope of the slope or an approximation of it): where the slope changes
/// sign over e and the extremum m of f there (refined as a root of the slope) lies beyond zero (of the other sign than
/// f at the start of e), the two roots beside it, which the isolation joined into one place because they lie within
/// half a leaf (an end of e within the target on the side of m is that root itself); and an end of e where f vanishes
/// within [`PROJECTION_TARGET`] (a root on the end, which the isolation counts as a touch where f lies within its
/// target there and on one side beside it). Otherwise none.
///
/// Decision: no start point where f only comes near zero, unlike the general way of a curve against a surface, which
/// reports a touch within the tolerance as a point. A branch that touches a rim of a leaf without crossing it lies on
/// one side of it there, in a leaf over which every branch crosses the rim (see [`Search::implicit_start_points`]):
/// it is found where it crosses. A start at the touch only adds a seed where the surfaces meet at a small angle, from
/// which a branch is traced that grazes the rim of a range (a cone touching a torus at the rim of both faces gave a
/// branch 3·10⁻⁵ long). Rejected: the touch points of the general way, for the same results on the same rims.
///
/// # Preconditions
/// e.t0 < e.t1; f is finite on e.
///
/// # Errors
/// [`SolveError::NotConverged`] if a refinement fails (see [`Roots::find_in`]).
///
/// # Cost
/// Two evaluations of f at the ends, and the refinements of the extremum and of up to two roots.
fn touch_crossings(
    f: impl Fn(f64) -> (f64, f64),
    bend: impl Fn(f64) -> f64,
    e: &Enclosure,
) -> Result<Vec<f64>, SolveError> {
    let ((v0, s0), (v1, s1)) = (f(e.t0), f(e.t1));
    if Roots::brackets(s0, s1) {
        let m = Roots::find_in(|t| (f(t).1, bend(t)), e.t0, e.t1, 0.0)?;
        let vm = f(m).0;
        // The value at the extremum against that at the start: of opposite sides, a root lies on each side of it (a
        // zero start counts as the positive side).
        let side =
            |v: f64| compare_exact(v, 0.0, "a value whose sign brackets a root for the solver") == Ordering::Less;
        if compare_exact(vm, 0.0, "a value whose zero brackets nothing") != Ordering::Equal && side(vm) != side(v0) {
            let mut roots = Vec::with_capacity(2);
            for (lo, vlo, hi, vhi) in [(e.t0, v0, m, vm), (m, vm, e.t1, v1)] {
                if compare_exact(lo, hi, "the ends of an enclosure and its extremum inside, ordered") != Ordering::Less
                {
                    continue;
                }
                if Roots::brackets(vlo, vhi) {
                    roots.push(Roots::find_in(&f, lo, hi, PROJECTION_TARGET)?);
                } else {
                    // The isolation samples f with the target as the band of its zeros, so an end of a touch may lie
                    // within the target with either sign (f comes back to zero at the end of the run without a
                    // passage through the band): that end is the root, as below.
                    let (t, v) = if side(vlo) == side(vm) { (hi, vhi) } else { (lo, vlo) };
                    if classify(v, PROJECTION_TARGET) == Comparison::Within {
                        roots.push(t);
                    }
                }
            }
            return Ok(roots);
        }
    }
    let (t, v) = match compare_exact(
        v0.abs(),
        v1.abs(),
        "values at the ends of an enclosure, the nearer to zero of which; on a tie the start",
    ) {
        Ordering::Less | Ordering::Equal => (e.t0, v0),
        Ordering::Greater => (e.t1, v1),
    };
    // A residual against the target of the projection: within it the end is a root.
    Ok(if classify(v, PROJECTION_TARGET) == Comparison::Within {
        vec![t]
    } else {
        Vec::new()
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, TAU};

    use std::sync::Arc;

    use pm_geometry::{Circle, Cylinder, KnotVector, Line, NurbsCurve, ParameterAxis, Plane, Sphere, Torus};
    use pm_numerics::{MIN_FEATURE_FACTOR, Vec3};

    use super::*;
    use crate::surface_test_support::{TOL, frame, region};
    use crate::surface_traced::RimLine;

    /// The roots of f = d ∘ C over the range `range` of `curve` against the implicit surface `surface` over its whole
    /// range: by the closed form ([`closed_roots`]) and by the isolation ([`isolated_roots`]), with the spans as
    /// [`Search::isolated_starts`] takes them.
    fn both_roots(curve: &Curve, surface: &Surface, range: (f64, f64)) -> (Option<Vec<f64>>, Vec<f64>) {
        let distance = surface.implicit().expect("an implicit surface");
        let (f, bend) = distance_along(curve, distance);
        let uv = region(surface, surface).uv_a;
        let closed = closed_roots(curve, (surface, uv), range, &f, &bend, TOL).map(|r| r.expect("closed form"));
        let spans = isolation_spans(curve, range, MIN_FEATURE_FACTOR * TOL).expect("a line or a conic has a bound");
        let isolated = isolated_roots(&f, &bend, (&spans, &|_, _| false), TOL).expect("the isolation converges");
        (closed, isolated)
    }

    #[test]
    fn a_line_is_isolated_span_by_span_with_the_speed_of_each() {
        // A cubic whose control points lie 1 apart at both ends and 100 apart in the middle: a curve that passes one
        // stretch fast.
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.0, 5.0, 5.0];
        let knots = KnotVector::new(3, knots, false).expect("valid knots");
        let points = [0.0, 1.0, 2.0, 3.0, 103.0, 104.0, 105.0, 106.0].map(|x| Vec3::new(x, 0.0, 0.0));
        let curve = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("regular"),
        ));
        let min_size = MIN_FEATURE_FACTOR * TOL;
        let spans = isolation_spans(&curve, (0.0, 5.0), min_size).expect("a bound per span");
        assert!((2..=5).contains(&spans.len()), "{spans:?}");
        // Each bound holds the speed of its span, and the ends are far below the bound of the whole.
        let whole = curve.derivative_bound(0.0, 5.0).expect("a NURBS has a bound");
        let (first, last) = (&spans[0], &spans[spans.len() - 1]);
        assert!(
            first.constant < whole / 10.0 && last.constant < whole / 10.0,
            "{spans:?} of {whole}"
        );
        for s in &spans {
            for k in 0..=8 {
                let t = s.lo + (s.hi - s.lo) * f64::from(k) / 8.0;
                assert!(
                    curve.derivatives(t, 1).at(1).length() <= s.constant + 1e-9,
                    "{s:?} at {t}"
                );
            }
            assert!((s.width * s.constant - min_size).abs() < 1e-12, "{s:?}");
        }
        assert!(
            isolation_spans(&curve, (1.0, 1.0), min_size).is_none(),
            "an empty interval"
        );
        // The general case: a plane across every part of the line, and one through a knot, on the boundary of two spans
        // that both report it, one root all the same.
        for x in [1.5, curve.eval(1.0).x, 50.0, curve.eval(3.0).x, 105.0] {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(x, 0.0, 0.0), Vec3::X)));
            let (f, bend) = distance_along(&curve, plane.implicit().expect("a plane is implicit"));
            let roots = isolated_roots(&f, &bend, (&spans, &|_, _| false), TOL).expect("the isolation converges");
            assert_eq!(roots.len(), 1, "{x}: {roots:?}");
            assert!((curve.eval(roots[0]).x - x).abs() < 1e-6, "{x}: {roots:?}");
        }
    }

    #[test]
    fn the_closed_form_of_a_rim_gives_the_roots_of_the_isolation() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let oblique = Vec3::new(FRAC_1_SQRT_2, 0.0, FRAC_1_SQRT_2);
        let line = |origin: Vec3, direction: Vec3| Curve::Line(Line::new(origin, direction));
        let circle = |centre: Vec3, axis: Vec3, radius: f64| Curve::Circle(Circle::new(frame(centre, axis), radius));
        let turn = (0.0, TAU);
        // Per case the curve over its range, the surface and how many times the curve crosses it.
        let cases = [
            (line(Vec3::new(0.0, 0.0, -1.0), oblique), (-3.0, 3.0), &plane, 1),
            (circle(Vec3::new(0.0, 0.0, 0.5), oblique, 2.0), turn, &plane, 2),
            (circle(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, 1.0), turn, &plane, 0),
            (line(Vec3::new(-5.0, 0.5, 0.0), Vec3::X), (0.0, 10.0), &cylinder, 2),
            (circle(Vec3::new(2.0, 0.0, 1.0), Vec3::Z, 1.5), turn, &cylinder, 2),
            (line(Vec3::new(-5.0, 0.0, 0.5), Vec3::X), (0.0, 10.0), &torus, 4),
            (circle(Vec3::new(1.0, 0.0, 0.0), Vec3::Y, 2.0), turn, &sphere, 2),
        ];
        for (curve, range, surface, crossings) in cases {
            let (closed, isolated) = both_roots(&curve, surface, range);
            let closed = closed.expect("a closed form");
            assert_eq!(
                (closed.len(), isolated.len()),
                (crossings, crossings),
                "{curve:?} on {surface:?}"
            );
            let (f, _) = distance_along(&curve, surface.implicit().expect("an implicit surface"));
            for (&c, &i) in closed.iter().zip(&isolated) {
                assert!(f(c).0.abs() <= PROJECTION_TARGET && f(i).0.abs() <= PROJECTION_TARGET);
                // Each root within the target of f, so within the target over the rate of f along the curve apart.
                let apart = 2.0 * PROJECTION_TARGET * curve.derivative(c).length() / f(c).1.abs();
                assert!(
                    curve.eval(c).dist(curve.eval(i)) <= apart,
                    "{c} against {i} on {surface:?}"
                );
            }
        }
    }

    #[test]
    fn a_touch_and_a_position_without_a_closed_form_are_isolated() {
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        // A circle whose lowest point lies half the tolerance above the plane: the closed form reports a touch, the
        // isolation no root, since f does not change its sign.
        let touching = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 2.0 + TOL / 2.0), Vec3::X), 2.0));
        let (closed, isolated) = both_roots(&touching, &plane, (0.0, TAU));
        assert!(closed.is_none());
        assert!(isolated.is_empty());
        // A circle tilted against the axis of a cylinder: no closed form.
        let tilted = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero");
        let oblique = Curve::Circle(Circle::new(frame(Vec3::new(2.0, 0.0, 0.0), tilted), 1.0));
        let (closed, isolated) = both_roots(&oblique, &cylinder, (0.0, TAU));
        assert!(closed.is_none());
        assert_eq!(isolated.len(), 2);
    }

    /// The parabola (t − at)² + lift with its slope, and its bend, the constant 2.
    fn parabola(at: f64, lift: f64) -> (impl Fn(f64) -> (f64, f64), impl Fn(f64) -> f64) {
        (move |t: f64| ((t - at) * (t - at) + lift, 2.0 * (t - at)), |_: f64| 2.0)
    }

    /// The enclosure [t0, t1] of `f` with its values at the ends.
    fn enclosure(f: &impl Fn(f64) -> (f64, f64), t0: f64, t1: f64) -> Enclosure {
        Enclosure {
            t0,
            t1,
            f0: f(t0).0,
            f1: f(t1).0,
        }
    }

    #[test]
    fn the_intervals_of_rims_on_one_line_are_merged_where_they_meet() {
        let line = RimLine {
            side: Side::A,
            axis: ParameterAxis::U,
            at: 0.5,
        };
        let rim = |t0: f64, t1: f64| Rim {
            line,
            t0,
            t1,
            other: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
        };
        let rims = [rim(0.0, 0.25), rim(0.25, 0.5), rim(0.3, 0.4), rim(0.75, 1.0)];
        assert_eq!(merged(&rims), vec![(0.0, 0.5), (0.75, 1.0)]);
    }

    #[test]
    fn a_place_that_dips_beyond_zero_gives_both_crossings_and_one_that_only_comes_near_none() {
        let (f, bend) = parabola(0.5, -1e-4);
        let crossings = touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges");
        assert_eq!(crossings.len(), 2, "{crossings:?}");
        // Refined until |f| is below the target, 10⁻⁸, where the slope is 0.02: within 5·10⁻⁷ of the roots.
        for (t, root) in crossings.iter().zip([0.49, 0.51]) {
            assert!((t - root).abs() < 5e-7, "{t} against {root}");
        }
        // Above zero by less than any tolerance: the curve only comes near, no crossing.
        let (f, bend) = parabola(0.5, 1e-9);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
        // Monotone over the enclosure: a root on its end, or none where the zero lies beyond.
        let (f, bend) = parabola(0.4, 0.0);
        assert_eq!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6)).expect("converges"),
            vec![0.4]
        );
        let (f, bend) = parabola(0.3, 0.0);
        assert!(
            touch_crossings(&f, &bend, &enclosure(&f, 0.4, 0.6))
                .expect("converges")
                .is_empty()
        );
    }

    #[test]
    fn crossings_between_which_f_stays_within_the_tolerance_are_one_point_in_their_middle() {
        let tol = 1e-5;
        // 10⁻⁶ deep between its roots 0.499 and 0.501: within the tolerance, joined in the middle.
        let (shallow, bend) = parabola(0.5, -1e-6);
        let points = joined(&[0.499, 0.501], &shallow, &bend, tol).expect("converges");
        assert_eq!(points.len(), 1);
        assert!((points[0] - 0.5).abs() < 1e-12, "{points:?}");
        // 10⁻² deep between 0.4 and 0.6: two crossings.
        let (deep, bend) = parabola(0.5, -1e-2);
        assert_eq!(
            joined(&[0.4, 0.6], &deep, &bend, tol).expect("converges"),
            vec![0.4, 0.6]
        );
        assert!(joined(&[], &deep, &bend, tol).expect("nothing to join").is_empty());
    }
    /// A rim of a piece of the box blend ([`crate::surface_test_support::box_blend`]) for the search of its zeros: the
    /// search against `plane`, the rim of `piece` at `at`, its exact line, and the approximation of the piece.
    struct BlendRim {
        plane: Surface,
        blend: Surface,
        piece: Box2,
        at: SurfaceSide,
    }

    impl BlendRim {
        /// The zeros along the rim by the patch ([`Search::patch_rim_roots`], joined as [`Search::line_rim_starts`]
        /// joins them) with the intervals it leaves to the general way, and by the exact isolation
        /// ([`isolated_roots`]), `None` where that gives up.
        fn roots(&self) -> (Vec<f64>, Vec<Rim>, Option<Vec<f64>>) {
            let search = Search::new(
                &self.plane,
                &self.blend,
                &region(&self.plane, &self.blend),
                &Hints::default(),
                TOL,
            )
            .expect("a search");
            let (rim, at) = patch_rims_on(Side::B, self.piece, search.uv(Side::A))
                .find(|(_, at)| *at == self.at)
                .expect("a rim on every side");
            let curve = self
                .blend
                .parameter_line(rim.line.axis, rim.line.at)
                .expect("a parameter line");
            let distance = self.plane.implicit().expect("a plane is implicit");
            let (f, bend) = distance_along(&curve, distance);
            let approximation = self.blend.approximate(self.piece).expect("a blend has Taylor patches");
            let patched = PatchRim {
                rim,
                at,
                approximation: &approximation,
            };
            let (mut roots, mut general) = (Vec::new(), Vec::new());
            search
                .patch_rim_roots(distance, &curve, (&f, &bend), &patched, &mut roots, &mut general)
                .expect("the roots converge");
            roots.sort_by(f64::total_cmp);
            let roots = joined(&roots, &f, &bend, TOL).expect("converges");
            let exact = isolation_spans(&curve, (rim.t0, rim.t1), MIN_FEATURE_FACTOR * TOL)
                .and_then(|spans| isolated_roots(&f, &bend, (&spans, &|_, _| false), TOL).ok());
            (roots, general, exact)
        }

        /// The point, the derivative and the second derivative of the rim line at the middle of the rim.
        fn middle(&self) -> (f64, Vec3, Vec3, Vec3) {
            let (rim, _) = patch_rims_on(Side::B, self.piece, Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)))
                .find(|(_, at)| *at == self.at)
                .expect("a rim on every side");
            let curve = self
                .blend
                .parameter_line(rim.line.axis, rim.line.at)
                .expect("a parameter line");
            let t = (rim.t0 + rim.t1) / 2.0;
            let d = curve.derivatives(t, 2);
            (t, d.at(0), d.at(1), d.at(2))
        }
    }

    /// The rims of a piece of the box blend across its round (curved) and along it (straight).
    fn blend_rims() -> (BlendRim, BlendRim) {
        use crate::surface_test_support::{box_blend, plane};
        let blend = box_blend();
        let range = blend
            .domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0)))
            .range;
        let (lo, hi) = (range.min, range.max);
        // An eighth of the range about its middle, whose patch deviates by some 10⁻² mm: coarse enough for zones
        // that hold two crossings, fine enough for those to lie on the rim.
        let (middle, half) = ((lo + hi) * 0.5, (hi - lo) * (1.0 / 16.0));
        let piece = Box2::new(middle - half, middle + half);
        let rim = |at: SurfaceSide| BlendRim {
            plane: plane(Vec3::ZERO, Vec3::Z),
            blend: blend.clone(),
            piece,
            at,
        };
        let (u, v) = (rim(SurfaceSide::VMin), rim(SurfaceSide::UMin));
        // The rim whose line bends is the one across the round.
        let bend = |r: &BlendRim| {
            let (_, _, d1, d2) = r.middle();
            (d2 - d1 * (d2.dot(d1) / d1.dot(d1))).length()
        };
        if bend(&u) > bend(&v) { (u, v) } else { (v, u) }
    }

    /// The same zeros within the target of the refinement over the speed of the line.
    fn same_zeros(patched: &[f64], exact: &[f64], case: &str) {
        assert_eq!(patched.len(), exact.len(), "{case}: {patched:?} against {exact:?}");
        for (p, e) in patched.iter().zip(exact) {
            assert!((p - e).abs() < 1e-6, "{case}: {patched:?} against {exact:?}");
        }
    }

    #[test]
    fn the_zeros_of_a_rim_on_its_patch_are_those_of_the_exact_isolation() {
        let (curved, _) = blend_rims();
        let (t, p, d1, d2) = curved.middle();
        let deviation = curved
            .blend
            .approximate(curved.piece)
            .expect("a patch")
            .deviation
            .position
            .value();
        let across = (d2 - d1 * (d2.dot(d1) / d1.dot(d1)))
            .normalized()
            .expect("the rim bends");
        let plane = |origin: Vec3, normal: Vec3| crate::surface_test_support::plane(origin, normal);
        // A plane across the rim at its middle: a simple zero there.
        let crossing = BlendRim {
            plane: plane(p, d1.normalized().expect("regular")),
            ..curved
        };
        let (roots, general, exact) = crossing.roots();
        assert!(general.is_empty());
        same_zeros(&roots, &exact.expect("isolates"), "crossing");
        assert!(roots.iter().any(|r| (r - t).abs() < 1e-6), "{roots:?} misses {t}");
        // The tangent plane at the middle: the rim touches it there from one side, no change of sign.
        let touch = BlendRim {
            plane: plane(p, across),
            ..crossing
        };
        let (roots, general, exact) = touch.roots();
        assert!(general.is_empty());
        same_zeros(&roots, &exact.expect("isolates"), "touch");
        // The tangent plane moved into the bend by half the deviation of the patch, far above the tolerance: two
        // crossings closer to each other than the zone of the patch, which the patch alone cannot tell apart.
        let lift = deviation / 2.0;
        assert!(lift > 100.0 * TOL, "a patch coarse enough for the case: {deviation}");
        let shallow = BlendRim {
            plane: plane(p + across * lift, across),
            ..touch
        };
        let (roots, general, exact) = shallow.roots();
        assert!(general.is_empty());
        same_zeros(&roots, &exact.expect("isolates"), "shallow");
        assert_eq!(roots.len(), 2, "{roots:?}");
    }

    #[test]
    fn a_rim_along_the_implicit_surface_takes_the_general_way() {
        let (_, straight) = blend_rims();
        let (_, p, d1, _) = straight.middle();
        // A plane that holds the straight rim: f vanishes along all of it.
        let normal = d1.cross(Vec3::new(0.3, 0.7, 0.1)).normalized().expect("not parallel");
        let along = BlendRim {
            plane: crate::surface_test_support::plane(p, normal),
            ..straight
        };
        let (roots, general, _) = along.roots();
        assert!(roots.is_empty(), "{roots:?}");
        // The whole rim, in the zones of its spans.
        let covered: f64 = general.iter().map(|r| r.t1 - r.t0).sum();
        let (rim, _) = patch_rims_on(Side::B, along.piece, Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)))
            .find(|(_, at)| *at == along.at)
            .expect("a rim on every side");
        assert!((covered - (rim.t1 - rim.t0)).abs() < 1e-9, "{general:?}");
    }

    #[test]
    fn a_slope_keeps_its_sign_where_the_cone_and_the_coefficients_part_from_zero() {
        let cone = NormalCone::new(Vec3::Z, 0.1);
        let rising = [Vec3::new(0.5, 0.0, 1.0), Vec3::new(-0.5, 0.2, 2.0)];
        assert!(keeps_sign(&cone, rising.into_iter(), 0.1));
        // A deviation of the slope larger than what is left: undecided.
        assert!(!keeps_sign(&cone, rising.into_iter(), 1.0));
        // Coefficients on both sides of the plane across the axis: undecided whatever the cone.
        let both = [Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, -1.0)];
        assert!(!keeps_sign(&NormalCone::new(Vec3::Z, 0.0), both.into_iter(), 0.0));
        assert!(!keeps_sign(&NormalCone::all(), rising.into_iter(), 0.0));
        // The special case against the general one: for every unit n in the cone and v near the hull, n · v > 0.
        for k in 0..16 {
            let (sin, cos) = pm_numerics::sin_cos(TAU * f64::from(k) / 16.0);
            let (s, c) = pm_numerics::sin_cos(0.1);
            let n = (Vec3::Z + Vec3::new(cos, sin, 0.0) * (s / c))
                .normalized()
                .expect("unit");
            for v in rising {
                assert!(n.dot(v) - 0.1 > 0.0, "{n:?} · {v:?}");
            }
        }
    }

    #[test]
    fn a_band_of_a_zone_lies_along_its_side_within_the_leaf() {
        let leaf = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(4.0, 2.0));
        // Along u at v = 0, a quarter of the side: a quarter of the leaf across.
        let low = zone_band(leaf, SurfaceSide::VMin, 0, (1.0, 2.0));
        assert_eq!(low, Box2::new(Vec2::new(1.0, 0.0), Vec2::new(2.0, 0.5)));
        let high = zone_band(leaf, SurfaceSide::VMax, 0, (1.0, 2.0));
        assert_eq!(high, Box2::new(Vec2::new(1.0, 1.5), Vec2::new(2.0, 2.0)));
        // Along v at u = 4.
        let side = zone_band(leaf, SurfaceSide::UMax, 1, (0.0, 1.0));
        assert_eq!(side, Box2::new(Vec2::new(2.0, 0.0), Vec2::new(4.0, 1.0)));
    }

    #[test]
    fn the_range_of_a_convex_distance_over_a_hull_holds_its_values() {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let points = [
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(2.5, 1.0, 1.0),
            Vec3::new(3.5, -0.5, 2.0),
            Vec3::new(2.2, 0.3, -1.0),
        ];
        let distance = cylinder.implicit().expect("implicit");
        let range = distance.hull_range(points.into_iter()).expect("a cylinder is convex");
        // The general case: d at convex combinations of the points lies in the range.
        for i in 0..points.len() {
            for j in 0..points.len() {
                for k in 0..=8 {
                    let s = f64::from(k) / 8.0;
                    let d = distance.signed_distance(points[i] * (1.0 - s) + points[j] * s).0;
                    assert!(
                        d >= range.lo() - 1e-12 && d <= range.hi() + 1e-12,
                        "{d} outside {range:?}"
                    );
                }
            }
        }
        assert!(
            torus
                .implicit()
                .expect("R > r")
                .hull_range(points.into_iter())
                .is_none()
        );
    }

    #[test]
    fn a_part_of_a_line_of_a_blend_proven_monotone_is_monotone_and_the_isolation_finds_the_same_roots() {
        use crate::surface_test_support::{crossing_blend, rim_blend};
        use crate::surface_traced::Way;
        // The rim round, whose centres run on the circle of radius 4 at height 2, against the tube of a round across
        // it, and against a torus about the x axis that crosses its band at the place u = π/2.
        let (p, x) = (rim_blend(), crossing_blend(2.5));
        let torus = Surface::Torus(Torus::new(frame(Vec3::new(0.0, 4.5, 2.5), Vec3::X), 1.0, 0.4));
        for other in [x, torus] {
            let search = Search::new(&p, &other, &region(&p, &other), &Hints::default(), TOL).expect("a search");
            let Way::Sections(Side::A, distance) = search.way else {
                panic!("the way along the cross sections with the rim round as P");
            };
            let own = search.uv(Side::A);
            let mut proven = 0;
            for (axis, at, lo, hi) in [
                (ParameterAxis::U, 0.3, own.min.x, own.max.x),
                (ParameterAxis::U, -1.2, own.min.x, own.max.x),
                (ParameterAxis::V, 1.0, own.min.y, own.max.y),
                (ParameterAxis::V, 1.7, own.min.y, own.max.y),
            ] {
                let line = RimLine {
                    side: Side::A,
                    axis,
                    at,
                };
                let curve = p.parameter_line(axis, at).expect("a parameter line");
                let (f, bend) = distance_along(&curve, distance);
                let monotone = search.rim_monotone(line, &curve, distance, (lo, hi));
                // The general case against the special one: f sampled over every part the proof holds for keeps the
                // direction of its change.
                for level in 1..8 {
                    let parts = 1 << level;
                    for k in 0..parts {
                        let t0 = lo + (hi - lo) * f64::from(k) / f64::from(parts);
                        let t1 = lo + (hi - lo) * f64::from(k + 1) / f64::from(parts);
                        if !monotone(t0, t1) {
                            continue;
                        }
                        proven += 1;
                        let values: Vec<f64> = (0..=16).map(|j| f(t0 + (t1 - t0) * f64::from(j) / 16.0).0).collect();
                        let rising = values.windows(2).all(|w| w[1] >= w[0] - 1e-12);
                        let falling = values.windows(2).all(|w| w[1] <= w[0] + 1e-12);
                        assert!(rising || falling, "{axis:?} at {at} over [{t0}, {t1}]: {values:?}");
                    }
                }
                let Some(spans) = isolation_spans(&curve, (lo, hi), MIN_FEATURE_FACTOR * TOL) else {
                    continue;
                };
                let plain = isolated_roots(&f, &bend, (&spans, &|_, _| false), TOL).expect("converges");
                let proved = isolated_roots(&f, &bend, (&spans, &monotone), TOL).expect("converges");
                assert_eq!(
                    plain.len(),
                    proved.len(),
                    "{axis:?} at {at}: {plain:?} against {proved:?}"
                );
                for (a, b) in plain.iter().zip(&proved) {
                    assert!(
                        curve.eval(*a).dist(curve.eval(*b)) < 10.0 * TOL,
                        "{plain:?} against {proved:?}"
                    );
                }
            }
            assert!(proven > 0, "the proof holds somewhere");
        }
    }

    #[test]
    fn the_bounds_of_the_implicit_range_on_the_patches_find_what_their_general_intersection_finds() {
        use crate::GeometricAlgorithmsCurve;
        use crate::SearchRegion;
        use crate::surface_test_support::{box_blend, plane};
        // The plane z = 9 cuts the round of the box blend along x; its range, 6 wide about (5, 1), has two bounds
        // across the tube of the blend, at x = 2 and x = 8 (or y = −2 and y = 4, which miss it, whichever way its axes
        // run), each crossing it twice over the range of the blend.
        let blend = box_blend();
        let level = plane(Vec3::new(5.0, 1.0, 9.0), Vec3::Z);
        let blend_range = blend
            .domain(Box2::new(Vec2::new(0.0, -10.0), Vec2::new(10.0, 10.0)))
            .range;
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0)),
            uv_b: blend_range,
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        let search = Search::new(&level, &blend, &region, &Hints::default(), TOL).expect("a search");
        // The range of the blend in the search (one period of its circles) as the one node near the plane: its patch is
        // coarse, and the bounds are searched on the patches of its descendants.
        let tree = Tree::patched(&blend, search.uv(Side::B));
        assert!(tree.bounds(Tree::ROOT).is_coarse(), "the case needs a coarse root");
        let mut near = [(tree, vec![Tree::ROOT])];
        let (mut starts, mut touches) = (Vec::new(), Vec::new());
        search
            .range_starts(Side::A, &mut near, &mut starts, &mut touches)
            .expect("the blend is no analytic surface");
        assert!(search.uncertain.borrow().is_empty() && touches.is_empty());
        // The general case: each bound intersected with the whole blend.
        let mut general = Vec::new();
        for (_, curve, (t0, t1), _) in search.range_bounds(Side::A) {
            let x = curve
                .intersect_surface(&blend, t0, t1, search.uv(Side::B), TOL)
                .expect("intersects");
            general.extend(x.points.iter().map(|p| p.position));
        }
        assert!(general.len() >= 2, "{general:?}");
        assert_eq!(starts.len(), general.len(), "{starts:?}");
        for p in &general {
            let start = starts
                .iter()
                .find(|s| s.position.coincides(*p, 10.0 * TOL))
                .unwrap_or_else(|| panic!("{p:?} not among {starts:?}"));
            assert!(blend.eval(start.uv_b.x, start.uv_b.y).coincides(start.position, TOL));
            assert!(level.eval(start.uv_a.x, start.uv_a.y).coincides(start.position, TOL));
        }
    }
}
