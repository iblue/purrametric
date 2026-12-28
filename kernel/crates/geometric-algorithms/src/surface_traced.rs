//! The intersection of two surfaces without a closed form: every branch in the search region, traced as an
//! intersection curve. Tracing a branch from a point belongs to the definition of the intersection curve and lies in
//! the geometry; here lies what decides with the tolerance: where branches begin, where they end, and what a singular
//! point is.
//!
//! 1. **Bounding the search region.** The parameter ranges are cut to the domains of their surfaces; a side where
//!    that happens carries the reason of the surface, and a branch that ends there ends in a point `Boundary` with it.
//! 2. **Choosing the form.** A surface with a signed distance enters by it ([`Surface::implicit`]); if both have one,
//!    the one with the earlier variant of [`Surface`], on equal variants a.
//! 3. **Start points**, with a guarantee after Sederberg and Meyers (1988): if the normals of two pieces share no
//!    direction, not even reversed, the pair has neither closed branches nor singular points, and every branch in it
//!    crosses a rim of one of the pieces. After Li et al. (2026) each surface has a bounding volume hierarchy, a tree
//!    over its parameter range whose nodes are quarters (or, where a node is long and narrow, halves) of their parent,
//!    each enclosed once when first visited, by the exact surface and, where it is likely to carry, by its patch, the
//!    approximation of the surface over its piece widened by its certified deviations (the meet of both): its box, its
//!    oriented box from the frame of its corners, its normal cone and the bounds of its derivatives (see the module
//!    [`crate::patch_tree`]). A list of pairs of nodes starts with both roots; a pair whose boxes (each widened by the
//!    tolerance) miss each other or the space of the region falls away, as does one whose oriented boxes part by more
//!    than the tolerance; one whose normal cones are separated is a leaf; one whose pieces are both smaller than the
//!    minimum size is a suspicious leaf; in every other one the node with the larger box is split, the other one where
//!    that is below the minimum size (or the one whose deviation leaves a test undecided), its children paired with
//!    the other node at the end of the list. The rims of
//!    the pieces of a leaf, parameter lines, are intersected with the other surface over the piece of the other node
//!    of the leaf only: their points are start points (merged per line and node, see [`Search::leaf_starts`]). So does
//!    e.g. the method of Hohmeyer (1991) work; open-source kernels instead start from the intersection of two meshes
//!    and can miss small loops. This is the general way; where a side enters by its signed distance the implicit way
//!    subdivides only the other side (see the further rules). Every point of the hints `through` is a start point too.
//!    Start points within the tolerance of a known branch fall away, those within the tolerance of an earlier one (the
//!    points of the hints first) merge into it, and the rest are sorted by (u_a, v_a, u_b, v_b), so that the order does
//!    not depend on the subdivision.
//!    A search asked only for what runs through the points of the hints ([`traced_through`]) leaves this step out: its
//!    start points are those points alone, where they lie on both surfaces, and a touch along a curve through one of
//!    them is the crest of the gap through it. It says nothing of a branch that passes none of them.
//! 4. **Tracing** from every start point that lies on no branch yet: the corrector pulls it onto both surfaces (the
//!    seed); the guide of the intersection curve is read in both directions until it leaves a parameter range (the
//!    first place along the curve where a coordinate of its curves in the parameter planes reaches a bound, or a point
//!    of the hints there, see [`Search::exit`]) or the branch ends. A branch that comes back to its seed either way is
//!    built again as closed (see [`Search::branch_with`]). Every start point within the tolerance of the branch then lies
//!    on it. A seed beyond the ranges (from a point of the hints) starts nothing: the piece of its branch within them
//!    crosses a rim of a leaf. A branch that leaves a range both ways within the minimum size of its seed touches or
//!    grazes a bound and falls away: within the ranges it is no edge but a point, which the intersections of the rims
//!    of the faces find.
//! 5. **Singular points** come from suspicious leaves (the critical point of the distance of both surfaces, if they
//!    come within the tolerance there), from start points where the surfaces do not cut across, and from branches
//!    that end in one. With Q = σ · II_b − II_a in an orthonormal basis of the common tangent plane (σ the sign of n_a
//!    · n_b), its eigenvalues λ₁, λ₂ (|λ₁| ≤ |λ₂|) and w_i = √(2 · tol / |λ_i|), how far the surfaces stay within the
//!    tolerance along each eigenvector, and D half the diagonal of the space of the region: farther apart than the
//!    tolerance there, an undecided region; w₁ and w₂ at least D, the continued surfaces lie on each other across the
//!    region, and contact is decided on the pieces over their ranges, never on their continuations: what the pieces
//!    share, bounded by their rims ([`Search::shared_pieces`]), is an overlap (a region where the surfaces lie on each
//!    other, the whole result), common rims (touches along them) or corners (points `Touching`), or nothing; only w₁,
//!    a touch along a curve across the region, explained by a known touch or a crest (see the further rules) or else
//!    the whole region undecided ([`Search::settled`]); none of these is a failure; Q definite, an
//!    isolated point `Touching`, without a closed branch that lies in the ball of radius w₂ around it (a cut shallower
//!    than the tolerance), and an undecided region if a branch ends there; Q indefinite, two branches cross: a point
//!    `Junction`. Its four half directions x (Q(x, x) = 0) each have the zone s₀ = √(tol / |Q · x|), in which the
//!    surfaces lie within the tolerance across the branch; the half directions without a traced branch are traced
//!    from a seed at s₀ along them, a branch that passes the crossing within the tolerance is split there, and every
//!    branch ends there with its zone of touch, in which its exact points are the foot of its guide. Its points beside
//!    the crossing are those of the gap by which the surfaces miss each other there; last of all every end there runs
//!    into the crossing from beyond them ([`crate::branch_through`]).
//! 6. **Assembling** into branches with both curves in the parameter planes as sides of the intersection curve, always
//!    `Transversal`, in the order of their seeds; before them the touches along rims, `Tangential`.
//! 7. **Undecided regions** instead of a failure of the whole call: the pairs (or pieces) still open where the
//!    subdivision reaches [`SUBDIVISION_MAX_PAIRS`], the step of a branch whose exit the corrector does not find, a
//!    candidate of a singular point that nothing resolves (with the ends of the branches at it), and a piece of a rim
//!    whose zeros cannot be found are each a region of both parameter planes with its reason
//!    ([`crate::UncertainRegion`]). A branch that runs into a region ends on its rim at a point `Uncertain`, a start
//!    point in one is not traced, and a leaf in one is not searched. Outside the regions the result is complete; the
//!    caller decides whether a region concerns its faces.
//!
//! Further rules:
//! - A branch is cut at the parameter ranges of the region, not at its space, which only bounds the search: as the
//!   closed forms do with their circles. The caller trims the branches with the loops of its faces anyway.
//! - A transversal section of a rim that lies on the other surface contributes a place where the surfaces cut across
//!   as a start point, its middle where they do there, and tracing follows it like any branch; it is no branch of its
//!   own with the parameter line as its curve. A tangential section (the normals parallel within the angular
//!   resolution at every place of it asked, [`crate::GeometricAlgorithmsSurface::crossing_along`]) is a **touch** along
//!   the rim: a branch with the parameter line as its curve, `Tangential`, cut to the parameter ranges. A section the
//!   surfaces cross along may touch at isolated places, its middle among them (the profile of a sweep where it meets the
//!   image of the sweep in a mirror through it), so one place where they cut across makes it transversal. Likewise a
//!   known branch is a touch only where the surfaces touch at every sample of it ([`Search::touches_over`]). No branch
//!   starts on a touch, and a singular point
//!   whose zone of touch (w₂ around it) a touch or a tangential branch of `known` passes is no unknown touch:
//!   the curve along which the surfaces touch is known. It is no point of its own either, unless branches end there (a
//!   point `Junction`, where they change from crossing to touching). The rims of the region itself carry the common
//!   touch (the edge where two faces touch), but the subdivision never makes them rims of a leaf there; they are
//!   intersected only when a singular point needs a touch to explain it.
//! - A singular point that step 5 would leave undecided as an unknown touch first asks for the crest of the gap
//!   through it ([`Search::seek_crest_at`]): where its band explains the point (a touch along the crest, or the place
//!   where the gap crosses zero on it and a branch turns round or ends), what the search found is sorted by the
//!   crests and traced again, as if a piece of the subdivision had found that crest.
//! - A seed whose band across the branch, tol / sin θ, is wider than half the space of the region lies in a zone of
//!   touch too: beside a touch the direction n_a × n_b runs along it, where θ does not grow.
//! - The subdivision drops a pair whose pieces both lie in the strip about a tangential branch of `known` in which the
//!   distance of the surfaces follows its second order across the branch (see [`Strip`]): the normal cones of pieces
//!   on a touch never separate.
//! - A candidate at the bottom of the subdivision on a touch along a curve (only w₁ at least D, and the candidate in
//!   the zone across the curve) is classified there, not in step 5, which takes such a candidate off the curve for a
//!   clean crossing ([`Search::bottom_touch`]): the touches along the rims and the contact curves are looked for at
//!   once, and the subdivision drops the pairs in the strips about them as about a branch of `known`; where none
//!   explains the candidate, the search ends at once with the whole region undecided, in every way.
//! - It drops a pair whose oriented boxes part by more than the tolerance, not only one whose boxes do: two surfaces
//!   side by side with parallel normals, e.g. two blends of one chain joined through a piece a micrometre long between
//!   them, part along the direction of the chain (an axis of the frame of the corners of a piece) at once, while their
//!   boxes part only once the pieces are shorter than the gap, which takes more pairs along the cross curve than
//!   [`SUBDIVISION_MAX_PAIRS`]. The oriented box is as conservative as the box: its ranges contain the piece.
//! - Likewise it drops a pair whose pieces both lie in the ball about a point of the hints `through` at which the
//!   surfaces touch, in which the gradient of their distance follows its second order (see [`Ball`]): about a shallow
//!   crossing the normal cones separate only far down, and the pairs on the way exceed [`SUBDIVISION_MAX_PAIRS`]. The
//!   point is a candidate for a singular point, resolved as in step 5. Where the ball has no radius about a point of
//!   the hints `touching` because Q has an eigenvalue zero, the pair falls away in the capsule about the point along
//!   the null direction instead (see [`Capsule`]); a start or a candidate in a capsule is one isolated touch with its
//!   point, a point `Touching`, whatever its second order says.
//! - Where a branch of `known` along which the surfaces cross ends in a touch at which Q has an eigenvalue that is flat
//!   across the region, no ball holds: the front of a wall that runs out without curvature, against the slanted wall
//!   below the same edge. The pairs are dropped in a zone about that end instead, the first circle about it on which
//!   the surfaces are farther apart than the tolerance or cross cleanly at every place over both ranges (see
//!   [`EndZone`]). A candidate in it is the end and no point of its own; where a traced branch stops in it short of the
//!   end, the place is an undecided region.
//! - A branch learns the zone of touch at an end where it runs into a crossing while it is traced, not when the
//!   crossing is resolved: the pieces of its last chunk need it, because the corrector fails within the zone.
//! - A seed in a zone of touch (see [`Search::in_touch_zone`]) is no seed: tangent and curvature of the intersection
//!   are not determined there, and the start belongs to the singular point. Its candidates within twice the zone of a
//!   crossing are one with it, at the one where the normals are nearest to parallel; the place of a crossing is only
//!   determined to its zone, its distance to the tolerance.
//! - Likewise the candidates in the zone of an isolated point `Touching` are one with it, not only those within the
//!   tolerance of each other: at the one where the surfaces are nearest, the place the rule for nearly touching
//!   surfaces gives the point. The zone is where the second order keeps the surfaces within the tolerance of each
//!   other, ½ · |Q(x, x)| ≤ tol: the ellipse in the tangent plane with the half axes w₁ and w₂ along the eigenvectors,
//!   within w₁ of the point ([`ZoneOfTouch`]). A candidate is a critical point of the distance found from the middle
//!   of a suspicious leaf, or a start where the surfaces do not cut across, and across the zone the distance stays
//!   within the tolerance, where its gradient is too flat to pin the critical point down: one touch gives many
//!   candidates, each farther than the tolerance from the others. In the zone no second touch can be told from the
//!   first, the surfaces lying within the tolerance between them.
//! - A point of the hints `touching` in the zone of a crossing or of an isolated touch is its point, nearest first,
//!   whatever the candidates say: the caller knows from its construction that the surfaces touch there, and the zone
//!   is where the tolerance cannot tell one point of it from another. The branches that end in the crossing end at the
//!   hint exactly, with their zones of touch fixed there ([`TouchZone::end`]), and the point of the result is the hint.
//! - Whether a start lies on a known branch is asked of its seed too: beside a crossing the band in which the surfaces
//!   lie within the tolerance is wide, and a start there can lie farther than the tolerance from its branch.
//! - The rims of the leaves are intersected locally, each with the piece of the other node of its leaf, as Li et al.
//!   (2026) do: where both nodes have a patch (an approximation of the surface over the piece with certified bounds
//!   of its deviation, [`Surface::approximate`]), the boundary curve of the patch of one node with the patch of the
//!   other by Bézier clipping with the reach of both deviations and the tolerance, and the places found pulled onto
//!   the exact surfaces by the corrector with the condition of the rim ([`Search::patch_rim_starts`]); where a node
//!   has none, the parameter line with the exact other surface over the piece of its node, merged per line and node of
//!   the other surface where they meet ([`Search::leaf_starts`]).
//! - A rim whose intersection with the other surface has a section that the intersection of a curve and a surface
//!   cannot represent (it fails as `Unsupported` at its middle, e.g. through the zone of a crossing) contributes that
//!   middle as a start point, as for every section.
//! - **The implicit way.** Where a side enters by its signed distance d (step 2), the subdivision of both surfaces into
//!   pairs and the intersection of the rims of the leaves with the other surface (step 3) give way to this: only the
//!   other side P is subdivided, and the start points are the zeros of f = d ∘ S_P in its parameter plane, the
//!   reduction to one parameter plane of Krishnan and Manocha (1997) for a pair with an implicit side. P is a tree
//!   enclosed by its patches, cut from the patch of the parent and refreshed where the deviation leaves a test
//!   undecided ([`crate::patch_tree::Tree::patched`], exactly where P has conic parameter lines). A node of P falls
//!   away where its box lies farther than the tolerance from the implicit surface over its range, by the distance at
//!   the centre of the box (d is 1-Lipschitz in space), by the first order of d along its gradients over the box, or
//!   by the range of a convex d over the hull of its patch; it is a leaf where its normal cone is separated from the
//!   cone of the gradients of d over its box ([`pm_geometry::Implicit::gradient_cone`]), or where f is monotone along u
//!   or v over it: ∇f vanishes only where the normal of P is parallel to the gradient of d, so f has no critical point
//!   over a leaf, the guarantee of Sederberg and Meyers with that cone for the other side. The rims of the leaves are
//!   searched along f instead of intersecting them with the other surface: by the closed form where the line (a line,
//!   a circle or an ellipse) has one against the implicit surface and crosses it, the special case; otherwise on the
//!   boundary of the patch of the leaf, whose zones within its deviation are resolved on the exact line, or by the
//!   Lipschitz constant of the exact line ([`pm_numerics::Lipschitz::isolate`]) where a leaf has no patch. A line that
//!   may lie on the implicit surface is intersected as in the general way, the bounds of the range of the implicit
//!   side near a leaf on its patch. Strips, balls, suspicious leaves, tracing and singular points are those of the
//!   general way, which stays for pairs without an implicit side and is the general case the implicit way is tested
//!   against. Cost: about log₂(size / leaf) levels of nodes in one parameter plane instead of 2 · log₂ levels of pairs
//!   in two, per node a cut patch and a projection onto the implicit side in closed form, an approximation of P where
//!   a node needs its own, and per rim a search on the polynomials and a Newton solve per zero. See the module
//!   [`implicit`].
//! - **The way along the cross sections.** Where one side is a blend surface and the other enters by a signed distance
//!   (an implicit surface, a spindle torus by the distance from its middle circle, or a blend surface of constant
//!   radius by the distance from the curve of its centres where its tube is proven not to overlap itself within the
//!   space of the region), the blend is searched as a channel surface. Of two blends the one with fewer spans is
//!   searched first. Without a reported touch, a shared ball or a known transverse space Curve takes the pair to the
//!   general search ([`sections_side`]). A cell
//!   of its parameter plane over which ∂f/∂v keeps its sign is a sweep, over which every branch runs on along u to a
//!   rim of the range, so only the rims of the range are searched there; where the circles run along the other surface
//!   the cells take the tests of the implicit way, and below the minimum size their rims are searched too. The special
//!   case of the implicit way, tested against the general way; where it declines (more cells than
//!   [`SUBDIVISION_MAX_PAIRS`]) or a search of its rims fails, the pair takes the implicit or the general way as
//!   without it. Cost: on a branch that crosses the band of a blend at an angle, cells millimetres wide and a closed
//!   form or an isolation per circle at the ends of the range, where the implicit way halves the pieces until their
//!   normal cones separate and searches every rim. See the module [`sections`].
//! - **The way of the tubes.** Where both sides are tubes of one radius about middle curves in one plane (two tori
//!   about parallel axes in one middle plane, a torus and a cylinder whose axis lies in that plane: the rounds of two
//!   edges of a planar profile), every common point lies over one of two conics, and the start points on the rims of
//!   the ranges and the points where the tubes touch, over the crossings of the middle curves, have a closed form. No
//!   subdivision: the normals stay nearly parallel along the mitre of a shallow kink, where the implicit way needs a
//!   number of pieces in proportion to the inverse of the kink. The special case of the implicit way, tested against
//!   the general way. See the module [`tubes`].
//! - Of two start points within the tolerance the point of the hints is kept: it is the exact event where a rim of a
//!   face crosses the other surface.
//! - **Touches by the crest of the gap.** On the implicit way and the way along the cross sections, a piece of the
//!   subdivided side that is nearly flat (its normals turn by at most [`TANGENCY_CANDIDATE_ANGLE`]) and that no test
//!   decides asks for a crest of the gap through itself ([`Search::seek_crest`], the module [`crate::surface_crest`]):
//!   the curve on which the distance from the other surface is extremal across, followed over the range of the side,
//!   across a seam where the range is a whole period. On the general way a pair of nearly flat pieces whose normal
//!   cones overlap asks the same: the crest lies in the parameter plane of one surface ([`Search::crest_side`]), and
//!   the gap is measured at the feet on the other, the first sought from the piece of that surface in the pair. The
//!   band of the least gap along it, in one dimension, decides the ribbon about it by enclosures: a stretch within the
//!   tolerance is a branch `Tangential` along the crest, a minimum within it a point `Touching`, a maximum within it a
//!   candidate of a crossing, resolved as in step 5, and where the least gap lies below the band the surfaces cross on
//!   both sides of the crest, from where two starts are traced as any. Where such a stretch borders a touch along the
//!   crest, its branches end in the point of the crest at the border, joined there with the touch: the branch from a
//!   start beside the crest by the zone preset for it ([`Search::zones_beside_crest`]), a branch from any other start
//!   that runs into the touch by being traced again with that end ([`Search::zones_at_touches`]). The part of the
//!   ribbon that the certificates cover, and the strips beside it over which the gap is proven above the band or
//!   rising, hold nothing else: the subdivision drops the pieces in it, and the starts, candidates and touches along
//!   rims found in it are the same touch seen again. A pair of the general way is dropped where its piece of the other
//!   surface lies under that part, about the feet of the crest ([`Search::in_crest_of_pair`]): the gap at the feet
//!   says nothing of another part of that surface that may come near the ribbon too. A stretch between two borders of
//!   the band that holds a point of the hints `touching` is that point. Where the least gap crosses zero, the branch
//!   beside the crest turns round on it: in the point of the hints on the crest there, if there is one
//!   ([`Search::turn_at`]), and where the crest lies on a rim of its range, it leaves the range in the zero. A branch
//!   whose guide passes the turn runs on; one whose guide stops within its zone, where the surfaces touch in the turn,
//!   ends in it, whatever start it was traced from, joined there with the other side ([`Search::zones_at_turns`]).
//!   Where they touch there and the stretch beside the turn has no start within the ranges, the two arms start at the
//!   border of the zone. Not covered: a crest that runs along a rim of a range, or whose feet run along a rim of the
//!   other surface; and an arm that leaves the ranges within the zone of its turn while the other one has its start in
//!   the stretch.
//! - **A turn on a crest whose band is not decided.** The certificates of the band need the gap convex across the whole
//!   ribbon, which a joint of a fitted surface in it can spoil. Where step 5 would then leave the end of a branch
//!   undecided, the least gap is measured along the crest ([`crate::surface_crest::Crest::turn_about`]): a point of the
//!   hints on it at which the surfaces touch is a turn if the gap leaves the band downward on one side of the point and
//!   upward on the other. Every branch that stops between these two borders ends in the point, and an arm that passes
//!   the lower border within the ranges and has no branch yet starts there ([`Search::ended_in_turn`]). The zone is
//!   that of the contact: a gap g = c · s³, which leaves zero with the third power of the distance s along the crest,
//!   leaves the band at s = ±∛(tol / c). An end beyond these borders, and any end that step 5 decides, stays as it is.
//! - **Curves along a rim both ranges share.** Where two pieces that both lie against a rim of their range are
//!   nearly flat and no crest runs through them (the feet of the points of one lie beyond the range of the other),
//!   the general way looks for the touches along the rims at once ([`Search::search_known_touches`], which otherwise
//!   waits for a candidate at the bottom): the edge two faces share, the cross circle at a joint of two rounds. A
//!   touch that runs along a rim of both ranges ([`Search::common_rim`]), and any branch of the hints `known` that
//!   does, explains the pairs of pieces on both sides of it that face each other: the ranges lie on opposite sides of
//!   the rim, proven over the pair by the first derivatives of both pieces ([`Search::beside_common_rim`]), so the
//!   surfaces come within the tolerance only along the rim itself. The distance from the other surface continued
//!   beyond its rim is no measure here: it is concave across along half of such a circle and crosses zero beyond the
//!   rim, where no surface is.
//! - **Singularities are declared, not searched.** Every surface names the parameter lines along which it is not
//!   regular or not smooth ([`SurfaceEval::singularities`]); the search takes them from there and from nowhere else:
//!   - A line of a jump (a joint across which a derivative up to the third may jump: a knot of a NURBS, a join of the
//!     pieces of a fit, a node of a loft, a joint of a guide or a spine) is where a node is split
//!     ([`crate::patch_tree::Tree::children`]), so that it becomes a rim of nodes instead of being divided towards.
//!   - At a pole (a parameter line that contracts to a point P: the pole of a sphere, the apex of a cone, a side of a
//!     NURBS patch that is one point) |S_u × S_v| vanishes, and no cone from S_u and S_v separates. The cone of the
//!     normals of a node at the pole comes from the second order instead: with S_u = (v − v₀) · G there, the normal
//!     has the direction of ±G × S_v ([`pm_geometry::Surface::approximate`]; exact for a NURBS piece, whose normal
//!     has the factor divided out), so the node is tested like any other, at an apex as at a smooth pole. The rim of a
//!     leaf on the pole is the point P and gives no start point: a branch through P crosses another rim of the leaf
//!     (separated cones leave no loop through P in it), and its march ends in P, stepping onto the pole where it lies
//!     on the other surface ([`pm_geometry::IntersectionCurve`]), with the curve in the parameter plane at the limit of
//!     the parameter along the pole ([`pm_geometry::GuideNode`]). A start at a pole is not traced, the tangent of a
//!     branch there not being determined by the parameters. A branch through a smooth pole is two branches that end in
//!     P: its curve on the surface of the pole jumps along the pole there, half a turn on a sphere, which no curve in
//!     the parameter plane can, and a face takes the jump as the move of its loop along the pole. A touch at P keeps
//!     the cones of its nodes from separating and is decided as every singular point is (step 5).
//!   - A seam is no rim: a range of a periodic surface is cut to one period only where it covers one, and a branch runs
//!     on across the seam in the parameter plane.

use std::cell::{OnceCell, RefCell};
use std::cmp::Ordering;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{
    Approach, ApproachBuffers, Approximation, BlendSurface, C1_JOINT_ORDER, Curve, CurveEval, DomainLimit, Line2,
    NurbsError, PCurve, PCurveEval, ParameterAxis, Ribbon, Segment, SingularityKind, SupportSide, Surface,
    SurfaceCurve, SurfaceEval, SurfaceSide, TUBE_PROOF_HALVINGS, WaveZeros, covers_period, representative_from, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, BoxTree, Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR,
    Placement, Range, Roots, SolveError, SymmetricEigen2, Vec2, Vec3, acos, atan2, clamp_exact, classify,
    compare_exact, compare_parameters, compare_with_tolerance, consecutive_stops, equal_exact, floored_tolerance,
    is_regular_within, is_sliver, larger_exact, largest_exact, proven_sign, same_parameter, second_order_reach,
    sign_of_bound, sin_cos, smaller_exact, solve_small, sqrt, total_order_key, touch_zone,
};

pub(crate) mod implicit;
mod radii;
mod sections;
mod tubes;

use crate::branch_through::into_crossing;
use crate::curve_distance::{PreparedCurve, is_longer_than, project, project_from, samples};
use crate::march::{
    Condition, Direction, GuideNode, GuidePoint, Side, SurfacePair, TouchZone, TracedBranch, implicit_side,
};
use crate::patch_tree::{LEAF_RIM_PLACE_SHARE, NodeBounds, RIM_BAND_FACTOR, Tree};
use crate::surface_crest::{Banded, Crest, CrestCurve, CrestPart, Gap, Lies, MeasuredTurn, Other};
use crate::surface_distance::{self, OntoSurface};
use crate::surface_lift::{Lift, Lifted, Pair, emit, shallow, within};
use crate::surface_surface::{Geometry, Raw, Unclosed};
use crate::{
    Contact, CurveSurfaceSection, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve, Hints, IntersectionError,
    IntersectionPoint, PointKind, SearchRegion, UncertainReason, UncertainRegion,
};
use implicit::merged;
use radii::RadiusTree;

/// The most pairs of pieces the search for start points lays out for a pair of surfaces: its budget of time. A pair
/// costs about 8 µs (its two boxes, its cones and what decides it), so
/// that the limit is about half a second, the longest a search works on one pair of surfaces before it leaves the rest
/// undecided: 2¹⁶ pairs. It guards against endless subdivision where the normal cones overlap down to the minimum
/// size, e.g. along a touch nobody knows, and must hold what honest pairs take:
///
/// - **Singular points.** Around an isolated one the pieces are halved until both are below the minimum size, per
///   piece and direction log₂(D / minimum size) times, at D at the edge of the model space (10⁶ mm) and the smallest
///   minimum size (10⁻⁴ mm) about 33, for two pieces in two directions about 133 levels. Per level about 8 pairs hold
///   the point (it can lie on the rims of the halves), about 1,000 pairs per singular point: the limit allows 64 of
///   them in a pair of faces, more than a realistic pair has.
/// - **Surfaces that lie close over their whole area.** No box separates two pieces curved alike while their sagitta
///   exceeds the gap between them, so the pieces are halved down to the size of the gap all over, not only about the
///   branches: the two ruled lofts above, tubes from one circle that lie a few millimetres apart over 100 mm and cross
///   at up to 20°, take those 17,879 pairs. No rule for the direction of the split and no strip about the known
///   branch changed that by more than a factor of two.
///
/// The implicit way (see the module) subdivides one surface only, and the limit bounds its pieces the same way: half
/// as many levels per singular point, and pieces instead of pairs.
pub const SUBDIVISION_MAX_PAIRS: usize = 65_536;

/// How many pieces the implicit way makes before it looks for the touches the geometry knows: a quarter of
/// [`SUBDIVISION_MAX_PAIRS`]. A search that goes this far subdivides along something the pieces do not separate from,
/// most often a touch: a piece falls away when its box fits a strip about the touch, some 0.05 mm wide at a radius of
/// round of 25 mm, so that a touch of 1 m takes some 20,000 pieces along it, and the three quarters left hold that
/// with the pieces away from the touch. A pair without a touch reaches this number rarely and pays for the search of
/// the rims once.
pub const SUBDIVISION_ASK_TOUCHES: usize = SUBDIVISION_MAX_PAIRS / 4;

/// True if the extent `extent` (a distance from the centre or the axis of a zone, with the margin of a box about it)
/// stays within the bound `bound` of a zone about a touch, a value at the bound included: compared exactly. The bounds
/// of the zones (the radius of a [`Strip`], a [`Ball`] or a [`Capsule`], the reach of a [`ZoneOfTouch`], the radius
/// of a crossing) are no measurements at their edge but bounds of their models with a margin, verified at samples
/// [`MODEL_GROWTH`] apart or a multiple of the zone of the second order, and what lies beyond them is halved on or
/// traced as anywhere else: the bound is the decision, and there is no third answer. So is the zone of a junction on a
/// fold ([`FOLD_ZONE_FACTOR`]), a bound of the march.
fn within_bound(extent: f64, bound: f64) -> bool {
    compare_exact(
        extent,
        bound,
        "an extent against the bound of a zone, a bound of its model with a margin: the bound is the decision",
    ) != Ordering::Greater
}

/// The radius of the zone of a point `Junction` on a fold of a surface, in which the ends of branches that run into the
/// fold are one with it (see [`Search::singular_points`]), as a multiple of the minimum size: two. Tracing gives up
/// before a fold where a step of at least its smallest width fails, and it halves the step down to there, so the last
/// step it tries is shorter than twice its smallest step ([`pm_geometry::MARCH_MIN_STEP`], the minimum size at the
/// smallest tolerance) and the fold lies within that of its last node. Depends on the halving of the march.
const FOLD_ZONE_FACTOR: f64 = 2.0;

/// How many places along a closed branch tell whether it lies in the zone of an isolated touch (see
/// [`Search::singular_points`]): sixteen, at most a sixteenth of a turn apart on the loop of a cut shallower than the
/// tolerance, which is an ellipse of the second order about the touch; the zone is decided by that order as well.
const LOOP_SAMPLES: usize = 16;

/// True if the box of a piece of the subdivision, with the diagonal `diagonal`, is below the minimum size `min_size`,
/// where the subdivision stops halving it: compared exactly. The minimum size bounds the subdivision as the smallest
/// step bounds a march; a piece at it is halved once more, which finds the same start points and candidates, so the
/// bound is the decision and there is no third answer.
fn below_minimum_size(diagonal: f64, min_size: f64) -> bool {
    compare_exact(
        diagonal,
        min_size,
        "the size of a piece against the bound at which the subdivision stops, a bound of the search",
    ) == Ordering::Less
}

/// The sign σ of n_a · n_b for the unit normals `na` and `nb` of both surfaces at a point, by which the normal of b is
/// turned to rise the same way as that of a ([`Search::second_order`], [`Heights`]). Where they are perpendicular
/// within the angular resolution, +1: there the surfaces cut across at a right angle, far from any touch, and the
/// second order matters only against sin θ = 1 (in [`Search::in_touch_zone`], whose zone needs sin² θ ≤ tol · |Q · x|,
/// there curvatures of 1 / tol, a radius of the tolerance, which no surface of a model has), which either sign
/// answers alike.
fn facing_sign(na: Vec3, nb: Vec3) -> f64 {
    match classify(na.dot(nb), ANGULAR_RESOLUTION) {
        Comparison::Greater => 1.0,
        // n_a · n_b ≈ 0: sin θ ≈ 1, and σ enters Q = σ · II_b − II_a, which decides only through the zone of touch
        // sin² θ ≤ tol · |Q · x|; with sin θ ≈ 1 that needs |Q · x| ≥ 1 / tol for either sign, curvatures of a radius
        // of the tolerance, so both signs give the same answer (no zone), and +1 is taken.
        Comparison::Within => 1.0,
        Comparison::Less => -1.0,
    }
}

/// A parameter line that bounds a piece of the subdivision: on the surface of `side`, along `axis` at the value `at`
/// of the other parameter.
#[derive(Clone, Copy, Debug)]
struct RimLine {
    side: Side,
    axis: ParameterAxis,
    at: f64,
}

impl RimLine {
    /// Whether this rim bounds the piece on the same Surface.
    fn borders(&self, piece: Box2) -> bool {
        let across = self.axis.other().index();
        [piece.min.component(across), piece.max.component(across)]
            .into_iter()
            .any(|x| {
                compare_exact(
                    x,
                    self.at,
                    "a side of a piece against a rim line of its range, the same value where it lies on it",
                ) == Ordering::Equal
            })
    }

    /// The line at `bound` of the parameter rectangle `range`.
    fn at_bound(side: Side, range: Box2, bound: SurfaceSide) -> Self {
        let (line, at) = match bound {
            SurfaceSide::UMin => (ParameterAxis::V, range.min.x),
            SurfaceSide::UMax => (ParameterAxis::V, range.max.x),
            SurfaceSide::VMin => (ParameterAxis::U, range.min.y),
            SurfaceSide::VMax => (ParameterAxis::U, range.max.y),
        };
        Self { side, axis: line, at }
    }

    /// The point of the parameter plane of the surface of the line at the parameter `t` along it.
    fn uv_at(&self, t: f64) -> Vec2 {
        Vec2::ZERO
            .with_component(self.axis.index(), t)
            .with_component(self.axis.other().index(), self.at)
    }

    /// The line as a curve in the parameter plane of its surface, with the parameter along it as its parameter.
    fn pcurve(&self) -> PCurve {
        PCurve::Line2(Line2::new(
            self.uv_at(0.0),
            Vec2::ZERO.with_component(self.axis.index(), 1.0),
        ))
    }

    /// A total order of the lines, equal for the same line.
    fn key(&self) -> (usize, usize, u64) {
        (self.side.index(), self.axis.index(), self.at.to_bits())
    }

    /// The rectangle in the parameter plane of its surface that the piece [t0, t1] of the line covers: [t0, t1] along
    /// its axis, its value across, a rectangle without a width there.
    fn piece(&self, t0: f64, t1: f64) -> Box2 {
        Box2::from_points([self.uv_at(t0), self.uv_at(t1)])
    }
}

/// A rim of a leaf: the piece [t0, t1] of a parameter line of one surface, and the piece of the other surface that it
/// meets in the leaf.
#[derive(Clone, Copy, Debug)]
struct Rim {
    line: RimLine,
    t0: f64,
    t1: f64,
    other: Box2,
}

/// The rims of the piece `own` of the surface of `side`: the lines along each direction at both of its ends across,
/// over the piece, each with the piece `other` of the other surface that it meets in the leaf.
fn rims_on(side: Side, own: Box2, other: Box2) -> impl Iterator<Item = Rim> {
    ParameterAxis::ALL.into_iter().flat_map(move |line| {
        let (axis, across) = (line.index(), line.other().index());
        let (t0, t1) = (own.min.component(axis), own.max.component(axis));
        [own.min.component(across), own.max.component(across)].map(|at| Rim {
            line: RimLine { side, axis: line, at },
            t0,
            t1,
            other,
        })
    })
}

/// The rims of the piece `own` of the surface of `side`, as [`rims_on`], each with the side of the piece it bounds:
/// the boundary of the patch of the piece that approximates it.
fn patch_rims_on(side: Side, own: Box2, other: Box2) -> impl Iterator<Item = (Rim, SurfaceSide)> {
    SurfaceSide::ALL.into_iter().map(move |bound| {
        let line = RimLine::at_bound(side, own, bound);
        let axis = line.axis.index();
        (
            Rim {
                line,
                t0: own.min.component(axis),
                t1: own.max.component(axis),
                other,
            },
            bound,
        )
    })
}

/// A polynomial piece of a rim with the bound of its deviation from the rim and the size its places are measured by
/// ([`Search::patch_rim_starts`]).
///
/// Invariant: `segment` lies within `deviation` of the rim at equal parameters over its range; `extent` > 0.
/// Established by its creators.
struct RimPiece {
    /// The piece, in the parameter of the rim.
    segment: Segment<Vec3>,
    /// The bound of its deviation from the rim.
    deviation: f64,
    /// The size of the node or the piece of line the rim bounds, of which [`LEAF_RIM_PLACE_SHARE`] bounds the places.
    extent: f64,
}

/// The factor by which the distance of the surfaces across a curve along which they touch may differ from its second
/// order, ½ · |λ₂| · s², within a strip about the curve (see [`Search::verified_reach`]). Two: a branch beside the
/// curve needs the distance to fall to zero, far below its second order, and within a factor of two the higher orders
/// change it by less than the second order itself, so the samples are far from such a zero. Depends on nothing else.
const STRIP_MODEL_FACTOR: f64 = 2.0;

/// The factor between neighbouring distances at which the strip about a touch is checked across it (see
/// [`Search::verified_reach`]) and the ball about a singular point around it (see [`Search::verified_ball`]):
/// doubling reaches the width of the strip or the radius of the ball from the band of the touch in about
/// log₂(width / band) samples and overshoots it at most twofold. Depends on nothing else.
const MODEL_GROWTH: f64 = 2.0;

/// A strip about a curve along which both surfaces touch: the points within `radius` of the curve whose foot on it
/// lies inside its range. Within it the distance of the surfaces follows its second order across the curve (checked at
/// samples, see [`Search::verified_reach`]), so they meet nowhere else in it; inside the band in which they lie within
/// the tolerance across the curve every cut is shallower than the tolerance, part of the touch. The subdivision drops a
/// pair whose pieces both lie in a strip: the normal cones of two pieces on a touch never separate, and halving them
/// down to the minimum size along the whole curve would cost its length over the minimum size in pairs.
///
/// The radius is checked per sample of the curve: where the surfaces stop separating as their second order says
/// (towards a point where a branch crosses the touch, λ₂ = 0) the strip narrows to nothing there, and the subdivision
/// halves the pairs about that point as about a singular point. The strip is checked at samples, as the general way
/// of a curve against a surface finds its start values, not with the guarantee of the normal cones.
///
/// The points of the curve at the samples are kept with them, so that a box asks no evaluation of the curve; a box
/// whose centre lies outside `reach` is outside the strip without the projection of its centre onto the curve, and the
/// projections of all boxes share the curve prepared over the range of the strip.
///
/// Invariant: `samples` holds at least two parameters of the curve, ascending, each with its radius ≥ 0; the range of
/// the strip runs from the first to the last; `curve` is the curve prepared over that range; `points` holds the point
/// of the curve at each sample, in their order; `radii` the radius of each, in their order; `by_place` the radii by
/// place; `reach` holds every point within the largest radius of the curve over the range. Established by
/// [`Strip::new`], with the samples from [`Search::strip_along`].
///
/// # Cost
/// Per sample its parameter, its radius and its point: 48 bytes, and about 20 bytes of the tree of radii; a box; the
/// prepared curve with what projections build of it.
#[derive(Clone, Debug)]
struct Strip {
    curve: Box<PreparedCurve>,
    samples: Vec<(f64, f64)>,
    points: Vec<Vec3>,
    radii: Vec<f64>,
    by_place: RadiusTree,
    reach: Box3,
}

impl Strip {
    /// The strip about `curve` with the radii `samples` (parameter, radius), with the points of the curve at them.
    ///
    /// # Preconditions
    /// `samples` holds at least two parameters of the curve, ascending, each with its radius ≥ 0.
    ///
    /// # Cost
    /// An evaluation of the curve per sample and its bounding box over the range, one allocation.
    fn new(curve: Curve, samples: Vec<(f64, f64)>) -> Strip {
        assert!(
            samples.len() >= 2,
            "a strip has at least two samples, got {}",
            samples.len()
        );
        let points: Vec<Vec3> = samples.iter().map(|&(t, _)| curve.eval(t)).collect();
        let radii: Vec<f64> = samples.iter().map(|&(_, r)| r).collect();
        let widest = largest_exact(
            samples.iter().map(|&(_, r)| r),
            0.0,
            "radii of a strip, the largest of which bounds them; a tie changes nothing",
        );
        // Grown by the linear resolution as well, so that the rounding of the box never cuts off a box at the bound.
        let (t0, t1) = (samples[0].0, samples[samples.len() - 1].0);
        let reach = curve.bounding_box(t0, t1).expanded(widest + LINEAR_RESOLUTION);
        Strip {
            curve: Box::new(PreparedCurve::new(&curve, t0, t1)),
            by_place: RadiusTree::new(&points, &radii),
            samples,
            points,
            radii,
            reach,
        }
    }

    /// True if the box lies in the strip: its centre within the radius less half its diagonal of the curve, with its
    /// foot at least half the diagonal (along the curve) from the ends of the range. The radius there is the smallest
    /// of the samples on both sides of the foot and of those within half the diagonal of it.
    fn holds(&self, b: &Box3) -> bool {
        if !self.reach.contains(b.center()) {
            return false;
        }
        let half = b.diagonal() / 2.0;
        let (t0, t1) = (self.samples[0].0, self.samples[self.samples.len() - 1].0);
        let (t, distance) = self.curve.project(b.center());
        let margin = |from: f64| {
            is_longer_than(
                self.curve.curve(),
                smaller_exact(
                    from,
                    t,
                    "the ends of a stretch in either order; a tie is the empty stretch",
                ),
                larger_exact(
                    from,
                    t,
                    "the ends of a stretch in either order; a tie is the empty stretch",
                ),
                half,
            )
        };
        if !margin(t0) || !margin(t1) {
            return false;
        }
        let foot = self.curve.curve().eval(t);
        // The foot is a measured parameter: within the parameter resolution of a sample it lies at it, and the radii
        // on both sides of the sample bound it, the smaller of them the strip.
        let at_foot = self.windows_at(t).fold(f64::INFINITY, |smallest, w| {
            smaller_exact(
                smaller_exact(
                    smallest,
                    self.radii[w],
                    "radii of a strip, the smallest of which bounds it; a tie changes nothing",
                ),
                self.radii[w + 1],
                "radii of a strip, the smallest of which bounds it; a tie changes nothing",
            )
        });
        let radius = self
            .by_place
            .smallest_within((&self.points, &self.radii), foot, half, at_foot);
        within_bound(distance + half, radius)
    }

    /// The windows between two neighbouring samples, by the index of the first, that hold the parameter `t` within the
    /// parameter resolution ([`Range::holds`]): one, or two where `t` lies at a sample.
    ///
    /// # Cost
    /// A binary search over the samples.
    fn windows_at(&self, t: f64) -> impl Iterator<Item = usize> + '_ {
        let holds = move |w: usize| Range::new(self.samples[w].0, self.samples[w + 1].0).holds(t) == Placement::Within;
        // The samples before t: the window that holds t, or the one whose end it is within the resolution of, is the
        // last of them or one next to it.
        let before = self.samples.partition_point(|&(s, _)| {
            compare_exact(
                s,
                t,
                "a sample of a strip against a foot, to find the windows about the foot",
            ) != Ordering::Greater
        });
        let windows = self.samples.len() - 1;
        let (first, last) = (before.saturating_sub(2), (before + 1).min(windows));
        (first..last).filter(move |&w| holds(w))
    }
}

/// The number of directions about a singular point at which its ball is checked (see [`Search::verified_ball`]),
/// evenly spaced in the common tangent plane. Sixteen: the four half directions of a crossing divide the circle into
/// sectors at least as wide as the ratio of the eigenvalues of Q allows, and two neighbouring samples lie 22.5° apart,
/// so that every wedge about a half direction in which the distance changes its sign along the circle holds samples
/// on both sides even where the crossing is shallow (two blends whose edges meet at a kink of 20°). Depends on nothing
/// else.
const BALL_DIRECTIONS: usize = 16;

/// In how many directions the rim of the zone about the end of a known branch is asked ([`Search::decided_around`]):
/// 32, steps of 11°. What lies between two of them is found by the sign of the distance or of its slope, which misses
/// only two turns of it between two directions. A choice of the search.
const END_DIRECTIONS: usize = 32;

/// How often the step between two directions is halved to find a place between them ([`Search::decided_around`]): 30,
/// down to 2·10⁻¹⁰ of the radius, below the tolerance for every radius within a region of a metre. A choice of the
/// search.
const END_HALVINGS: usize = 30;

/// The largest deviation of the gradient of the distance of the surfaces about a singular point from its second order
/// Q · x, as a fraction of |λ₁| · |x| (λ₁ the eigenvalue of Q of smaller magnitude), within its ball (see
/// [`Search::verified_ball`]). One half: |Q · x| ≥ |λ₁| · |x|, so the gradient vanishes nowhere but at the point; and
/// where Q(x, x) is below half of |λ₁| (the wedge about a half direction of a crossing) the gradient along the circle
/// is at least √3/2 · |λ₁| · |x| of the model, so the distance changes its sign there exactly once. Depends on nothing
/// else.
const BALL_MODEL_FRACTION: f64 = 0.5;

/// A ball about a point at which both surfaces touch (a point `Junction` where two branches cross, or an isolated
/// point `Touching`), known before the search from the hints `through`, or found by the subdivision of the general way
/// about a pair it marks as a candidate of a tangency ([`Search::tangency_ball`]): within `radius` of `centre` the
/// gradient of
/// their distance follows its second order (checked at samples, see [`Search::verified_ball`]), so they meet there
/// only along the half branches of the crossing, which [`Search::crossing`] traces from beside the point, and not at
/// all about a touching point. The subdivision drops a pair whose pieces both lie in a ball: the normal cones of two
/// pieces about the point separate only where the pieces are smaller than their distance from it times the ratio k of
/// the eigenvalues of Q to the curvatures of the surfaces (for the rounds of two edges of the same radius that meet at
/// a kink, the sine of its angle), and halving them down to the minimum size costs, per level, pairs in proportion to
/// 1 / k² (about 500 for blends whose edges meet at a kink of 25°, beyond [`SUBDIVISION_MAX_PAIRS`] over the levels
/// down to the minimum size).
///
/// The centre is where the second order of the gradient of the distance vanishes, within the first circle of the check
/// about the critical point the search found (see [`Search::verified_ball`]). As for the strip, the ball is checked at
/// samples, not with the guarantee of the normal cones.
///
/// Invariant: `radius` > 0. Established by [`Search::verified_ball`] and by the way along the cross sections.
#[derive(Clone, Copy, Debug)]
struct Ball {
    centre: Vec3,
    radius: f64,
}

impl Ball {
    /// True if the box lies in the ball.
    fn holds(&self, b: &Box3) -> bool {
        within_bound(b.center().dist(self.centre) + b.diagonal() / 2.0, self.radius)
    }
}

/// A capsule about a point at which both surfaces touch while Q has an eigenvalue zero, known before the search from
/// the hints `touching`: a cylinder of `radius` about the segment through `centre` along the null direction `along` of
/// Q, reaching `reach[0]` behind and `reach[1]` ahead of the point, with flat ends. Within it the distance of the
/// surfaces falls across the segment towards a valley by its second order, and along the valley it lies within the
/// tolerance only about the point (checked at samples, see [`Search::verified_capsule`]), so they meet in it only
/// there, in the zone in which they lie within the tolerance of each other: one isolated touch, the point `Touching`
/// of the hint. The subdivision drops a pair whose pieces both lie in a capsule, as in a [`Ball`].
///
/// The case: a round whose contact curve passes a smooth circular edge of its support beside it, the edge to a round
/// of the rim, touches the face beyond that edge at the point of the circle nearest to the contact. All
/// three surfaces have the normal curvature zero along the circle there (the plane, the round of the rim at its tangent
/// edge, and the round along its contact on the plane), so Q has the eigenvalue zero along the circle: the distance of
/// the round from the face beyond grows across by its second order and along the tangent of the circle by the fourth,
/// as the circle bends away from it, and they lie within the tolerance of each other over a zone long along the circle
/// and narrow across it. A [`Ball`] needs the second order in every direction and has no radius there, and the normal
/// cones of the pieces in the zone never separate.
///
/// The capsule is measured at samples in both directions along the null direction separately, and reaches as far as
/// the surfaces part as the model says, not only as far as they lie within the tolerance.
///
/// Invariant: `along` is a unit vector, `reach` both > 0, `radius` > 0. Established by [`Search::verified_capsule`].
#[derive(Clone, Copy, Debug)]
struct Capsule {
    centre: Vec3,
    along: Vec3,
    reach: [f64; 2],
    radius: f64,
}

impl Capsule {
    /// True if the box lies in the capsule.
    fn holds(&self, b: &Box3) -> bool {
        self.within(b.center(), b.diagonal() / 2.0)
    }

    /// True if the point lies in the capsule.
    fn contains(&self, x: Vec3) -> bool {
        self.within(x, 0.0)
    }

    /// True if the ball of radius `margin` about `x` lies in the capsule: its foot on the axis at least `margin` inside
    /// the ends, and `x` at least `margin` inside the radius.
    fn within(&self, x: Vec3, margin: f64) -> bool {
        let d = x - self.centre;
        let t = d.dot(self.along);
        within_bound(margin - t, self.reach[0])
            && within_bound(t + margin, self.reach[1])
            && within_bound((d - self.along * t).length() + margin, self.radius)
    }
}

/// The heights of both surfaces over the tangent plane of a at a point at which they touch: along the normal `normal`
/// of a there, the normal of b turned by `sign`, the sign σ of n_a · n_b, so that both rise the same way. Their
/// difference g = f_b − f_a is the distance of the surfaces about the point (see [`Search::height_gradient`]).
#[derive(Clone, Copy, Debug)]
struct Heights {
    normal: Vec3,
    sign: f64,
}

/// A zone about a touch known before the search from the hints, in which the subdivision drops a pair whose pieces
/// both lie: a [`Strip`] about a tangential branch of `known`, a [`Ball`] about a point of `through` at which the
/// surfaces touch with a definite or indefinite Q, a [`Capsule`] about a point of `touching` at which Q has an
/// eigenvalue zero, an [`EndZone`] about the end of a branch of `known` at which Q says nothing.
#[derive(Clone, Debug)]
enum KnownTouch {
    Strip(Strip),
    Ball(Ball),
    Capsule(Capsule),
    End(EndZone),
}

/// A zone about the end of a branch of the hints `known` along which the surfaces cross, where they touch at that end
/// and part from it by a higher order than the second: a ball about the end on whose rim every place both ranges reach
/// is decided, the surfaces farther apart than the tolerance or crossing cleanly there ([`Search::end_zone`]). Within
/// it the tolerance cannot tell what they share from that end, which is known. A branch that left the end besides the
/// known one would cross the rim and be found beyond it.
///
/// The subdivision drops a pair whose pieces both lie in the zone, a start in it has no seed, and a candidate in it is
/// the end itself: no point of its own, and an undecided region where a traced branch stops at it.
///
/// Invariant: `radius` > 0. Established by [`Search::end_zone`].
#[derive(Clone, Copy, Debug)]
struct EndZone(Ball);

impl KnownTouch {
    /// True if the box lies in the zone.
    fn holds(&self, b: &Box3) -> bool {
        match self {
            KnownTouch::Strip(s) => s.holds(b),
            KnownTouch::Ball(ball) => ball.holds(b),
            KnownTouch::Capsule(c) => c.holds(b),
            KnownTouch::End(zone) => zone.0.holds(b),
        }
    }

    /// True if `x` lies in a zone in which the surfaces share nothing but the point it is about, whatever a search or a
    /// second order at `x` says: a capsule or the zone of an end.
    fn explains(&self, x: Vec3) -> bool {
        match self {
            KnownTouch::Capsule(c) => c.contains(x),
            KnownTouch::End(zone) => within_bound(x.dist(zone.0.centre), zone.0.radius),
            KnownTouch::Strip(_) | KnownTouch::Ball(_) => false,
        }
    }

    /// The capsule, if the zone is one.
    fn capsule(&self) -> Option<&Capsule> {
        match self {
            KnownTouch::Capsule(c) => Some(c),
            KnownTouch::Strip(_) | KnownTouch::Ball(_) | KnownTouch::End(_) => None,
        }
    }
}

/// What a search for start points knows of the curves and points at which the surfaces meet without a subdivision: the
/// branches of the hints along a rim both ranges share ([`Search::known_found`]), and the touches found while its
/// subdivision ran: along curves where a candidate at its
/// bottom asked for them ([`Search::bottom_touch`]), the touches along the rims of the region and along the contact
/// curves of a blend surface ([`Search::region_touches`]), each with the strip about it; and at points, the balls about
/// the tangencies the general way found about the pairs it marked ([`Search::tangency_ball`]). The subdivision drops a
/// piece or a pair in a strip or a ball, as in a [`KnownTouch`].
///
/// Invariant: `strips` is empty unless `searched`; once `searched`, the touches along the rims are among the touches of
/// the search. Established by [`Search::bottom_touch`]; a way that declines drops it with what it found.
#[derive(Debug, Default)]
struct FoundTouches {
    /// Whether the touches along the rims of the region were looked for.
    searched: bool,
    /// The branches of the hints `known` and, once `searched`, the touches along the rims that run along a rim of the
    /// range of both surfaces ([`Search::common_rim`]).
    rims: Vec<CommonRim>,
    /// The strips about those of them along which the distance follows its second order ([`Search::strip_along`]).
    strips: Vec<Strip>,
    /// The balls about the tangencies found by the subdivision, with their points; no centre lies in another ball.
    balls: Vec<(GuidePoint, Ball)>,
}

impl FoundTouches {
    /// True if all the boxes `boxes` (one piece, or both pieces of a pair) lie in the strip about one of the touches or
    /// in one of the balls.
    fn holds(&self, boxes: &[Box3]) -> bool {
        self.strips.iter().any(|s| boxes.iter().all(|b| s.holds(b)))
            || self.balls.iter().any(|(_, ball)| boxes.iter().all(|b| ball.holds(b)))
    }
}

/// The share of the rate at which a piece beside a rim leaves it that must be left after the turning of the rim over
/// the pair is taken off, for the pair to count as holding nothing but the curve along the rim
/// ([`Search::beside_common_rim`]): a half; and the rim may turn across by at most its speed along. Points within
/// the tolerance τ of each other then lie within 4 (τ + d) of the rim over the rate of leaving it, d the distance of
/// the two rims along the curve, at most τ: within the least size of a piece. A choice of the search.
const RIM_LEFT: f64 = 0.5;

/// How many places along a curve are taken to tell whether it runs along a rim of a range, and to match the
/// parameters of the two rims along it ([`Search::common_rim`]): seventeen, both ends and fifteen between. The
/// parameters between two places are matched in proportion, which a fitted curve follows to its accuracy over a
/// sixteenth of its range. A choice of the search.
const COMMON_RIM_PLACES: usize = 17;

/// A curve on both surfaces that runs along a rim of the range of each: the edge two faces share, the cross circle at a
/// joint of two rounds. The surfaces may touch along it, cross along it, or cross along it and touch at places of it.
/// Where the ranges lie on opposite sides of it, the surfaces come near each other only along it, and a pair of pieces
/// on both sides of it holds nothing else ([`Search::beside_common_rim`]).
///
/// Invariant: `lines` are the rim lines of the ranges of a and b the curve runs along; `places` the parameters along
/// the rim of a and along the rim of b at [`COMMON_RIM_PLACES`] places of the curve, distinct, those of a ascending,
/// those of b ascending or descending. Established by [`Search::common_rim`].
#[derive(Clone, Debug)]
struct CommonRim {
    lines: [RimLine; 2],
    places: Vec<[f64; 2]>,
}

impl CommonRim {
    /// The range of the parameter along the rim of the other surface that belongs to the range [s0, s1] along the rim
    /// of the surface `of` (0 for a, 1 for b), ascending; empty where [s0, s1] does not lie within the curve.
    ///
    /// # Cost
    /// A binary search among the places per end; no allocation.
    fn facing(&self, of: usize, (s0, s1): (f64, f64)) -> Option<(f64, f64)> {
        let other = 1 - of;
        let count = self.places.len();
        let ascending = compare_exact(
            self.places[0][of],
            self.places[count - 1][of],
            "the parameters along a rim at the ends of a curve along it, the lower of which starts it",
        ) == Ordering::Less;
        // The places in ascending order of the parameter along the rim of `of`.
        let place = |k: usize| self.places[if ascending { k } else { count - 1 - k }];
        if compare_exact(
            s0,
            place(0)[of],
            "a range along a rim against the start of a curve along it",
        ) == Ordering::Less
            || compare_exact(
                s1,
                place(count - 1)[of],
                "a range along a rim against the end of a curve along it",
            ) == Ordering::Greater
        {
            return None;
        }
        let image = |s: f64| {
            let before = |p: &[f64; 2]| compare_exact(p[of], s, "places of a curve against a parameter along it");
            let after = if ascending {
                self.places.partition_point(|p| before(p) == Ordering::Less)
            } else {
                count - self.places.partition_point(|p| before(p) != Ordering::Less)
            }
            .clamp(1, count - 1);
            let (p, q) = (place(after - 1), place(after));
            p[other] + (q[other] - p[other]) * (s - p[of]) / (q[of] - p[of])
        };
        let (a, b) = (image(s0), image(s1));
        Some((
            smaller_exact(a, b, "the images of the ends of a range, the lower of which starts it"),
            larger_exact(a, b, "the images of the ends of a range, the higher of which ends it"),
        ))
    }
}

/// The largest half angle of the normal cone of each node of a pair whose cones overlap for which the general way looks
/// for a tangency about the pair ([`Search::tangency_ball`]): 1/16 rad, about 3.6°. Below it both pieces are nearly
/// flat, and cones that still overlap say that the normals of both surfaces may be parallel there, the system of a
/// tangency may have a root (the mark of a candidate box of the tangential case in Cheng et al. 2023). Above it the
/// cones overlap because the pieces are curved, as they do at every crossing near the top of the trees, and a search
/// there would find a point of a transversal branch. At the meeting of two rounds of a mitre the pair is marked some
/// levels above the leaves that its cones would otherwise end in.
const TANGENCY_CANDIDATE_ANGLE: f64 = 1.0 / 16.0;

/// The share of the size of the space of a pair asked for a tangency ([`Search::tangency_ball`]) below which its
/// descendants are asked again: 1/4, two halvings of the space, about every four splits of the one node at a time. The
/// critical point from the middles of a pair converges to the tangency once the pair holds little else; asking every
/// pair costs a search for a critical point per pair about a transversal crossing at a small angle, where the cones
/// overlap while narrow down to the leaves.
const TANGENCY_ASK_SHRINK: f64 = 1.0 / 4.0;

/// The first excursion of a fitted PCurve outside a parameter rectangle, from [`Search::leaving`].
/// The step reaches `at` first and `beyond` halfway through the excursion, in the direction of the walk.
#[derive(Clone, Copy)]
struct RangeExit {
    at: f64,
    beyond: f64,
    side: Side,
    index: usize,
}

/// How a traced branch ends in one direction.
#[derive(Clone, Copy, Debug)]
enum Stop {
    /// It leaves a parameter range of the region, or the range of a surface ends: a point `Boundary`.
    Boundary {
        /// The parameter the branch ends at: that of the bound, or that of a point of the hints beside it
        /// ([`Search::exit_at_hint`]).
        t: f64,
        /// The parameter through which starts belong to this branch, including its crossing of the
        /// rim on the two Surfaces where the fitted PCurve reaches the rim earlier.
        bound: f64,
        /// The reason of the surface where its range ends.
        limit: Option<DomainLimit>,
    },
    /// It comes back to its seed: the branch is closed.
    Loop,
    /// It runs into a singular point after its last node, at t and the point.
    Singular(f64, Vec3),
    /// Tracing gives up after the node at t: the corrector finds no point where the branch leaves a range. The index of
    /// the undecided region over the step, on whose rim the node lies.
    Uncertain(f64, usize),
}

/// What tracing from a seed gives ([`Search::branch_with`]).
#[derive(Default)]
struct Walked {
    /// The branch as data; none where the guide takes no step from the seed either way.
    branch: Option<Raw>,
    /// The ends (0 the start of the branch, 1 its end) where it runs into a singular point, and that point.
    singular: Vec<(usize, Vec3)>,
    /// Pieces from the displayed ends to the crossings of the rims ([`Stop::Boundary`]). A start on one
    /// of them belongs to this branch even when a hint or the fitted PCurve ends it short of that start.
    tails: Vec<Raw>,
}

/// The part of the step (lo, hi) of a walk in `direction` before `end`, where the curve ends: the step up to `end` if
/// `end` lies within it, the whole step if beyond it, empty if `end` lies at its start or before it.
///
/// # Preconditions
/// lo ≤ hi, both and `end` parameters of one guide.
fn step_before_end(direction: Direction, (lo, hi): (f64, f64), end: f64) -> Option<(f64, f64)> {
    match direction {
        Direction::Ahead => {
            let after = compare_exact(
                end,
                lo,
                "the end of the pieces against the start of the step, of one guide",
            );
            (after == Ordering::Greater).then(|| {
                (
                    lo,
                    smaller_exact(hi, end, "the end of the step and of the pieces, of one guide"),
                )
            })
        }
        Direction::Behind => {
            let before = compare_exact(
                end,
                hi,
                "the end of the pieces against the start of the step, of one guide",
            );
            (before == Ordering::Less).then(|| {
                (
                    larger_exact(lo, end, "the end of the step and of the pieces, of one guide"),
                    hi,
                )
            })
        }
    }
}

/// How an open branch ends one way (see [`Stop::end`]).
#[derive(Clone, Copy, Debug)]
struct End {
    /// The parameter of the end.
    t: f64,
    /// The parameter of the bound of the range the branch leaves there ([`Stop::Boundary`]); elsewhere that of the end.
    bound: f64,
    /// The reason of the surface whose range ends there.
    limit: Option<DomainLimit>,
    /// The point where the branch runs into a singular point.
    singular: Option<Vec3>,
    /// The undecided region the branch runs into there.
    uncertain: Option<usize>,
}

impl End {
    /// An end at the parameter `t` without a reason.
    fn at(t: f64) -> End {
        End {
            t,
            bound: t,
            limit: None,
            singular: None,
            uncertain: None,
        }
    }
}

impl Stop {
    /// The end of an open branch; empty where the branch comes back to its seed.
    fn end(self) -> Option<End> {
        match self {
            Stop::Boundary { t, bound, limit } => Some(End {
                bound,
                limit,
                ..End::at(t)
            }),
            Stop::Singular(t, p) => Some(End {
                singular: Some(p),
                ..End::at(t)
            }),
            Stop::Uncertain(t, region) => Some(End {
                uncertain: Some(region),
                ..End::at(t)
            }),
            Stop::Loop => None,
        }
    }
}

/// The zone of an isolated point `Touching` (see the module): where the second order keeps the surfaces within the
/// tolerance of each other, ½ · |Q(x, x)| ≤ tol for x the offset from the point in the common tangent plane, an
/// ellipse with the half axes w₁ and w₂; and within w₁ of the point, the farthest the ellipse reaches, since the
/// tangent plane does not see an offset along the normal (the other pole of a sphere lies in the ellipse about the
/// first, at the offset zero).
///
/// Invariant: `axes` is the orthonormal basis of the common tangent plane at `centre` in which `q` holds the entries
/// (q₁₁, q₁₂, q₂₂) of Q, and `reach` is w₁ for them. Established by [`Search::zone_of_touch`].
#[derive(Clone, Copy, Debug)]
struct ZoneOfTouch {
    centre: Vec3,
    axes: [Vec3; 2],
    q: [f64; 3],
    reach: f64,
    tol: f64,
}

impl ZoneOfTouch {
    /// True if `x` lies in the zone.
    fn holds(&self, x: Vec3) -> bool {
        let d = x - self.centre;
        let (c, s) = (d.dot(self.axes[0]), d.dot(self.axes[1]));
        let [q11, q12, q22] = self.q;
        // The distance of the surfaces by their second order, ½ · Q(x, x), against the tolerance: within it the
        // measurement does not part them, the zone itself.
        let height = 0.5 * (q11 * c * c + 2.0 * q12 * c * s + q22 * s * s);
        within_bound(d.length(), self.reach) && classify(height, self.tol) == Comparison::Within
    }
}

/// A candidate for a singular point: where, and which branches end there (index of the branch, 0 for its start, 1 for
/// its end).
#[derive(Clone, Debug)]
struct Candidate {
    point: GuidePoint,
    ends: Vec<(usize, usize)>,
}

/// What resolving a crossing gives besides its branches (see [`Search::crossing`]): the candidates at the other ends
/// of the branches it traced, and the ends of branches that moved to another branch when it split them, (from, to),
/// which the candidates still to come follow.
#[derive(Default)]
struct Resolved {
    extra: Vec<Candidate>,
    moved: Vec<[(usize, usize); 2]>,
    /// The branches that lie within the radius of the crossing whole: one with it, they go once every candidate is
    /// resolved.
    dropped: Vec<usize>,
    /// The pieces rebuilt at the crossing, see [`Search::replace_meeting`].
    rebuilt: Vec<usize>,
    /// No branch ends at the crossing, and every one of its half branches starts beyond the ranges of the region: the
    /// surfaces cross there, and their regions meet in the point alone (a corner both ranges share).
    isolated: bool,
}

/// A part of a branch rebuilt at a crossing (see [`Search::replace_meeting`]): the piece, which of its ends lie at the
/// crossing, and its other singular ends with their points.
type Rebuilt = (Raw, [bool; 2], Vec<(usize, Vec3)>);

/// How a branch meets a crossing that it does not end at yet (see [`Search::crossing`]).
#[derive(Clone, Copy)]
enum Meets {
    /// It passes the crossing at its parameter t, inside its range, within the reach of the crossing.
    Passes(f64),
    /// Its end (0 its start, 1 its end), where it leaves a range, lies within the radius of the crossing.
    RunsInto(usize),
}

/// A crossing being resolved (see [`Search::crossing`]): its point, its four half directions with their zones s₀,
/// the radius within which candidates are one with it, and its reach w₁, within which a branch passes it.
struct CrossingAt<'a> {
    /// Ends already traced to this crossing before splitting any passing branches.
    stopped: &'a [(usize, usize)],
    point: GuidePoint,
    halves: Vec<(Vec3, f64)>,
    radius: f64,
    reach: f64,
}

impl CrossingAt<'_> {
    /// Per half direction, whether an end at the crossing runs along it, the ends leaving it along `leaving`: each end
    /// along a half of its own, the ends matched to the halves one to one with the least sum of the angles between
    /// them (the first such matching in the order of the halves); every half where there are as many ends as halves.
    ///
    /// # Cost
    /// O(h!) for h = 4 halves: 24 matchings at most.
    fn claimed(&self, leaving: &[Vec3]) -> Vec<bool> {
        let n = self.halves.len();
        if leaving.len() >= n {
            return vec![true; n];
        }
        let mut best: Option<(f64, Vec<usize>)> = None;
        self.match_halves(leaving, &mut Vec::with_capacity(leaving.len()), 0.0, &mut best);
        let mut claimed = vec![false; n];
        for h in best.expect("fewer ends than halves have a matching").1 {
            claimed[h] = true;
        }
        claimed
    }

    /// Extends the matching `assignment` of the first ends of `leaving` to distinct halves, at the sum of angles
    /// `cost`, by every half still free for the next end, and keeps the complete matching of least cost in `best`.
    fn match_halves(
        &self,
        leaving: &[Vec3],
        assignment: &mut Vec<usize>,
        cost: f64,
        best: &mut Option<(f64, Vec<usize>)>,
    ) {
        let Some(&d) = leaving.get(assignment.len()) else {
            let least_so_far = best.as_ref().is_none_or(|(least, _)| {
                compare_exact(
                    cost,
                    *least,
                    "sums of angles of matchings, the least of which is kept; on a tie the first matching stays",
                ) == Ordering::Less
            });
            if least_so_far {
                *best = Some((cost, assignment.clone()));
            }
            return;
        };
        for h in 0..self.halves.len() {
            if !assignment.contains(&h) {
                assignment.push(h);
                self.match_halves(leaving, assignment, cost + self.halves[h].0.angle(d), best);
                assignment.pop();
            }
        }
    }

    /// The zone of an end traced towards the crossing: fixed there, and as long as its reach, within which a branch
    /// that passes the crossing passes it; the foot of the guide counts up to the zone of its half directions, which is
    /// the same along all four (|Q · x| = √|det Q| where Q(x, x) = 0).
    fn fixed(&self) -> TouchZone {
        TouchZone {
            length: self.reach,
            foot: self.halves.first().map_or(self.reach, |&(_, length)| length),
            end: Some(self.point),
        }
    }

    /// True if the piece `r` stays within the radius of the crossing: one with it, as a candidate there is.
    fn holds(&self, r: &Raw) -> bool {
        r.curve
            .bounding_box(r.t0, r.t1)
            .corners()
            .iter()
            .all(|x| within_bound(x.dist(self.point.position), self.radius))
    }
}

/// The intersection of two surfaces without a closed form, see the module: the branches and the points `Touching`,
/// before the hints are applied.
///
/// # Preconditions
/// The parameter ranges of `region`, cut to the domains of the surfaces, are finite (in a periodic direction a range
/// may be unbounded or cover a period within the parameter resolution, [`covers_period`]; it then counts as one period
/// without bounds); `tol` > 0.
///
/// # Errors
/// [`IntersectionError::NotConverged`] where a value is no number, and those of the intersections of curves and
/// surfaces the search asks. Contact is no failure: where the pieces lie on each other the result is a region,
/// where a touch along a curve is not known an undecided region ([`Search::settled`]), and what the search or tracing
/// cannot decide is an undecided region of the result (step 7 of the module).
///
/// # Cost
/// The subdivision: two boxes and two cones per pair, about 2 · log₂(size / piece) levels until the cones separate;
/// one intersection per parameter line that bounds a leaf; per branch the guide and its pieces as far as it reaches
/// within the region; per start point a projection onto the branches near it.
pub(crate) fn traced(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<Geometry, IntersectionError> {
    let Some(search) = Search::new(a, b, region, hints, tol) else {
        return Ok(Geometry::default());
    };
    search
        .on_its_way(|| search.settled(search.traced(hints)))
        .map(|g| search.with_feet(g, region))
}

/// What of the intersection of two surfaces without a closed form runs through the points of the hints `through`
/// ([`crate::GeometricAlgorithmsSurface::intersect_through`]) and through the points `starts`
/// ([`crate::GeometricAlgorithmsSurface::branch_near`]), at which, unlike at those of the hints, no branch is split. The
/// region is not searched for start points; every branch is traced from one of the points, and a touch through such a
/// point is the crest of the gap through it.
///
/// # Preconditions
/// As for [`traced`]; every point of `starts` lies on both surfaces, at its parameters, in their ranges.
///
/// # Errors
/// As for [`traced`].
///
/// # Cost
/// Per point its critical point and, where the surfaces touch there, the crest through it with its band;
/// per branch the guide and its pieces as far as it reaches within the region. No subdivision.
pub(crate) fn traced_through(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    starts: &[GuidePoint],
) -> Result<Geometry, IntersectionError> {
    let Some(search) = Search::new(a, b, region, hints, tol) else {
        return Ok(Geometry::default());
    };
    search
        .on_its_way(|| search.settled(search.traced_through(hints, starts)))
        .map(|g| search.with_feet(g, region))
}

/// The same from the given start points and those on the rims of the parameter ranges instead of the search for
/// them: for a pair whose closed form knows a point on its branches (the vertex of a parabola or a hyperbola of a
/// plane and a cone) and whose parameter lines meet the other surface in closed form. The start points are pulled
/// onto both surfaces like those of the hints `through`; one that meets nothing there (a hyperbola of a plane near
/// the axis of a nearly flat cone, with its vertex next to the apex and the face far out, pulled to the rim of the
/// range) starts nothing. Every branch within the ranges holds a given start point or crosses a rim of a range
/// ([`Search::range_rim_starts`]).
///
/// # Preconditions
/// As for [`traced`]; every branch that crosses no rim of the ranges runs through one of `starts`.
///
/// # Errors
/// As for [`traced`] and [`Search::range_rim_starts`].
///
/// # Cost
/// One intersection of a parameter line with the other surface per bounded rim of both ranges, at most eight, then
/// tracing.
pub(crate) fn traced_from(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    starts: &[Vec3],
) -> Result<Geometry, IntersectionError> {
    let Some(search) = Search::new(a, b, region, hints, tol) else {
        return Ok(Geometry::default());
    };
    search.on_its_way(|| {
        let mut starts: Vec<GuidePoint> = starts
            .iter()
            .map(|&p| search.through(p))
            .filter(|s| search.meets(s))
            .collect();
        let mut touches = Vec::new();
        let found = search
            .range_rim_starts(&mut starts, &mut touches)
            .and_then(|()| search.trace(starts, Vec::new(), touches, hints, &[], false));
        search.settled(found)
    })
}

/// Which way the search for start points takes (see the module): the way along the cross sections, with the side of
/// the blend surface; the implicit way, with the side that enters by its signed distance; or the general way. A value
/// of the search, chosen from the pair by [`Search::new`]; the tests set the implicit or the general way for a pair
/// that would take a special one, the general cases against which the special ways are tested.
#[derive(Clone, Copy, Debug)]
enum Way<'s> {
    /// The blend surface of this side is searched along its cross sections against the other side, which enters by
    /// the signed distance with it (see the module [`sections`]); where that way declines, the implicit or the general
    /// way.
    Sections(Side, sections::Distance<'s>),
    /// Only the other side is subdivided, and its rims are searched along the signed distance of this side.
    Implicit(Side),
    /// Both sides are subdivided into pairs, and the rims are intersected with the other surface.
    General,
    /// Two tubes of one radius about middle curves in one plane: the start points in closed form (see the module
    /// [`tubes`]).
    Tubes(tubes::Tubes),
}

impl Way<'_> {
    /// The identifier of the way as in the source, for the trace.
    fn name(&self) -> &'static str {
        match self {
            Way::Sections(..) => "Sections",
            Way::Implicit(_) => "Implicit",
            Way::General => "General",
            Way::Tubes(_) => "Tubes",
        }
    }
}

/// The fractions of a straight step over which it lies in a rectangle of an undecided region, and the side of the
/// rectangle (the parameter and its value) through which it enters, none where it starts inside
/// ([`Search::region_entry`]).
type Slab = (f64, f64, Option<(ParameterAxis, f64)>);

/// The search of one call: the pair with its form, the region cut to the domains with the reasons at its sides, and
/// the tolerance.
struct Search<'s> {
    pair: SurfacePair,
    /// The way of the search for start points, chosen from the pair on first use ([`Search::way`]): a search that
    /// only traces from points it is given never asks.
    way: OnceCell<Way<'s>>,
    /// A reported touch or, in its absence, a transverse cut with an independent space Curve.
    /// Following a PCurve entails evaluating its Surface at every sample of the known cut.
    reported: Option<Contact>,
    a: &'s Surface,
    b: &'s Surface,
    region: SearchRegion,
    /// Per surface and side of its range (in the order of [`pm_geometry::SurfaceSide`]): the reason where the range of
    /// the surface ends there.
    limits: [[Option<DomainLimit>; 4]; 2],
    /// Per surface and direction: whether the range bounds a branch (not in a periodic direction over at least a
    /// period).
    bounded: [[bool; 2]; 2],
    /// The points of the hints `through` with their feet on both surfaces in the ranges: start points, and where a
    /// branch that leaves a range there ends ([`Search::exit_at_hint`]).
    through: Vec<GuidePoint>,
    tol: f64,
    /// The undecided regions found so far, in the order found ([`Search::undecided`]): filled while the search and
    /// tracing run, which work through shared references, and taken by the result.
    uncertain: RefCell<Vec<UncertainRegion>>,
    /// The crests found so far ([`Search::seek_crest`]), in the order found: filled while the search runs, and read by
    /// the tests of its pieces and by the result.
    crests: RefCell<Vec<FoundCrest<'s>>>,
    /// The starts of the branches beside the crests where the least gap lies below the band, with where each branch
    /// ends ([`Search::crest_results`]): read when such a start is traced.
    beside_crests: RefCell<Vec<BesideCrest>>,
    /// The borders of the touches along the crests towards the stretches below the band ([`Search::crest_results`]):
    /// read when a branch from any start runs into such a touch ([`Search::zones_at_touches`]).
    touch_borders: RefCell<Vec<TouchBorder>>,
    /// The turns of the crests ([`Search::crest_results`]): read when the guide of a branch from any start stops within
    /// one ([`Search::zones_at_turns`]).
    crest_turns: RefCell<Vec<CrestTurn>>,
    /// A point at which the surfaces lie on each other by the definition of a region ([`Gap::lies_at`]), where the
    /// search found one ([`Search::seek_flat`]): the result then has a region, with the orientation there.
    lying: RefCell<Option<Vec3>>,
    /// What the pieces share where the surfaces lie on each other across the region, once a candidate asked
    /// ([`Search::shared_pieces`]).
    shared: RefCell<Option<Shared>>,
}

/// What the pieces of a search share where the continued surfaces lie on each other across its region (both
/// eigenvalues of Q flat across it at a candidate, see the module): the set of the points of one piece within the
/// tolerance of the other, which the rims of both ranges bound ([`Search::shared_pieces`]).
#[derive(Clone, Debug)]
enum Shared {
    /// A point where the surfaces lie on each other lies inside both ranges, or a rim of one piece runs on the other
    /// piece over more than the minimum size, not along a rim of that piece: the pieces overlap over an area, a region
    /// where the surfaces lie on each other.
    Region,
    /// Rims of both pieces run along each other on the other surface over more than the minimum size, and no rim runs
    /// inside the other piece: the pieces share these rims, touches along curves.
    Rims,
    /// No rim of either piece runs on the other piece over more than the minimum size: the pieces share the corners
    /// of their ranges that lie on the other piece, each a point where the surfaces touch, merged within the
    /// tolerance. Empty: they share nothing, and the surfaces lie on each other only on their continuations.
    Corners(Vec<GuidePoint>),
}

/// What a piece that comes near the other surface is where no crest explains it ([`Search::seek_flat`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Flat {
    /// The surfaces lie on each other over it: within the band, the curvatures equal.
    Lying,
    /// It lies at the rim of a region: the surfaces do not cross over it, or lie within the band over all of it, and
    /// where they are within the band a point of a region lies within the reach of the difference of the curvatures.
    Rim,
    /// The surfaces are farther apart than the tolerance over it.
    Apart,
    /// Nothing of these is found.
    Open,
}

/// Within how many tolerances of the other surface the middle of a piece must lie for the piece to be asked whether
/// it lies on that surface, at the rim of where it does, or apart from it as a whole ([`Search::seek_flat`]): 4.
/// Within one the piece may lie on it; up to four it may run beside it just beyond the tolerance, which the boxes of
/// its pieces do not tell before they are of the size of the tolerance. A choice of the search.
pub(super) const REGION_ASK: f64 = 4.0;

/// At how many places on each side a point of a region is sought from a point of the band beside it
/// ([`Search::beside_region`]): 16, a sixteenth of the reach apart. A choice of the search.
const REGION_PROBES: usize = 16;

/// The part of its curvature a gap keeps from a place in the zone of a touch to the line of the touch, one Newton
/// step across it ([`Lies::critical`]), from which the place counts as lying in that zone
/// ([`Search::beside_region`]): 3/4. In the
/// zone of a touch the curvatures of the surfaces differ by as much everywhere, and the gap keeps all of its
/// curvature. Beside a region the gap leaves it with an order p ≥ 3 (as x^p), since slope and curvature vanish at its
/// rim; the Newton step towards that rim then divides the distance to it by p − 1 and leaves
/// ((p − 2) / (p − 1))^(p − 2) of the curvature: a half for p = 3, less for every higher order, towards 1/e. Between
/// the two; a choice of the search.
const TOUCH_KEEPS_CURVATURE: f64 = 0.75;

/// How far from a point of the band a point of a region is sought, as a multiple of the width √(2τ/Δκ) of the zone
/// of the difference Δκ of the curvatures there ([`pm_numerics::second_order_reach`]): twice, since the gap may rise
/// from −τ to τ on the way, which is √2 of that width, and the rim of the region is where the curvatures stop being
/// the same, not where the gap starts to rise. A choice of the search.
const REGION_REACH: f64 = 2.0;

/// Where a branch beside a crest ends at a border of its stretch: in a point of the crest.
#[derive(Clone, Copy, Debug)]
struct CrestStop {
    /// The point of the crest the branch ends in.
    point: GuidePoint,
    /// How far from that point the branch counts as running into it: its distance from the point at the border of the
    /// band; at a turn no guide passes, the width of the touch across the crest there ([`Search::reaches`]), within
    /// which both sides of the branch come together.
    reach: f64,
    /// Whether the branches that end there are joined in a junction: where a touch along the crest begins there,
    /// which ends in that point too, and where one branch turns round there in a zone no guide passes, whose two
    /// sides end in it. Otherwise the crest lies on a rim of its range where the least gap crosses zero, and the
    /// branch leaves the range in that point.
    joined: bool,
}

impl CrestStop {
    /// The zone of the end of a branch that ends in the point: fixed there, and [`CREST_STOP_FACTOR`] times as long
    /// as its reach.
    fn zone(self) -> TouchZone {
        TouchZone {
            length: CREST_STOP_FACTOR * self.reach,
            foot: CREST_STOP_FACTOR * self.reach,
            end: Some(self.point),
        }
    }
}

/// A border of a touch along a crest towards a stretch of it below the band: where the branches beside the crest end
/// in a point of the crest ([`CrestStop`]), whichever start they are traced from.
#[derive(Clone, Copy, Debug)]
struct TouchBorder {
    /// The crest, by its index among those found, and the stretch along it over which the surfaces touch.
    crest: usize,
    touch: (f64, f64),
    /// The point of the crest at the border, in which the branches end and are joined with the touch.
    stop: CrestStop,
}

/// A turn of a crest ([`CrestPart::Turn`]) within its range: the least gap crosses zero there, and the two sides of the
/// crest over the stretch below the band beside it are one branch that runs round the crest from one onto the other. In
/// the part of the ribbon the crest explains over the zone of the turn the surfaces have nothing else in common.
#[derive(Clone, Copy, Debug)]
struct CrestTurn {
    /// The crest, by its index among those found.
    crest: usize,
    /// The place along the crest at which the branch runs over it ([`Search::turn_at`]).
    at: f64,
    /// The stretch along the crest about it over which the least gap lies within the tolerance of zero.
    zone: (f64, f64),
    /// The point in which the branches whose guides stopped within the zone end; empty as long as none did, and where
    /// the surfaces do not touch in the turn.
    stop: Option<CrestStop>,
}

/// At how many places between two sections of a rim along which a crest says the surfaces touch the rim is asked
/// whether it lies on the other surface ([`Search::rim_touch`]): 3, the quarters of the stretch between them. A
/// stretch that touches within the band between two sections crosses it there, and lies within it at more than a
/// point. A choice.
const RIM_TOUCH_PROBES: usize = 3;

/// A start of a branch beside a crest, on a stretch of it over which the least gap lies below the band: the branch
/// runs along the crest on its side of it, and ends where the stretch borders a touch along the crest, or where the
/// least gap crosses zero on a rim of the range of the crest.
#[derive(Clone, Copy, Debug)]
struct BesideCrest {
    start: GuidePoint,
    /// The crest, by its index among those found, the stretch along it below the band, and the side of the crest the
    /// start lies on (that of the growing parameter across, or the other).
    crest: usize,
    stretch: (f64, f64),
    above: bool,
    /// Whether a branch was traced from the start and kept.
    traced: bool,
    /// Towards the start and towards the end of the stretch: the point of the crest the branch ends in there; empty
    /// where it ends in none.
    stops: [Option<CrestStop>; 2],
}

/// At how many places along a branch, besides its start, it is asked whether it runs beside a crest
/// ([`Search::runs_beside_crest`]): 32. A branch beside a crest runs through the ribbon over the whole stretch below the
/// band, far longer than a thirty-second of the branch unless the branch is far longer than the crest; its ends are
/// among the places, and a branch that leaves the ribbon at its end and runs on has its other end beyond. A choice of
/// the search.
const CREST_BRANCH_SAMPLES: usize = 32;

/// How far from the point where a touch along a crest ends a branch beside the crest ends in it, as a multiple of its
/// distance from that point at the border of the band: twice, so that the step of its guide that reaches the border
/// lies within the zone whatever the length of the step before. Depends on nothing else.
const CREST_STOP_FACTOR: f64 = 2.0;

/// A crest of the gap of the two surfaces that the search followed, see the module [`crate::surface_crest`].
struct FoundCrest<'s> {
    /// The side of the surface in whose parameter plane the crest lies; the other enters by its signed distance, or
    /// by the feet on it where it has none.
    side: Side,
    crest: Crest<'s>,
    /// The parts of its band, where the band was decided: then the part of the ribbon the crest explains holds
    /// nothing but what they say. Empty where it was not: the crest then only marks where one was followed, so that it
    /// is not followed again.
    parts: Option<Vec<CrestPart>>,
}

impl FoundCrest<'_> {
    /// True if `p` lies in the part of the ribbon the crest explains over the stretch `stretch` along it
    /// ([`Crest::locate`]), at some turn of a periodic direction the crest was followed across. For a crest without a
    /// decided band that part is as wide as its certificates would cover, and what it holds is not proven.
    ///
    /// # Cost
    /// That of [`Crest::locate`].
    fn holds(&self, p: &GuidePoint, stretch: (f64, f64)) -> bool {
        let period = self.crest.periods()[self.crest.across().other().index()];
        self.crest
            .locate(p.uv(self.side))
            .is_some_and(|(s, _)| crest_holds(period, s, stretch))
    }
}

/// A turn of a branch in a point of the hints on a crest whose band is not decided, as the least gap measured along
/// that crest shows it ([`Search::turn_in_hint`]).
#[derive(Clone, Copy, Debug)]
struct HintTurn {
    /// The crest, by its index among those found.
    crest: usize,
    /// The point of the hints, with its feet on both surfaces.
    point: GuidePoint,
    /// The zone of the turn along the crest, and the border of it at which the arms of the branch begin.
    turn: MeasuredTurn,
}

/// What became of a piece of a subdivision, for the step of its level.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PieceOutcome {
    /// It lies away from the other surface.
    Away,
    /// It was halved.
    Split,
    /// It is a leaf: every branch over it crosses its rim.
    Leaf,
    /// It is below the minimum size without being a leaf.
    Suspicious,
}

/// How a rim line was searched for zeros, for its step.
#[derive(Clone, Copy)]
enum RimWay {
    /// A closed form answers along the whole line.
    ClosedForm,
    /// Isolation by the Lipschitz constant `constant` down to parts of `width`.
    Lipschitz { constant: f64, width: f64 },
}

/// The samples of a curve in a picture of a step: smooth at the width of a panel, whatever the curve.
const PICTURE_SAMPLES: usize = 240;

/// The samples of the ellipse of a zone of touch: every 5°, a smooth outline at the size it is drawn.
const ELLIPSE_SAMPLES: usize = 72;

/// How far a segment of a curve in the parameter plane may jump before a picture breaks it, in units of the parameter:
/// a step between neighbouring samples stays far below it, and a seam of a periodic parameter far above.
const PICTURE_SEAM_JUMP: f64 = 1.0;

/// The length of the tangent of a seed in a picture, as a share of the diagonal of the region: long enough to see.
const SEED_TANGENT_SHARE: f64 = 0.04;

/// The length of the tangents of a guide in a picture, as a share of the diagonal: shorter, as there are many.
const GUIDE_TANGENT_SHARE: f64 = 0.012;

/// The largest half axis of the ellipse of a zone in a picture, as a share of the half diagonal of the region: a zone
/// wider than that says nothing more and would hide the rest.
const ZONE_SHARE: f64 = 0.2;

/// The steps of a walkthrough of the search.
#[cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "what a step draws and writes: only a picture depends on these values, nothing the kernel decides"
    )
)]
impl Search<'_> {
    /// The side whose parameter plane a walkthrough shows: the subdivided one.
    fn shown(&self) -> Side {
        match self.way() {
            Way::Sections(side, _) => side,
            Way::Implicit(side) => side.other(),
            Way::General | Way::Tubes(_) => Side::A,
        }
    }

    fn step_region(&self) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.region", || {
            let side = self.shown();
            let way = match self.way() {
                Way::Sections(Side::A, _) => {
                    "along the cross sections of the blend surface a, b enters by its signed distance"
                }
                Way::Sections(Side::B, _) => {
                    "along the cross sections of the blend surface b, a enters by its signed distance"
                }
                Way::Implicit(Side::A) => "implicit, a enters by its signed distance",
                Way::Implicit(Side::B) => "implicit, b enters by its signed distance",
                Way::General => "general, both sides are subdivided into pairs",
                Way::Tubes(_) => "the tubes: start points in closed form",
            };
            (
                format!(
                    "a = {}, b = {}, way: {way}, range of the subdivided side {:?}",
                    self.a,
                    self.b,
                    self.uv(side)
                ),
                vec![
                    Tagged::value("uv.range", crate::traced::TracedUvBoxes(vec![self.uv(side)])),
                    Tagged::value("uv.field", self.side_field()),
                ],
            )
        });
    }

    /// The sides of the other surface over the parameter plane a walkthrough shows.
    fn side_field(&self) -> crate::traced::TracedSideField {
        use crate::traced::{SideMeasure, TracedSideField};
        let side = self.shown();
        TracedSideField {
            surface: self.pair.surface(side).clone(),
            range: self.uv(side),
            against: match self.way() {
                Way::Sections(blend, _) if self.pair.surface(blend.other()).implicit().is_some() => {
                    SideMeasure::Distance(self.pair.surface(blend.other()).clone())
                }
                Way::Implicit(implicit) => SideMeasure::Distance(self.pair.surface(implicit).clone()),
                Way::Sections(..) | Way::General | Way::Tubes(_) => SideMeasure::Foot {
                    other: self.pair.surface(side.other()).clone(),
                    range: self.uv(side.other()),
                },
            },
        }
    }

    fn trace_subdivision(&self, side: Side, log: &[(u32, PieceOutcome, Box2)], level_ends: &[Option<u64>]) {
        use pm_trace::{Module, Tagged, Trace, TraceValue};
        use std::sync::Arc;
        let last = log.last().map_or(0, |e| e.0);
        for level in 0..=last {
            let end = level_ends.get(level as usize).copied().flatten();
            Trace::step_at(end, Module::GeometricAlgorithms, "ssi.subdivide", || {
                let of = |outcome: PieceOutcome| -> Vec<Box2> {
                    log.iter()
                        .filter(|e| e.0 == level && e.1 == outcome)
                        .map(|e| e.2)
                        .collect()
                };
                let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
                let mut counts = Vec::new();
                for (outcome, name, uv) in [
                    (PieceOutcome::Away, "away", "uv.away"),
                    (PieceOutcome::Split, "split", "uv.split"),
                    (PieceOutcome::Leaf, "leaf", "uv.leaf"),
                    (PieceOutcome::Suspicious, "suspicious", "uv.suspicious"),
                ] {
                    let pieces = of(outcome);
                    counts.push(format!("{} {name}", pieces.len()));
                    if pieces.is_empty() {
                        continue;
                    }
                    values.push(Tagged::value(uv, crate::traced::TracedUvBoxes(pieces.clone())));
                    if outcome != PieceOutcome::Away {
                        values.push(Tagged::value(
                            name,
                            crate::traced::TracedPieces {
                                surface: self.pair.surface(side).clone(),
                                pieces,
                            },
                        ));
                    }
                }
                (format!("level {level}: {}", counts.join(", ")), values)
            });
        }
    }

    fn trace_rims(&self, side: Side, rims: &[Rim], starts: &[GuidePoint]) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.roots", || {
            let lines: Vec<[Vec2; 2]> = rims.iter().map(|r| [r.line.uv_at(r.t0), r.line.uv_at(r.t1)]).collect();
            (
                format!(
                    "{} rims of leaves, {} zeros of the distance along them",
                    rims.len(),
                    starts.len()
                ),
                vec![
                    Tagged::value("uv.rim", crate::traced::TracedUvSegments(lines)),
                    Tagged::value(
                        "uv.root",
                        crate::traced::TracedUvPoints(starts.iter().map(|s| s.uv(side)).collect()),
                    ),
                    Tagged::value(
                        "root",
                        pm_numerics::TracedPoints::new(starts.iter().map(|s| s.position).collect()),
                    ),
                ],
            )
        });
    }

    /// The curve of a branch in the parameter plane of the side shown, cut at the seams of a periodic parameter.
    fn uv_segments(&self, r: &Raw) -> Vec<[Vec2; 2]> {
        let side = self.shown();
        let pcurve = if side == Side::A { &r.pcurve_a } else { &r.pcurve_b };
        let (pu, pv) = self.pair.surface(side).periods();
        let range = self.uv(side);
        let wrap = |x: f64, lo: f64, p: Option<f64>| p.map_or(x, |p| lo + (x - lo).rem_euclid(p));
        let at = |i: usize| {
            let p = pcurve.eval(r.t0 + (r.t1 - r.t0) * i as f64 / PICTURE_SAMPLES as f64);
            Vec2::new(wrap(p.x, range.min.x, pu), wrap(p.y, range.min.y, pv))
        };
        (0..PICTURE_SAMPLES)
            .map(|i| [at(i), at(i + 1)])
            .filter(|[p, q]| (*p - *q).length() < PICTURE_SEAM_JUMP)
            .collect()
    }

    fn step_branch(&self, number: usize, start: &GuidePoint, seed: &GuidePoint, r: &Raw) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.branch", || {
            let side = self.shown();
            (
                format!(
                    "branch {number}: {} over [{:.4}, {:.4}], closed: {}, seed {} from its start",
                    r.curve,
                    r.t0,
                    r.t1,
                    r.closed,
                    (seed.position - start.position).length()
                ),
                vec![
                    Tagged::value("start", pm_numerics::TracedPoints::new(vec![start.position])),
                    Tagged::value("seed", pm_numerics::TracedPoints::new(vec![seed.position])),
                    Tagged::value("branch", crate::traced::TracedCurve::new(r.curve.clone(), r.t0, r.t1)),
                    Tagged::value("uv.seed", crate::traced::TracedUvPoints(vec![seed.uv(side)])),
                    Tagged::value("uv.branch", crate::traced::TracedUvSegments(self.uv_segments(r))),
                ],
            )
        });
    }

    /// One merged interval of a rim line: which way finds its zeros, with f along it.
    fn step_rim(
        &self,
        curve: &Curve,
        line: RimLine,
        (lo, hi): (f64, f64),
        f: &impl Fn(f64) -> (f64, f64),
        way: RimWay,
        roots: Option<&[f64]>,
    ) {
        use pm_numerics::{TracedPoints, TracedPolyline};
        use pm_trace::{Module, Tagged, Trace, TraceValue};
        Trace::step(Module::GeometricAlgorithms, "ssi.rim", || {
            let at = |t: f64| line.uv_at(t);
            let plot: Vec<Vec3> = (0..=PICTURE_SAMPLES)
                .map(|i| {
                    let t = lo + (hi - lo) * i as f64 / PICTURE_SAMPLES as f64;
                    Vec3::new(t, f(t).0, 0.0)
                })
                .collect();
            let mut values: Vec<std::sync::Arc<dyn TraceValue>> = vec![
                Tagged::value("plot.f", TracedPolyline::new(plot)),
                Tagged::value("rim", crate::traced::TracedCurve::new(curve.clone(), lo, hi)),
                Tagged::value("uv.active", crate::traced::TracedUvSegments(vec![[at(lo), at(hi)]])),
            ];
            let parameter = if line.axis.index() == 0 { "u" } else { "v" };
            let across = if line.axis.index() == 0 { "v" } else { "u" };
            let by = match way {
                RimWay::ClosedForm => "closed form".to_string(),
                RimWay::Lipschitz { constant, width } => {
                    format!("Lipschitz, L = {constant:.4} (bound of |C′|), leaf width {width:.2e}")
                }
            };
            let mut text = format!(
                "{curve} along {parameter} over [{lo:.4}, {hi:.4}] at {across} = {:.4}, f = d ∘ C by {by}",
                line.at
            );
            if let Some(roots) = roots {
                let at_t: Vec<String> = roots.iter().map(|t| format!("{t:.6}")).collect();
                text.push_str(&format!(", zeros at t = [{}]", at_t.join(", ")));
                values.push(Tagged::value(
                    "plot.root",
                    TracedPoints::new(roots.iter().map(|&t| Vec3::new(t, 0.0, 0.0)).collect()),
                ));
            }
            (text, values)
        });
    }

    fn step_clean(&self, before: usize, after: &[GuidePoint]) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.clean", || {
            (
                format!(
                    "{before} start points, {} after merging those within the tolerance",
                    after.len()
                ),
                vec![Tagged::value(
                    "root",
                    pm_numerics::TracedPoints::new(after.iter().map(|s| s.position).collect()),
                )],
            )
        });
    }

    /// A start point and what the corrector made of it.
    fn step_seed(&self, start: &GuidePoint, seed: Option<&GuidePoint>) {
        use pm_trace::{Module, Tagged, Trace, TraceValue};
        Trace::step(Module::GeometricAlgorithms, "ssi.seed", || {
            let side = self.shown();
            let mut values: Vec<std::sync::Arc<dyn TraceValue>> = vec![Tagged::value(
                "start",
                pm_numerics::TracedPoints::new(vec![start.position]),
            )];
            let text = match seed {
                Some(s) => {
                    values.push(Tagged::value("seed", pm_numerics::TracedPoints::new(vec![s.position])));
                    values.push(Tagged::value(
                        "uv.seed",
                        crate::traced::TracedUvPoints(vec![s.uv(side)]),
                    ));
                    if let Some(t) = self.tangent(s) {
                        let reach = self.region.space.diagonal() * SEED_TANGENT_SHARE;
                        values.push(Tagged::value(
                            "tangent",
                            pm_numerics::TracedSegments(vec![[s.position, s.position + t * reach]]),
                        ));
                    }
                    format!(
                        "pulled onto both surfaces along n_a × n_b, moved {:.3e}, sin θ = {:.4}",
                        s.position.dist(start.position),
                        self.sine(s)
                    )
                }
                None => format!(
                    "no seed: sin θ = {:.4}, the surfaces do not cut across here or the point lies in a zone of touch",
                    self.sine(start)
                ),
            };
            (text, values)
        });
    }

    /// The guide of a branch in one direction: its nodes up to where the walk ended.
    fn step_guide(&self, curve: &TracedBranch, direction: Direction, stop: &Stop) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.guide", || {
            let side = self.shown();
            let end = match stop {
                Stop::Boundary { t, .. } | Stop::Singular(t, _) | Stop::Uncertain(t, _) => Some(t.abs()),
                Stop::Loop => None,
            };
            let mut nodes: Vec<GuideNode> = Vec::new();
            for k in 0.. {
                let Some(chunk) = curve.guide_chunk(direction, k) else {
                    break;
                };
                // The first node of a chunk after the first is the last of the one before.
                nodes.extend(chunk.nodes().iter().skip(usize::from(k > 0)).copied());
                let past = end.is_some_and(|e| chunk.nodes().last().is_some_and(|n| n.t.abs() >= e));
                if past || chunk.closes() || chunk.limit().is_some() {
                    break;
                }
            }
            nodes.retain(|n| end.is_none_or(|e| n.t.abs() <= e));
            let (pu, pv) = self.pair.surface(side).periods();
            let range = self.uv(side);
            let wrap = |x: f64, lo: f64, p: Option<f64>| p.map_or(x, |p| lo + (x - lo).rem_euclid(p));
            let uv: Vec<Vec2> = nodes
                .iter()
                .map(|n| {
                    let q = n.point().uv(side);
                    Vec2::new(wrap(q.x, range.min.x, pu), wrap(q.y, range.min.y, pv))
                })
                .collect();
            let steps: Vec<f64> = nodes.windows(2).map(|w| w[0].position.dist(w[1].position)).collect();
            let (mut smallest, mut largest) = (f64::INFINITY, 0.0f64);
            for &s in &steps {
                smallest = smallest.min(s);
                largest = largest.max(s);
            }
            let reach = self.region.space.diagonal() * GUIDE_TANGENT_SHARE;
            let tangents: Vec<[Vec3; 2]> = nodes
                .iter()
                .map(|n| [n.position, n.position + n.direction() * reach])
                .collect();
            (
                format!(
                    "{}: {} nodes, step width {smallest:.3} .. {largest:.3}, ended by {stop:?}",
                    match direction {
                        Direction::Ahead => "ahead",
                        Direction::Behind => "behind",
                    },
                    nodes.len()
                ),
                vec![
                    Tagged::value(
                        "guide.node",
                        pm_numerics::TracedPoints::new(nodes.iter().map(|n| n.position).collect()),
                    ),
                    Tagged::value("tangent", pm_numerics::TracedSegments(tangents)),
                    Tagged::value("uv.guide", crate::traced::TracedUvPoints(uv)),
                ],
            )
        });
    }

    /// What a candidate for a singular point turned out to be, by the second order of the distance of both surfaces.
    fn step_classify(&self, p: &GuidePoint, verdict: &'static str, reason: &'static str) {
        use pm_trace::{Module, Tagged, Trace, TraceValue};
        Trace::step(Module::GeometricAlgorithms, "ssi.classify", || {
            let (l1, l2) = self.separation(p);
            let (w1, w2) = self.widths(l1, l2);
            let half = self.region.space.diagonal() / 2.0;
            let mut values: Vec<std::sync::Arc<dyn TraceValue>> = vec![Tagged::value(
                "singular",
                pm_numerics::TracedPoints::new(vec![p.position]),
            )];
            if let Some(([e1, e2], [q11, q12, q22])) = self.second_order(p) {
                let eigen = SymmetricEigen2::new(q11, q12, q22);
                let smaller = eigen.smaller();
                let (x, y) = (q12, smaller - q11);
                let n = pm_numerics::sqrt(x * x + y * y);
                let (a, b) = if n > 0.0 { (x / n, y / n) } else { (1.0, 0.0) };
                let (mut v1, mut v2) = (e1 * a + e2 * b, e2 * a - e1 * b);
                if (smaller.abs() - l1.abs()).abs() > (smaller.abs() - l2.abs()).abs() {
                    (v1, v2) = (v2, v1);
                }
                let (r1, r2) = (w1.min(half * ZONE_SHARE), w2.min(half * ZONE_SHARE));
                let ellipse: Vec<Vec3> = (0..=ELLIPSE_SAMPLES)
                    .map(|i| {
                        let phi = std::f64::consts::TAU * i as f64 / ELLIPSE_SAMPLES as f64;
                        p.position + v1 * (r1 * pm_numerics::cos(phi)) + v2 * (r2 * pm_numerics::sin(phi))
                    })
                    .collect();
                values.push(Tagged::value("zone", pm_numerics::TracedPolyline::new(ellipse)));
                let crossing: Vec<[Vec3; 2]> = self
                    .crossing_directions(p)
                    .iter()
                    .map(|&(d, s)| [p.position, p.position + d * s.max(half * 0.06)])
                    .collect();
                if !crossing.is_empty() {
                    values.push(Tagged::value("half-direction", pm_numerics::TracedSegments(crossing)));
                }
            }
            (
                format!(
                    "λ₁ = {l1:.5}, λ₂ = {l2:.5}, λ₁·λ₂ {} 0, w₁ = {w1:.4}, w₂ = {w2:.4}, gap {:.2e}: {verdict}, {reason}",
                    if l1 * l2 < 0.0 { "<" } else { ">" },
                    self.gap(p)
                ),
                values,
            )
        });
    }

    fn step_skipped(&self, why: &'static str, start: &GuidePoint) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.skip", || {
            (
                format!("start at {:?} {why}", <[f64; 3]>::from(start.position)),
                vec![Tagged::value(
                    "skipped",
                    pm_numerics::TracedPoints::new(vec![start.position]),
                )],
            )
        });
    }

    fn step_singular(&self, candidates: usize, points: &[IntersectionPoint]) {
        use pm_trace::{Module, Tagged, Trace};
        Trace::step(Module::GeometricAlgorithms, "ssi.singular", || {
            let kinds: Vec<String> = points.iter().map(|p| format!("{:?}", p.kind)).collect();
            (
                format!("{candidates} candidates, classified as [{}]", kinds.join(", ")),
                vec![Tagged::value(
                    "singular",
                    pm_numerics::TracedPoints::new(points.iter().map(|p| p.position).collect()),
                )],
            )
        });
    }
}

impl<'s> Search<'s> {
    /// `body`, the work of the search, inside the span of its way in the trace, so that the measurement of each call
    /// tells the ways apart.
    ///
    /// # Cost
    /// That of `body`; below [`pm_trace::TraceLevel::Calls`] one comparison more.
    fn on_its_way<T>(&self, body: impl FnOnce() -> T) -> T {
        // The way is the name of the span: chosen for it only where the span is recorded.
        if pm_trace::Trace::level() < pm_trace::TraceLevel::Calls {
            return body();
        }
        pm_trace::Trace::span(
            pm_trace::Span::IntersectionWay(self.way().name()),
            pm_trace::Module::GeometricAlgorithms,
            body,
        )
    }

    /// The result of the work `found` of the search: what ended it before its end is a result, not a failure. The
    /// classification of a candidate ends the search in two cases (step 5 of the module, [`Search::bottom_touch`]),
    /// each at the place of the candidate:
    /// - [`IntersectionError::Coincident`]: the continued surfaces lie on each other across the region and the pieces
    ///   overlap ([`Shared::Region`]). The gap stays within the tolerance over the whole region, so every crossing in
    ///   it lies within the band: the result is the region where the surfaces lie on each other, with the orientation
    ///   at that place, and nothing else.
    /// - [`IntersectionError::Tangential`]: the surfaces touch along a curve that runs across the region and that no
    ///   known touch, contact curve or crest gives. Where on the pieces they touch is not known: the result is the
    ///   whole region, undecided ([`UncertainReason::Flat`]).
    ///
    /// Every other result passes unchanged.
    ///
    /// # Errors
    /// Those of `found` other than these two.
    ///
    /// # Cost
    /// O(1); for a region the orientation at its place (a projection onto each surface).
    fn settled(&self, found: Result<Geometry, IntersectionError>) -> Result<Geometry, IntersectionError> {
        match found {
            Err(IntersectionError::Coincident(at)) => Ok(Geometry {
                regions: vec![crate::CoincidentRegion {
                    orientation: crate::surface_surface::orientation(self.a, self.b, at, &self.region),
                }],
                ..Geometry::default()
            }),
            Err(IntersectionError::Tangential(_)) => Ok(Geometry {
                uncertain: vec![UncertainRegion {
                    uv_a: self.region.uv_a,
                    uv_b: self.region.uv_b,
                    space: self.region.space,
                    reason: UncertainReason::Flat,
                }],
                ..Geometry::default()
            }),
            found => found,
        }
    }

    /// The search over `region` cut to the domains, with the points of the hints `through`, its way to be chosen on
    /// first use with the touches the hints report ([`Search::way`]); empty if a range is empty there, or if the space
    /// of the region is below the minimum size (its diagonal at most [`MIN_FEATURE_FACTOR`] times the tolerance): every
    /// curve in it is shorter than an edge may be, and its only content is the points of the hints, which the caller
    /// has.
    fn new(a: &'s Surface, b: &'s Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> Option<Search<'s>> {
        let through = &hints.through;
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        // A measured length: within the tolerance of the minimum size it does not surely reach it, and counts as
        // below it, the side that does less.
        match compare_with_tolerance(region.space.diagonal(), MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        let mut cut = *region;
        let mut limits = [[None; 4]; 2];
        let mut bounded = [[true; 2]; 2];
        for (i, s) in [a, b].into_iter().enumerate() {
            let uv = if i == 0 { region.uv_a } else { region.uv_b };
            let (pu, pv) = s.periods();
            let mut window = uv;
            for (axis, period) in [pu, pv].into_iter().enumerate() {
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                if let Some(p) = period
                    && covers_period(lo, hi, p)
                {
                    bounded[i][axis] = false;
                    let start = if lo.is_finite() { lo } else { 0.0 };
                    window.min = window.min.with_component(axis, start);
                    window.max = window.max.with_component(axis, start + p);
                }
            }
            let domain = s.domain(window);
            if domain.range.is_empty() {
                return None;
            }
            assert!(
                domain.range.is_finite(),
                "the parameter range of a traced intersection is finite, got {:?} on {s}",
                domain.range
            );
            limits[i] = domain.limits;
            if i == 0 {
                cut.uv_a = domain.range;
            } else {
                cut.uv_b = domain.range;
            }
        }
        let implicit = implicit_side(a, b);
        let reported = if !hints.touching.is_empty() || hints.known.iter().any(|k| k.contact == Contact::Tangential) {
            Some(Contact::Tangential)
        } else if hints
            .known
            .iter()
            .any(|branch| !matches!(branch.curve, Curve::Surface(_)))
        {
            Some(Contact::Transversal)
        } else {
            None
        };
        let mut search = Search {
            pair: SurfacePair::new(a.clone(), b.clone(), implicit),
            way: OnceCell::new(),
            reported,
            a,
            b,
            region: cut,
            limits,
            bounded,
            through: Vec::with_capacity(through.len()),
            tol,
            uncertain: RefCell::new(Vec::new()),
            crests: RefCell::new(Vec::new()),
            beside_crests: RefCell::new(Vec::new()),
            touch_borders: RefCell::new(Vec::new()),
            crest_turns: RefCell::new(Vec::new()),
            lying: RefCell::new(None),
            shared: RefCell::new(None),
        };
        search.through = through.iter().map(|&p| search.through(p)).collect();
        Some(search)
    }

    /// `geometry` with the feet of the points of the hints that the search projected at its start, where its ranges are
    /// those of `region` (they differ where the search cut a range to one period or to the domain of a surface, and
    /// the feet over the cut range may lie elsewhere than over the whole): the same projections the intersection
    /// makes, spared there ([`Geometry::feet`]).
    fn with_feet(&self, mut geometry: Geometry, region: &SearchRegion) -> Geometry {
        let same = |own: Box2, asked: Box2| own.total_order_key() == asked.total_order_key();
        if same(self.region.uv_a, region.uv_a) && same(self.region.uv_b, region.uv_b) {
            geometry.feet = self.through.iter().map(|p| [p.uv_a, p.uv_b]).collect();
        }
        geometry
    }

    /// The way of the search for start points, chosen from the pair with the touches the hints report
    /// ([`sections_side`]) on the first call.
    ///
    /// # Cost
    /// The first call: the proof of the tube of a blend surface ([`sections::Distance::of`]) where one side is one;
    /// otherwise O(1). Then a copy.
    fn way(&self) -> Way<'s> {
        *self.way.get_or_init(|| {
            match (
                sections_side(self.a, self.b, &self.region, self.reported, self.tol),
                implicit_side(self.a, self.b),
            ) {
                (Some((blend, distance)), _) => Way::Sections(blend, distance),
                (None, side) => match (self.tubes(), side) {
                    (Some(tubes), _) => Way::Tubes(tubes),
                    (None, Some(side)) => Way::Implicit(side),
                    (None, None) => Way::General,
                },
            }
        })
    }

    /// The tubes of the pair, where it has them ([`tubes::Tubes::of`]), whether or not the pair takes their way.
    fn tubes(&self) -> Option<tubes::Tubes> {
        tubes::Tubes::of(self.a, self.b, self.region.space.diagonal(), self.tol)
    }

    /// The tubes of the pair where it takes the way of the tubes, which the way along the cross sections precedes. The
    /// choice of the way is made only for a pair that has tubes: any other is not on that way, whichever it takes.
    ///
    /// # Cost
    /// O(1) for a pair without tubes; otherwise that of [`Search::way`].
    fn tubes_way(&self) -> Option<tubes::Tubes> {
        if self.way.get().is_none() {
            self.tubes()?;
        }
        match self.way() {
            Way::Tubes(tubes) => Some(tubes),
            Way::Sections(..) | Way::Implicit(_) | Way::General => None,
        }
    }

    /// Sets the way, for the tests of a way against the general case.
    #[cfg(test)]
    fn set_way(&mut self, way: Way<'s>) {
        self.way = OnceCell::from(way);
    }

    /// The intersection, see [`traced`]: the zones of the touches known from the hints (see [`KnownTouch`]), the start
    /// points by the way of the search, then what the crests give and tracing ([`Search::traced_from_found`]).
    ///
    /// Where the classification of the singular points fails at a touch along a curve that nothing explains
    /// ([`IntersectionError::Tangential`]), the crest of the gap through that point is asked for
    /// ([`Search::seek_crest_at`]); where it explains the point, what was found is sorted by the crests and traced
    /// again, with that crest among them. A crest is found by a piece that is nearly flat against the other surface;
    /// a piece whose normal cone is separated from the other by any angle is a leaf at once and asks for none, though
    /// a branch may turn round within the zone of a touch on it: a trough over the ground tilted by 10⁻⁴ along its
    /// lowest line, over the half on one side of that line, has its one branch come to the rim along the line where
    /// the trough passes through the ground, a crossing of the rim too flat for a seed, and that start was a touch
    /// along a curve nobody knew.
    ///
    /// # Errors
    /// As for [`traced`].
    fn traced(&self, hints: &Hints) -> Result<Geometry, IntersectionError> {
        self.step_region();
        let about_points = self.point_zones(hints);
        let zones: Vec<KnownTouch> = self
            .strips(hints)
            .into_iter()
            .map(KnownTouch::Strip)
            .chain(about_points.iter().map(|(_, zone)| zone.clone()))
            .collect();
        if let Some(tubes) = self.tubes_way() {
            return self.traced_as_tubes(&tubes, hints, &zones);
        }
        let mut touches = Vec::new();
        let mut found = self.known_found(hints);
        let (starts, candidates) = self.start_points(&zones, hints, &mut touches, &mut found)?;
        // The balls the subdivision found are zones and candidates as those about the points of the hints.
        let zones: Vec<KnownTouch> = zones
            .into_iter()
            .chain(found.balls.iter().map(|&(_, ball)| KnownTouch::Ball(ball)))
            .collect();
        let about: Vec<GuidePoint> = found
            .balls
            .iter()
            .map(|&(point, _)| point)
            .chain(about_points.into_iter().map(|(point, _)| point))
            .collect();
        let undecided = self.uncertain.borrow().len();
        let mut geometry = loop {
            let from = (starts.clone(), candidates.clone(), touches.clone());
            match self.traced_from_found(hints, &zones, from, &about, found.searched) {
                Err(IntersectionError::Tangential(at)) if self.seek_crest_at(at) => {
                    // What the attempt left: its undecided regions, and the starts beside the crests it knew with the
                    // borders of their touches.
                    self.uncertain.borrow_mut().truncate(undecided);
                    self.beside_crests.borrow_mut().clear();
                    self.touch_borders.borrow_mut().clear();
                    self.crest_turns.borrow_mut().clear();
                }
                done => break done?,
            }
        };
        // The region, without its boundary, as the closed forms give one.
        if let Some(x) = *self.lying.borrow() {
            let orientation = crate::surface_surface::orientation(self.a, self.b, x, &self.region);
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.lying", || {
                (
                    format!("the surfaces lie on each other, {orientation:?}: a region of the result"),
                    vec![pm_trace::Tagged::value(
                        "region",
                        pm_numerics::TracedPoints::new(vec![x]),
                    )],
                )
            });
            geometry.regions.push(crate::CoincidentRegion { orientation });
        }
        Ok(geometry)
    }

    /// Looks for the crest of the gap through the point `at`, at which the classification of the singular points
    /// failed for a touch along a curve that nothing explains: through the critical point of the distance near it
    /// ([`Search::critical_near`], [`Search::seek_crest_through`]). True if a crest was found that was not known and
    /// whose decided band explains that point ([`Search::in_crest_at`]): the search then knows what it failed by.
    ///
    /// # Cost
    /// Two projections and a critical point; the following of the crest and its band where the surfaces meet there.
    fn seek_crest_at(&self, at: Vec3) -> bool {
        let p = self.critical_near(at);
        let explained = self.meets(&p) && self.seek_crest_through(&p) && self.in_crest_at(&p);
        if explained {
            pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.crest-at", || {
                (
                    format!(
                        "a crest through {:?} explains the touch there: what was found is sorted and traced again",
                        <[f64; 3]>::from(p.position)
                    ),
                    vec![pm_trace::Tagged::value(
                        "singular",
                        pm_numerics::TracedPoints::new(vec![p.position]),
                    )],
                )
            });
        }
        explained
    }

    /// What the search found, sorted by the crests known and traced: the start points `starts`, the candidates of
    /// singular points `candidates` and the touches `touches` of [`Search::start_points`], with the zones `zones`; the
    /// points `about`, whose zones are among them, are candidates too, whatever the crests say. With `rims_searched`
    /// the touches along the rims of the region are among `touches` already.
    ///
    /// # Errors
    /// Those of [`Search::crest_results`] and [`Search::trace`].
    ///
    /// # Cost
    /// What the crests give and the tracing; the undecided regions and the starts beside the crests it adds to the
    /// search stay, and whoever asks again takes them back.
    fn traced_from_found(
        &self,
        hints: &Hints,
        zones: &[KnownTouch],
        (starts, mut candidates, mut touches): (Vec<GuidePoint>, Vec<Candidate>, Vec<Raw>),
        about: &[GuidePoint],
        rims_searched: bool,
    ) -> Result<Geometry, IntersectionError> {
        // In the part of a ribbon a crest explains, the surfaces meet only as the band of the crest says: what the
        // search found there besides is the same touch seen again, and goes; the crest gives its touches, its points
        // and the starts of the branches beside it. Of the starts that go, those on a rim of a range tell the crest
        // where a branch beside it leaves the region.
        let (explained, mut starts): (Vec<GuidePoint>, Vec<GuidePoint>) =
            starts.into_iter().partition(|p| self.in_crest_at(p));
        candidates.retain(|c| !self.in_crest_at(&c.point));
        // Where the surfaces lie on each other, or at the rim of where they do, they have nothing else in common: what
        // the search found there is the region, a crossing within its rim too.
        starts.retain(|p| !self.at_region(p));
        candidates.retain(|c| !self.at_region(&c.point));
        touches.retain(|r| {
            let t = r.t0 + (r.t1 - r.t0) / 2.0;
            !self.at_region(&GuidePoint {
                position: r.curve.eval(t),
                uv_a: r.pcurve_a.eval(t),
                uv_b: r.pcurve_b.eval(t),
            })
        });
        touches.retain(|r| {
            let t = r.t0 + (r.t1 - r.t0) / 2.0;
            !self.in_crest_at(&GuidePoint {
                position: r.curve.eval(t),
                uv_a: r.pcurve_a.eval(t),
                uv_b: r.pcurve_b.eval(t),
            })
        });
        let crest_points = self.crest_results(hints, &explained, &mut touches, &mut starts, &mut candidates)?;
        candidates.extend(about.iter().map(|&point| Candidate {
            point,
            ends: Vec::new(),
        }));
        let mut geometry = self.trace(starts, candidates, touches, hints, zones, rims_searched)?;
        geometry.points.extend(crest_points);
        self.join_at_crests(&mut geometry);
        self.undecided_crossings(&mut geometry);
        Ok(geometry)
    }

    /// What runs through the points of the hints and `starts`, see [`traced_through`]: the zones about the points of the
    /// hints ([`Search::point_zones`]); the starts are the points of the hints that lie on both surfaces within the
    /// tolerance and those of `starts`; per start at which the surfaces may touch, and about which no ball is verified,
    /// the crest of the gap through it ([`Search::seek_crest_through`]); what the crests give, then tracing from the
    /// starts. A pair on the way of the tubes takes that way: it finds its start points in closed form.
    ///
    /// # Errors
    /// As for [`traced`].
    fn traced_through(&self, hints: &Hints, starts: &[GuidePoint]) -> Result<Geometry, IntersectionError> {
        self.step_region();
        let about_points = self.point_zones(hints);
        // The strips about the tangential branches of the hints serve the subdivision, which this search does not run;
        // tracing reads only the capsules among the zones.
        let zones: Vec<KnownTouch> = about_points.iter().map(|(_, zone)| zone.clone()).collect();
        if let Some(tubes) = self.tubes_way() {
            return self.traced_as_tubes(&tubes, hints, &zones);
        }
        // The points of the hints that lie on both surfaces: the starts. One that lies off a surface starts nothing;
        // pulled onto the surfaces it would start whatever branch lies nearest, which nobody asked for.
        let on = |surface: &Surface, p: Vec3, uv: Vec2| {
            classify(p.dist(surface.eval(uv.x, uv.y)), self.tol) == Comparison::Within
        };
        let hinted: Vec<GuidePoint> = self
            .through
            .iter()
            .copied()
            .filter(|p| on(self.a, p.position, p.uv_a) && on(self.b, p.position, p.uv_b))
            .collect();
        let mut from: Vec<GuidePoint> = hinted.iter().copied().chain(starts.iter().copied()).collect();
        for (k, p) in from.iter().enumerate() {
            // A point of the hints has its feet already; a given start is projected anew.
            let c = if k < hinted.len() {
                self.critical_from(*p)
            } else {
                self.critical_near(p.position)
            };
            let in_zone = about_points
                .iter()
                .any(|(q, _)| q.position.coincides(c.position, self.tol));
            if self.meets(&c) && self.may_be_singular(&c) && !in_zone {
                self.seek_crest_through(&c);
            }
        }
        let (mut touches, mut beside, mut candidates) = (Vec::new(), Vec::new(), Vec::new());
        let crest_points = self.crest_results(hints, &[], &mut touches, &mut beside, &mut candidates)?;
        candidates.extend(about_points.into_iter().map(|(point, _)| Candidate {
            point,
            ends: Vec::new(),
        }));
        from.extend(beside);
        let mut geometry = self.trace_from(from, candidates, touches, hints, &zones, false)?;
        geometry.points.extend(crest_points);
        self.join_at_crests(&mut geometry);
        self.undecided_crossings(&mut geometry);
        Ok(geometry)
    }

    /// Whether this branch covers a start already traced beside a crest, or runs on the same side of the
    /// same explained stretch at one of [`CREST_BRANCH_SAMPLES`] samples. A short stretch near a touch
    /// can lie entirely between samples. Its start must match on both Surfaces as well as in space.
    ///
    /// A sample on the crest itself, within the tolerance, is on neither side. The branches of both sides end in a turn
    /// of the crest ([`Search::zones_at_turns`]), and the end there says nothing of which one this is.
    ///
    /// # Cost
    /// Nothing without a traced start beside a crest. Otherwise one projection per such start, then
    /// two PCurve evaluations per sample and a location test per traced stretch; for a sample on the side of
    /// one, an evaluation of the branch and of the surface of the crest.
    fn runs_beside_crest(&self, raw: &Raw) -> bool {
        let beside = self.beside_crests.borrow();
        if !beside.iter().any(|b| b.traced) {
            return false;
        }
        let crests = self.crests.borrow();
        if beside
            .iter()
            .filter(|b| b.traced)
            .any(|b| foot_on_raw(raw, b.start.position, self.tol).is_some_and(|t| self.at_places_of(&b.start, raw, t)))
        {
            return true;
        }
        (0..=CREST_BRANCH_SAMPLES).any(|k| {
            let t = raw.t0 + (raw.t1 - raw.t0) * (k as f64 / CREST_BRANCH_SAMPLES as f64);
            let uvs = [raw.pcurve_a.eval(t), raw.pcurve_b.eval(t)];
            beside.iter().filter(|b| b.traced).any(|b| {
                let found = &crests[b.crest];
                let on_crest = |s: f64| {
                    let uv = found.crest.at(s);
                    let there = self.surface_of(found.side).eval(uv.x, uv.y);
                    there.coincides(raw.curve.eval(t), self.tol)
                };
                found
                    .crest
                    .locate(uvs[found.side.index()])
                    .is_some_and(|(s, above)| above == b.above && crest_holds(None, s, b.stretch) && !on_crest(s))
            })
        })
    }

    /// The zones at the ends of the branch traced from `seed`, the corrected `start`, where the start is one beside
    /// a crest ([`BesideCrest`]): at the end towards a border where a touch along the crest begins, the zone with that
    /// point of the crest as its fixed end, in which the guide ends. None for any other start.
    ///
    /// # Cost
    /// O(starts beside crests); a node of the guide where the start is one.
    fn zones_beside_crest(&self, start: &GuidePoint, seed: &GuidePoint) -> [Option<TouchZone>; 2] {
        let Some((found, reversed)) = self.beside_crest(start, seed) else {
            return [None, None];
        };
        let zones = found.stops.map(|stop| stop.map(CrestStop::zone));
        if reversed { [zones[1], zones[0]] } else { zones }
    }

    /// The start beside a crest that `start` is ([`BesideCrest`]), with whether the guide from `seed`, the corrected
    /// start, runs behind towards the end of its stretch: the guide runs ahead towards the end of the stretch where the
    /// parameter along the crest grows along it, which its rate in the parameter plane of the crest says
    /// ([`GuideNode::rate`]). None for any other start.
    ///
    /// # Cost
    /// O(starts beside crests); a node of the guide where the start is one.
    fn beside_crest(&self, start: &GuidePoint, seed: &GuidePoint) -> Option<(BesideCrest, bool)> {
        let found = *self.beside_crests.borrow().iter().find(|b| b.start == *start)?;
        let runs_back = self.runs_back_along(&self.crests.borrow()[found.crest], seed)?;
        Some((found, runs_back))
    }

    /// Whether the guide from `seed`, a point of both surfaces beside the crest `found`, runs ahead towards the smaller
    /// parameters along that crest, by its rate in the parameter plane of the crest ([`GuideNode::rate`]). None where
    /// the surfaces do not cut across at the seed.
    ///
    /// # Cost
    /// A node of the guide.
    fn runs_back_along(&self, found: &FoundCrest<'_>, seed: &GuidePoint) -> Option<bool> {
        let rate = self.pair.node(*seed, 0.0)?.rate(found.side);
        let along = found.crest.across().other();
        Some(side_of(rate.component(along.index())) == Ordering::Less)
    }

    /// The zones at the ends of the branch `raw` traced with `zones`, where it has to be traced again because it ran
    /// into a touch along a crest: at an end without a zone that came to a singular point (`singular`) within such a
    /// touch, having passed the border of the touch within the reach of its stop ([`TouchBorder`]), the zone of that
    /// stop. None where no end changes.
    ///
    /// The branch beside a crest ends at the border of a touch along it by the zone preset for its start
    /// ([`Search::zones_beside_crest`]). A branch between two points where the surfaces touch runs beside the crest
    /// of each over its last stretch, and has its start beside one of them: at the other it came from afar, ran on
    /// through the border over the stretch the touch along that crest holds already, and stopped in the point where
    /// the surfaces touch. The stretch below the band there has no start of its own where the branch lies beyond the
    /// part its crest explains at the middle of the stretch, or the start it has lies on the branch already traced.
    ///
    /// # Cost
    /// Per singular end without a zone and border of a touch a place against the crest; a projection onto the
    /// branch where the end lies in the touch.
    fn zones_at_touches(
        &self,
        raw: &Raw,
        zones: [Option<TouchZone>; 2],
        singular: &[(usize, Vec3)],
    ) -> Option<[Option<TouchZone>; 2]> {
        let borders = self.touch_borders.borrow();
        // No touch along a crest borders a stretch below the band: no branch runs into one.
        if borders.is_empty() {
            return None;
        }
        let crests = self.crests.borrow();
        let mut again = zones;
        for &(end, _) in singular {
            if again[end].is_some() {
                continue;
            }
            let at = end_point(raw, end);
            let stop = borders.iter().find_map(|border| {
                let in_touch = crests[border.crest].holds(&at, border.touch);
                // The branch passed the border where the crest places its branches: within the reach of the stop.
                let passed = || {
                    let (_, distance) = project(&raw.curve, border.stop.point.position, raw.t0, raw.t1);
                    match compare_with_tolerance(distance, border.stop.reach, self.tol + raw.deviation) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    }
                };
                (in_touch && passed()).then_some(border.stop)
            });
            if let Some(stop) = stop {
                again[end] = Some(stop.zone());
            }
        }
        (again != zones).then_some(again)
    }

    /// The zones at the ends of the branch `raw` traced with `zones`, where it has to be traced again because its guide
    /// stopped within the zone of a turn of a crest ([`CrestTurn`]): at an end without a zone that came to a singular
    /// point (`singular`) there, the zone with the point of the turn as its fixed end. None where no end stopped so.
    ///
    /// The turn ends a branch only after its guide failed to pass it: the two sides of a crest over a stretch below the
    /// band are one branch where the least gap crosses zero, and a guide passes that turn where the surfaces cross
    /// steeply enough at it. Where they cross too flatly, each side ends in the point of the turn, where the two are
    /// joined; the width of the touch across the crest is what both sides come together within.
    ///
    /// Too flatly is a touch: a singular point can lie in the point of the turn ([`Search::may_be_singular`]). Where
    /// the surfaces cross there more steeply, something else stopped the guide, such as the end of the data of a
    /// surface. The turn does not explain that end, and it stays where it is: the way from there to the turn is no
    /// width of a touch, and a branch led over it would leave the surfaces.
    ///
    /// Which start the branch comes from does not matter. The start beside the crest is the one place of it the crest
    /// knows, and it has none where the branch lies beyond the part the crest explains at the middle of the stretch.
    /// The end says that the branch belongs to the turn: it lies in the part the crest explains over the zone, where
    /// nothing but that branch is. An end beyond that part, or beyond the zone along the crest, is none of the turn.
    ///
    /// # Cost
    /// Per singular end without a zone and turn a place against the crest; for one that lies in the zone an evaluation,
    /// a projection and the second order of the surfaces in the point of the turn.
    fn zones_at_turns(
        &self,
        raw: &Raw,
        zones: [Option<TouchZone>; 2],
        singular: &[(usize, Vec3)],
    ) -> Option<[Option<TouchZone>; 2]> {
        let mut turns = self.crest_turns.borrow_mut();
        // No crest turns a branch round: none stops in a turn.
        if turns.is_empty() {
            return None;
        }
        let crests = self.crests.borrow();
        let mut again = zones;
        for &(end, _) in singular {
            if again[end].is_some() {
                continue;
            }
            let stopped = end_point(raw, end);
            let stop = turns.iter_mut().find_map(|turn| {
                let found = &crests[turn.crest];
                if !found.holds(&stopped, turn.zone) {
                    return None;
                }
                if turn.stop.is_none() {
                    let point = self.beside(found, found.crest.at(turn.at));
                    turn.stop = self.may_be_singular(&point).then(|| CrestStop {
                        point,
                        reach: self.reaches(&point).1,
                        joined: true,
                    });
                }
                turn.stop
            });
            if let Some(stop) = stop {
                again[end] = Some(stop.zone());
            }
        }
        (again != zones).then_some(again)
    }

    /// The turn of a branch in whose zone the point `p` lies, in a point of the hints `through` on a crest whose band
    /// is not decided: the surfaces touch in that point ([`Search::meets`], [`Search::may_be_singular`]), it lies on
    /// the crest within the tolerance, and beside it the least gap leaves the band downward on one side and upward on
    /// the other ([`Crest::turn_about`]). Of several such points the one where the normals are nearest to parallel, on
    /// a tie the first. None on a crest with a decided band, whose turns are known ([`Search::zones_at_turns`]).
    ///
    /// None either for a point on a rim of a range: no branch turns round there, it leaves the range where the rim
    /// crosses the other surface, and a point of the hints within the tolerance may lie beside that place.
    ///
    /// # Cost
    /// Per point of the hints at which the surfaces touch and crest without a decided band the place of the point
    /// against the crest, and [`Crest::turn_about`] where it lies on the crest.
    fn turn_in_hint(&self, p: &GuidePoint) -> Option<HintTurn> {
        let crests = self.crests.borrow();
        let turn_on = |crest: usize, point: &GuidePoint| {
            let found = &crests[crest];
            let (s, _) = found.crest.locate(point.uv(found.side))?;
            let there = self.beside(found, found.crest.at(s)).position;
            if !there.coincides(point.position, self.tol) {
                return None;
            }
            let turn = found.crest.turn_about(s)?;
            found.holds(p, turn.zone).then_some(HintTurn {
                crest,
                point: *point,
                turn,
            })
        };
        let on_rim = |point: &GuidePoint| {
            [Side::A, Side::B]
                .into_iter()
                .any(|side| self.at_rim(side, Box2::new(point.uv(side), point.uv(side))))
        };
        self.through
            .iter()
            .filter(|point| self.meets(point) && self.may_be_singular(point) && !on_rim(point))
            .filter_map(|point| {
                (0..crests.len())
                    .filter(|&crest| crests[crest].parts.is_none())
                    .find_map(|crest| turn_on(crest, point))
            })
            .min_by(|x, y| {
                compare_exact(
                    self.sine(&x.point),
                    self.sine(&y.point),
                    "sines at points of the hints, the nearest to parallel of which is the turn; on a tie the first",
                )
            })
    }

    /// The point `uv` of the parameter plane of the surface of a crest as a point of both surfaces: there on its
    /// surface (in a periodic direction the crest was followed across the seam, at the turn of the window of the
    /// search), and at its foot on the other one.
    ///
    /// # Cost
    /// An evaluation and a projection.
    fn beside(&self, found: &FoundCrest<'_>, uv: Vec2) -> GuidePoint {
        let (surface, other) = (self.surface_of(found.side), self.surface_of(found.side.other()));
        let (window, periods) = (self.uv(found.side), found.crest.periods());
        let uv = Vec2::new(
            periods[0].map_or(uv.x, |p| representative_from(uv.x, window.min.x, p)),
            periods[1].map_or(uv.y, |p| representative_from(uv.y, window.min.y, p)),
        );
        let position = surface.eval(uv.x, uv.y);
        let foot = surface_distance::project(other, position, self.uv(found.side.other())).0;
        GuidePoint::on(found.side, position, uv, foot)
    }

    /// Marks a crossing of two branches that the band of a crest found ([`CrestPart::Saddle`]) and that came out as a
    /// junction in which no branch ends as undecided: an undecided region over the zone of the crossing along the
    /// crest ([`UncertainReason::Tracing`]), with the point as its mark ([`PointKind::Uncertain`]). A branch that ends
    /// beside the crossing within the tolerance ends in it: where the surfaces miss each other at the crossing by less
    /// than the tolerance, their branches pass it on both sides, and leave a range whose rim runs through it there.
    ///
    /// The stretches below the band beside such a crossing take their branches from its resolution, which traces
    /// each half branch from the crossing. Where the least gap stays above zero at the crossing (a maximum within
    /// the band: the surfaces come within the tolerance and do not meet), no half branch starts there, and the
    /// branches beside, which end at the rims of the ranges before they reach the crossing, are not found: a
    /// junction without them would say that nothing is there.
    ///
    /// # Cost
    /// O(crossings · points · branches); per crossing left without branches two points of the crest.
    fn undecided_crossings(&self, geometry: &mut Geometry) {
        let crests = self.crests.borrow();
        for found in crests.iter() {
            let Some(parts) = &found.parts else {
                continue;
            };
            let on_crest = |s: f64| self.beside(found, found.crest.at(s));
            for part in parts {
                let CrestPart::Saddle { zone, .. } = *part else {
                    continue;
                };
                for index in 0..geometry.points.len() {
                    let point = geometry.points[index];
                    if point.kind != PointKind::Junction {
                        continue;
                    }
                    let mark = GuidePoint {
                        position: point.position,
                        uv_a: point.uv_a,
                        uv_b: point.uv_b,
                    };
                    if !found.holds(&mark, zone) || self.end_in_point(&mut geometry.branches, (index, point.position)) {
                        continue;
                    }
                    let region =
                        self.undecided_over(&[on_crest(zone.0), mark, on_crest(zone.1)], UncertainReason::Tracing);
                    geometry.points[index].kind = PointKind::Uncertain(region);
                }
            }
        }
        geometry.uncertain = self.uncertain.borrow().clone();
    }

    /// Joins the branches that end in a point of a crest ([`CrestStop::joined`]): where a touch along the crest borders
    /// a stretch below the band, the touch and the two branches beside the crest end in one point `Junction`, the
    /// point of the crest at the border; where a branch turns round on the crest in a zone no guide passes, its two
    /// sides end in one, the point of the crest at the zero of the least gap.
    ///
    /// # Cost
    /// O(borders · branches).
    fn join_at_crests(&self, geometry: &mut Geometry) {
        let mut joined: Vec<GuidePoint> = Vec::new();
        // The stops of the starts beside the crests, and those at the borders of the touches along them and at their
        // turns, which a branch from another start ends in too.
        let stops: Vec<CrestStop> = self
            .beside_crests
            .borrow()
            .iter()
            .flat_map(|beside| beside.stops.into_iter().flatten())
            .chain(self.touch_borders.borrow().iter().map(|border| border.stop))
            .chain(self.crest_turns.borrow().iter().filter_map(|turn| turn.stop))
            .filter(|stop| stop.joined)
            .collect();
        {
            for point in stops.into_iter().map(|stop| stop.point) {
                if joined.iter().any(|j| j.position.coincides(point.position, self.tol)) {
                    continue;
                }
                joined.push(point);
                let index = geometry.points.len();
                // A point where no branch ends is none: the branches beside the crest ran past it.
                if self.end_in_point(&mut geometry.branches, (index, point.position)) {
                    geometry.points.push(point.as_result(PointKind::Junction));
                }
            }
        }
    }

    /// Lets every end of `branches` that ends in no point yet and lies within the tolerance of the point `at`, the one
    /// with the index `index`, end in it. Whether a branch ends in the point, by this or before it.
    ///
    /// # Cost
    /// O(branches), an evaluation per open end.
    fn end_in_point(&self, branches: &mut [Raw], (index, at): (usize, Vec3)) -> bool {
        let mut met = false;
        for branch in branches.iter_mut().filter(|branch| !branch.closed) {
            for end in 0..2 {
                if branch.ends[end].is_none() && end_point(branch, end).position.coincides(at, self.tol) {
                    branch.ends[end] = Some(index);
                }
                met |= branch.ends[end] == Some(index);
            }
        }
        met
    }

    /// The surface of `side`, for as long as the search borrows it.
    fn surface_of(&self, side: Side) -> &'s Surface {
        match side {
            Side::A => self.a,
            Side::B => self.b,
        }
    }

    /// True if the rectangle `piece` of the parameter plane of the surface of `side` lies in the part of a ribbon that
    /// a crest with a decided band explains ([`Crest::explains`]). For the ways that search one surface against the
    /// signed distance of the whole other one, whose crests speak of the whole other surface; a pair of the general
    /// way asks [`Search::in_crest_of_pair`].
    ///
    /// # Cost
    /// Per crest of that side a few evaluations of a cubic.
    pub(super) fn in_crest(&self, side: Side, piece: Box2) -> bool {
        self.crests
            .borrow()
            .iter()
            .any(|c| c.side == side && c.parts.is_some() && c.crest.explains(piece))
    }

    /// True if the point `p` lies, on the side of a crest with a decided band, in the part of its ribbon it explains,
    /// and on the other side on the part of that surface the band speaks of ([`Crest::covers`]).
    fn in_crest_at(&self, p: &GuidePoint) -> bool {
        self.crests.borrow().iter().any(|c| {
            let (uv, other) = (p.uv(c.side), p.uv(c.side.other()));
            c.parts.is_some() && c.crest.explains_point(uv) && c.crest.covers(Box2::new(other, other))
        })
    }

    /// True if the pair of rectangles `pieces` of the parameter planes of a and b lies where a crest with a decided
    /// band says how the surfaces meet: the one of its side in the part of its ribbon it explains
    /// ([`Crest::explains`]), the other on the part of the other surface the band speaks of ([`Crest::covers`]).
    ///
    /// # Cost
    /// Per crest a few evaluations of two cubics.
    fn in_crest_of_pair(&self, pieces: [Box2; 2]) -> bool {
        self.crests.borrow().iter().any(|c| {
            let (piece, other) = (pieces[c.side.index()], pieces[c.side.other().index()]);
            c.parts.is_some() && c.crest.explains(piece) && c.crest.covers(other)
        })
    }

    /// Looks for a crest of the gap of the surface of `side` from the other surface through the line across the
    /// middle of `piece`, a rectangle of the parameter plane of the surface of `side`; follows it over the range of
    /// that surface and decides its band ([`Crest::decided`]). The gap is the signed distance of the other surface
    /// where it has one, and else measured at the feet on it within its range ([`Other`]), the first of them sought
    /// near the middle of `beside`, the rectangle of the other surface that was asked with `piece`; without a signed
    /// distance and without `beside` no crest is sought. True if a crest with a decided band was found that was not
    /// known before.
    ///
    /// A crest whose band is not decided is kept without parts: its ribbon is not explained, but a later start in it
    /// is the same crest and is not followed again.
    ///
    /// # Cost
    /// A jet of the gap where it is not convex there; otherwise the following of the crest and its band.
    pub(super) fn seek_crest(&self, side: Side, piece: Box2, beside: Option<Box2>) -> bool {
        let at = piece.center();
        // A crest found before runs through the piece or beside it: the search from here would follow it again. Asked
        // before anything is evaluated: beside a touch every piece that is not yet explained asks, once per size, and
        // where the gap is measured at feet each jet of it is a search of one.
        if self
            .crests
            .borrow()
            .iter()
            .any(|c| c.side == side && c.crest.runs_by(piece))
        {
            return false;
        }
        // Without a signed distance the gap is measured to the part of the other surface about the feet: only a pair
        // says which part that is, and only a pair is then dropped ([`Search::in_crest_of_pair`]).
        let other = match (self.surface_of(side.other()).implicit(), beside) {
            (Some(level), _) => Other::Distance(level),
            (None, Some(_)) => Other::Foot(self.surface_of(side.other()), self.unrolled(side.other()).0),
            (None, None) => return false,
        };
        // At a pole the parameters do not resolve the surface: a derivative of the gap along the pole vanishes
        // whatever the surfaces do, and a crest in the parameters says nothing. A touch there is decided as every
        // singular point at a pole is.
        if self
            .surface_of(side)
            .singularities(piece)
            .iter()
            .any(|line| line.kind == SingularityKind::Pole)
        {
            return false;
        }
        let Some((gap, across)) = Gap::across(self.surface_of(side), other, at, beside.map(|b| b.center())) else {
            return false;
        };
        let (range, _) = self.unrolled(side);
        // A zone of the touch wider than the piece is no crest for it: across the piece the gap changes by less than
        // the tolerance. And its crest passes through it or beside it, within its own size. But for a piece that
        // spans the range across from rim to rim: nothing wider can ask, and the crest of the range, held at its
        // rims where the gap has its least value beyond them, says what the whole strip holds. Without it a strip
        // narrower than the zone of a touch was subdivided until a crossing at a few 10⁻⁴ of a radian was proven
        // piece by piece (the side of a round against the cylinder beside it: a second, and regions at the limit of
        // the pairs).
        let (lo, hi) = (piece.min.component(across.index()), piece.max.component(across.index()));
        let extent = hi - lo;
        let spans = same_parameter(lo, range.min.component(across.index()))
            && same_parameter(hi, range.max.component(across.index()));
        let resolved = if spans { f64::INFINITY } else { extent };
        let asked = (resolved, (lo - extent, hi + extent));
        // First beside the piece alone, along the crest too: only a crest that comes near the band there is the touch
        // the piece may lie on. The gap has a crest through almost every piece, far from the band, and following
        // each over the whole range and deciding its band would cost more than the search it spares.
        let along = across.other().index();
        let reach = piece.max.component(along) - piece.min.component(along);
        let mut beside = range;
        beside.min = beside.min.with_component(
            along,
            larger_exact(
                range.min.component(along),
                piece.min.component(along) - reach,
                "the starts of the range and of the neighbourhood of a piece, the later of which bounds both",
            ),
        );
        beside.max = beside.max.with_component(
            along,
            smaller_exact(
                range.max.component(along),
                piece.max.component(along) + reach,
                "the ends of the range and of the neighbourhood of a piece, the earlier of which bounds both",
            ),
        );
        let Some(on) = Crest::follow(gap, across, at, beside, [None; 2], asked, self.tol).and_then(|c| c.near().next())
        else {
            return false;
        };
        self.follow_crest(side, gap, across, on)
    }

    /// Looks for the crest of the gap through the point `p` at which the surfaces meet and may touch: on the side the
    /// way of the search follows crests on (the subdivided one along the cross sections and on the implicit way,
    /// [`Search::crest_side`] on the general way), across the place of `p` there, the gap measured as for
    /// [`Search::seek_crest`], the feet on the other surface sought from the place of `p` on it. Follows it over the
    /// range of that surface and decides its band. True if a crest with a decided band was found that was not known
    /// before. Unlike a piece of the subdivision, the search has no bound of the zone and no neighbourhood across: the
    /// point lies on both surfaces, and the line of least gap across it lies within the zone of its touch.
    ///
    /// # Cost
    /// A jet of the gap where it is not convex there or `p` lies at a pole; otherwise the following of the crest and
    /// its band.
    fn seek_crest_through(&self, p: &GuidePoint) -> bool {
        let side = match self.way() {
            Way::Sections(side, _) => side,
            Way::Implicit(implicit) => implicit.other(),
            Way::General | Way::Tubes(_) => self.crest_side(),
        };
        let (at, foot) = (p.uv(side), p.uv(side.other()));
        let other = match self.surface_of(side.other()).implicit() {
            Some(level) => Other::Distance(level),
            None => Other::Foot(self.surface_of(side.other()), self.unrolled(side.other()).0),
        };
        // As for a piece: at a pole a crest in the parameters says nothing.
        if self
            .surface_of(side)
            .singularities(Box2::new(at, at))
            .iter()
            .any(|line| line.kind == SingularityKind::Pole)
        {
            return false;
        }
        let Some((gap, across)) = Gap::across(self.surface_of(side), other, at, Some(foot)) else {
            return false;
        };
        self.follow_crest(side, gap, across, at)
    }

    /// Follows the crest of `gap` across `across` through the point of it nearest across to `on`, over the range of
    /// the surface of `side`, decides its band and keeps it; nothing where `on` lies on a crest of this side found
    /// before, decided or not (the same touch again). True if its band is decided.
    ///
    /// # Cost
    /// The following of the crest and its band.
    fn follow_crest(&self, side: Side, gap: Gap<'s>, across: ParameterAxis, on: Vec2) -> bool {
        if self
            .crests
            .borrow()
            .iter()
            .any(|c| c.side == side && c.crest.passes(on))
        {
            return false;
        }
        // In a periodic direction the search does not bound, the crest runs on across the seam.
        let (range, periods) = self.unrolled(side);
        let anywhere = (f64::INFINITY, (f64::NEG_INFINITY, f64::INFINITY));
        let Some(mut crest) = Crest::follow(gap, across, on, range, periods, anywhere, self.tol) else {
            return false;
        };
        let (lo, hi) = crest.range();
        let parts = crest.decided().ok();
        let decided = parts.is_some();
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.crest", || {
            (
                format!(
                    "a crest over [{lo}, {hi}] across {across:?}: {}",
                    parts
                        .as_ref()
                        .map_or("its band is not decided".to_string(), |p| format!("{p:?}"))
                ),
                Vec::new(),
            )
        });
        self.crests.borrow_mut().push(FoundCrest { side, crest, parts });
        decided
    }

    /// What the rectangle `piece` of the parameter plane of the surface of `side` is against the other surface, where
    /// that has a signed distance: lying on it, at the rim of where the surfaces lie on each other, apart from it as
    /// a whole, or none of these.
    ///
    /// One certificate of the gap over the piece ([`Gap::banded`]) says whether it lies within the band of the
    /// tolerance as a whole, beyond it as a whole, or whether it may cross the other surface (its enclosure holds
    /// zero: nothing is said, the rims of the piece are searched for the branch). Then the definition of a region is
    /// asked at the middle and the corners of the piece ([`Gap::lies_at`]):
    ///
    /// - **lying**: within the band as a whole, and the surfaces agree at all five places;
    /// - **rim**: the surfaces do not cross over the piece, at least one of the places lies within the band, and each
    ///   place within the band either agrees or has a point of a region beside it ([`Search::beside_region`]): the
    ///   surfaces stay within the tolerance of each other from the region to there;
    /// - **apart**: beyond the band as a whole.
    ///
    /// A piece that lies or lies at a rim with a place where the surfaces agree records the region of the result.
    ///
    /// # Cost
    /// A ribbon and its certificate, up to five jets of the gap with the curvatures of both surfaces, and per place
    /// within the band where the surfaces do not agree what [`Search::beside_region`] asks: one place in the zone of
    /// a touch, where the piece is done, else its probes.
    pub(super) fn seek_flat(&self, side: Side, piece: Box2) -> Flat {
        let Some(level) = self.surface_of(side.other()).implicit() else {
            return Flat::Open;
        };
        let surface = self.surface_of(side);
        let gap = Gap::new(surface, Other::Distance(level), 1.0);
        let within = match gap.banded(piece, self.tol) {
            Banded::Beyond => return Flat::Apart,
            Banded::Unknown => return Flat::Open,
            Banded::Within => true,
            // The surfaces may cross over the piece: its rims are searched for the branch.
            Banded::Open(range) if proven_sign(range.lo(), range.hi()) == Ordering::Equal => return Flat::Open,
            Banded::Open(_) => false,
        };
        let places = [
            piece.center(),
            piece.min,
            piece.max,
            Vec2::new(piece.min.x, piece.max.y),
            Vec2::new(piece.max.x, piece.min.y),
        ];
        let mut all = true;
        // A place within the band: without one, what of the piece lies within the band is not seen, and nothing is
        // said of it.
        let mut seen = false;
        let mut region = None;
        for uv in places {
            let Some(lies) = gap.lies_at(uv, None, self.uv(side), self.region.space.diagonal(), self.tol) else {
                return Flat::Open;
            };
            seen |= lies.in_band;
            if lies.in_band && lies.equal {
                region.get_or_insert(uv);
                continue;
            }
            all = false;
            // A place within the band that neither agrees nor has a region beside it: the piece is none of these,
            // whatever its other places say.
            if lies.in_band && !self.beside_region(&gap, side, uv, &lies) {
                return Flat::Open;
            }
        }
        let flat = if within && all {
            Flat::Lying
        } else if seen {
            Flat::Rim
        } else {
            Flat::Open
        };
        if let (Some(uv), true) = (region, flat != Flat::Open) {
            let mut lying = self.lying.borrow_mut();
            if lying.is_none() {
                *lying = Some(surface.eval(uv.x, uv.y));
            }
        }
        flat
    }

    /// True if a point of a region lies beside the point `uv` of the surface of `side`, a point within the band at
    /// which the surfaces do not agree (`lies`): within [`REGION_REACH`] times the width of the zone of the difference
    /// of the curvatures there, along the gradient of the gap by arc length or against it, at one of
    /// [`REGION_PROBES`] places on each side. The surfaces then stay within the tolerance of each other from the
    /// region to the point: it lies at the rim of the region, where the surfaces part or cross.
    ///
    /// A place beyond the range is asked at the nearest place of the range, on its rim: from a point on a rim of the
    /// range the gradient leads out of it wherever it is not exactly along that rim, as the rounding of a fitted
    /// surface makes it, and the region beside the point is then found along the rim.
    ///
    /// False without asking where the gap is steeper at the point than its curvature turns it within that reach,
    /// slope > bend · reach: the normals agree at no place within the reach then. False too where the gap curves within
    /// the least size of a feature ([`pm_numerics::is_regular_within`]): no region lies where a surface does, and the
    /// reach there is below that size.
    ///
    /// False after one place where the point lies in the zone of a touch: the place where the gap loses its slope
    /// across the direction of its largest curvature by its second order, one Newton step ([`Lies::critical`]), lies
    /// within the reach and within the band and keeps [`TOUCH_KEEPS_CURVATURE`] of the curvature of the gap.
    ///
    /// # Cost
    /// One jet of the gap with the curvatures of both surfaces in the zone of a touch, else up to twice
    /// [`REGION_PROBES`] more.
    fn beside_region(&self, gap: &Gap<'_>, side: Side, uv: Vec2, lies: &Lies) -> bool {
        let surface = self.surface_of(side);
        let d = surface.derivatives(uv.x, uv.y, 1);
        let (su, sv) = (d.at(1, 0), d.at(0, 1));
        // The direction of the steepest change of the gap by arc length, in the parameter plane.
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        if sign_of_bound(det) != Ordering::Greater || sign_of_bound(lies.bend) != Ordering::Greater {
            return false;
        }
        // A gap that curves within the least size of a feature: a fold or the neighbourhood of a pole of a surface,
        // where nothing is a region and the reach is a few tolerances.
        if !is_regular_within(lies.bend, self.tol) {
            return false;
        }
        let steepest = Vec2::new(
            (g * lies.slope.x - f * lies.slope.y) / det,
            (e * lies.slope.y - f * lies.slope.x) / det,
        );
        let speed = (su * steepest.x + sv * steepest.y).length();
        if sign_of_bound(speed) != Ordering::Greater {
            return false;
        }
        let reach = REGION_REACH * second_order_reach(lies.bend, self.tol);
        // Over the reach the curvature of the gap turns its slope by at most bend · reach. A gap that is steeper at
        // the point has no place within the reach at which the normals agree: the surfaces cross here, however near
        // a region is. Nothing is asked then, which is every crossing at an angle that is not flat.
        let turned = lies.bend * reach;
        if compare_exact(
            speed,
            turned,
            "the slope of a gap against what its curvature turns it by within a reach, a bound of the search",
        ) == Ordering::Greater
        {
            return false;
        }
        let range = self.uv(side);
        let size = self.region.space.diagonal();
        // The place at which the gap has no slope across the direction of its largest curvature by its second order,
        // one Newton step ([`Lies::critical`]). Within the band with nearly the curvature of the gap here, it lies on
        // the line of a touch, in whose zone this point lies: the curvatures of the surfaces differ along the whole
        // zone, and no region lies in it.
        if let Some(step) = lies.critical {
            let within_reach = compare_exact(
                (su * step.x + sv * step.y).length(),
                reach,
                "a Newton step of the gap against the reach of the search, a bound of the search",
            ) != Ordering::Greater;
            let critical = within_reach
                .then(|| gap.lies_at(range.held(uv + step), None, range, size, self.tol))
                .flatten();
            if let Some(there) = critical.filter(|there| there.in_band) {
                if there.equal {
                    return true;
                }
                let kept = compare_exact(
                    there.bend,
                    TOUCH_KEEPS_CURVATURE * lies.bend,
                    "the curvature of a gap at its critical point against a part of that beside it, a choice of the \
                     search: the bound is the decision",
                ) == Ordering::Greater;
                if kept {
                    return false;
                }
            }
        }
        [1.0, -1.0].into_iter().any(|way| {
            (1..=REGION_PROBES).any(|k| {
                let at = range.held(uv + steepest * (way * reach * (k as f64 / REGION_PROBES as f64) / speed));
                gap.lies_at(at, None, range, size, self.tol)
                    .is_some_and(|there| there.in_band && there.equal)
            })
        })
    }

    /// True if the search found a region and the point `p` lies in it or at its rim ([`Search::beside_region`]): a
    /// crossing of the surfaces there is the rim of the region, no branch of its own, and a touch along a rim of a
    /// range there is the region seen along that rim.
    ///
    /// # Cost
    /// Nothing without a region; else a jet of the gap and the probes of [`Search::beside_region`].
    fn at_region(&self, p: &GuidePoint) -> bool {
        if self.lying.borrow().is_none() {
            return false;
        }
        [Side::A, Side::B].into_iter().any(|side| {
            let Some(level) = self.surface_of(side.other()).implicit() else {
                return false;
            };
            let gap = Gap::new(self.surface_of(side), Other::Distance(level), 1.0);
            let uv = p.uv(side);
            gap.lies_at(uv, None, self.uv(side), self.region.space.diagonal(), self.tol)
                .is_some_and(|lies| (lies.in_band && lies.equal) || self.beside_region(&gap, side, uv, &lies))
        })
    }

    /// The side in whose parameter plane the general way follows a crest of the gap, the other surface entering by
    /// the feet on it: the surface with more lines across which a derivative jumps in its range, a on a tie.
    ///
    /// # Cost
    /// The singular lines of both surfaces over their ranges, once per search of the general way.
    fn crest_side(&self) -> Side {
        let joints = |side: Side| {
            self.surface_of(side)
                .singularities(self.uv(side))
                .iter()
                .filter(|line| matches!(line.kind, SingularityKind::Joint(_)))
                .count()
        };
        if joints(Side::B) > joints(Side::A) {
            Side::B
        } else {
            Side::A
        }
    }

    /// The range of the search on the surface of `side`, unbounded in each periodic direction that the search does not
    /// bound, with the period of each such direction: what runs on across a seam there is followed across it.
    fn unrolled(&self, side: Side) -> (Box2, [Option<f64>; 2]) {
        let surface_periods = self.surface_of(side).periods();
        let index = side.index();
        let mut range = self.uv(side);
        let mut periods = [None; 2];
        for (axis, period) in [surface_periods.0, surface_periods.1].into_iter().enumerate() {
            if !self.bounded[index][axis] {
                periods[axis] = period;
                range.min = range.min.with_component(axis, f64::NEG_INFINITY);
                range.max = range.max.with_component(axis, f64::INFINITY);
            }
        }
        (range, periods)
    }

    /// What the crests with a decided band give the result: the touches along them go to `touches`, the starts of the
    /// branches on both sides of a crest where the least gap lies below the band to `starts`, the points where two
    /// branches cross within the tolerance to `candidates`, which the classification of the singular points resolves
    /// into a junction with its four half branches ([`Search::crossing`]), and the points where the surfaces touch in
    /// a point are returned.
    ///
    /// A branch beside a crest lies in the region only where its points lie in the ranges of both surfaces, and the
    /// band of the crest knows nothing of the range of the other surface. Over a stretch below the band the branch of
    /// a side is cut at the places where it crosses a rim of a range: those among `explained`, the start points the
    /// search found in the parts the crests explain, and those of the rims through the part the crest explains over
    /// the stretch ([`Search::rim_crossings_beside`]), which no way searches, since the pieces a crest explains fall
    /// away before their rims are. Between two such places next to each other, and between one and an end of the
    /// stretch, the branch lies in the region as a whole or not at all. Each of these pieces has its start at its
    /// middle, where that lies in the ranges ([`Search::within_ranges`]). Without such a place the branch of the side
    /// has the one start at the middle of the stretch, or none. The crest starts the branches beside it, with the rims
    /// as the cuts; the start points on the rims are not traced from.
    ///
    /// A touch along a crest whose curve on the other surface cannot be fitted is an undecided region over the box of
    /// the crest there. A stretch of a touch whose ends and middle lie within the minimum size of a feature of each
    /// other is no object, and gives nothing.
    ///
    /// A stretch of a touch that ends at borders of the band on both sides and holds a point of the hints `touching` is
    /// that point, not a branch: over such a stretch a short touch along a curve and a touch in a point with that zone
    /// describe the same points, and the caller knows the touch in the point. The branches beside the crest next to it
    /// end in that point, as at a crossing found on the crest, not at the border of the stretch. Without the hint it is
    /// the stretch. A stretch that reaches an end of the range of the crest is a touch along a curve whatever the hints
    /// say.
    ///
    /// # Errors
    /// Those of [`Search::rim_crossings_beside`].
    ///
    /// # Cost
    /// Per touch along a crest the fit of its curve on the other surface; per stretch below the band two root
    /// searches across; per turn [`Search::turn_at`].
    fn crest_results(
        &self,
        hints: &Hints,
        explained: &[GuidePoint],
        touches: &mut Vec<Raw>,
        starts: &mut Vec<GuidePoint>,
        candidates: &mut Vec<Candidate>,
    ) -> Result<Vec<IntersectionPoint>, IntersectionError> {
        let mut points = Vec::new();
        let crests = self.crests.borrow();
        for (number, found) in crests.iter().enumerate() {
            let Some(parts) = &found.parts else {
                continue;
            };
            let (surface, other) = (self.surface_of(found.side), self.surface_of(found.side.other()));
            // What lies in the ribbon of a crest found before is decided by that one: the same touch from another
            // start, or a second crest across it through the same point.
            let earlier = |uv: Vec2| {
                crests[..number]
                    .iter()
                    .any(|c| c.side == found.side && c.parts.is_some() && c.crest.explains_point(uv))
            };
            let guide = |uv: Vec2| self.beside(found, uv);
            // The turns of this crest, each with the place of its zero and its zone, and the stretches below the band
            // that have no start within the ranges: each asked for its branches, and neither side of the crest gave
            // one.
            let mut turns: Vec<(f64, (f64, f64))> = Vec::new();
            let mut unstarted: Vec<(f64, f64)> = Vec::new();
            // The stretches that are a point of the hints `touching`, no touch along the crest.
            let mut known_points: Vec<(f64, f64)> = Vec::new();
            // Where a branch beside the crest ends at the border `border` of a turn whose zero lies at `s`: where the
            // crest lies on a rim of its range there, in the point of the crest at the zero. The branch cannot turn
            // round on the crest, whose other side lies beyond the rim: it leaves the range in that point, where the
            // surfaces cross too flatly for a guide to reach it.
            let turn_stop = |s: f64, border: f64| {
                found
                    .crest
                    .on_rim_at(s)
                    .then(|| self.crest_stop(found, s, border, false))
            };
            for part in parts {
                let (from, to) = part.extent();
                if earlier(found.crest.at(from + (to - from) / 2.0)) {
                    continue;
                }
                match *part {
                    CrestPart::Along { s0, s1, gap } => {
                        // The touch of the pieces: the crest was followed within the range of its side
                        // ([`Search::unrolled`]), so the stretch lies on the piece, never on the continuation of its
                        // surface. A stretch whose ends and middle lie within the minimum size of each other is no
                        // object.
                        let ends = [s0, (s0 + s1) / 2.0, s1].map(|s| guide(found.crest.at(s)).position);
                        if ends[0].coincides(ends[2], self.min_size()) && ends[0].coincides(ends[1], self.min_size()) {
                            continue;
                        }
                        // A touch along the whole of a crest that comes round is closed.
                        let whole = found.crest.range();
                        let between_borders = !same_parameter(s0, whole.0) && !same_parameter(s1, whole.1);
                        let along = found.crest.across().other().index();
                        let known_point = between_borders
                            && hints.touching.iter().any(|&h| {
                                let p = &self.through[h];
                                let uv = p.uv(found.side);
                                found.crest.explains_point(uv)
                                    && crest_holds(found.crest.periods()[along], uv.component(along), (s0, s1))
                            });
                        if known_point {
                            known_points.push((s0, s1));
                            continue;
                        }
                        let closed =
                            found.crest.is_closed() && same_parameter(s0, whole.0) && same_parameter(s1, whole.1);
                        // Piece by piece, where the crest runs along a rim over a part of the stretch only; a piece
                        // without a curve leaves the whole stretch undecided.
                        let pieces = found.crest.curves_over(s0, s1);
                        let (before, one) = (touches.len(), pieces.len() == 1);
                        let mut touched = !pieces.is_empty();
                        for (a, b, curve) in pieces {
                            touched &= match curve {
                                // Along a rim of the range: what that rim has in common with the other surface, as
                                // for every rim.
                                CrestCurve::Rim(at) => {
                                    let line = RimLine {
                                        side: found.side,
                                        axis: found.crest.across().other(),
                                        at,
                                    };
                                    self.rim_touch(line, (a, b), touches)
                                }
                                CrestCurve::Spline(on_surface) => {
                                    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(
                                        surface.clone(),
                                        on_surface.clone(),
                                    )));
                                    match curve.pcurve_on(other, a, b, false) {
                                        Ok((on_other, fitted)) => {
                                            let [pcurve_a, pcurve_b] = found.side.in_order(on_surface, on_other);
                                            touches.push(Raw {
                                                deviation: larger_exact(
                                                    gap.largest_magnitude(),
                                                    fitted,
                                                    "deviations of a touch, the largest of which bounds all; a tie \
                                                     changes nothing",
                                                ),
                                                ..Raw::exact(
                                                    curve,
                                                    pcurve_a,
                                                    pcurve_b,
                                                    (a, b),
                                                    closed && one,
                                                    Contact::Tangential,
                                                )
                                            });
                                            true
                                        }
                                        Err(_) => false,
                                    }
                                }
                            };
                        }
                        if !touched {
                            touches.truncate(before);
                        }
                        if !touched {
                            let ends = [guide(found.crest.at(s0)), guide(found.crest.at(s1))];
                            self.undecided_over(&ends, UncertainReason::Tracing);
                        }
                    }
                    CrestPart::Touch { s, .. } => {
                        let p = guide(found.crest.at(s));
                        // A touch whose foot lies beyond the range of the other surface is none of the region.
                        if !self.within_ranges(&p) {
                            continue;
                        }
                        points.push(p.as_result(PointKind::Touching));
                    }
                    // Two branches cross there within the tolerance: a candidate of a singular point.
                    CrestPart::Saddle { s, .. } => {
                        let point = guide(found.crest.at(s));
                        if self.within_ranges(&point) {
                            candidates.push(Candidate {
                                point,
                                ends: Vec::new(),
                            });
                        }
                    }
                    // One branch turns round there: traced from the stretch below the band beside it, or, where that
                    // has no start within the ranges, from where it leaves them (below). On a rim of its range the
                    // branch leaves it instead, in the zero: there the rim crosses the other surface.
                    CrestPart::Turn { s, zone } => {
                        if found.crest.on_rim_at(s) {
                            turns.push((s, zone));
                        } else {
                            let at = self.turn_at(found, s, zone);
                            turns.push((at, zone));
                            self.crest_turns.borrow_mut().push(CrestTurn {
                                crest: number,
                                at,
                                zone,
                                stop: None,
                            });
                        }
                    }
                }
            }
            let borders = |(s0, s1): (f64, f64), border: f64| same_parameter(s0, border) || same_parameter(s1, border);
            let at_known_point = |border: f64| known_points.iter().any(|&stretch| borders(stretch, border));
            for (a, b) in found.crest.below(parts) {
                let middle = a + (b - a) / 2.0;
                if earlier(found.crest.at(middle)) {
                    continue;
                }
                // Where the stretch borders a touch along the crest, the branches end in the point of the crest there.
                let touch_at = |border: f64| {
                    parts.iter().find_map(|part| match *part {
                        CrestPart::Along { s0, s1, .. } if borders((s0, s1), border) && !at_known_point(border) => {
                            Some((s0, s1))
                        }
                        _ => None,
                    })
                };
                let stop = |border: f64| {
                    touch_at(border)
                        .map(|_| self.crest_stop(found, border, border, true))
                        .or_else(|| {
                            turns
                                .iter()
                                .find(|(_, zone)| same_parameter(zone.0, border) || same_parameter(zone.1, border))
                                .and_then(|&(s, _)| turn_stop(s, border))
                        })
                };
                // Beside a crossing of two branches the stretch has its branches from the resolution of the crossing,
                // which traces each half branch from the crossing itself: no start in the piece of the stretch that
                // borders the crossing. Where a branch leaves the ranges on its way along the stretch, what lies
                // beyond that is another branch, which the crossing does not reach, and has its start here. A point of
                // the hints `touching` beside such a stretch is a crossing: the surfaces cross on both sides of the
                // crest up to it.
                let crossing_at = |border: f64| {
                    let is_saddle =
                        |part: &CrestPart| matches!(*part, CrestPart::Saddle { zone, .. } if borders(zone, border));
                    at_known_point(border) || parts.iter().any(is_saddle)
                };
                let crossings = [crossing_at(a), crossing_at(b)];
                let stops = [stop(a), stop(b)];
                for (border, stop) in [a, b].into_iter().zip(stops) {
                    if let (Some(touch), Some(stop)) = (touch_at(border), stop) {
                        self.touch_borders.borrow_mut().push(TouchBorder {
                            crest: number,
                            touch,
                            stop,
                        });
                    }
                }
                let along = found.crest.across().other();
                let period = found.crest.periods()[along.index()];
                let before = starts.len();
                let on_rims = self.on_rims_beside(found, explained, (a, b))?;
                for above in [false, true] {
                    // Where the branch of this side crosses a rim of a range, along the crest.
                    let mut cuts: Vec<f64> = on_rims
                        .iter()
                        .filter_map(|p| found.crest.locate(p.uv(found.side)))
                        .filter(|&(s, side)| side == above && crest_holds(period, s, (a, b)))
                        .map(|(s, _)| s)
                        .collect();
                    cuts.sort_by(|x, y| compare_exact(*x, *y, "parameters along a crest, in their order"));
                    let ends: Vec<f64> = [a].into_iter().chain(cuts).chain([b]).collect();
                    for piece in ends.windows(2).filter(|piece| !same_parameter(piece[0], piece[1])) {
                        if (crossings[0] && same_parameter(piece[0], a))
                            || (crossings[1] && same_parameter(piece[1], b))
                        {
                            continue;
                        }
                        let at = piece[0] + (piece[1] - piece[0]) / 2.0;
                        // The side of a crossing by where it lies on its line across against the crest there: it
                        // may lie beyond the part the crest explains, where the crest does not place a point
                        // ([`Crest::locate`]).
                        let across = found.crest.across().index();
                        let on_crest = found.crest.at(at).component(across);
                        let on_side = found.crest.crossings(at).into_iter().find(|uv| {
                            let beyond = compare_exact(
                                uv.component(across),
                                on_crest,
                                "a crossing beside a crest against the crest on the same line across, for its side",
                            ) == Ordering::Greater;
                            beyond == above
                        });
                        let Some(uv) = on_side else {
                            continue;
                        };
                        let start = guide(uv);
                        // A piece beyond the range of a surface is none of the region.
                        if !self.within_ranges(&start) {
                            continue;
                        }
                        self.beside_crests.borrow_mut().push(BesideCrest {
                            start,
                            crest: number,
                            stretch: (a, b),
                            above,
                            traced: false,
                            stops,
                        });
                        starts.push(start);
                    }
                }
                if starts.len() == before {
                    unstarted.push((a, b));
                }
            }
            // A turn beside a stretch below the band that has no start within the ranges: in the middle of the stretch
            // the branch lies beyond the ranges or beyond what the crest explains. Its two arms have their starts
            // beside the turn, over the half of the zone below the band. Where the surfaces touch in the turn no guide
            // passes it, and each arm that reaches the border of the zone within the ranges starts there; one guide
            // runs over both arms of any other turn, from wherever it started. An arm that leaves the ranges before
            // the border (a range across narrower than the zone) starts where it does, at a rim of a range that crosses
            // the other surface within the zone. On the crest itself the surfaces cross too flatly for a start. The
            // arms end as every branch beside the crest does.
            let along = found.crest.across().other();
            let period = found.crest.periods()[along.index()];
            for (s, zone) in turns {
                // The half of the zone on the side of the stretch without a start, its border to that stretch, and the
                // stop at the zero.
                let after = unstarted.iter().any(|&(a, _)| same_parameter(a, zone.1));
                let before = unstarted.iter().any(|&(_, b)| same_parameter(b, zone.0));
                let (stretch, border, stops) = if after {
                    ((s, zone.1), zone.1, [turn_stop(s, zone.1), None])
                } else if before {
                    ((zone.0, s), zone.0, [None, turn_stop(s, zone.0)])
                } else {
                    continue;
                };
                let at_border = if self.may_be_singular(&guide(found.crest.at(s))) {
                    found.crest.crossings(border)
                } else {
                    Vec::new()
                };
                let on_rims = self.on_rims_beside(found, explained, zone)?;
                for start in at_border.into_iter().map(guide).chain(on_rims) {
                    let Some((_, above)) = found
                        .crest
                        .locate(start.uv(found.side))
                        .filter(|&(at, _)| crest_holds(period, at, stretch))
                    else {
                        continue;
                    };
                    if !self.within_ranges(&start) {
                        continue;
                    }
                    self.beside_crests.borrow_mut().push(BesideCrest {
                        start,
                        crest: number,
                        stretch,
                        above,
                        traced: false,
                        stops,
                    });
                    starts.push(start);
                }
            }
        }
        Ok(points)
    }

    /// Where along the crest `found` the branch turns round whose turn was found at `s`, on no rim of the range of the
    /// crest, with the zone `zone` ([`CrestPart::Turn`]): at the point of the hints `through` that lies on the crest
    /// within that zone, the nearest to `s`, or at `s` where none does. A point of both surfaces on the crest is a zero
    /// of the least gap, and the zone holds one: the caller knows its place better than the gap tells it. The root
    /// search ends where the gap is zero to its accuracy, and a gap that leaves zero to the third order is that over
    /// some thousandths of a millimetre: along the contact curve of a circular blend beyond the one of a
    /// curvature-continuous blend it crosses on their common support, where their cut ends in the crossing.
    ///
    /// On a rim no branch turns round. It leaves the range there, where the rim crosses the other surface, and a point
    /// of the hints on that rim within the tolerance is a place beside that crossing: none moves the turn.
    ///
    /// # Cost
    /// Per point of the hints its place against the crest; an evaluation, a projection and a point of the crest for one
    /// within the zone.
    fn turn_at(&self, found: &FoundCrest<'_>, s: f64, zone: (f64, f64)) -> f64 {
        let along = found.crest.across().other().index();
        let period = found.crest.periods()[along];
        self.through
            .iter()
            .filter_map(|p| {
                let (at, _) = found.crest.locate(p.uv(found.side))?;
                let within = crest_holds(period, at, zone);
                let on_crest = || {
                    let there = self.beside(found, found.crest.at(at)).position;
                    there.coincides(p.position, self.tol)
                };
                (within && on_crest() && !found.crest.on_rim_at(at)).then_some(at)
            })
            .min_by(|x, y| {
                compare_exact(
                    (x - s).abs(),
                    (y - s).abs(),
                    "distances of hints along a crest from the zero found, the nearest of which is taken; on a tie the \
                     first",
                )
            })
            .unwrap_or(s)
    }

    /// The stop of the branches beside the crest `found` at its place `at`, for branches that come to it over the border
    /// `border` of a part of the crest: the point of the crest there, with the largest distance of the branches at that
    /// border from it as the reach; `joined` as in [`CrestStop`].
    ///
    /// # Cost
    /// A point of the crest on both surfaces and the two root searches across at the border.
    fn crest_stop(&self, found: &FoundCrest<'_>, at: f64, border: f64, joined: bool) -> CrestStop {
        let surface = self.surface_of(found.side);
        let point = self.beside(found, found.crest.at(at));
        let reach = largest_exact(
            found
                .crest
                .crossings(border)
                .into_iter()
                .map(|uv| surface.eval(uv.x, uv.y).dist(point.position)),
            0.0,
            "distances of the branches at a border from the point they end in, the largest of which sets the zone",
        );
        CrestStop { point, reach, joined }
    }

    /// The places where a branch beside the crest `found` may cross a rim of a range over the stretch `stretch` along
    /// it: those among `explained`, the start points in the parts the crests explain, that lie on a rim, then those of
    /// the rims through the part this crest explains there ([`Search::rim_crossings_beside`]).
    ///
    /// # Errors
    /// Those of [`Search::rim_crossings_beside`].
    ///
    /// # Cost
    /// That of [`Search::rim_crossings_beside`], and the rims of both ranges per point of `explained`.
    fn on_rims_beside(
        &self,
        found: &FoundCrest<'_>,
        explained: &[GuidePoint],
        stretch: (f64, f64),
    ) -> Result<Vec<GuidePoint>, IntersectionError> {
        let on_rim = |p: &&GuidePoint| {
            [Side::A, Side::B]
                .into_iter()
                .any(|side| self.at_rim(side, Box2::new(p.uv(side), p.uv(side))))
        };
        let crossings = self.rim_crossings_beside(found, stretch)?;
        Ok(explained.iter().filter(on_rim).copied().chain(crossings).collect())
    }

    /// The points where the rims of the ranges of both surfaces cross the other surface in the part of its ribbon
    /// that the crest `found` explains over the stretch `stretch` along it: each parameter line at a bound of the
    /// range of the other surface ([`Search::range_rims`]) against the surface of the crest over the rectangle that
    /// holds that part ([`Crest::explained_over`]), and each bound of the range of the surface of the crest that runs
    /// along the crest through that rectangle, over the stretch, against the other surface over its range.
    ///
    /// The pieces a crest explains fall away from the subdivision before their rims are searched, so the bounds of
    /// the ranges are searched here where a crest has branches beside it. The touches along those lines are left to
    /// the band of the crest.
    ///
    /// # Errors
    /// Those of [`Search::curve_starts`].
    ///
    /// # Cost
    /// One intersection of a parameter line with a surface per bound of the range of the other surface, at most four,
    /// each over a rectangle of the size of the stretch; rarely one more per bound of the own range along the crest.
    fn rim_crossings_beside(
        &self,
        found: &FoundCrest<'_>,
        (a, b): (f64, f64),
    ) -> Result<Vec<GuidePoint>, IntersectionError> {
        let (side, other) = (found.side, found.side.other());
        let (own, opposite) = (self.uv(side), self.uv(other));
        let part = found.crest.explained_over(a, b);
        let mut crossings = Vec::new();
        // The band of the crest says where the surfaces touch: a touch along a rim found here is not asked.
        let mut touches = Vec::new();
        let against = part.intersection(&own);
        if !against.is_empty() {
            for line in self.range_rims(other) {
                let axis = line.axis.index();
                let rim = Rim {
                    line,
                    t0: opposite.min.component(axis),
                    t1: opposite.max.component(axis),
                    other: against,
                };
                self.line_starts(line, &[rim], against, &mut crossings, &mut touches)?;
            }
        }
        let (along, across) = (found.crest.across().other(), found.crest.across().index());
        let (t0, t1) = (
            larger_exact(
                a,
                own.min.component(along.index()),
                "the start of a stretch of a crest and of the range it lies in, the later of which starts the rim",
            ),
            smaller_exact(
                b,
                own.max.component(along.index()),
                "the end of a stretch of a crest and of the range it lies in, the earlier of which ends the rim",
            ),
        );
        if compare_exact(t0, t1, "the ends of the piece of a rim along a crest, in their order") != Ordering::Less {
            return Ok(crossings);
        }
        for line in self.range_rims(side).filter(|line| {
            line.axis == along
                && compare_exact(
                    line.at,
                    part.min.component(across),
                    "a bound of a range against the lower side of what a crest explains",
                ) != Ordering::Less
                && compare_exact(
                    line.at,
                    part.max.component(across),
                    "a bound of a range against the upper side of what a crest explains",
                ) != Ordering::Greater
        }) {
            let Some(curve) = self.pair.surface(side).parameter_line(line.axis, line.at) else {
                continue;
            };
            let rim = Rim {
                line,
                t0,
                t1,
                other: opposite,
            };
            self.curve_starts(&curve, rim, None, &[rim], &mut crossings, &mut touches)?;
        }
        Ok(crossings)
    }

    /// Traces from every start point (and every point of the hints `through`) that lies on no branch yet, nor on what a
    /// branch has beyond a point of the hints it ends at ([`Walked::tails`]), then classifies the singular points:
    /// steps 4 to 6 of the module. The touches along rims (see
    /// [`Search::line_starts`]) are branches from the start, cut to the parameter ranges of the region; with
    /// `rims_searched` those along the rims of the region and the contact curves are among them already
    /// ([`Search::bottom_touch`]).
    ///
    /// A start whose guide takes no step from its seed one way while it runs on the other way, and stops there at a
    /// singular end whose critical point is no place of a singular point (the surfaces cross cleanly there,
    /// [`Search::may_be_singular`], and no pole, [`Search::at_pole`]), is put back behind the other starts and traced
    /// only if no branch traced from them holds it: its seed lies where the march cannot leave it that way, not at a
    /// singular point.
    fn trace(
        &self,
        starts: Vec<GuidePoint>,
        candidates: Vec<Candidate>,
        touches: Vec<Raw>,
        hints: &Hints,
        zones: &[KnownTouch],
        rims_searched: bool,
    ) -> Result<Geometry, IntersectionError> {
        // The points of the hints first: of two starts within the tolerance the earlier one is kept, and a point of
        // the hints is the exact event where a rim of a face crosses the other surface.
        let starts = self.through.iter().copied().chain(starts).collect();
        self.trace_from(starts, candidates, touches, hints, zones, rims_searched)
    }

    /// [`Search::trace`] from the start points `starts` alone, in the order of their rank (of two within the
    /// tolerance the earlier one is kept): for a search in which not every point of the hints is a start
    /// ([`Search::traced_through`]).
    ///
    /// # Errors
    /// As for [`Search::trace`].
    fn trace_from(
        &self,
        starts: Vec<GuidePoint>,
        mut candidates: Vec<Candidate>,
        mut touches: Vec<Raw>,
        hints: &Hints,
        zones: &[KnownTouch],
        rims_searched: bool,
    ) -> Result<Geometry, IntersectionError> {
        let before = starts.len();
        let mut starts = self.cleaned(starts, &touches, hints);
        // The starts beside a crest before every other: their branches end where a touch along the crest begins, and a
        // start elsewhere on such a branch, traced first, would run on past that point.
        starts.sort_by_key(|start| !self.beside_crests.borrow().iter().any(|b| b.start == *start));
        self.step_clean(before, &starts);
        let mut branches: Vec<Raw> = Vec::new();
        self.touch_branches(&touches, &mut branches)?;
        let mut known: Vec<Known> = branches.iter().map(|r| Known::of(r, self.tol)).collect();
        let mut tails: Vec<Raw> = Vec::new();
        let mut queue: Vec<(GuidePoint, bool)> = starts.into_iter().map(|s| (s, true)).collect();
        let mut next = 0;
        while next < queue.len() {
            let (start, deferrable) = queue[next];
            next += 1;
            let on_known = |p: &GuidePoint, branches: &[Raw]| {
                branches
                    .iter()
                    .zip(&known)
                    .any(|(r, k)| k.holds(r, p.position, self.tol, |t| self.at_places_of(p, r, t)))
                    || tails
                        .iter()
                        .any(|r| foot_on_raw(r, p.position, self.tol).is_some_and(|t| self.at_places_of(p, r, t)))
            };
            if on_known(&start, &branches) {
                self.step_skipped("lies on a branch already traced", &start);
                continue;
            }
            if self.in_undecided(&start) {
                self.step_skipped("lies in an undecided region", &start);
                continue;
            }
            // At a pole the parameters of its surface do not determine the tangent of a branch, and the corrector is
            // singular there; every branch through the pole is traced from a start elsewhere and its march ends at the
            // pole (see the local procedure at a pole in the module).
            if self.at_pole(&start) {
                self.step_skipped("lies at a pole", &start);
                continue;
            }
            // In a capsule or the zone of an end the surfaces meet only in the touch about its point: a start there is
            // one with it.
            let seed = if zones.iter().any(|zone| zone.explains(start.position)) {
                None
            } else {
                pm_trace::Trace::detail(|| self.seed(&start))
            };
            self.step_seed(&start, seed.as_ref());
            let Some(seed) = seed else {
                // In the part a crest explains the surfaces meet as its band says (along it, in a point, crossing or
                // turning round), each with its own result. A start there without a seed lies in the zone of one of
                // those and is no singular point of its own: a point of the hints or a rim of a range that crosses
                // the other surface within the zone of a turn, whose branch lies beyond the range.
                if self.in_crest_at(&start) {
                    self.step_skipped("lies in the part a crest explains", &start);
                    continue;
                }
                // Where the surfaces lie on each other they have nothing else in common, and the region is the
                // result: a point of the hints in it or at its rim is no singular point either. The start points of
                // the search fall away there before they come here; a round that lay on the cylinder it was to be
                // cut by, asked through the corners of its face, failed as surfaces lying on each other.
                if self.at_region(&start) {
                    self.step_skipped("lies where the surfaces lie on each other", &start);
                    continue;
                }
                candidates.push(Candidate {
                    point: start,
                    ends: Vec::new(),
                });
                continue;
            };
            // Beside a crossing the band in which the surfaces lie within the tolerance is wide, and a start there
            // can lie farther than the tolerance from the branch its seed lies on. Beside a curve along which the
            // surfaces touch the band is as wide, and the direction n_a × n_b runs along that curve, where the
            // surfaces stay together: no branch starts there.
            if on_known(&seed, &branches)
                || !self.within_ranges(&seed)
                || self.on_touch(&seed, self.reaches(&seed).1, &touches, hints)
            {
                continue;
            }
            // On a fold of a surface no guide starts: the surfaces cut across there, but its rate along the tangent is
            // lost to rounding. That is no touch, and a branch through the fold is traced from a seed on either side.
            if self.pair.folds_at(seed) {
                self.step_skipped("lies on a fold of a surface", &start);
                continue;
            }
            let mut zones = self.zones_beside_crest(&start, &seed);
            let Walked {
                branch: mut walked,
                mut singular,
                tails: mut beyond,
            } = self.branch_with(seed, zones)?;
            // A turn of a crest the guide did not pass ends the branch in its point: traced again with that end.
            if let Some(raw) = &walked
                && let Some(at_turns) = self.zones_at_turns(raw, zones, &singular)
            {
                zones = at_turns;
                Walked {
                    branch: walked,
                    singular,
                    tails: beyond,
                } = self.branch_with(seed, zones)?;
            }
            // An end that ran into a touch along a crest ends at the border of that touch, as the branch from a start
            // beside the crest does: traced again with that end.
            if let Some(raw) = &walked
                && let Some(at_touches) = self.zones_at_touches(raw, zones, &singular)
            {
                zones = at_touches;
                Walked {
                    branch: walked,
                    singular,
                    tails: beyond,
                } = self.branch_with(seed, zones)?;
            }
            // An end in the zone of a border of a touch along a crest ends in the point of the crest there: no
            // singular point to classify. An end whose guide did not run into the point fixed for it stopped at a
            // singular point like any other.
            singular.retain(|&(end, p)| !ended_in(zones[end], p, self.tol));
            // The seed lies at the parameter 0 of its guide: an end there with a singular point is a walk that took no
            // step from it.
            let stuck = |end: usize, t: f64| {
                singular.iter().any(|&(e, p)| {
                    let c = self.critical_near(p);
                    e == end && !self.may_be_singular(&c) && !self.at_pole(&c)
                }) && compare_exact(t, 0.0, "an end of a walk against the parameter of its seed, both exact")
                    == Ordering::Equal
            };
            // A walk that takes no step from its seed either way has no curve to show: its branch has no pieces to
            // evaluate, not even at the seed, and both its ends lie at the seed. The checks below decide what it is.
            let ends = walked.as_ref().map_or((0.0, 0.0), |r| (r.t0, r.t1));
            let closed = walked.as_ref().is_some_and(|r| r.closed);
            if deferrable && !closed && (stuck(0, ends.0) || stuck(1, ends.1)) {
                self.step_skipped(
                    "its guide takes no step from its seed one way: traced after the others",
                    &start,
                );
                queue.push((start, false));
                continue;
            }
            let Some(raw) = walked else {
                self.step_skipped("its guide takes no step from its seed either way", &start);
                if singular.is_empty() {
                    // It leaves the parameter ranges both ways at its seed: a point of a bound, no edge.
                    continue;
                }
                // The guide takes no step from the seed: it lies at a singular point.
                candidates.push(Candidate {
                    point: self.critical_near(seed.position),
                    ends: Vec::new(),
                });
                continue;
            };
            // In the part of a ribbon a crest explains, the only branches over a stretch below the band are the two
            // beside the crest, traced before every other from their starts there: a branch from another start that
            // runs into the ribbon there, on the side of one of them, is that one, found again where the band of a
            // shallow crossing, τ / sin θ, is wider than the tolerance by which a start is told to lie on a branch.
            let beside = self.beside_crests.borrow().iter().position(|b| b.start == start);
            if beside.is_none() && self.runs_beside_crest(&raw) {
                self.step_skipped("runs beside a crest where its branch is traced", &start);
                continue;
            }
            if let Some(k) = beside {
                self.beside_crests.borrow_mut()[k].traced = true;
            }
            self.step_branch(branches.len(), &start, &seed, &raw);
            if !raw.closed
                && singular.is_empty()
                && !is_longer_than(&raw.curve, raw.t0, raw.t1, self.min_size())
                && !self.joins_hints(&raw)
            {
                // The branch leaves the parameter ranges both ways within the minimum size of its seed: it touches a
                // bound from outside or grazes it, and within the ranges it is no edge, only a point of the bound.
                continue;
            }
            for (end, p) in singular {
                candidates.push(Candidate {
                    point: self.critical_near(p),
                    ends: vec![(branches.len(), end)],
                });
            }
            known.push(Known::of(&raw, self.tol));
            branches.push(raw);
            tails.append(&mut beyond);
        }
        let count = candidates.len();
        let points = self.singular_points(candidates, &mut branches, &mut touches, hints, zones, rims_searched)?;
        self.step_singular(count, &points);
        Ok(Geometry {
            branches,
            regions: Vec::new(),
            points,
            uncertain: self.uncertain.borrow().clone(),
            feet: Vec::new(),
        })
    }

    /// Records an undecided region over the rectangles `uv_a` and `uv_b` with the box `space` and the reason `reason`
    /// (see [`UncertainRegion`]); its index among the regions of the search, which the result merges.
    ///
    /// # Cost
    /// One push.
    fn undecided(&self, uv_a: Box2, uv_b: Box2, space: Box3, reason: UncertainReason) -> usize {
        let mut regions = self.uncertain.borrow_mut();
        regions.push(UncertainRegion {
            uv_a,
            uv_b,
            space,
            reason,
        });
        regions.len() - 1
    }

    /// Records the undecided regions over the pairs of pieces `pieces` (a rectangle on a and one on b each), left open
    /// where the subdivision reached its limit ([`UncertainReason::PairLimit`]): merged where they touch or overlap on
    /// both surfaces ([`UncertainRegion::merged`]), each with the common part of the boxes of both surfaces over its
    /// rectangles as its space. A merged region whose boxes miss each other holds no common point and is no region.
    /// The pairs open at the limit are not judged any further.
    ///
    /// # Cost
    /// The merging, O(n²) for n pairs; per merged region the boxes of both surfaces over its rectangles.
    fn undecided_pieces(&self, pieces: impl Iterator<Item = [Box2; 2]>) {
        let open: Vec<UncertainRegion> = pieces
            .map(|[uv_a, uv_b]| UncertainRegion {
                uv_a,
                uv_b,
                space: self.region.space,
                reason: UncertainReason::PairLimit,
            })
            .collect();
        for region in UncertainRegion::merged(&open).0 {
            let space = self
                .a
                .bounding_box(region.uv_a)
                .intersection(&self.b.bounding_box(region.uv_b));
            if !space.is_empty() {
                self.undecided(region.uv_a, region.uv_b, space, region.reason);
            }
        }
    }

    /// Records the undecided region over the points `points` of both surfaces (a step of a guide, a candidate with the
    /// ends of the branches at it) with the reason `reason`: per surface the box of their parameters, grown by the
    /// parameter length that covers the minimum size there ([`Surface::parameter_reach`]) and cut to the range of the
    /// search, and the box of their positions grown by the minimum size. The minimum size, because below it the search
    /// decides nothing anyway, and a region of a point alone would say that the intersection is undecided at that point
    /// only. Its index, see [`Search::undecided`].
    ///
    /// # Preconditions
    /// At least one point.
    ///
    /// # Cost
    /// One evaluation of the first derivatives of each surface per point.
    fn undecided_over(&self, points: &[GuidePoint], reason: UncertainReason) -> usize {
        let reach = self.min_size();
        let grown = |side: Side| {
            let uv = Box2::from_points(points.iter().map(|p| p.uv(side)));
            let step = self
                .pair
                .surface(side)
                .parameter_reach(points.iter().map(|p| p.uv(side)), reach);
            let within = Box2::new(uv.min - step, uv.max + step).intersection(&self.uv(side));
            if within.is_empty() { uv } else { within }
        };
        let space = Box3::from_points(points.iter().map(|p| p.position)).expanded(reach);
        self.undecided(grown(Side::A), grown(Side::B), space, reason)
    }

    /// Records the undecided region about the candidate `p` of a singular point that cannot be resolved and the ends
    /// `ends` (branch, end) of the branches `branches` at it ([`Search::undecided_over`], reason
    /// [`UncertainReason::Tracing`]: the branches end there and no singular point explains it), and ends them in it.
    ///
    /// # Cost
    /// One evaluation of each end, and those of [`Search::undecided_over`].
    fn undecided_at(&self, p: &GuidePoint, ends: &[(usize, usize)], branches: &mut [Raw]) {
        let mut points = Vec::with_capacity(ends.len() + 1);
        points.push(*p);
        points.extend(ends.iter().map(|&(b, end)| end_point(&branches[b], end)));
        let region = self.undecided_over(&points, UncertainReason::Tracing);
        for &(b, end) in ends {
            branches[b].uncertain[end] = Some(region);
        }
    }

    /// Records the undecided region over the piece [lo, hi] of the rim line `line`, whose curve is `curve`, against
    /// the range `other` of the other surface, with the reason `reason` (where the zeros along it cannot be found,
    /// [`UncertainReason::Tracing`]: the start points there cannot be found; where the line or the other surface has
    /// no bound there, [`UncertainReason::NoBound`]): the piece of the line in its parameter plane, `other` in the
    /// other, the box of the curve over the piece grown by the tolerance. Its index.
    ///
    /// # Cost
    /// The box of the curve over the piece.
    fn undecided_rim(
        &self,
        line: RimLine,
        curve: &Curve,
        (lo, hi): (f64, f64),
        other: Box2,
        reason: UncertainReason,
    ) -> usize {
        let own = line.piece(lo, hi);
        let [uv_a, uv_b] = line.side.in_order(own, other);
        let space = curve.bounding_box(lo, hi).expanded(self.tol);
        self.undecided(uv_a, uv_b, space, reason)
    }

    /// True if the rectangles `uv_a` and `uv_b` lie inside one undecided region found so far, each in its rectangle on
    /// its surface: every point over both lies in the region, where no start point is traced.
    ///
    /// # Cost
    /// O(regions).
    fn inside_undecided(&self, uv_a: Box2, uv_b: Box2) -> bool {
        let holds = |r: Box2, b: Box2| r.contains(b.min) && r.contains(b.max);
        self.uncertain
            .borrow()
            .iter()
            .any(|r| holds(r.uv_a, uv_a) && holds(r.uv_b, uv_b))
    }

    /// True if `p` lies in an undecided region found so far: its parameters in both of its rectangles. A start point
    /// there is not traced (see [`UncertainRegion`]).
    ///
    /// # Cost
    /// O(regions).
    fn in_undecided(&self, p: &GuidePoint) -> bool {
        self.uncertain
            .borrow()
            .iter()
            .any(|r| r.uv_a.contains(p.uv_a) && r.uv_b.contains(p.uv_b))
    }

    /// True if the open branch `raw` runs from one point of the hints to another: each of its ends lies within the
    /// tolerance of a point of `through`, and the two nearest lie farther than that from each other. The caller holds
    /// them as two places at which the branch crosses the bounds of its faces, and between them the surfaces meet
    /// along it, however short it is: without it the cut has a gap there.
    ///
    /// # Cost
    /// Two evaluations of the branch and a distance per end and point of the hints.
    fn joins_hints(&self, raw: &Raw) -> bool {
        let at = |t: f64| {
            let end = raw.curve.eval(t);
            self.through
                .iter()
                .map(|p| (p.position, p.position.dist(end)))
                .min_by(|x, y| {
                    compare_exact(
                        x.1,
                        y.1,
                        "distances of hints to one end, the nearest of which is taken; on a tie the first",
                    )
                })
                .filter(|&(hint, _)| hint.coincides(end, self.tol))
        };
        match (at(raw.t0), at(raw.t1)) {
            (Some((from, _)), Some((to, _))) => !from.coincides(to, self.tol),
            _ => false,
        }
    }

    /// True if `raw`, a branch beside the crossing `at`, joins it to another point of the hints: it ends at the crossing
    /// within the tolerance and runs through that point. However short it is, the caller has a place on it there, and
    /// without it the cut has a gap between the two. A branch that stops short of the crossing joins nothing to it.
    ///
    /// # Cost
    /// Two evaluations of the branch, and a distance and a projection onto it per point of the hints.
    fn joins_to_hint(&self, raw: &Raw, at: Vec3) -> bool {
        [raw.t0, raw.t1]
            .iter()
            .any(|&t| raw.curve.eval(t).coincides(at, self.tol))
            && self.through.iter().any(|hint| {
                !hint.position.coincides(at, self.tol) && foot_on_raw(raw, hint.position, self.tol).is_some()
            })
    }

    /// The minimum size of the search: [`MIN_FEATURE_FACTOR`] times its tolerance. Below it no node of a tree, no
    /// piece of the implicit way and no cell along the cross sections is split ([`below_minimum_size`] of
    /// [`NodeBounds::size`]); a node there is a suspicious leaf. The one bound of every way of the search.
    ///
    /// # Cost
    /// O(1).
    fn min_size(&self) -> f64 {
        MIN_FEATURE_FACTOR * self.tol
    }

    /// The parameter range of the surface of `side`.
    fn uv(&self, side: Side) -> Box2 {
        match side {
            Side::A => self.region.uv_a,
            Side::B => self.region.uv_b,
        }
    }

    /// Adds the touches along rims to `branches`: tangential, with their exact curves in the parameter planes, cut to
    /// the parameter ranges of the region.
    ///
    /// # Errors
    /// None in fact: the curves are exact, and only a fit could fail.
    fn touch_branches(&self, touches: &[Raw], branches: &mut Vec<Raw>) -> Result<(), IntersectionError> {
        let mut along = Geometry::default();
        for touch in touches {
            let (on_a, on_b) = (Lift::Exact(touch.pcurve_a.clone()), Lift::Exact(touch.pcurve_b.clone()));
            let lifted = Lifted {
                curve: &touch.curve,
                range: (touch.t0, touch.t1, touch.closed),
                lifts: [&on_a, &on_b],
                stops: &[],
                contact: Contact::Tangential,
                deviation: touch.deviation,
            };
            let pair = Pair {
                a: self.a,
                b: self.b,
                region: &self.region,
                tol: self.tol,
            };
            emit(pair, &lifted, &mut along).map_err(|e| match e {
                Unclosed::Failed(e) => e,
                Unclosed::Traced => unreachable!("exact curves in the parameter planes need no closed form"),
            })?;
        }
        branches.extend(along.branches);
        Ok(())
    }

    /// The start points from the subdivision and the candidates for singular points from its suspicious leaves; the
    /// touches along the rims of the leaves go to `touches` (see [`Search::line_starts`]), and with them those a
    /// candidate at the bottom asked for, which `found` records ([`Search::bottom_touch`]). By the way of the search:
    /// [`Search::section_start_points`], [`Search::implicit_start_points`] or [`Search::general_start_points`].
    ///
    /// Where the way along the cross sections declines or fails, the implicit way searches the pair from the start, as
    /// if the special case did not exist; what the special case found is dropped, and its failure is no failure of the
    /// intersection. A candidate at the bottom that lies on a touch along a curve nobody explains fails the pair in
    /// every way ([`Search::bottom_touch`]), and that failure is passed on.
    ///
    /// # Errors
    /// Those of a candidate at the bottom ([`Search::bottom_touch`]) and of the intersections of the rims; beyond
    /// [`SUBDIVISION_MAX_PAIRS`] pairs or pieces the open ones are undecided regions.
    fn start_points(
        &self,
        zones: &[KnownTouch],
        hints: &Hints,
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        // What the way along the cross sections left undecided goes with it where it declines or fails.
        let before = self.uncertain.borrow().len();
        match self.way() {
            Way::Sections(side, distance) => match self.section_start_points(side, distance, zones, hints, found)? {
                Ok(Some((starts, candidates, found))) => {
                    touches.extend(found);
                    Ok((starts, candidates))
                }
                Ok(None) => {
                    *found = self.known_found(hints);
                    self.uncertain.borrow_mut().truncate(before);
                    self.start_points_without_sections(zones, hints, touches, found)
                }
                Err(e) => {
                    self.step_declined(|| format!("a search of its rims failed: {e:?}"));
                    *found = self.known_found(hints);
                    self.uncertain.borrow_mut().truncate(before);
                    self.start_points_without_sections(zones, hints, touches, found)
                }
            },
            Way::Implicit(side) => self.implicit_start_points(side, zones, hints, touches, found),
            Way::General => self.general_start_points(zones, hints, touches, found),
            Way::Tubes(_) => unreachable!("the way of the tubes finds its start points itself ([`Search::traced`])"),
        }
    }

    /// The start points of the way the pair takes where the way along the cross sections declines: the implicit way
    /// where a side is implicit, otherwise (a spindle torus) the general way.
    ///
    /// # Errors
    /// Those of [`Search::implicit_start_points`] and [`Search::general_start_points`].
    fn start_points_without_sections(
        &self,
        zones: &[KnownTouch],
        hints: &Hints,
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        match implicit_side(self.a, self.b) {
            Some(side) => self.implicit_start_points(side, zones, hints, touches, found),
            None => self.general_start_points(zones, hints, touches, found),
        }
    }

    /// The start points of the general way (step 3 of the module): the pairs of nodes of the trees of both surfaces
    /// ([`Tree`]), from the pair of their roots, in the order of a list (level by level). Per pair:
    ///
    /// - it falls away where the boxes of its nodes, each grown by the tolerance, miss each other or the space of the
    ///   region (the cheap test first), or where both lie in one of the zones `zones` (see [`KnownTouch`]) or in the
    ///   strip about one of the touches `found`;
    /// - it falls away where the oriented boxes of its nodes part by more than the tolerance
    ///   ([`pm_numerics::OrientedBox::parts_from`]): no point of the one lies within the tolerance of the other;
    /// - it is a leaf where the normal cones of its nodes are separated (Sederberg and Meyers): every branch over it
    ///   crosses a rim of one of its pieces; unless a node is coarse ([`Tree::is_coarse`]: its deviation a larger share
    ///   of its size than [`crate::patch_tree::NODE_APPROXIMATION_SHARE`], or without a patch because a line of a jump
    ///   runs through it), which is split first (the one with the larger deviation), so that the rims of a leaf are
    ///   searched on patches, with a reach small against its nodes;
    /// - where only the positional error bounds keep the boxes or oriented boxes together, split the node
    ///   with the larger deviation. Where only the angular error bounds keep the cones together, split the node
    ///   with the larger angular uncertainty. Use the angular deviation for a patched piece and the full
    ///   normal cone half angle for a piece without a patch. When the first node is below the minimum size
    ///   split the other one instead;
    /// - it is a suspicious leaf where both pieces are below the minimum size: its candidate from the middles
    ///   ([`Search::suspicious`]), classified at once where it lies on a touch along a curve
    ///   ([`Search::bottom_touch`]);
    /// - otherwise the node with the larger box (by its diagonal, a on a tie) is split ([`Tree::children`]), or the
    ///   other one where that is below the minimum size ([`Search::min_size`]), and the pairs of its children with the
    ///   other node go to the end of the list.
    ///
    /// Then the rims of the pieces of every leaf are intersected with the other surface over the piece of the other
    /// node of the leaf only ([`Search::leaf_starts`]).
    ///
    /// The order of the tests is that of Li et al. (2026), the bounding volumes before the normal cones, so that a pair
    /// that parts is no leaf. One node of a pair is split per level, not both at once; the node, its children and their
    /// enclosures stay in the tree for every other pair they lie in.
    ///
    /// # Errors
    /// As for [`Search::start_points`].
    ///
    /// # Cost
    /// Per node of either tree visited its enclosures once ([`NodeBounds`], one approximation of the surface); per pair
    /// up to four box tests, at most thirty directions of the oriented boxes and the tests of two pairs of cones. Then
    /// the intersections of the rims of the leaves.
    fn general_start_points(
        &self,
        zones: &[KnownTouch],
        hints: &Hints,
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(Vec<GuidePoint>, Vec<Candidate>), IntersectionError> {
        let min_size = self.min_size();
        let mut trees = [Tree::of(self.a, self.region.uv_a), Tree::of(self.b, self.region.uv_b)];
        // Per pair the size of the space of the last of its ancestors (or itself) that was asked for a tangency
        // ([`Search::tangency_ball`]), none where none was: its descendants lie in that space, and are asked again only
        // once they are smaller by [`TANGENCY_ASK_SHRINK`].
        let mut pairs: Vec<([usize; 2], Option<f64>)> = vec![([Tree::ROOT, Tree::ROOT], None)];
        let crest_side = self.crest_side();
        let mut leaves: Vec<[usize; 2]> = Vec::new();
        let mut candidates = Vec::new();
        let mut next = 0;
        let recording = pm_trace::Trace::records_steps();
        let mut log: Vec<(u32, PieceOutcome, Box2)> = Vec::new();
        let mut level_ends: Vec<Option<u64>> = Vec::new();
        let (mut level, mut level_end) = (0u32, 1usize);
        'pairs: while next < pairs.len() {
            if next == level_end {
                if recording {
                    level_ends.push(pm_trace::Trace::now());
                }
                level += 1;
                level_end = pairs.len();
            }
            let (pair, mut asked) = pairs[next];
            next += 1;
            let (piece_a, piece_b) = (trees[0].piece(pair[0]), trees[1].piece(pair[1]));
            let mut note = |outcome: PieceOutcome| {
                if recording {
                    log.push((level, outcome, piece_a));
                }
            };
            pm_trace::Trace::count(pm_trace::Counter::SubdivisionPairs, 1);
            let apart = |[a, b]: &[NodeBounds; 2], found: &FoundTouches| {
                let (wide_a, wide_b) = (a.space.expanded(self.tol), b.space.expanded(self.tol));
                !wide_a.intersects(&wide_b)
                    || !wide_a.intersects(&self.region.space)
                    || !wide_b.intersects(&self.region.space)
                    || (zones.iter().any(|z| z.holds(&a.space) && z.holds(&b.space))
                        || found.holds(&[a.space, b.space]))
                    || a.parts_from(b, self.tol)
            };
            // In the part of a ribbon a crest explains, on the part of the other surface its band speaks of, the
            // surfaces meet only as that band says.
            if self.in_crest_of_pair([piece_a, piece_b]) || self.beside_common_rim(&found.rims, [piece_a, piece_b]) {
                note(PieceOutcome::Away);
                continue 'pairs;
            }
            'judge: loop {
                let mut bounds = [*trees[0].bounds(pair[0]), *trees[1].bounds(pair[1])];
                if apart(&bounds, found) {
                    note(PieceOutcome::Away);
                    continue 'pairs;
                }
                // A pair the exact enclosures leave undecided is decided on the patches of its nodes, built now where
                // they were skipped (see [`NodeBounds::of`]), and its rims are searched on them where it is a leaf.
                if !bounds[0].patched || !bounds[1].patched {
                    bounds = [*trees[0].with_patch(pair[0]), *trees[1].with_patch(pair[1])];
                    if apart(&bounds, found) {
                        note(PieceOutcome::Away);
                        continue 'pairs;
                    }
                }
                let [bounds_a, bounds_b] = bounds;
                let (box_a, box_b) = (bounds_a.space, bounds_b.space);
                // Which node to split before any other rule: the one whose deviation decides a test.
                let splittable = |k: usize| !below_minimum_size(bounds[k].size(), min_size);
                let larger = |of: fn(&NodeBounds) -> f64| {
                    let k = match compare_exact(
                        of(&bounds_a),
                        of(&bounds_b),
                        "refinement priorities of a pair, the larger of which is split, with a first on ties",
                    ) {
                        Ordering::Less => 1,
                        Ordering::Equal | Ordering::Greater => 0,
                    };
                    [k, 1 - k].into_iter().find(|&k| splittable(k))
                };
                let core_apart = bounds_a.patched
                    && bounds_b.patched
                    && (!bounds_a
                        .core_space
                        .expanded(self.tol)
                        .intersects(&bounds_b.core_space.expanded(self.tol))
                        || bounds_a.oriented.parts_from(&bounds_b.oriented, self.tol));
                // Apart without the widening, together with it: undecided only for the deviations.
                let undecided = if core_apart { larger(|b| b.deviation) } else { None };
                let refine = if undecided.is_some() {
                    undecided
                } else if bounds_a.cone.is_separated(&bounds_b.cone) {
                    let coarse = [0, 1].map(|k| trees[k].is_coarse(pair[k]));
                    let refine = larger(|b| b.deviation)
                        .filter(|&k| coarse[k])
                        .or_else(|| (0..2).find(|&k| coarse[k] && splittable(k)));
                    if refine.is_none() {
                        note(PieceOutcome::Leaf);
                        leaves.push(pair);
                        continue 'pairs;
                    }
                    refine
                } else if bounds_a.core_cone.is_separated(&bounds_b.core_cone) {
                    // A piece without a patch can narrow its cone only by subdivision.
                    larger(|b| if b.patched { b.angle } else { b.cone.half_angle() })
                } else {
                    None
                };
                // Overlapping cones that are both narrow: a candidate of a tangency, whose ball drops the pair and
                // every pair about the point; the pair is judged again with it.
                let narrow = |b: &NodeBounds| {
                    compare_exact(
                        b.cone.half_angle(),
                        TANGENCY_CANDIDATE_ANGLE,
                        "a half angle of a cone against the bound of a candidate, a choice of the search: the bound is \
                         the decision",
                    ) != Ordering::Greater
                };
                let extent = box_a.union(&box_b).diagonal();
                let due = asked.is_none_or(|last| {
                    compare_exact(
                        extent,
                        TANGENCY_ASK_SHRINK * last,
                        "the size of a pair against that of the space last asked, a choice of the search: the bound \
                         is the decision",
                    ) != Ordering::Greater
                });
                if due
                    && refine.is_none()
                    && !bounds_a.cone.is_separated(&bounds_b.cone)
                    && narrow(&bounds_a)
                    && narrow(&bounds_b)
                {
                    asked = Some(extent);
                    // A crest of the gap through the pair, where there is one, decides the ribbon about itself, and
                    // with it this pair where it lies in the ribbon.
                    let (piece, beside) = match crest_side {
                        Side::A => (piece_a, piece_b),
                        Side::B => (piece_b, piece_a),
                    };
                    if self.seek_crest(crest_side, piece, Some(beside)) && self.in_crest_of_pair([piece_a, piece_b]) {
                        note(PieceOutcome::Away);
                        continue 'pairs;
                    }
                    // Both pieces against a rim of their range: where the ranges share that rim, the touch along it is
                    // found by the rim lines against the other surface, once per search, and the pair may lie beside
                    // it. No crest runs there: the feet of the points of one piece lie beyond the range of the other.
                    if !found.searched && self.at_rim(Side::A, piece_a) && self.at_rim(Side::B, piece_b) {
                        self.search_known_touches(touches, found)?;
                        if self.beside_common_rim(&found.rims, [piece_a, piece_b]) {
                            note(PieceOutcome::Away);
                            continue 'pairs;
                        }
                    }
                    if self.tangency_ball([&bounds_a, &bounds_b], [piece_a, piece_b], zones, found)? {
                        continue 'judge;
                    }
                }
                if refine.is_none() && !splittable(0) && !splittable(1) {
                    note(PieceOutcome::Suspicious);
                    if let Some(c) = self.suspicious_pair([piece_a, piece_b], [box_a, box_b]) {
                        self.bottom_touch(&c.point, hints, zones, touches, found)?;
                        candidates.push(c);
                    }
                    continue 'pairs;
                }
                // The node with the larger box, or the other one where that is below the minimum size: at least one is
                // not, or the pair would be a suspicious leaf.
                let split = refine.unwrap_or_else(|| {
                    let larger = match compare_exact(
                        bounds_a.core_space.diagonal(),
                        bounds_b.core_space.diagonal(),
                        "the sizes of the pieces of a pair, the larger of which is split; on a tie that of a",
                    ) {
                        Ordering::Less => 1,
                        Ordering::Equal | Ordering::Greater => 0,
                    };
                    if splittable(larger) { larger } else { 1 - larger }
                });
                // A node with an inherited patch takes its own before it is split where its deviation leaves the pair
                // undecided or exceeds the node; the pair is judged again at once, not queued as a pair of its own,
                // which counted it twice against the limit of the pairs.
                let node = pair[split];
                let worth = refine.is_some() || bounds[split].deviation_exceeds_node();
                if worth && trees[split].refresh(node) {
                    continue 'judge;
                }
                let children = trees[split].children(pair[split]);
                if pairs.len() + children.len() > SUBDIVISION_MAX_PAIRS {
                    // The pairs still open, this one and those after it in the list, are undecided regions.
                    let open = std::iter::once(pair).chain(pairs[next..].iter().map(|&(p, _)| p));
                    self.undecided_pieces(open.map(|[i, j]| [trees[0].piece(i), trees[1].piece(j)]));
                    break 'pairs;
                }
                note(PieceOutcome::Split);
                pairs.extend(children.map(|k| {
                    let mut child = pair;
                    child[split] = k;
                    (child, asked)
                }));
                break;
            }
        }
        if recording {
            level_ends.push(pm_trace::Trace::now());
        }
        self.trace_subdivision(Side::A, &log, &level_ends);
        // A leaf inside an undecided region gives only start points there, which start nothing.
        leaves.retain(|&[i, j]| !self.inside_undecided(trees[0].piece(i), trees[1].piece(j)));
        let (starts, rims) = self.leaf_starts(&trees, &leaves, touches)?;
        let shown: Vec<Rim> = rims.into_iter().filter(|r| r.line.side == Side::A).collect();
        self.trace_rims(Side::A, &shown, &starts);
        Ok((starts, candidates))
    }

    /// The start points on the rims of the leaves `leaves` (pairs of nodes of `trees`, a and b), with the rims that
    /// were intersected; the touches along them go to `touches`. Per leaf, the rims of each of its pieces (the
    /// parameter lines at both ends of each direction, over the piece) are intersected with the other surface over
    /// the piece of the other node of the leaf only, the local intersection of the boundary curves of the sub-patches
    /// of Li et al. (2026): every branch over the leaf crosses one of them there.
    ///
    /// Where both nodes of a leaf have a patch ([`Tree::approximation`]), the rims are the boundary curves of the
    /// patch of their node, intersected with the patch of the other node by Bézier clipping, and the places found are
    /// pulled onto the exact surfaces ([`Search::patch_rim_starts`]): no projection onto an exact surface and no
    /// sampling of one. A rim that two leaves share (neighbouring nodes of one size against the same node of the other
    /// surface) is intersected once.
    ///
    /// Where a node of the leaf has no patch, its rims are intersected with the exact surface, the second source
    /// (see [`NodeBounds::of`]): the probes along a rim measure the distance from the whole range of the other surface,
    /// prepared once per surface ([`Tree::projection`]), and of the points found those whose foot lies in the piece of
    /// the other node are kept. Per line and node of the other surface the rims are merged where they meet or overlap
    /// ([`merged`]), and each merged interval is intersected once with the piece of that node; a merged interval falls
    /// away where the line over it parts from the piece of the other node by more than the tolerance
    /// ([`Search::parts_from_node`]).
    ///
    /// # Errors
    /// Those of [`Search::curve_starts`].
    ///
    /// # Cost
    /// Per rim of a leaf with patches a search of places on the polynomials ([`pm_geometry::Patch::approaches`]) and a
    /// Newton solve per run of places; per merged interval of the exact way the box and three extents of the line over
    /// it and, where it comes near, an intersection of a curve with the surface over the piece of the other node.
    fn leaf_starts(
        &self,
        trees: &[Tree<'_>; 2],
        leaves: &[[usize; 2]],
        touches: &mut Vec<Raw>,
    ) -> Result<(Vec<GuidePoint>, Vec<Rim>), IntersectionError> {
        // Per rim of a leaf with patches: the side of its node it bounds, its node and the node it is intersected with.
        let mut patch_rims: Vec<(Rim, SurfaceSide, usize, usize)> = Vec::with_capacity(leaves.len() * 8);
        // Per rim of a leaf without: the node of the other surface it is intersected with.
        let mut rims: Vec<(Rim, usize)> = Vec::new();
        for &[i, j] in leaves {
            let (piece_a, piece_b) = (trees[0].piece(i), trees[1].piece(j));
            if trees[0].approximation(i).is_some() && trees[1].approximation(j).is_some() {
                patch_rims.extend(patch_rims_on(Side::A, piece_a, piece_b).map(|(r, at)| (r, at, i, j)));
                patch_rims.extend(patch_rims_on(Side::B, piece_b, piece_a).map(|(r, at)| (r, at, j, i)));
            } else {
                rims.extend(rims_on(Side::A, piece_a, piece_b).map(|r| (r, j)));
                rims.extend(rims_on(Side::B, piece_b, piece_a).map(|r| (r, i)));
            }
        }
        let mut starts = Vec::new();
        let mut searched = Vec::new();
        let key = |r: &Rim, partner: usize| (r.line.key(), r.t0.to_bits(), r.t1.to_bits(), partner);
        patch_rims.sort_by(|(x, _, _, i), (y, _, _, j)| {
            x.line.key().cmp(&y.line.key()).then(i.cmp(j)).then(
                compare_exact(
                    x.t0,
                    y.t0,
                    "the starts of rims on one line, ends of pieces of one tree, sorted exactly",
                )
                .then(compare_exact(
                    x.t1,
                    y.t1,
                    "the ends of rims on one line, ends of pieces of one tree, sorted exactly",
                )),
            )
        });
        patch_rims.dedup_by(|(x, _, _, i), (y, _, _, j)| key(x, *i) == key(y, *j));
        let mut buffers = ApproachBuffers::default();
        for &(rim, at, own, partner) in &patch_rims {
            let side = rim.line.side;
            let (own_tree, partner_tree) = (&trees[side.index()], &trees[side.other().index()]);
            let (Some(own), Some(other)) = (own_tree.approximation(own), partner_tree.approximation(partner)) else {
                unreachable!("the rims of a leaf with patches are those of nodes with an approximation")
            };
            let piece = RimPiece {
                segment: own.approximation().patch.boundary(at),
                deviation: own.deviation().position.value(),
                extent: own.patch_box().diagonal(),
            };
            self.patch_rim_starts(rim, &piece, &other.approximation(), &mut buffers, &mut starts);
            searched.push(rim);
        }
        rims.sort_by(|(x, i), (y, j)| {
            x.line.key().cmp(&y.line.key()).then(i.cmp(j)).then(compare_exact(
                x.t0,
                y.t0,
                "the starts of rims on one line, ends of pieces of one tree, sorted exactly",
            ))
        });
        for line_rims in rims.chunk_by(|(x, _), (y, _)| x.line.key() == y.line.key()) {
            let line = line_rims[0].0.line;
            let Some(curve) = self.pair.surface(line.side).parameter_line(line.axis, line.at) else {
                continue;
            };
            let partners = &trees[line.side.other().index()];
            for group in line_rims.chunk_by(|(_, i), (_, j)| i == j) {
                let (partner, other) = (partners.bounds(group[0].1), group[0].0.other);
                let on_line: Vec<Rim> = group.iter().map(|(r, _)| *r).collect();
                for (t0, t1) in merged(&on_line) {
                    let rim = Rim { line, t0, t1, other };
                    if partner.parts_from_curve(&curve, (rim.t0, rim.t1), self.tol) {
                        continue;
                    }
                    self.curve_starts(&curve, rim, Some(partners.projection()), &[rim], &mut starts, touches)?;
                    searched.push(rim);
                }
            }
        }
        Ok((starts, searched))
    }

    /// The start points on the rim `rim` of a leaf whose nodes both have a patch, to `starts`: its polynomial piece
    /// `piece` (the boundary curve of the patch of its node, the rim within the deviation of that patch; or the piece
    /// of a parameter line of an analytic surface, see [`Search::range_starts`]) is intersected with the patch of
    /// `other` with the reach δ₁ + δ₂ + the tolerance ([`pm_geometry::Patch::approaches`]), the tolerant intersection:
    /// an exact branch crosses the rim where the patches may come apart by up to δ₁ + δ₂, most of all where it crosses
    /// flatly. The places that follow each other along the rim form a run; per run the corrector pulls the place where
    /// the patches come nearest onto both exact surfaces with the condition of the rim ([`Condition::Parameter`],
    /// [`SurfacePair::correct_with`]). A point that it finds on the rim and in the range of the other surface is a
    /// start point; the places of the run farther from it than the band in which the rim stays within the reach of
    /// the other surface about a crossing at its angle ([`RIM_BAND_FACTOR`] · reach / (|S_t| · sin θ), S_t the
    /// derivative along the rim, θ its angle with the tangent plane of the other surface) are left over, and each
    /// stretch of them that follows each other is a run again. A run without a point (the corrector fails, or ends off
    /// the rim) is a near miss.
    ///
    /// The places are no finer than [`LEAF_RIM_PLACE_SHARE`] of the extent of the piece (the diagonal of the node of
    /// the rim), at least the reach: they are only start values, and two crossings that close fall into one run only
    /// where the rim stays within the reach between them, where the band about the first explains the second only if
    /// they are one crossing as far as the band can tell.
    ///
    /// # Cost
    /// The search of places on the polynomials; per run (and stretch left over) one Newton solve on the exact surfaces
    /// and, where it converges, their first derivatives at its point.
    fn patch_rim_starts(
        &self,
        rim: Rim,
        piece: &RimPiece,
        other: &Approximation,
        buffers: &mut ApproachBuffers,
        starts: &mut Vec<GuidePoint>,
    ) {
        let (places, reach) = self.rim_places(piece, other, buffers);
        self.place_starts(rim, &piece.segment, (&places, reach), starts);
    }

    /// The places where the polynomial piece `piece` of a rim comes within the reach δ₁ + δ₂ + the tolerance of the
    /// patch of `other` ([`pm_geometry::Patch::approaches`]), no finer than [`LEAF_RIM_PLACE_SHARE`] of the extent of
    /// the piece and at least the reach, sorted along the rim, with that reach: the tolerant intersection of
    /// [`Search::patch_rim_starts`].
    ///
    /// # Cost
    /// The search of places on the polynomials.
    fn rim_places(
        &self,
        piece: &RimPiece,
        other: &Approximation,
        buffers: &mut ApproachBuffers,
    ) -> (Vec<Approach>, f64) {
        let reach = piece.deviation + other.deviation.position.value() + self.tol;
        let size = larger_exact(
            LEAF_RIM_PLACE_SHARE * piece.extent,
            reach,
            "a size of the places and the reach, the larger of which bounds them; a tie changes nothing",
        );
        (other.patch.approaches_in(&piece.segment, reach, size, buffers), reach)
    }

    /// The start points on the rim `rim` from the places `places` (sorted along the rim, each a range of the
    /// polynomial piece `segment` of the rim and a rectangle of the other surface, see [`Search::rim_places`]) found
    /// with the reach `reach`, to `starts`: per run of places ([`Approach::runs`]) the corrector from the place where
    /// they come nearest, the band about each point found, and the stretches beyond it as runs again, see
    /// [`Search::patch_rim_starts`]. The places may come from the patches of several pieces of the other surface along
    /// the rim; the reach is then the largest of theirs.
    ///
    /// # Cost
    /// Per run (and stretch left over) one Newton solve on the exact surfaces and, where it converges, their first
    /// derivatives at its point.
    fn place_starts(
        &self,
        rim: Rim,
        segment: &Segment<Vec3>,
        (places, reach): (&[Approach], f64),
        starts: &mut Vec<GuidePoint>,
    ) {
        let Rim {
            line:
                RimLine {
                    side,
                    axis: line,
                    at: across_at,
                },
            t0,
            t1,
            ..
        } = rim;
        let axis = line.index();
        let condition = Condition::Parameter {
            side,
            axis: line.other(),
            value: across_at,
        };
        let surface = self.pair.surface(side);
        let other_surface = self.pair.surface(side.other());
        let other_range = self.uv(side.other());
        let mut runs = Approach::runs(places);
        let mut found = 0;
        while let Some(run) = runs.pop() {
            let best = run
                .iter()
                .min_by(|x, y| {
                    compare_exact(
                        x.gap,
                        y.gap,
                        "distances of the middles of places on polynomials, the least of which starts Newton; on a \
                         tie the first",
                    )
                })
                .expect("a run has a place");
            let t = (best.t0 + best.t1) / 2.0;
            let start = GuidePoint::on(side, segment.value(t), rim.line.uv_at(t), best.uv.center());
            // Held near the region: a point beyond it is rejected below, and the way far beyond evaluates the
            // surfaces there.
            let near = |uv: Box2| uv.expanded(uv.diagonal());
            let Ok(point) =
                self.pair
                    .correct_with_within(start, condition, [near(self.uv(Side::A)), near(self.uv(Side::B))])
            else {
                continue;
            };
            let (own_uv, other_uv) = (point.uv(side), point.uv(side.other()));
            let along = own_uv.component(axis);
            // Measured parameters: within the parameter resolution of an end they lie on the rim, in the range.
            let holds = |lo: f64, hi: f64, x: f64| Range::new(lo, hi).holds(x) == Placement::Within;
            if !holds(t0, t1, along)
                || !holds(other_range.min.x, other_range.max.x, other_uv.x)
                || !holds(other_range.min.y, other_range.max.y, other_uv.y)
            {
                continue;
            }
            starts.push(point);
            found += 1;
            // The band about the point in which the rim stays within the reach of the other surface.
            let d = surface.derivatives(own_uv.x, own_uv.y, 1);
            let tangent = d.along(line).at(1);
            let rate = tangent.dot(other_surface.normal(other_uv.x, other_uv.y)).abs();
            let band = RIM_BAND_FACTOR * reach / rate;
            let outside = |x: &Approach| {
                compare_exact(
                    x.t1,
                    along - band,
                    "a place against the band about a point, a bound of the search",
                ) == Ordering::Less
                    || compare_exact(
                        x.t0,
                        along + band,
                        "a place against the band about a point, a bound of the search",
                    ) == Ordering::Greater
            };
            // A point whose band misses its run lies elsewhere on the rim: the corrector left the run, which is then
            // a near miss like one where it fails. Otherwise the stretches beyond the band are runs again; the place
            // the solve started from is never one of them.
            if run.iter().all(outside) {
                continue;
            }
            runs.extend(
                run.split(|x| !outside(x) || std::ptr::eq(x, best))
                    .filter(|stretch| !stretch.is_empty()),
            );
        }
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.rim-patch", || {
            (
                format!(
                    "a rim of a patch against the patch of the other node, reach {reach:e}: {} places, {found} points",
                    places.len()
                ),
                vec![pm_trace::Tagged::value(
                    "root",
                    pm_numerics::TracedPoints::new(starts[starts.len() - found..].iter().map(|p| p.position).collect()),
                )],
            )
        });
    }

    /// The candidate for a singular point of a suspicious leaf, whose pieces are below the minimum size: the critical
    /// point of the distance of both surfaces from `start`, if it is found and the surfaces lie within the tolerance
    /// there.
    ///
    /// # Cost
    /// One search for a critical point ([`SurfacePair::critical_point`]).
    fn suspicious(&self, start: GuidePoint) -> Option<Candidate> {
        let c = self
            .pair
            .critical_point(start, [self.region.uv_a, self.region.uv_b])
            .ok()?;
        self.meets(&c).then(|| Candidate {
            point: c,
            ends: Vec::new(),
        })
    }

    /// The candidate for a singular point of a suspicious leaf of the general way, the pieces `pieces` (a, b), whose
    /// boxes have the middle `middle`: the critical point of the distance from the middles of the pieces
    /// ([`Search::suspicious`]), or where Newton finds none, the place where the pieces meet nearest. Contact is decided
    /// on the pieces: where the critical points of the distance are no isolated points (the surfaces lie on each
    /// other, or touch along a curve, also only on their continuations), Newton for one fails, while the pieces may
    /// still meet, as two diagonal neighbours on one surface do at their common corner. The leaf is below the minimum
    /// size, no object of its own, so a place of it is its candidate: of the corners and the middle of the piece of a,
    /// the one nearest to the middle of the box of the piece of b, with its foot on that piece
    /// ([`surface_distance::project`]), where they meet there ([`Search::meets`]).
    ///
    /// # Cost
    /// One search for a critical point; where it fails five evaluations of a and one projection onto b.
    fn suspicious_pair(&self, pieces: [Box2; 2], boxes: [Box3; 2]) -> Option<Candidate> {
        let start = GuidePoint {
            position: (boxes[0].center() + boxes[1].center()) * 0.5,
            uv_a: pieces[0].center(),
            uv_b: pieces[1].center(),
        };
        self.suspicious(start).or_else(|| {
            let toward = boxes[1].center();
            let [p, q, r, t] = pieces[0].corners();
            let (uv_a, position) = [p, q, r, t, pieces[0].center()]
                .into_iter()
                .map(|uv| (uv, self.a.eval(uv.x, uv.y)))
                .min_by(|x, y| {
                    compare_exact(
                        x.1.dist(toward),
                        y.1.dist(toward),
                        "distances of places of a piece from the middle of the box of another, the nearest of which; \
                         a tie keeps the first",
                    )
                })?;
            let (uv_b, _) = surface_distance::project(self.b, position, pieces[1]);
            let nearest = GuidePoint { position, uv_a, uv_b };
            self.meets(&nearest).then(|| Candidate {
                point: nearest,
                ends: Vec::new(),
            })
        })
    }

    /// Looks for a tangency about a pair of the general way whose normal cones overlap while both are narrow (see
    /// [`TANGENCY_CANDIDATE_ANGLE`]), `bounds` and `pieces` its nodes (a, b): the critical point of the distance from
    /// the middles of both (as for a suspicious leaf, [`Search::suspicious`]), and where both surfaces meet there and a
    /// singular point can lie ([`Search::may_be_singular`]), the ball about it ([`Search::verified_ball`]), which joins
    /// `found` with its point as a candidate of the classification, unless its centre lies in a ball found before. True
    /// if the pair lies in the ball found, which drops it. The caller marks the pair and its descendants, which lie in
    /// its space, whatever the answer, and asks them again only once they are smaller by [`TANGENCY_ASK_SHRINK`]: the
    /// critical point from the middles of a large pair may lie on a transversal branch beside the tangency, which a
    /// smaller pair about it no longer holds.
    ///
    /// The step is that of Cheng et al. 2023, Algorithm 1, steps 2 and 3: a box whose system of a tangency may hold a
    /// root is marked as a candidate, and the topology about the root is decided in it. The mark is the overlap of the
    /// cones, and the decision is the ball checked at samples; a certified solver of the system of a tangency after that
    /// paper can replace the ball in exactly these pairs.
    ///
    /// The cheap exclusions come first: a pair whose critical point lies in a ball found before, or that the surfaces
    /// do not meet, costs no ball; the ball is checked only about a point where the normals are parallel or that lies
    /// in a zone of touch. A ball that does not hold the pair drops nothing of it, and joins only where its centre lies
    /// in no ball found before, so that the critical points of many pairs that lead to one tangency give it once.
    ///
    /// A candidate at which the continued surfaces lie on each other across the region asks what the pieces share
    /// ([`Search::shared_pieces`]), as one at the bottom does: where they overlap, the search ends there, since pairs
    /// of pieces that lie on each other are never decided by the subdivision.
    ///
    /// # Errors
    /// [`IntersectionError::Coincident`] at the candidate where the pieces overlap, the end of the search that
    /// [`Search::settled`] makes its result; those of [`Search::shared_pieces`].
    ///
    /// # Cost
    /// One search for a critical point, and where it is a candidate the second order there and
    /// [`Search::verified_ball`]; a scan of the balls found, which are few; once per search what the pieces share
    /// where both eigenvalues are flat.
    fn tangency_ball(
        &self,
        bounds: [&NodeBounds; 2],
        pieces: [Box2; 2],
        zones: &[KnownTouch],
        found: &mut FoundTouches,
    ) -> Result<bool, IntersectionError> {
        let candidate = self.suspicious(GuidePoint {
            position: (bounds[0].space.center() + bounds[1].space.center()) * 0.5,
            uv_a: pieces[0].center(),
            uv_b: pieces[1].center(),
        });
        // In a zone that explains it the candidate says nothing of an overlap, and needs no ball.
        if candidate
            .as_ref()
            .is_some_and(|c| zones.iter().any(|zone| zone.explains(c.point.position)))
        {
            return Ok(false);
        }
        self.overlap_ends_at(pieces, candidate.as_ref().map(|c| &c.point))?;
        Ok(candidate
            .and_then(|c| self.record_ball(c.point, found))
            .is_some_and(|ball| bounds.iter().all(|node| ball.holds(&node.space))))
    }

    /// Keep a singular point and its verified neighbourhood for tracing the branches through it.
    /// Return the ball only when it is new. Its caller may discard pieces wholly inside it.
    fn record_ball(&self, c: GuidePoint, found: &mut FoundTouches) -> Option<Ball> {
        if !self.may_be_singular(&c)
            || found
                .balls
                .iter()
                .any(|(_, ball)| ball.holds(&Box3::from_point(c.position)))
        {
            return None;
        }
        let ball = self.verified_ball(&c, self.region.space.diagonal() / 2.0)?;
        found.balls.push((c, ball));
        Some(ball)
    }

    /// Ends the search where the pieces `pieces` (a, b) of a pair meet with parallel normals at a point of both pieces,
    /// the continued surfaces lie on each other across the region there (both
    /// eigenvalues of Q flat across it, [`Search::flat_across`]) and the pieces of the region overlap
    /// ([`Shared::Region`]): the region is the whole result ([`Search::settled`]), which no pair of the subdivision
    /// decides however small. Asked by a candidate of a tangency, as a candidate at the bottom asks
    /// ([`Search::bottom_touch`]).
    ///
    /// The point is the critical point of the distance found for the pair, `critical`, where it lies inside both
    /// ranges ([`Search::inside_both`]); where it lies beyond, the foot on the piece of b of the middle of the piece of
    /// a, where they meet; without one, nothing is asked. Where the surfaces lie on each other the critical points are
    /// no isolated points: Newton stops anywhere in their set, also beyond a range, where the second order is that of
    /// the continuations (a continuation of a NURBS surface parts from the surface it continues by its second
    /// derivatives).
    ///
    /// # Errors
    /// [`IntersectionError::Coincident`] at that point where the pieces overlap, the end of the search; those of
    /// [`Search::shared_pieces`].
    ///
    /// # Cost
    /// The rates of both surfaces at `critical`; where it lies beyond a range, an evaluation of a and a projection onto
    /// b; where they meet, the normals and the second order there; once per search what the pieces share where
    /// both eigenvalues are flat.
    fn overlap_ends_at(&self, pieces: [Box2; 2], critical: Option<&GuidePoint>) -> Result<(), IntersectionError> {
        let c = match critical {
            None => return Ok(()),
            Some(c) if self.inside_both(c) => *c,
            Some(_) => {
                let middle = pieces[0].center();
                let on_a = self.a.eval(middle.x, middle.y);
                let (foot, distance) = surface_distance::project(self.b, on_a, pieces[1]);
                // A distance from the piece of b: within the tolerance the pieces meet there.
                if classify(distance, self.tol) == Comparison::Greater {
                    return Ok(());
                }
                GuidePoint {
                    position: on_a,
                    uv_a: middle,
                    uv_b: foot,
                }
            }
        };
        if !self.may_be_singular(&c) {
            return Ok(());
        }
        let (l1, l2) = self.separation(&c);
        if self.flat_across(l1) && self.flat_across(l2) && matches!(self.shared_at(&c)?, Shared::Region) {
            self.step_classify(
                &c,
                "Coincident",
                "both eigenvalues flat across the region at a pair asked for a tangency, and the pieces overlap: the \
                 surfaces lie on each other",
            );
            return Err(IntersectionError::Coincident(c.position));
        }
        Ok(())
    }

    /// True if the surfaces stay within the tolerance of each other by their second order across the region along an
    /// eigenvector of Q with the eigenvalue `l` ([`Search::separation`]): half the space of the region, D, lies in the
    /// zone of the touch that way, w ≥ D ([`touch_zone`]). Both eigenvalues flat: the continued surfaces lie on each
    /// other across the region; one: they touch along a curve across it.
    ///
    /// # Cost
    /// O(1).
    fn flat_across(&self, l: f64) -> bool {
        touch_zone(self.region.space.diagonal() / 2.0, l, self.tol) == Comparison::Within
    }

    /// The through point at which a line of tangency ends on both ranges. Each
    /// direction along the flat axis must leave one range across its rim. The
    /// inward normals in the tangent plane must agree with the two opposite
    /// directions over the second order reach across the line. A second distinct
    /// event in the same zone leaves the candidate unresolved.
    ///
    /// # Preconditions
    /// One eigenvalue at `c` is flat across the region. `reach` is the width
    /// across the line of tangency, from the other eigenvalue.
    ///
    /// # Cost
    /// One pass over the through points. Second derivatives only within the zone.
    fn opposite_rim_touch(&self, c: &GuidePoint, reach: f64) -> Option<GuidePoint> {
        let mut event: Option<GuidePoint> = None;
        for &p in &self.through {
            if !p.position.coincides(c.position, reach)
                || !self.a.is_same_place(p.uv_a, c.uv_a, reach)
                || !self.b.is_same_place(p.uv_b, c.uv_b, reach)
                || !self.meets(&p)
                || classify(self.sine(&p) * reach, self.tol) != Comparison::Within
            {
                continue;
            }
            let Some(([e1, e2], [x, y, z])) = self.second_order(&p) else {
                continue;
            };
            let eigen = SymmetricEigen2::new(x, y, z);
            let (l1, l2) = eigen.by_magnitude();
            if !self.flat_across(l1) || self.flat_across(l2) {
                continue;
            }
            let v = eigen.dominant_axis().perpendicular();
            let along = e1 * v.x + e2 * v.y;
            let enters = |side, direction| self.enters_across_rim(&p, side, direction, reach);
            if !(enters(Side::A, along) && enters(Side::B, -along) || enters(Side::A, -along) && enters(Side::B, along))
            {
                continue;
            }
            if let Some(q) = event {
                if !p.position.coincides(q.position, self.tol) || !self.at_places(&p, q.uv_a, q.uv_b) {
                    return None;
                }
                // Duplicate observations of one event. Use the closest pair of feet,
                // with a stable order of the coordinates for equally close pairs.
                let key = |t: &GuidePoint| {
                    let x = t.position;
                    [self.gap(t), x.x, x.y, x.z, t.uv_a.x, t.uv_a.y, t.uv_b.x, t.uv_b.y].map(total_order_key)
                };
                if key(&q) <= key(&p) {
                    continue;
                }
            }
            event = Some(p);
        }
        event
    }

    /// Whether `direction` points straight into the range at a bounded rim at `p`,
    /// within the tolerance over `reach`. The inward normal to the rim in the tangent
    /// plane accounts for skew parameter lines.
    fn enters_across_rim(&self, p: &GuidePoint, side: Side, direction: Vec3, reach: f64) -> bool {
        let uv = p.uv(side);
        let d = self.surface_of(side).derivatives(uv.x, uv.y, 1);
        let Some(normal) = d.normal() else {
            return false;
        };
        self.range_rims(side).any(|line| {
            let j = line.axis.other().index();
            let (across, inward) = match line.axis {
                ParameterAxis::U => (d.at(0, 1), normal.cross(d.at(1, 0))),
                ParameterAxis::V => (d.at(1, 0), d.at(0, 1).cross(normal)),
            };
            let distance = (uv.component(j) - line.at).abs() * across.length();
            if classify(distance, self.tol) != Comparison::Within {
                return false;
            }
            let lower = compare_exact(
                line.at,
                self.uv(side).min.component(j),
                "the rim is one of the two stored bounds",
            ) == Ordering::Equal;
            let want = if lower { direction } else { -direction };
            inward
                .normalized()
                .is_some_and(|n| n.is_same_direction_within(want, reach, self.tol))
        })
    }

    /// Classifies the candidate `c` from the bottom of a subdivision at once where it lies on a touch along a curve:
    /// λ₁ of Q is flat across the region (w₁ at least half its diagonal, as for `Tangential` in step 5) while λ₂ is
    /// not, and `c` lies in the zone across that curve, where the band in which the surfaces lie within the tolerance
    /// of each other, tol / sin θ, is wider than the way across to where their normals are parallel, sin θ / |λ₂|:
    /// sin² θ ≤ tol · |λ₂|, the zone of touch of [`Search::in_touch_zone`] with the rate across the curve. Such a touch
    /// is `Tangential` unless opposite rims bound it at a point ([`Search::opposite_rim_touch`]) or a known touch
    /// explains it ([`Search::on_touch`]). The search checks the rims and the contact curves once
    /// ([`Search::region_touches`]): they join `touches`, and the strips about them join `found`, in which the
    /// subdivision drops what lies along them. Where both eigenvalues are flat and the normals parallel
    /// ([`Search::may_be_singular`]), the continued surfaces lie on each other across the region, and what the
    /// pieces share decides ([`Search::shared_pieces`]), as in step 5: an overlap is a region where the surfaces lie
    /// on each other, which ends the search; common rims are touches, looked for now with their strips; corners are
    /// points, left to step 5. A candidate the classification resolves before its second order (on a fold of a blend
    /// surface, at a pole, or in a capsule) is left to it, as is every other one.
    ///
    /// A touch along a curve shorter than the region, whose w₁ lies below half its diagonal, is no touch along a curve
    /// here or in step 5 (Q definite: an isolated touch), and its candidates in the flat valley are no candidates of
    /// it; the subdivision still halves along such a curve.
    ///
    /// # Preconditions
    /// `c` lies within the tolerance of both surfaces ([`Search::meets`]), as a candidate of [`Search::suspicious`].
    ///
    /// # Errors
    /// The ends of the search at `c` as in step 5, which [`Search::settled`] makes its result:
    /// [`IntersectionError::Coincident`] where the pieces overlap, [`IntersectionError::Tangential`] where nothing
    /// explains the touch; those of [`Search::region_touches`] and [`Search::shared_pieces`].
    ///
    /// # Cost
    /// The second order at `c` (an evaluation of both surfaces with their second derivatives), which ends the check for
    /// every candidate with no flat eigenvalue; for the others the normals at `c`, and once per search the touches
    /// along the rims and the contact curves and their strips ([`Search::strip_along`]), or what the pieces share
    /// ([`Search::shared_pieces`]).
    fn bottom_touch(
        &self,
        c: &GuidePoint,
        hints: &Hints,
        zones: &[KnownTouch],
        touches: &mut Vec<Raw>,
        found: &mut FoundTouches,
    ) -> Result<(), IntersectionError> {
        let (l1, l2) = self.separation(c);
        let flat = |l: f64| self.flat_across(l);
        if !flat(l1) {
            return Ok(());
        }
        let resolved_before =
            self.at_pole(c) || self.fold_near(c).is_some() || zones.iter().any(|zone| zone.explains(c.position));
        if resolved_before {
            return Ok(());
        }
        if flat(l2) {
            if !self.may_be_singular(c) {
                return Ok(());
            }
            // The continued surfaces lie on each other across the region: what the pieces share decides.
            return match self.shared_at(c)? {
                Shared::Region => {
                    self.step_classify(
                        c,
                        "Coincident",
                        "both eigenvalues flat across the region at the bottom, and the pieces overlap: the surfaces \
                         lie on each other",
                    );
                    Err(IntersectionError::Coincident(c.position))
                }
                // The strips about the common rims drop the pairs along them.
                Shared::Rims => self.search_known_touches(touches, found),
                // Points, which step 5 gives.
                Shared::Corners(_) => Ok(()),
            };
        }
        let sine = self.sine(c);
        let across = compare_exact(
            sine * sine,
            self.tol * l2.abs(),
            "the band of a candidate against its way across to the touch, equal at the bound of the zone: the bound is \
             the decision",
        ) != Ordering::Greater;
        if !across {
            return Ok(());
        }
        let w2 = self.widths(l1, l2).1;
        if self.on_touch(c, w2, touches, hints) {
            return Ok(());
        }
        if !found.searched {
            self.search_known_touches(touches, found)?;
            if self.on_touch(c, w2, touches, hints) {
                return Ok(());
            }
        }
        if self.opposite_rim_touch(c, w2).is_some() {
            return Ok(());
        }
        self.step_classify(
            c,
            "Tangential",
            "one eigenvalue flat across the region at the bottom, and no known curve explains the touch",
        );
        Err(IntersectionError::Tangential(c.position))
    }

    /// The touches along the rims of the region and the contact curves ([`Search::region_touches`]), joined to
    /// `touches`, and the strips about them, joined to `found`; once per search, nothing if they were looked for.
    ///
    /// # Errors
    /// Those of [`Search::region_touches`].
    ///
    /// # Cost
    /// Those of [`Search::region_touches`], and a strip per touch ([`Search::strip_along`]).
    fn search_known_touches(&self, touches: &mut Vec<Raw>, found: &mut FoundTouches) -> Result<(), IntersectionError> {
        if found.searched {
            return Ok(());
        }
        found.searched = true;
        let before = touches.len();
        self.region_touches(touches)?;
        found.strips.extend(
            touches[before..]
                .iter()
                .filter_map(|r| self.strip_along(&r.curve, [&r.pcurve_a, &r.pcurve_b], r.t0, r.t1)),
        );
        found
            .rims
            .extend(touches[before..].iter().filter_map(|r| self.common_rim(r)));
        Ok(())
    }

    /// The curve `r`, on both surfaces, as one along a rim of the range of each, where it is one: at
    /// [`COMMON_RIM_PLACES`] places along it, its curve in the parameter plane of each surface lies within the least
    /// size of a piece ([`Search::min_size`]) of one rim line of the range of that surface, measured in space, and its
    /// parameter along the rim of each moves on from place to place.
    ///
    /// # Cost
    /// Per place an evaluation of both curves and of both surfaces to the first order; one allocation.
    fn common_rim(&self, r: &Raw) -> Option<CommonRim> {
        let at = |k: usize| r.t0 + (r.t1 - r.t0) * (k as f64 / (COMMON_RIM_PLACES - 1) as f64);
        let uv = |side: Side, t: f64| match side {
            Side::A => r.pcurve_a.eval(t),
            Side::B => r.pcurve_b.eval(t),
        };
        // The rim line of the range of a side that the curve runs along: within the least size of a piece of it at
        // every place.
        let line_of = |side: Side| {
            self.range_rims(side).find(|line| {
                let across = line.axis.other();
                (0..COMMON_RIM_PLACES).all(|k| {
                    let uv = uv(side, at(k));
                    let d = self.surface_of(side).derivatives(uv.x, uv.y, 1);
                    let speed = d.along(across).at(1).length();
                    match classify(
                        ((uv.component(across.index()) - line.at) * speed).abs(),
                        self.min_size(),
                    ) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    }
                })
            })
        };
        let lines = [line_of(Side::A)?, line_of(Side::B)?];
        let mut places: Vec<[f64; 2]> = (0..COMMON_RIM_PLACES)
            .map(|k| {
                [Side::A, Side::B].map(|side| {
                    let line = lines[side.index()];
                    uv(side, at(k)).component(line.axis.index())
                })
            })
            .collect();
        if compare_exact(
            places[0][0],
            places[COMMON_RIM_PLACES - 1][0],
            "the parameters along a rim at the ends of a curve along it, the lower of which starts it",
        ) == Ordering::Greater
        {
            places.reverse();
        }
        // The way the parameter along the rim of a side goes between two places.
        let way = |k: usize, w: &[[f64; 2]]| {
            compare_exact(
                w[0][k],
                w[1][k],
                "the parameters along a rim at neighbouring places of a curve",
            )
        };
        let along_b = way(1, &places[..2]);
        let moves_on = along_b != Ordering::Equal
            && places
                .windows(2)
                .all(|w| way(0, w) == Ordering::Less && way(1, w) == along_b);
        moves_on.then_some(CommonRim { lines, places })
    }

    /// True if the pair of rectangles `pieces` of the parameter planes of a and b lies on both sides of a curve along
    /// a rim that both ranges share, facing each other across it, and the surfaces come within the tolerance of each
    /// other over it only along that rim: what the pair holds is the curve, which is known. How the surfaces lie to
    /// each other along the curve (touching, crossing, or crossing and touching at an end of it) plays no part: the
    /// ranges alone keep them apart beside it.
    ///
    /// Proven from either side ([`Search::faces_across_rim`]): where the curve ends inside a rim of one range, the
    /// piece of that range about its end reaches beyond the curve, while the piece of the other, whose range ends
    /// there, lies within it.
    ///
    /// # Cost
    /// Nothing without such a curve or for a pair not against its rims; else once or twice two ribbons and some forty
    /// operations on ranges.
    fn beside_common_rim(&self, rims: &[CommonRim], pieces: [Box2; 2]) -> bool {
        rims.iter().any(|rim| {
            self.faces_across_rim(rim, pieces, [Side::A, Side::B])
                || self.faces_across_rim(rim, pieces, [Side::B, Side::A])
        })
    }

    /// The proof of [`Search::beside_common_rim`] for the curve `rim` from the side `first` of `[first, second]`, below
    /// named a, the other one b.
    ///
    /// Each piece lies against its rim line; that of a along within the curve, that of b along
    /// within the part of its rim that faces the piece of a, and one length of that part beyond each end (the
    /// neighbours along, which share a point of the rim with it). Then, with ∂ₓ the derivative into the range and ∂ₛ
    /// the one along the rim, each enclosed over the piece of a and over the piece of b with the part of its rim
    /// facing a ([`pm_geometry::Ribbon`]), a unit vector `along` the rim and a unit vector `inward` across it into the
    /// range of a:
    ///
    /// - c_a ≤ ∂ₓ S_a · inward and c_b ≤ −∂ₓ S_b · inward, both positive: the ranges lie on opposite sides of the rim;
    /// - |∂ₓ S_a · along| ≤ ε_a, |∂ₓ S_b · along| ≤ ε_b, |∂ₛ S_b · inward| ≤ γ and v ≤ |∂ₛ S_b · along|, v positive.
    ///
    /// A point p of a at the depth x_a and a point q of b at the depth x_b, at the rim parameters s and s′, differ by
    /// the way into a, the step between the rims at s (at most the gap d of the curve), the way along the rim of b
    /// from the place facing s to s′, of the length δ in its parameter, and the way out of b. So
    /// (p − q) · inward ≥ c_a x_a + c_b x_b − γ δ − d and |(p − q) · along| ≥ v δ − ε_a x_a − ε_b x_b − d. Where both are at
    /// most τ: x_a (c_a − γ ε_a / v) + x_b (c_b − γ ε_b / v) ≤ (τ + d) (1 + γ / v). With γ ≤ v and each factor at least
    /// [`RIM_LEFT`] of its c, points within the tolerance of each other lie within 4 (τ + d) / c of the rim, a few
    /// tolerances: on the curve along it.
    ///
    /// # Cost
    /// Two ribbons and some forty operations on ranges for a pair against the rims; O(1) for any other.
    fn faces_across_rim(&self, rim: &CommonRim, pieces: [Box2; 2], [first, second]: [Side; 2]) -> bool {
        // Each piece against its rim line, with the sign of the direction into its range.
        let inward = |side: Side| {
            let (line, piece) = (rim.lines[side.index()], pieces[side.index()]);
            let across = line.axis.other().index();
            let on = |x: f64| {
                compare_exact(
                    x,
                    line.at,
                    "a side of a piece against a rim line of its range, the same value where it lies on it",
                ) == Ordering::Equal
            };
            if on(piece.min.component(across)) {
                Some(1.0)
            } else if on(piece.max.component(across)) {
                Some(-1.0)
            } else {
                None
            }
        };
        let (Some(into_a), Some(into_b)) = (inward(first), inward(second)) else {
            return false;
        };
        let along = |side: Side| {
            let k = side.index();
            let axis = rim.lines[k].axis.index();
            (pieces[k].min.component(axis), pieces[k].max.component(axis))
        };
        let Some(facing) = rim.facing(first.index(), along(first)) else {
            return false;
        };
        let (b0, b1) = along(second);
        let reach = facing.1 - facing.0;
        if compare_exact(
            b0,
            facing.0 - reach,
            "a piece against the start of the part of a rim that faces another",
        ) == Ordering::Less
            || compare_exact(
                b1,
                facing.1 + reach,
                "a piece against the end of the part of a rim that faces another",
            ) == Ordering::Greater
        {
            return false;
        }
        // The derivatives into the range and along the rim over a rectangle, in the measure of the rectangle.
        let derivatives = |side: Side, rectangle: Box2| {
            let axis = rim.lines[side.index()].axis;
            let half = (rectangle.max - rectangle.min) * 0.5;
            let unit = |axis: ParameterAxis| Vec2::ZERO.with_component(axis.index(), half.component(axis.index()));
            let ribbon = Ribbon::of(
                self.surface_of(side),
                rectangle.center(),
                unit(axis),
                unit(axis.other()),
            )?;
            let whole = Range::new(-1.0, 1.0);
            Some((ribbon.over(0, 1, whole), ribbon.over(1, 0, whole)))
        };
        // The piece of b with the part of its rim that faces the piece of a.
        let axis_b = rim.lines[second.index()].axis.index();
        let widened = Box2::new(
            pieces[second.index()].min.with_component(
                axis_b,
                smaller_exact(
                    b0,
                    facing.0,
                    "starts of two ranges, the earlier of which starts their hull",
                ),
            ),
            pieces[second.index()].max.with_component(
                axis_b,
                larger_exact(b1, facing.1, "ends of two ranges, the later of which ends their hull"),
            ),
        );
        let (Some((into_of_a, _)), Some((into_of_b, along_of_b))) =
            (derivatives(first, pieces[first.index()]), derivatives(second, widened))
        else {
            return false;
        };
        let middle = |r: [Range; 3]| Vec3::new(r[0].middle(), r[1].middle(), r[2].middle());
        let Some(tangent) = middle(along_of_b).normalized() else {
            return false;
        };
        let across = middle(into_of_a) * into_a;
        let Some(inward) = (across - tangent * across.dot(tangent)).normalized() else {
            return false;
        };
        let dot = |r: [Range; 3], v: Vec3| r[0].scaled(v.x).plus(r[1].scaled(v.y)).plus(r[2].scaled(v.z));
        let c_a = dot(into_of_a, inward).scaled(into_a).lo();
        let c_b = dot(into_of_b, inward).scaled(-into_b).lo();
        let (e_a, e_b) = (
            dot(into_of_a, tangent).largest_magnitude(),
            dot(into_of_b, tangent).largest_magnitude(),
        );
        let turn = dot(along_of_b, inward).largest_magnitude();
        let speed = dot(along_of_b, tangent).distance_to(0.0);
        if sign_of_bound(speed) != Ordering::Greater {
            return false;
        }
        let ratio = Range::point(turn).over(Range::point(speed));
        // What is left of the rate c of leaving the rim after the turning of the rim: at least its share.
        let left = |c: f64, e: f64| {
            sign_of_bound(
                Range::point(c)
                    .scaled(1.0 - RIM_LEFT)
                    .minus(ratio.times(Range::point(e)))
                    .lo(),
            ) != Ordering::Less
        };
        sign_of_bound(c_a) == Ordering::Greater
            && sign_of_bound(c_b) == Ordering::Greater
            && compare_exact(
                turn,
                speed,
                "certified bounds of the turning of a rim and of its speed: the bound is the decision",
            ) != Ordering::Greater
            && left(c_a, e_a)
            && left(c_b, e_b)
    }

    /// True if the rectangle `piece` of the parameter plane of the surface of `side` lies against a rim line of the
    /// range of that surface ([`Search::range_rims`]).
    fn at_rim(&self, side: Side, piece: Box2) -> bool {
        self.range_rims(side).any(|line| line.borders(piece))
    }

    /// The parameter lines that bound the range of the surface of `side` in the directions in which it bounds a
    /// branch: per such direction across, the lines at both of its ends.
    fn range_rims(&self, side: Side) -> impl Iterator<Item = RimLine> + use<'_, 's> {
        let i = side.index();
        let range = self.uv(side);
        ParameterAxis::ALL
            .into_iter()
            .filter(move |line| self.bounded[i][line.other().index()])
            .flat_map(move |line| {
                let across = line.other().index();
                [range.min.component(across), range.max.component(across)].map(|at| RimLine { side, axis: line, at })
            })
    }

    /// The start points where branches cross the rims of the parameter ranges of both surfaces, and the touches along
    /// them: each parameter line at a bound of a range ([`Search::range_rims`]) intersected with the other surface
    /// over its range ([`Search::line_starts`]), its points over the whole line.
    ///
    /// # Errors
    /// Those of [`Search::line_starts`].
    ///
    /// # Cost
    /// One intersection of a parameter line with the other surface per bounded rim, at most eight.
    fn range_rim_starts(&self, starts: &mut Vec<GuidePoint>, touches: &mut Vec<Raw>) -> Result<(), IntersectionError> {
        for side in [Side::A, Side::B] {
            let (own, other) = (self.uv(side), self.uv(side.other()));
            for line in self.range_rims(side) {
                let axis = line.axis.index();
                let rim = Rim {
                    line,
                    t0: own.min.component(axis),
                    t1: own.max.component(axis),
                    other,
                };
                self.line_starts(line, &[rim], other, starts, touches)?;
            }
        }
        Ok(())
    }

    /// The touches along the rims of the region itself (see [`Search::line_starts`]) and along the contact curves of a
    /// blend surface ([`Search::contact_touches`]): the subdivision never makes them rims of a leaf (the normal cones
    /// of pieces on both sides of a touch never separate), while a touch along a rim of the region is the common case,
    /// the edge where two faces touch or the contact curve of a blend whose cross section spans the same angle along
    /// it. Looked for only when a singular point needs a touch to explain it (see [`Search::singular_points`]), so
    /// that a pair without one pays nothing for them.
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsCurve::intersect_surface`], see [`Search::line_starts`].
    ///
    /// # Cost
    /// One intersection of a parameter line with the other surface per bounded rim, at most eight; for a blend
    /// surface those of [`Search::contact_touches`].
    fn region_touches(&self, touches: &mut Vec<Raw>) -> Result<(), IntersectionError> {
        for side in [Side::A, Side::B] {
            for line in self.range_rims(side) {
                self.line_starts(line, &[], self.uv(side.other()), &mut Vec::new(), touches)?;
            }
            self.contact_touches(side, touches)?;
        }
        Ok(())
    }

    /// What the pieces of the region share where the continued surfaces lie on each other across it ([`Shared`]):
    /// contact is decided on the pieces over their ranges, never on their continuations. The rims of both ranges
    /// ([`Search::range_rims`]) are intersected with the other surface over its range, as for the touches along the
    /// rims of the region ([`Search::line_starts`]). A touch along a rim longer than the minimum size
    /// ([`Search::min_size`]) that runs along a rim of the other range too is a common rim ([`Search::common_rim`]);
    /// any other runs inside the other piece, which then lies on both sides of it, so that the pieces overlap. A
    /// shorter one is no object: a rim through the common corner of two diagonal neighbours on one smooth surface lies
    /// on the continuation of the other and meets the other piece only in the corner. Where no rim runs on the other
    /// piece, the pieces share the corners of their ranges that lie on it ([`Search::corners_on_other`]).
    ///
    /// Once per search: what the pieces share depends on their ranges, not on the candidate that asks.
    ///
    /// Limit: the intersection of a curve with a procedural surface it lies on gives no section where no band in one
    /// dimension decides it (a rim on a NURBS surface gives a point), so that rims say nothing there; an overlap of
    /// such pieces shows at a point inside both ([`Search::shared_at`]).
    ///
    /// # Errors
    /// Those of [`Search::line_starts`].
    ///
    /// # Cost
    /// One intersection of a parameter line with the other surface per bounded rim, at most eight; where no rim runs
    /// on the other piece, one projection onto the other surface per corner, at most eight. Once per search.
    fn shared_pieces(&self) -> Result<Shared, IntersectionError> {
        if let Some(shared) = self.shared.borrow().as_ref() {
            return Ok(shared.clone());
        }
        let mut rims = Vec::new();
        for side in [Side::A, Side::B] {
            for line in self.range_rims(side) {
                self.line_starts(line, &[], self.uv(side.other()), &mut Vec::new(), &mut rims)?;
            }
        }
        let long: Vec<&Raw> = rims
            .iter()
            .filter(|r| is_longer_than(&r.curve, r.t0, r.t1, self.min_size()))
            .collect();
        let shared = if long.iter().any(|r| self.common_rim(r).is_none()) {
            Shared::Region
        } else if !long.is_empty() {
            Shared::Rims
        } else {
            Shared::Corners(self.corners_on_other())
        };
        *self.shared.borrow_mut() = Some(shared.clone());
        Ok(shared)
    }

    /// What the pieces share about `c`, a point where the continued surfaces lie on each other across the region:
    /// where `c` lies inside both ranges ([`Search::inside_both`]), the pieces lie on each other about it, an overlap;
    /// otherwise what their rims and corners share ([`Search::shared_pieces`]).
    ///
    /// # Errors
    /// Those of [`Search::shared_pieces`].
    ///
    /// # Cost
    /// [`Search::inside_both`]; where it does not hold, [`Search::shared_pieces`].
    fn shared_at(&self, c: &GuidePoint) -> Result<Shared, IntersectionError> {
        if self.inside_both(c) {
            return Ok(Shared::Region);
        }
        self.shared_pieces()
    }

    /// True if the parameters of `p` lie inside the ranges of both surfaces, farther than the minimum size
    /// ([`Search::min_size`]) from every rim line of both, the way measured in space by the rate of the surface along
    /// the parameter at `p` (first order): a point of both pieces about which both pieces reach on every side. A
    /// direction in which a range bounds no branch (a period) has no rim.
    ///
    /// # Cost
    /// Both surfaces with their first derivatives at `p`.
    fn inside_both(&self, p: &GuidePoint) -> bool {
        [Side::A, Side::B].into_iter().enumerate().all(|(i, side)| {
            let (uv, range) = (p.uv(side), self.uv(side));
            let d = self.surface_of(side).derivatives(uv.x, uv.y, 1);
            let rates = [d.at(1, 0).length(), d.at(0, 1).length()];
            (0..2).filter(|&axis| self.bounded[i][axis]).all(|axis| {
                let at = uv.component(axis);
                [at - range.min.component(axis), range.max.component(axis) - at]
                    .into_iter()
                    .all(|way| {
                        // A way along the surface against the minimum size: within its tolerance the point does not
                        // surely lie beyond it.
                        compare_with_tolerance(way * rates[axis], self.min_size(), self.tol) == Comparison::Greater
                    })
            })
        })
    }

    /// The corners of the ranges of both surfaces that lie within the tolerance of the other piece (its surface over
    /// its range, [`surface_distance::project`]), each with its foot there, merged within the tolerance (those of a
    /// first, then those of b): the points the pieces share where no rim of one runs on the other
    /// ([`Search::shared_pieces`]). A range has corners only where it bounds a branch in both directions.
    ///
    /// # Cost
    /// One evaluation of a surface and one projection onto the other per corner, at most eight; one allocation.
    fn corners_on_other(&self) -> Vec<GuidePoint> {
        let mut corners: Vec<GuidePoint> = Vec::new();
        for (i, side) in [Side::A, Side::B].into_iter().enumerate() {
            if !(self.bounded[i][0] && self.bounded[i][1]) {
                continue;
            }
            let other = self.surface_of(side.other());
            for corner in self.uv(side).corners() {
                let p = self.surface_of(side).eval(corner.x, corner.y);
                let (foot, distance) = surface_distance::project(other, p, self.uv(side.other()));
                // A distance from the other piece: within the tolerance the corner lies on it.
                if classify(distance, self.tol) == Comparison::Greater {
                    continue;
                }
                let point = GuidePoint::on(side, p, corner, foot);
                if !corners.iter().any(|c| c.position.coincides(point.position, self.tol)) {
                    corners.push(point);
                }
            }
        }
        corners
    }

    /// The touches along the contact curves of the surface of `side` with its supports, where it is a blend surface:
    /// each contact curve over the range of u of the region within the range of the edge of the blend (where it has
    /// its cross sections; the range of a face may exceed it by roundings) intersected with the other surface over its
    /// range, and of the sections those along which the surfaces touch ([`Search::touches_over`]) added as for a rim
    /// ([`Search::add_touch`]). A blend touches each support along its contact curve, so where the other surface lies
    /// on a support (the plane of a face beside a round, in which a face of another body lies) the surfaces touch
    /// along that curve. A section along which they cross is a branch, which tracing finds from the start points.
    ///
    /// A contact curve without a cross section over the range, or one that the intersection of a curve and a surface
    /// cannot represent on the other surface (on an extrusion, see [`GeometricAlgorithmsCurve::intersect_surface`]),
    /// explains nothing: the singular point then needs another explanation.
    ///
    /// # Errors
    /// As for [`GeometricAlgorithmsCurve::intersect_surface`].
    ///
    /// # Cost
    /// Per support the fits of the contact curve ([`BlendSurface::contact_pcurves`]), one intersection of a curve
    /// with a surface and per section [`Search::touches_over`].
    fn contact_touches(&self, side: Side, touches: &mut Vec<Raw>) -> Result<(), IntersectionError> {
        let surface = self.pair.surface(side);
        let Surface::Blend(blend) = surface else {
            return Ok(());
        };
        let (t0, t1) = blend.range();
        let u0 = larger_exact(
            self.uv(side).min.x,
            t0,
            "the starts of two ranges, the later of which bounds both",
        );
        let u1 = smaller_exact(
            self.uv(side).max.x,
            t1,
            "the ends of two ranges, the earlier of which bounds both",
        );
        if compare_exact(u0, u1, "the ends of the common range of two ranges") != Ordering::Less {
            return Ok(());
        }
        let other = self.pair.surface(side.other());
        for support in [SupportSide::Left, SupportSide::Right] {
            let Ok((on_blend, _, _)) = blend.contact_pcurves(support, u0, u1) else {
                continue;
            };
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), on_blend.clone())));
            let x = match curve.intersect_surface(other, u0, u1, self.uv(side.other()), self.tol) {
                Err(IntersectionError::Unsupported(_)) => continue,
                x => x?,
            };
            for s in &x.sections {
                let pcurves = side.in_order(&on_blend, &s.pcurve);
                if self.touches_over(&curve, pcurves, s.t0, s.t1) {
                    self.add_touch(side, &curve, &on_blend, s, touches);
                }
            }
        }
        Ok(())
    }

    /// What a search knows of the rims both ranges share before it looks for any: the branches of the hints `known`
    /// that run along a rim of the range of both surfaces ([`Search::common_rim`]), as a touch found along the rims
    /// would ([`Search::search_known_touches`]). The pairs on both sides of such a branch hold nothing but the branch
    /// ([`Search::beside_common_rim`]), wherever it is known from: the edge two faces share is a known branch of the
    /// Boolean, not found again along the rims.
    ///
    /// Whether the surfaces touch or cross along it plays no part. A branch they cross along that ends where they touch
    /// is the case that needs it: towards such an end the angle between the surfaces falls to nothing, the normal cones
    /// of two pieces about it never separate, and where the surfaces touch there to a higher order than the second, no
    /// second order tells what meets there either.
    ///
    /// # Cost
    /// Per branch of `known` [`Search::common_rim`]: its curves and both surfaces at a few places.
    fn known_found(&self, hints: &Hints) -> FoundTouches {
        FoundTouches {
            rims: hints
                .known
                .iter()
                .filter_map(|k| {
                    let ends = (k.t0, k.t1);
                    let closed = matches!(k.ends, crate::BranchEnds::Closed);
                    let raw = Raw::exact(
                        k.curve.clone(),
                        k.pcurve_a.clone(),
                        k.pcurve_b.clone(),
                        ends,
                        closed,
                        k.contact,
                    );
                    self.common_rim(&raw)
                })
                .collect(),
            ..FoundTouches::default()
        }
    }

    /// The strips about the tangential branches of the hints `known`, see [`Strip`] and [`Search::strip_along`]: at
    /// each of its samples as wide as the distance of the surfaces follows its second order across the branch there,
    /// so that the samples check the distance on a grid of about equal spacing both along and across the branch. A
    /// branch where that fails at every sample gives none.
    ///
    /// # Cost
    /// Per branch [`Search::strip_along`].
    fn strips(&self, hints: &Hints) -> Vec<Strip> {
        hints
            .known
            .iter()
            .filter(|k| self.touches_along(k))
            .filter_map(|k| self.strip_along(&k.curve, [&k.pcurve_a, &k.pcurve_b], k.t0, k.t1))
            .collect()
    }

    /// The strip about the curve `curve` over [t0, t1], along which the surfaces touch, with the curves `pcurves` in
    /// their parameter planes (a, b): of a tangential branch of `known` ([`Search::strips`]) or of a touch found while
    /// the subdivision runs ([`Search::bottom_touch`]). At each sample of the curve as wide as the distance of the
    /// surfaces follows its second order across it there ([`Search::verified_reach`], up to half the diagonal of the
    /// space of the region), with samples added between two neighbours that lie farther apart than the narrower of
    /// them is wide. Empty where that fails at every sample.
    ///
    /// # Preconditions
    /// t0 < t1; the curves in the parameter planes lie on both surfaces over [t0, t1].
    ///
    /// # Cost
    /// [`Search::verified_reach`] at the samples of the curve ([`samples`]) and at about its length over the width of
    /// the strip more. All samples share the projection onto b over the same widened range.
    fn strip_along(&self, curve: &Curve, pcurves: [&PCurve; 2], t0: f64, t1: f64) -> Option<Strip> {
        let half = self.region.space.diagonal() / 2.0;
        let around = around(self.b, self.region.uv_b, half);
        let prepared = OnceCell::new();
        let distance = |q| surface_distance::project_repeatedly(self.b, q, around, &prepared).1;
        let reach = |t: f64| {
            let p = GuidePoint {
                position: curve.eval(t),
                uv_a: pcurves[0].eval(t),
                uv_b: pcurves[1].eval(t),
            };
            (t, self.verified_reach(&p, curve.derivative(t), half, distance))
        };
        let mut samples: Vec<(f64, f64)> = samples(curve, t0, t1).into_iter().map(reach).collect();
        let mut i = 0;
        while i + 1 < samples.len() {
            let ((s, r), (u, q)) = (samples[i], samples[i + 1]);
            let narrower = smaller_exact(
                r,
                q,
                "radii of a strip at neighbouring samples, the narrower of which spaces them; a tie changes nothing",
            );
            if compare_exact(narrower, 0.0, "a radius, zero exactly where the strip is not verified")
                == Ordering::Greater
                && is_longer_than(curve, s, u, narrower)
            {
                samples.insert(i + 1, reach((s + u) / 2.0));
            } else {
                i += 1;
            }
        }
        let verified = samples.iter().any(|&(_, r)| {
            compare_exact(r, 0.0, "a radius, zero exactly where the strip is not verified") == Ordering::Greater
        });
        verified.then(|| Strip::new(curve.clone(), samples))
    }

    /// True if the surfaces touch along the known branch `k`: it says so, or they touch along its curve
    /// ([`Search::touches_over`]). The contact of a known branch says only how its normals lie against the angular
    /// resolution where the caller asked, and the contact curve of a fitted blend on its support lies a fit off it.
    ///
    /// # Cost
    /// That of [`Search::touches_over`] where the branch is not tangential.
    fn touches_along(&self, k: &crate::IntersectionBranch) -> bool {
        k.contact == Contact::Tangential || self.touches_over(&k.curve, [&k.pcurve_a, &k.pcurve_b], k.t0, k.t1)
    }

    /// True if the surfaces touch along the curve `curve` over [t0, t1], which lies on both with the curves `pcurves`
    /// in their parameter planes (a, b): at every sample of it ([`samples`], the start values of a search along it) a
    /// singular point may lie ([`Search::may_be_singular`]). Not the normals against the angular resolution, which a
    /// fitted surface misses along the curve where it touches another by construction (the contact curve of a fitted
    /// blend on its support). One sample where the surfaces cut across makes the curve one they cross along, touching
    /// at most at isolated places: the ends and the middle alone can all be such places, as the start and the middle
    /// of a ring along which two mirror images of a surface meet where it crosses the mirror at a right angle.
    ///
    /// # Preconditions
    /// The curves in the parameter planes lie on both surfaces over [t0, t1], within the tolerance of `curve`.
    ///
    /// # Cost
    /// Per sample, [`DISTANCE_SAMPLES`](crate::DISTANCE_SAMPLES) per span of the curve, an evaluation of the curves in
    /// the parameter planes and of the second order of both surfaces, up to the first where they cut across.
    fn touches_over(&self, curve: &Curve, pcurves: [&PCurve; 2], t0: f64, t1: f64) -> bool {
        samples(curve, t0, t1).into_iter().all(|t| {
            self.may_be_singular(&GuidePoint {
                position: curve.eval(t),
                uv_a: pcurves[0].eval(t),
                uv_b: pcurves[1].eval(t),
            })
        })
    }

    /// How far, up to `limit`, from the point `p` of a curve along which the surfaces touch (with the tangent
    /// `tangent`) the distance of a from b follows its second order across the curve, ½ · |λ₂| · s² (λ₂ of
    /// [`Search::separation`]), within the factor [`STRIP_MODEL_FACTOR`]: on a across the curve to both sides from
    /// s = w₂ (of [`Search::reaches`]) on, [`MODEL_GROWTH`] times as far each time, the largest s that holds on both
    /// sides; a side holds as far as `limit` or as far as it stays in the parameter range of a. Zero where the surfaces
    /// do not separate across the curve, or not as their second order says already at w₂. `distance_to_b` measures
    /// over a range wider than that of b in the region: where a touch runs along the rims of both ranges, from
    /// opposite sides (the end of a cylinder and the torus revolved from it), the feet over the range itself stop at
    /// the rim, and the distance grows with the first order, though the surfaces part with the second.
    ///
    /// # Cost
    /// One projection onto b per sample, at most 2 · log₂(`limit` / w₂).
    fn verified_reach(&self, p: &GuidePoint, tangent: Vec3, limit: f64, distance_to_b: impl Fn(Vec3) -> f64) -> f64 {
        let (l1, l2) = self.separation(p);
        let w2 = self.widths(l1, l2).1;
        if compare_exact(
            l2,
            0.0,
            "an eigenvalue, whose zero alone leaves no second order to follow",
        ) == Ordering::Equal
            || !w2.is_finite()
        {
            return 0.0;
        }
        let da = self.a.derivatives(p.uv_a.x, p.uv_a.y, 1);
        let Some(across) = da
            .normal()
            .and_then(|n| n.cross(tangent).normalized())
            .and_then(|e| da.parameters_of(e))
        else {
            return 0.0;
        };
        let mut reach = limit;
        for sign in [1.0, -1.0] {
            let mut verified = 0.0;
            let mut s = w2;
            let side = loop {
                let uv = p.uv_a + across * (sign * s);
                let beyond_limit = compare_exact(
                    s,
                    limit,
                    "an offset grown by a factor against the limit of the check, a bound of the sampling",
                ) == Ordering::Greater;
                if beyond_limit || !self.region.uv_a.contains(uv) {
                    break limit;
                }
                let q = self.a.eval(uv.x, uv.y);
                let distance = distance_to_b(q);
                let offset = q.dist(p.position);
                let model = 0.5 * l2.abs() * offset * offset;
                // The factor of the model is its margin: a distance at it follows.
                let below = compare_exact(
                    distance * STRIP_MODEL_FACTOR,
                    model,
                    "a distance against its model within the factor of the model, a margin: the factor is the decision",
                ) == Ordering::Less;
                let above = compare_exact(
                    distance,
                    model * STRIP_MODEL_FACTOR,
                    "a distance against its model within the factor of the model, a margin: the factor is the decision",
                ) == Ordering::Greater;
                if below || above {
                    break verified;
                }
                verified = offset;
                s *= MODEL_GROWTH;
            };
            reach = smaller_exact(
                reach,
                side,
                "the reaches of both sides, the smaller of which bounds the strip; a tie changes nothing",
            );
        }
        reach
    }

    /// The zones about the points of the hints `through` at which both surfaces touch: per point the critical point
    /// of the distance near it ([`Search::critical_near`]), if the surfaces lie within the tolerance there, with
    ///
    /// - a [`Ball`] ([`Search::verified_ball`]) where their normals are parallel or it lies in a zone of touch
    ///   ([`Search::in_touch_zone`]), and the gradient of their distance follows its second order about it;
    /// - otherwise an [`EndZone`] ([`Search::end_zone`]) where a branch of `known` along which the surfaces cross ends
    ///   at the point and an eigenvalue of Q is flat across the region there, about the point itself;
    /// - otherwise a [`Capsule`] ([`Search::verified_capsule`]) where the point is one of the hints `touching`;
    ///
    /// none where the zone has no extent. All reach up to half the diagonal of the space of the region. Each with its
    /// point, which is a candidate for a singular point.
    ///
    /// Where the ball finds no radius, because the higher orders outweigh the second along the eigenvector of λ₁
    /// already at its first circle, λ₁ is zero for the search whatever its value. A point `touching` is not asked
    /// whether the normals are parallel or it lies in a zone of touch: the caller knows the touch.
    ///
    /// # Preconditions
    /// `hints` are those the search was made with: `self.through` holds the feet of their points.
    ///
    /// # Cost
    /// Per point of the hints a critical point, and for a point of touch [`Search::verified_ball`]; without a ball, for
    /// an end of a known branch [`Search::end_zone`] and for a point `touching` [`Search::verified_capsule`].
    fn point_zones(&self, hints: &Hints) -> Vec<(GuidePoint, KnownTouch)> {
        let half = self.region.space.diagonal() / 2.0;
        self.through
            .iter()
            .enumerate()
            .filter_map(|(i, &start)| {
                let c = self.critical_from(start);
                if !self.meets(&c) {
                    return None;
                }
                if self.may_be_singular(&c)
                    && let Some(ball) = self.verified_ball(&c, half)
                {
                    return Some((c, KnownTouch::Ball(ball)));
                }
                if self.ends_a_crossing(hints, i)
                    && self.may_be_singular(&start)
                    && let Some(zone) = self.end_zone(&start, half)
                {
                    return Some((start, KnownTouch::End(zone)));
                }
                if !hints.touching.contains(&i) {
                    return None;
                }
                self.verified_capsule(&c, half)
                    .map(|capsule| (c, KnownTouch::Capsule(capsule)))
            })
            .collect()
    }

    /// True if a branch of the hints `known` along which the surfaces cross ends at the point `i` of the hints
    /// `through`.
    ///
    /// # Cost
    /// Per branch that ends there [`Search::touches_along`].
    fn ends_a_crossing(&self, hints: &Hints, i: usize) -> bool {
        hints
            .known
            .iter()
            .any(|k| matches!(k.ends, crate::BranchEnds::Open(s, e) if s == i || e == i) && !self.touches_along(k))
    }

    /// The zone about the end `p` of a known branch at which both surfaces touch (see [`EndZone`]), up to `limit`: the
    /// first of the circles about p, from the least size of a piece ([`Search::min_size`]) on and [`MODEL_GROWTH`]
    /// times as wide each time, on which every place is decided ([`Search::decided_around`]).
    ///
    /// None where neither eigenvalue of the second order at p is flat across the region ([`Search::flat_across`]): the
    /// second order tells there how the surfaces part, and the end is a crossing or a touch as any other, whose
    /// branches step 5 joins, also where no ball holds about it. None as well where no circle up to the limit is
    /// decided: the surfaces stay within the tolerance of each other along a way across the region, and the end
    /// explains nothing.
    ///
    /// # Cost
    /// The second order at p; where it is flat, [`Search::decided_around`] per circle, at most
    /// log₂(`limit` / min_size) + 1.
    fn end_zone(&self, p: &GuidePoint, limit: f64) -> Option<EndZone> {
        if !self.flat_across(self.separation(p).0) {
            return None;
        }
        let ([e1, e2], _) = self.second_order(p)?;
        let heights = self.heights(p);
        let mut radius = self.min_size();
        while compare_exact(
            radius,
            limit,
            "a radius against the limit of the check, a bound of the sampling",
        ) != Ordering::Greater
        {
            if self.decided_around(p, heights, [e1, e2], radius) {
                return Some(EndZone(Ball {
                    centre: p.position,
                    radius,
                }));
            }
            radius *= MODEL_GROWTH;
        }
        None
    }

    /// True if both surfaces are decided at every place of the circle of `radius` about `p` in their common tangent
    /// plane (`axes`) that lies over both ranges: farther apart than the tolerance, or crossing where no singular point
    /// may lie ([`Search::may_be_singular`]).
    ///
    /// The circle is asked in [`END_DIRECTIONS`] directions. Between two of them the least decided places are sought by
    /// halving: where the ranges end, where the surfaces cross, and where the distance turns round towards zero. So a
    /// valley of the distance narrower than the step between two directions is found, where its slope along the circle
    /// changes its sign.
    ///
    /// # Cost
    /// Two feet and two normals per direction, and [`END_HALVINGS`] times that per place sought between two.
    fn decided_around(&self, p: &GuidePoint, heights: Heights, axes: [Vec3; 2], radius: f64) -> bool {
        // At an angle on the circle: the feet, the distance along the normal and its slope along the circle; empty
        // where the place lies beyond a range or has no foot.
        let at = |angle: f64| -> Option<(GuidePoint, f64, f64)> {
            let (sin, cos) = sin_cos(angle);
            let q = p.position + axes[0] * (radius * cos) + axes[1] * (radius * sin);
            let mut feet = (p.uv_a, p.uv_b);
            let gradient = self.height_gradient(heights, axes, q, &mut feet)?;
            let x = GuidePoint {
                position: self.a.eval(feet.0.x, feet.0.y),
                uv_a: feet.0,
                uv_b: feet.1,
            };
            let apart = (self.b.eval(feet.1.x, feet.1.y) - x.position).dot(heights.normal);
            (self.region.uv_a.contains(feet.0) && self.region.uv_b.contains(feet.1))
                .then(|| (x, apart, gradient.dot(Vec2::new(-sin, cos))))
        };
        let decided = |(x, apart, _): &(GuidePoint, f64, f64)| {
            classify(*apart, self.tol) != Comparison::Within || !self.may_be_singular(x)
        };
        let sign = |value: f64| compare_exact(value, 0.0, "the sign of a sampled function, whose change is halved");
        // The place between two angles at which `before` turns from true to false.
        let halved = |mut low: f64, mut high: f64, before: &dyn Fn(f64) -> bool| {
            for _ in 0..END_HALVINGS {
                let middle = (low + high) / 2.0;
                if before(middle) {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            (low, high)
        };
        // Between two places on both ranges: the crossing or the turn of the distance towards zero.
        let between = |(t0, s0): (f64, (GuidePoint, f64, f64)), (t1, s1): (f64, (GuidePoint, f64, f64))| {
            let place = if sign(s0.1) != sign(s1.1) {
                halved(t0, t1, &|t| at(t).is_some_and(|s| sign(s.1) == sign(s0.1))).0
            } else if sign(s0.1 * s0.2) == Ordering::Less && sign(s1.1 * s1.2) == Ordering::Greater {
                halved(t0, t1, &|t| at(t).is_some_and(|s| sign(s.2) == sign(s0.2))).0
            } else {
                return true;
            };
            at(place).is_some_and(|s| decided(&s))
        };
        let angle = |k: usize| std::f64::consts::TAU * k as f64 / END_DIRECTIONS as f64;
        (0..END_DIRECTIONS).all(|k| {
            let (t0, t1) = (angle(k), angle(k + 1));
            match (at(t0), at(t1)) {
                (None, None) => true,
                (Some(s0), Some(s1)) => decided(&s0) && between((t0, s0), (t1, s1)),
                (Some(s0), None) => {
                    let end = halved(t0, t1, &|t| at(t).is_some()).0;
                    decided(&s0) && at(end).is_some_and(|s| decided(&s) && between((t0, s0), (end, s)))
                }
                (None, Some(s1)) => {
                    let start = halved(t0, t1, &|t| at(t).is_none()).1;
                    decided(&s1) && at(start).is_some_and(|s| decided(&s) && between((start, s), (t1, s1)))
                }
            }
        })
    }

    /// The ball about the point `p` at which both surfaces touch, up to `limit`: its centre and how far from it the
    /// gradient of their distance follows its second order; none where that is nowhere. With the heights f_a and f_b of both surfaces over their
    /// common tangent plane at p (along the normal of a, that of b turned by the sign σ of n_a · n_b), their difference
    /// g = f_b − f_a has the gradient g₀ + Q · x at x to second order (Q of [`Search::second_order`], g₀ the gradient
    /// at p), which vanishes at x₀ = −Q⁻¹ · g₀, the centre. Checked in [`BALL_DIRECTIONS`] directions on circles about
    /// the centre from the larger of w₂ (of [`Search::reaches`]) and the zone of a crossing ([`Search::zone_radius`]) on,
    /// [`MODEL_GROWTH`] times as far each time, at the feet of the points of the circle on both surfaces: the largest
    /// radius at which every sample deviates from Q · y (y the offset from the centre) by at most
    /// [`BALL_MODEL_FRACTION`] · |λ₁| · |y|. The surfaces are evaluated over their whole domains, not the ranges of the
    /// region: the ball concerns their shape about the point, and a point of touch on the rim of a range (the contact
    /// curve of a blend that bounds its band) has its ball on both sides. None where Q has an eigenvalue zero, itself or
    /// to the solver of the centre ([`solve_small`]; a touch along a curve, see [`Strip`]), a foot is not found, a normal turns away from that at p by a right angle or more,
    /// the centre lies beyond the first circle about p, or the first circle fails already.
    ///
    /// # Cost
    /// The gradient at p, then two feet and two normals per sample, at most [`BALL_DIRECTIONS`] · log₂(`limit` / w₂)
    /// samples.
    fn verified_ball(&self, p: &GuidePoint, limit: f64) -> Option<Ball> {
        let ([e1, e2], [q11, q12, q22]) = self.second_order(p)?;
        let (l1, _) = self.separation(p);
        if compare_exact(
            l1,
            0.0,
            "an eigenvalue, whose zero alone leaves no second order to follow",
        ) == Ordering::Equal
        {
            return None;
        }
        let heights = self.heights(p);
        let mut at_p = (p.uv_a, p.uv_b);
        let g0 = self.height_gradient(heights, [e1, e2], p.position, &mut at_p)?;
        // x₀ = −Q⁻¹ · g₀. An eigenvalue that is zero but for rounding (a touch along a curve whose λ₁ the second
        // order gives as a last bit) leaves Q singular to the solver: no centre, as for one that is zero itself.
        let [x, y] = solve_small([[q11, q12], [q12, q22]], [-g0.x, -g0.y])?;
        let x0 = Vec2::new(x, y);
        let first = larger_exact(
            self.reaches(p).1,
            self.zone_radius(p),
            "the radii from which the check starts, the larger of which it needs; a tie changes nothing",
        );
        // The centre beyond the first circle: the second order at p says nothing about the place it puts it.
        if compare_exact(
            x0.length(),
            first,
            "the offset of the centre against the first circle, a bound of the check: the bound is the decision",
        ) == Ordering::Greater
        {
            return None;
        }
        let centre = p.position + e1 * x0.x + e2 * x0.y;
        let directions: Vec<Vec3> = (0..BALL_DIRECTIONS)
            .map(|k| {
                let (s, c) = sin_cos(std::f64::consts::TAU * k as f64 / BALL_DIRECTIONS as f64);
                e1 * c + e2 * s
            })
            .collect();
        // Per direction the feet of the last circle: the start of the feet on the next one.
        let mut near: Vec<(Vec2, Vec2)> = vec![at_p; BALL_DIRECTIONS];
        let mut verified = 0.0;
        let mut circle = first;
        let ball = |radius: f64| {
            (compare_exact(radius, 0.0, "a radius, zero exactly where no circle was verified") == Ordering::Greater)
                .then_some(Ball { centre, radius })
        };
        loop {
            let s = smaller_exact(
                circle,
                limit,
                "a radius bounded by the limit of the check, a bound of the sampling",
            );
            for (d, last) in directions.iter().zip(near.iter_mut()) {
                let Some(g) = self.height_gradient(heights, [e1, e2], centre + *d * s, last) else {
                    return ball(verified);
                };
                let (c, t) = (d.dot(e1) * s, d.dot(e2) * s);
                let model = Vec2::new(q11 * c + q12 * t, q12 * c + q22 * t);
                // The fraction of the model is its margin: a deviation at it follows.
                if compare_exact(
                    (g - model).length(),
                    BALL_MODEL_FRACTION * l1.abs() * s,
                    "a deviation from the model against its fraction, a margin: the fraction is the decision",
                ) == Ordering::Greater
                {
                    return ball(verified);
                }
            }
            verified = s;
            if compare_exact(
                s,
                limit,
                "a radius bounded by the limit, which it equals once it reaches it",
            ) != Ordering::Less
            {
                return ball(verified);
            }
            circle *= MODEL_GROWTH;
        }
    }

    /// The heights of both surfaces over the tangent plane of a at `p`, see [`Heights`].
    fn heights(&self, p: &GuidePoint) -> Heights {
        let normal = self.a.normal(p.uv_a.x, p.uv_a.y);
        let sign = facing_sign(normal, self.b.normal(p.uv_b.x, p.uv_b.y));
        Heights { normal, sign }
    }

    /// The gradient at the point `q` of the difference g = f_b − f_a of the heights `heights` of both surfaces, in the
    /// orthonormal basis `axes` of their plane: the slopes of both surfaces at the feet of q, found from the feet
    /// `near`, which the feet found replace. The surfaces are evaluated over their whole domains. Empty where a foot is
    /// not found, or a surface has no normal there or one that turns away from that of the heights by a right angle or
    /// more.
    ///
    /// # Cost
    /// Two feet and two normals.
    fn height_gradient(&self, heights: Heights, axes: [Vec3; 2], q: Vec3, near: &mut (Vec2, Vec2)) -> Option<Vec2> {
        let (Ok(uv_a), Ok(uv_b)) = (self.pair.foot(Side::A, q, near.0), self.pair.foot(Side::B, q, near.1)) else {
            return None;
        };
        // The gradient of the height over the plane of a surface with the normal n at its foot.
        // Within the angular resolution of the plane the normal has no slope over it, as beyond the right angle.
        let slope = |n: Vec3| -> Option<Vec2> {
            let up = n.dot(heights.normal);
            match classify(up, ANGULAR_RESOLUTION) {
                Comparison::Greater => Some(Vec2::new(-n.dot(axes[0]) / up, -n.dot(axes[1]) / up)),
                Comparison::Less | Comparison::Within => None,
            }
        };
        let ga = slope(self.a.normal_off_folds(uv_a.x, uv_a.y)?)?;
        let gb = slope(self.b.normal_off_folds(uv_b.x, uv_b.y)? * heights.sign)?;
        *near = (uv_a, uv_b);
        Some(gb - ga)
    }

    /// The capsule about the point `p` at which both surfaces touch while the second order does not hold along the
    /// eigenvector of the smaller eigenvalue λ₁ of Q (see [`Capsule`]), up to `limit`. With the gradient G of the
    /// difference of the heights of both surfaces over their tangent plane at p ([`Search::height_gradient`]), split
    /// into its parts along that eigenvector e and across it, and λ₂ the other eigenvalue (of [`Search::separation`]),
    /// G across follows its second order at an offset s across where it deviates from λ₂ · s by at most
    /// [`BALL_MODEL_FRACTION`] · |λ₂| · |s|. Then:
    ///
    /// - The offsets across are w₂ (of [`Search::reaches`]) and [`MODEL_GROWTH`] times as far each time, as far as G
    ///   across follows to both sides of p; the last is the width.
    /// - The places along e, behind and ahead each on its own, are w₂ from p and as often [`MODEL_GROWTH`] times as
    ///   far. At each, the valley lies where G across vanishes, one step of the second order from the axis, and the
    ///   least distance of the surfaces across there is at least the distance at that step less the part that a
    ///   curvature across of at least (1 − [`BALL_MODEL_FRACTION`]) · |λ₂| allows for the slope left there. G across
    ///   follows at every offset to both sides of the valley, and the valley lies within the width of the axis.
    /// - The reach is the last place at which all of this holds, as far as the model holds at the samples, beyond the
    ///   zone of the touch (where the valley lies within the tolerance): the zone lies in the capsule. It ends before
    ///   the surfaces come near each other again: at the last place before one where the valley, farther apart than
    ///   the tolerance at a place before, lies within it once more, the next touch.
    /// - The radius is the width less the farthest the valley strays from the axis within the reaches.
    ///
    /// The surfaces are evaluated over their whole domains, as for the ball: the point of such a touch lies on the rim
    /// of the range of the face beyond a smooth edge, with the zone on both sides of it. Empty where Q is not defined,
    /// λ₂ is zero too, G across does not follow at w₂, or the valley stays within the tolerance up to a reach: the
    /// surfaces touch along a curve there (a plane on the flat circle of a torus), see [`Strip`].
    ///
    /// # Cost
    /// Two feet and two normals per sample: 2 · k samples for the width, k = log₂(width / w₂) + 1 offsets, and
    /// 2 · (k + 1) per place along, at most log₂(`limit` / w₂) + 1 places each way.
    fn verified_capsule(&self, p: &GuidePoint, limit: f64) -> Option<Capsule> {
        let ([e1, e2], [q11, q12, q22]) = self.second_order(p)?;
        let eigen = SymmetricEigen2::new(q11, q12, q22);
        let (l1, l2) = eigen.by_magnitude();
        let w2 = self.widths(l1, l2).1;
        if !w2.is_finite() {
            return None;
        }
        // The eigenvector of λ₂ in the basis (e₁, e₂), and the null direction perpendicular to it.
        let across = eigen.dominant_axis();
        let along = across.perpendicular();
        let in_space = |x: Vec2| e1 * x.x + e2 * x.y;
        let heights = self.heights(p);
        // The fraction of the model is its margin: a deviation at it follows.
        let follows = |g: Vec2, s: f64| {
            compare_exact(
                (g.dot(across) - l2 * s).abs(),
                BALL_MODEL_FRACTION * l2.abs() * s.abs(),
                "a deviation from the model against its fraction, a margin: the fraction is the decision",
            ) != Ordering::Greater
        };
        let at_p = (p.uv_a, p.uv_b);
        // True if G across follows its second order at `offset` to both sides of `centre`, with the feet there found
        // from `feet` (per side), which they replace.
        let across_holds = |centre: Vec3, offset: f64, feet: &mut [(Vec2, Vec2); 2]| {
            [1.0, -1.0].into_iter().zip(feet.iter_mut()).all(|(sign, last)| {
                self.height_gradient(heights, [e1, e2], centre + in_space(across) * (sign * offset), last)
                    .is_some_and(|g| follows(g, sign * offset))
            })
        };
        // The offsets across at which G is checked, as far as it follows at p, each with its feet at p: where the feet
        // at the next place along start.
        let mut offsets: Vec<(f64, [(Vec2, Vec2); 2])> = Vec::new();
        let mut last = [at_p; 2];
        let mut s = w2;
        loop {
            let offset = smaller_exact(
                s,
                limit,
                "an offset bounded by the limit of the check, a bound of the sampling",
            );
            if !across_holds(p.position, offset, &mut last) {
                break;
            }
            offsets.push((offset, last));
            if compare_exact(
                offset,
                limit,
                "an offset bounded by the limit, which it equals once it reaches it",
            ) != Ordering::Less
            {
                break;
            }
            s *= MODEL_GROWTH;
        }
        let width = offsets.last()?.0;
        // How far the surfaces lie apart at the place of the feet `feet`, positive the way they part across the axis.
        // λ₂ is not zero, its reach w₂ being finite.
        let parting = match compare_exact(l2, 0.0, "an eigenvalue, not zero where its reach is finite: its sign") {
            Ordering::Less => -1.0,
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        let apart = |feet: (Vec2, Vec2)| {
            let (uv_a, uv_b) = feet;
            (self.b.eval(uv_b.x, uv_b.y) - self.a.eval(uv_a.x, uv_a.y)).dot(heights.normal) * parting
        };
        let mut reach = [0.0; 2];
        // The farthest the valley strays from the axis within the reaches.
        let mut strays = 0.0_f64;
        for (end, sign) in reach.iter_mut().zip([-1.0, 1.0]) {
            let mut on_axis_feet = at_p;
            let mut beside: Vec<[(Vec2, Vec2); 2]> = offsets.iter().map(|&(_, feet)| feet).collect();
            // Whether the valley lies farther apart than the tolerance at the reach.
            let mut parted = false;
            let mut t = w2;
            loop {
                let offset = smaller_exact(
                    t,
                    limit,
                    "an offset bounded by the limit of the check, a bound of the sampling",
                );
                let on_axis = p.position + in_space(along) * (sign * offset);
                let Some(g) = self.height_gradient(heights, [e1, e2], on_axis, &mut on_axis_feet) else {
                    break;
                };
                // The valley across the axis, where G across vanishes: one step of the second order from the axis,
                // and there the least distance that a curvature across of at least (1 − fraction) · |λ₂| allows.
                let off_axis = -g.dot(across) / l2;
                let in_valley = on_axis + in_space(across) * off_axis;
                let mut feet = on_axis_feet;
                let Some(g) = self.height_gradient(heights, [e1, e2], in_valley, &mut feet) else {
                    break;
                };
                let slope = g.dot(across);
                let valley = apart(feet) - slope * slope / (2.0 * (1.0 - BALL_MODEL_FRACTION) * l2.abs());
                let holds = offsets
                    .iter()
                    .zip(beside.iter_mut())
                    .all(|(&(s, _), feet)| across_holds(in_valley, s, feet));
                let strayed = compare_exact(
                    off_axis.abs(),
                    width,
                    "the offset of the valley against the width of the capsule, a bound of its model: the bound is the \
                     decision",
                ) != Ordering::Less;
                // The least distance of the valley against the tolerance: within it the surfaces meet there.
                let near = match classify(valley, self.tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                if !holds || strayed || (parted && near) {
                    break;
                }
                (*end, parted) = (offset, !near);
                strays = larger_exact(
                    strays,
                    off_axis.abs(),
                    "offsets of the valley, the farthest of which narrows the capsule; a tie changes nothing",
                );
                if compare_exact(
                    offset,
                    limit,
                    "an offset bounded by the limit, which it equals once it reaches it",
                ) != Ordering::Less
                {
                    break;
                }
                t *= MODEL_GROWTH;
            }
            // The zone of the touch ends within the reach. Otherwise the surfaces touch along the valley as far as
            // the capsule is checked: a touch along a curve (see [`Strip`]), no isolated one.
            if !parted {
                return None;
            }
        }
        Some(Capsule {
            centre: p.position,
            along: in_space(along),
            reach,
            radius: width - strays,
        })
    }

    /// The start points on the rims `rims` of leaves on the parameter line `rim` over the whole range of its surface:
    /// [`Search::curve_starts`] of the line over that range against the other surface over `against`. For the lines
    /// that the implicit way intersects the general way, and for the rims of the region itself (without `rims`).
    ///
    /// # Preconditions
    /// `rims` lie on `rim`; `against` lies in the range of the other surface and is not empty.
    ///
    /// # Errors
    /// Those of [`Search::curve_starts`].
    fn line_starts(
        &self,
        rim: RimLine,
        rims: &[Rim],
        against: Box2,
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let axis = rim.axis.index();
        let own = self.uv(rim.side);
        let Some(curve) = self.pair.surface(rim.side).parameter_line(rim.axis, rim.at) else {
            return Ok(());
        };
        let whole = Rim {
            line: rim,
            t0: own.min.component(axis),
            t1: own.max.component(axis),
            other: against,
        };
        self.curve_starts(&curve, whole, None, rims, starts, touches)
    }

    /// The start points on the rims `rims` of leaves from the intersection of the parameter line `curve` of `rim`
    /// over [`rim.t0`, `rim.t1`] with the other surface over `rim.other`, see the module, its distance measured from
    /// the surface as `onto` is prepared where given (over a range that holds `rim.other`): of its points, and of the
    /// middles of its transversal sections, those on a rim with their point of the other surface in the piece of that
    /// rim; also the middle of a section that the intersection of a curve and a surface cannot represent (e.g. where
    /// the line passes through the zone of touch of a crossing within the tolerance): it reports the middle as the
    /// point of its failure. A section along which the normals of both surfaces are parallel within the angular
    /// resolution (at its middle) is a touch along the line: it goes to `touches`, with the line in its own parameter
    /// plane and the curve of the section in the other, unless a touch found before holds its ends and its middle
    /// (the same line seen from both surfaces). Without `rims` (a rim of the region itself) only the touches.
    ///
    /// # Preconditions
    /// `curve` is the parameter line of `rim.line`; `rims` lie on it; `rim.other` lies in the range of the other
    /// surface and is not empty.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::intersect_surface`] but `Unsupported`.
    fn curve_starts(
        &self,
        curve: &Curve,
        rim: Rim,
        onto: Option<&OntoSurface<'_>>,
        rims: &[Rim],
        starts: &mut Vec<GuidePoint>,
        touches: &mut Vec<Raw>,
    ) -> Result<(), IntersectionError> {
        let Rim {
            line: RimLine { side, .. },
            t0,
            t1,
            other: other_range,
        } = rim;
        let (surface, other) = (self.pair.surface(side), self.pair.surface(side.other()));
        let x = match onto.map_or_else(
            || curve.intersect_surface(other, t0, t1, other_range, self.tol),
            |onto| crate::curve_surface::intersect_prepared(curve, onto, t0, t1, other_range, self.tol),
        ) {
            Err(IntersectionError::Unsupported(middle)) => {
                if !rims.is_empty() {
                    starts.push(self.through(middle));
                }
                return Ok(());
            }
            // The intersection of the line gives up: its start points cannot be found, and the rim is undecided.
            Err(IntersectionError::NotConverged(_)) => {
                self.undecided_rim(rim.line, curve, (t0, t1), other_range, UncertainReason::Tracing);
                return Ok(());
            }
            x => x?,
        };
        let uv_at = |t: f64| rim.line.uv_at(t);
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.rim-general", || {
            (
                format!(
                    "{curve} intersected with {other} as a curve against a surface: {} points, {} sections",
                    x.points.len(),
                    x.sections.len()
                ),
                vec![
                    pm_trace::Tagged::value("rim", crate::traced::TracedCurve::new(curve.clone(), t0, t1)),
                    pm_trace::Tagged::value(
                        "root",
                        pm_numerics::TracedPoints::new(x.points.iter().map(|p| p.position).collect()),
                    ),
                ],
            )
        });
        let mut push = |t: f64, position: Vec3, uv: Vec2| {
            // A measured parameter: within the parameter resolution of the end of a rim it lies on that rim.
            if rims
                .iter()
                .any(|r| Range::new(r.t0, r.t1).holds(t) == Placement::Within && r.other.contains(uv))
            {
                starts.push(GuidePoint::on(side, position, uv_at(t), uv));
            }
        };
        for point in &x.points {
            push(point.t, point.position, point.uv);
        }
        let own_line = rim.line.pcurve();
        for s in &x.sections {
            // A section along which the surfaces touch is a touch along the rim; one along which they cut across
            // contributes a place where they do as a start point, its middle where they cut across there.
            let crossing =
                crate::surface_surface::crossing_along((surface, other), curve, [&own_line, &s.pcurve], s.t0, s.t1);
            match crossing {
                None => self.add_touch(side, curve, &own_line, s, touches),
                Some(t) => push(t, curve.eval(t), s.pcurve.eval(t)),
            }
        }
        Ok(())
    }

    /// Adds the touches along the stretch [t0, t1] of the parameter line `line`, a rim of the range of its surface
    /// along which a crest says the surfaces touch, to `touches`: every section of the line on the other surface over
    /// its range ([`Search::add_touch`]), joined with the next across a stretch between them on which the line lies
    /// on that surface too, with its curve on it fitted over the whole run. Where the other surface ends before the
    /// stretch does, so does the touch. False, with no touch added, where the intersection of the line with the
    /// other surface gives up, the surface has no such line, a stretch between two sections lies on the other
    /// surface at some of its places and off it at others, or the curve of a run cannot be fitted.
    ///
    /// # Cost
    /// One intersection of a parameter line with a surface.
    fn rim_touch(&self, line: RimLine, (t0, t1): (f64, f64), touches: &mut Vec<Raw>) -> bool {
        let Some(curve) = self.pair.surface(line.side).parameter_line(line.axis, line.at) else {
            return false;
        };
        let other = self.pair.surface(line.side.other());
        let Ok(x) = curve.intersect_surface(other, t0, t1, self.uv(line.side.other()), self.tol) else {
            return false;
        };
        // Between two sections the line lies off the other surface (beyond its range, or farther from it than the
        // tolerance), or on it: where it crosses the surface within the band, the intersection of a curve and a
        // surface gives the crossing as a point and the sections end there. The stretches between the sections are
        // asked at [`RIM_TOUCH_PROBES`] places each: one that lies on the surface at all of them joins the sections
        // beside it into one touch, one that lies off it at all of them parts them, and one that does both says
        // nothing.
        let mut sections: Vec<&CurveSurfaceSection> = x.sections.iter().collect();
        sections.sort_by(|p, q| compare_exact(p.t0, q.t0, "starts of sections along a line, in their order"));
        let range = self.uv(line.side.other());
        let lies_on = |g0: f64, g1: f64| {
            let on = (1..=RIM_TOUCH_PROBES)
                .filter(|&k| {
                    let t = g0 + (g1 - g0) * (k as f64 / (RIM_TOUCH_PROBES + 1) as f64);
                    match classify(surface_distance::project(other, curve.eval(t), range).1, self.tol) {
                        Comparison::Within | Comparison::Less => true,
                        Comparison::Greater => false,
                    }
                })
                .count();
            match on {
                0 => Some(false),
                RIM_TOUCH_PROBES => Some(true),
                _ => None,
            }
        };
        // The runs of the stretch that lie on the other surface: from, to, and the section where a run is one.
        let mut runs: Vec<(f64, f64, Option<&CurveSurfaceSection>)> = Vec::new();
        let mut open: Option<(f64, f64, Option<&CurveSurfaceSection>)> = None;
        let mut from = t0;
        let ends = sections.iter().map(|s| Some(*s)).chain([None]);
        for section in ends {
            let (g0, g1) = (from, section.map_or(t1, |s| s.t0));
            let gap = compare_parameters(g0, g1) == Comparison::Less;
            let joined = if gap {
                match lies_on(g0, g1) {
                    Some(joined) => joined,
                    None => return false,
                }
            } else {
                // Nothing between: the sections meet, or the stretch begins or ends with one. Two sections that meet
                // stay two: each has its curve on the other surface, and where they meet that surface may have a
                // pole or a rim of its range, through which no curve is fitted.
                false
            };
            match (open, joined) {
                (Some((r0, _, _)), true) => open = Some((r0, section.map_or(t1, |s| s.t1), None)),
                (Some(run), false) => {
                    runs.push(run);
                    open = section.map(|s| (s.t0, s.t1, Some(s)));
                }
                (None, true) => open = Some((g0, section.map_or(t1, |s| s.t1), None)),
                (None, false) => open = section.map(|s| (s.t0, s.t1, Some(s))),
            }
            if let Some(s) = section {
                from = s.t1;
            }
        }
        runs.extend(open);
        let own = line.pcurve();
        let mut found = Vec::with_capacity(runs.len());
        for (r0, r1, section) in runs {
            match section {
                Some(s) => self.add_touch(line.side, &curve, &own, s, &mut found),
                None => {
                    let Ok((on_other, fitted)) = curve.pcurve_on(other, r0, r1, false) else {
                        return false;
                    };
                    let [pcurve_a, pcurve_b] = line.side.in_order(own.clone(), on_other);
                    found.push(Raw {
                        deviation: fitted,
                        ..Raw::exact(curve.clone(), pcurve_a, pcurve_b, (r0, r1), false, Contact::Tangential)
                    });
                }
            }
        }
        touches.extend(found);
        true
    }

    /// Adds the section `s` of the curve `curve` on the surface of `side`, whose curve in the parameter plane of that
    /// surface is `own`, on the other surface to `touches` as a touch along the curve, with `own` and the curve of the
    /// section on the other surface, unless a touch found before holds its ends and its middle (the same curve seen
    /// from both surfaces).
    ///
    /// A section whose curve on the other surface lies farther from `curve` than any object may carry as its tolerance
    /// ([`MAX_LOCAL_TOL`]) is no touch and is not added: the intersection of a curve and a surface gives such a
    /// section where the curve lies on the surface but the fit of its curve in the parameter plane follows other
    /// feet, as over a line along which the surface meets itself (the contact curve of a round over the edge of a
    /// ring swept with a twist: off by the radius of the round). As a touch it was a branch beside the curve, and the
    /// round of that edge did not close.
    ///
    /// # Preconditions
    /// `curve` is the image of `own` on the surface of `side` over the section, and the surfaces touch along it.
    fn add_touch(&self, side: Side, curve: &Curve, own: &PCurve, s: &CurveSurfaceSection, touches: &mut Vec<Raw>) {
        match classify(s.deviation, MAX_LOCAL_TOL) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return,
        }
        let t = (s.t0 + s.t1) / 2.0;
        let held = |r: &Raw| {
            [s.t0, t, s.t1]
                .iter()
                .all(|&x| foot_on_raw(r, curve.eval(x), self.tol).is_some())
        };
        if touches.iter().any(held) {
            return;
        }
        let [pcurve_a, pcurve_b] = side.in_order(own.clone(), s.pcurve.clone());
        let closed = curve.period().is_some_and(|p| same_parameter(s.t1 - s.t0, p));
        touches.push(Raw {
            deviation: s.deviation,
            ..Raw::exact(
                curve.clone(),
                pcurve_a,
                pcurve_b,
                (s.t0, s.t1),
                closed,
                Contact::Tangential,
            )
        });
    }

    /// A point of the hints `through` as a start point, with its projections onto both surfaces.
    fn through(&self, p: Vec3) -> GuidePoint {
        GuidePoint {
            position: p,
            uv_a: surface_distance::project(self.a, p, self.region.uv_a).0,
            uv_b: surface_distance::project(self.b, p, self.region.uv_b).0,
        }
    }

    /// The start points without those on a known branch or on a touch along a rim, the later of two within the
    /// tolerance at the same places ([`Search::at_places`]), sorted by (u_a, v_a, u_b, v_b).
    fn cleaned(&self, starts: Vec<GuidePoint>, touches: &[Raw], hints: &Hints) -> Vec<GuidePoint> {
        let mut kept: Vec<GuidePoint> = Vec::new();
        for s in starts {
            // Within the tolerance of a branch and its deviation, the sum of the tolerances of both, at its places.
            let known = hints.known.iter().any(|k| {
                let (t, distance) = project(&k.curve, s.position, k.t0, k.t1);
                classify(distance, self.tol + k.tolerance()) == Comparison::Within
                    && self.at_places(&s, k.pcurve_a.eval(t), k.pcurve_b.eval(t))
            }) || touches
                .iter()
                .any(|r| foot_on_raw(r, s.position, self.tol).is_some_and(|t| self.at_places_of(&s, r, t)));
            let merged = kept
                .iter()
                .any(|k| k.position.coincides(s.position, self.tol) && self.at_places(&s, k.uv_a, k.uv_b));
            if !known && !merged {
                kept.push(s);
            }
        }
        let key = |p: &GuidePoint| [p.uv_a.x, p.uv_a.y, p.uv_b.x, p.uv_b.y];
        kept.sort_by(|x, y| {
            key(x)
                .iter()
                .zip(key(y).iter())
                .map(|(p, q)| {
                    compare_exact(
                        *p,
                        *q,
                        "parameters of start points, sorted exactly so that the order does not depend on the \
                         subdivision; a tie keeps the order of the starts",
                    )
                })
                .find(|o| o.is_ne())
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        kept
    }

    /// True if the point `p` lies at the places `uv_a` and `uv_b` of the two surfaces, which reach its point within the
    /// tolerance: the same place on each within the minimum size ([`SurfaceEval::is_same_place`]). A surface may meet
    /// itself along its rims, as the side of a profile that the twist of a closed path turns onto the side of its
    /// neighbour does: a point of such a rim lies at two places, and a branch or a start at one of them is none at
    /// the other. The same place is within the minimum size, not within the tolerance: two places of one point are no
    /// closer along the surface than the width of the face between them, and a face narrower than the minimum size is
    /// a sliver.
    ///
    /// The same holds where a surface runs on beyond a closed curve it does not take for periodic, a blend along a
    /// closed curve of an intersection over more than one turn of it: a branch there is traced at both turns.
    ///
    /// # Cost
    /// Four evaluations of the surfaces.
    fn at_places(&self, p: &GuidePoint, uv_a: Vec2, uv_b: Vec2) -> bool {
        let reach = MIN_FEATURE_FACTOR * self.tol;
        self.a.is_same_place(p.uv_a, uv_a, reach) && self.b.is_same_place(p.uv_b, uv_b, reach)
    }

    /// [`Search::at_places`] at the places of the branch `r` at its parameter `t`.
    fn at_places_of(&self, p: &GuidePoint, r: &Raw, t: f64) -> bool {
        self.at_places(p, r.pcurve_a.eval(t), r.pcurve_b.eval(t))
    }

    /// True if `p` lies within the tolerance of both surfaces over their parameter ranges. A seed beyond them (pulled
    /// there from a point of the hints `through` outside the ranges) starts no branch: the branches are cut at the
    /// ranges, and the piece of its branch within them crosses a rim of a leaf, whose start point finds it.
    ///
    /// # Cost
    /// One projection onto each surface.
    fn within_ranges(&self, p: &GuidePoint) -> bool {
        // Distances, not negative: within the tolerance the point lies on the surface.
        classify(
            surface_distance::project(self.a, p.position, self.region.uv_a).1,
            self.tol,
        ) == Comparison::Within
            && classify(
                surface_distance::project(self.b, p.position, self.region.uv_b).1,
                self.tol,
            ) == Comparison::Within
    }

    /// The seed of a start point: the start pulled onto both surfaces along n_a × n_b; empty where the surfaces do
    /// not cut across within the angular resolution, the seed lies in a zone of touch, or the corrector fails.
    fn seed(&self, start: &GuidePoint) -> Option<GuidePoint> {
        let tangent = self.tangent(start)?;
        let seed = self
            .pair
            .correct(start.position, tangent, start.uv_a, start.uv_b)
            .ok()?;
        let tangent = self.tangent(&seed)?;
        (!self.in_touch_zone(&seed, tangent)).then_some(seed)
    }

    /// [`in_touch_zone`] at `p` of the surfaces of the search with its tolerance over the space of its region: a seed
    /// there belongs to the singular point (or the touch).
    fn in_touch_zone(&self, p: &GuidePoint, tangent: Vec3) -> bool {
        in_touch_zone([self.a, self.b], p, tangent, self.tol, self.region.space.diagonal())
    }

    /// True if a singular point can lie at `p`: the normals of both surfaces are parallel within the angular
    /// resolution, or `p` lies in a zone of touch along the direction of their intersection
    /// ([`Search::in_touch_zone`]). Elsewhere the surfaces cross cleanly.
    fn may_be_singular(&self, p: &GuidePoint) -> bool {
        self.tangent(p).is_none_or(|tangent| self.in_touch_zone(p, tangent))
    }

    /// [`sine`] at `p` of the surfaces of the search.
    fn sine(&self, p: &GuidePoint) -> f64 {
        sine([self.a, self.b], p)
    }

    /// The unit tangent n_a × n_b of the intersection at a point; empty where the normals are parallel within the
    /// angular resolution.
    fn tangent(&self, p: &GuidePoint) -> Option<Vec3> {
        let n = self
            .a
            .normal(p.uv_a.x, p.uv_a.y)
            .cross(self.b.normal(p.uv_b.x, p.uv_b.y));
        // The sine of the angle between the unit normals against the angular resolution: within it they are
        // parallel and the surfaces do not cut across; a length is not negative.
        match classify(n.length(), ANGULAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => None,
            Comparison::Greater => n.normalized(),
        }
    }

    /// The distance of the points of both surfaces at the parameters of `p`.
    fn gap(&self, p: &GuidePoint) -> f64 {
        self.a.eval(p.uv_a.x, p.uv_a.y).dist(self.b.eval(p.uv_b.x, p.uv_b.y))
    }

    /// True if the surfaces meet at the parameters of `p`: their points there lie within the tolerance of each other
    /// ([`Search::gap`], [`classify`] is `Within`; a distance is not negative). The one place of this rule for a
    /// candidate, a singular point and the end of a branch.
    fn meets(&self, p: &GuidePoint) -> bool {
        classify(self.gap(p), self.tol) == Comparison::Within
    }

    /// The critical point of the distance near the last node of a branch, or that node if Newton does not find it.
    fn critical_near(&self, at: Vec3) -> GuidePoint {
        self.critical_from(self.through(at))
    }

    /// The critical point of the distance from `start`, a point with its feet on both surfaces, or `start` if Newton
    /// does not find it: [`Search::critical_near`] for a point whose feet are known.
    fn critical_from(&self, start: GuidePoint) -> GuidePoint {
        self.pair
            .critical_point(start, [self.region.uv_a, self.region.uv_b])
            .unwrap_or(start)
    }

    /// The branch through `seed` within the region: its piece between the points where it leaves the region or ends, or
    /// the whole closed branch, as data ([`raw`]); none where the guide takes no step from the seed either way; with
    /// the ends (0 its start, 1 its end) where it runs into a singular point. An end at a crossing gets its zone of
    /// touch (the length s₀ of the half direction in which the branch leaves it): the zone must be known before the
    /// pieces are built, because the corrector fails within it. The branch is closed if its walk comes back to the seed
    /// either way: ahead first, and behind only if ahead it ends. A walk behind that comes back to the seed closes the
    /// branch as one ahead does, though ahead it left the ranges: both walks follow the same guide around the same
    /// loop, and the one that comes back shows the whole loop within the ranges up to the tolerance.
    ///
    /// An end gets a zone only where the end of the walk is the end of its guide ([`zones_at_ends`]), a preset one too;
    /// a walk that ends where the pieces of the curve cannot be built further ([`Search::cut`]) has no zone to end in.
    ///
    /// With the zones `preset` (behind, ahead) from the start: an end towards a crossing or a border of a touch known
    /// before the branch is traced, fixed at that point, where the guide ends also if tracing passes it instead of
    /// running into it (see [`TouchZone::end`]). A singular end with a preset zone keeps it; the others get theirs as
    /// said above. Without a preset, both empty.
    fn branch_with(&self, seed: GuidePoint, preset: [Option<TouchZone>; 2]) -> Result<Walked, IntersectionError> {
        // A seed where the surfaces do not cut across: they touch along a curve no closed form gives, e.g. a torus and
        // a cylinder tangent along a circle, where another branch meets it.
        if self.pair.node(seed, 0.0).is_none() {
            return Err(IntersectionError::Tangential(seed.position));
        }
        let traced = TracedBranch::new(self.pair.clone(), seed, false);
        let open = Arc::new(if preset == [None, None] {
            traced
        } else {
            traced.with_touch_zones(preset)
        });
        let ahead_stop = self.walk(&open, Direction::Ahead);
        self.step_guide(&open, Direction::Ahead, &ahead_stop);
        let ends = match ahead_stop.end() {
            Some(ahead) => {
                let behind_stop = self.walk(&open, Direction::Behind);
                self.step_guide(&open, Direction::Behind, &behind_stop);
                behind_stop.end().map(|behind| (behind, ahead))
            }
            None => None,
        };
        let Some((start, end)) = ends else {
            let closed = Arc::new(TracedBranch::new(self.pair.clone(), seed, true));
            let period = closed.period().expect("a closed branch has a period");
            // A loop whose guide runs through a point at which the surfaces touch (their normals parallel there, so
            // that the tangent n_a × n_b of a node beyond it points back) has a piece that is not regular and no
            // closed data: it is open, from the far node of that piece around the loop to its near node, both ends at
            // that singular point, which the classification of the singular points resolves as before.
            // The pieces of the loop reach around it, unless they end before: an exact point between two nodes is not
            // found, or its node lies on another sheet of a surface. Then the loop runs into a singular point there,
            // and the branch is open, from that point around the loop to it.
            let reach = closed.reach_ahead(period);
            if compare_exact(
                reach,
                period,
                "the reach of the pieces against the period, both of one guide",
            ) == Ordering::Less
            {
                return self.around_from(&open, reach - period, reach);
            }
            return match data_of(&closed, 0.0, period, true, [None, None]) {
                Ok(raw) => Ok(Walked {
                    branch: Some(raw),
                    ..Walked::default()
                }),
                Err(NurbsError::Singular(at)) => {
                    let (lo, hi) = closed.piece_around(at.x);
                    self.around_from(&open, hi - period, lo)
                }
                Err(_) => Err(IntersectionError::NotConverged(seed.position)),
            };
        };
        let [start, end] =
            regular_about_seed(&open, [start, end]).ok_or(IntersectionError::NotConverged(seed.position))?;
        let (t0, t1) = (start.t, end.t);
        let singular: Vec<(usize, Vec3)> = [(1, end.singular), (0, start.singular)]
            .into_iter()
            .filter_map(|(index, p)| p.map(|p| (index, p)))
            .collect();
        let limits = [start.limit, end.limit];
        let uncertain = [start.uncertain, end.uncertain];
        if !takes_a_step(t0, t1) {
            // No step from the seed: no branch. The caller drops it where both ways end at a bound, otherwise it takes
            // it for a singular point.
            return Ok(Walked {
                singular,
                ..Walked::default()
            });
        }
        // The data of the walked branch only where they are kept (no zone, or the zones leave no piece) or the
        // direction away from a crossing needs a point of them; that the data are regular is asked of the pieces
        // ([`TracedBranch::first_unproven`]), the error of [`raw`] where they are not.
        if open.first_unproven(t0, t1).is_some() {
            return Err(IntersectionError::NotConverged(open.eval(t0)));
        }
        let mut tails = Vec::new();
        for (lo, hi) in [(start.bound, t0), (t1, end.bound)] {
            match compare_parameters(lo, hi) {
                Comparison::Less => tails.push(raw(&open, lo, hi, false, [None, None])?),
                // The branch ends at the bound, or beyond it: it has nothing between the two that it does not show.
                Comparison::Within | Comparison::Greater => {}
            }
        }
        let mut walked: Option<Raw> = None;
        let walked_data = |walked: &mut Option<Raw>| -> Result<Raw, IntersectionError> {
            if walked.is_none() {
                *walked = Some(Raw {
                    uncertain,
                    ..raw(&open, t0, t1, false, limits)?
                });
            }
            Ok(walked.clone().expect("built above"))
        };
        let mut zones = preset;
        for &(index, p) in &singular {
            if preset[index].is_some() {
                continue;
            }
            let c = self.critical_near(p);
            if !self.meets(&c) {
                continue;
            }
            let halves = self.crossing_directions(&c);
            // As [`Search::away`] on the walked data: towards the first node of the guide away from the crossing, or
            // the middle of the data where no node lies there.
            let towards = match self.node_away_on(&open, (t0, t1), index, c.position, self.tol) {
                Some(n) => n.position,
                None => walked_data(&mut walked)?.curve.eval((t0 + t1) / 2.0),
            };
            if let Some(d) = (towards - c.position).normalized()
                && let Some(&(_, length)) = halves.iter().min_by(|x, y| {
                    compare_exact(
                        x.0.angle(d),
                        y.0.angle(d),
                        "angles to the half directions, the nearest of which is taken; on a tie the first",
                    )
                })
            {
                zones[index] = Some(TouchZone {
                    length,
                    foot: length,
                    end: None,
                });
            }
        }
        let zones = zones_at_ends(&open, zones, (t0, t1));
        if zones == preset {
            return Ok(Walked {
                branch: Some(walked_data(&mut walked)?),
                singular,
                tails,
            });
        }
        let zoned = Arc::new(open.with_touch_zones(zones));
        // The guide stays, but the pieces in a zone are built anew, and the corrector may give out before them: the
        // branch reaches as far as its pieces do there, as in the walk, which read the curve without the zones.
        // Where the zones leave no piece at all the curve has no parameter left, and the branch stays as it was walked.
        let reach = zoned.domain(t0, t1);
        let Some(range) = reach.range.filter(|r| !is_sliver(r.lo(), r.hi())) else {
            return Ok(Walked {
                branch: Some(walked_data(&mut walked)?),
                singular,
                tails,
            });
        };
        let limits = [reach.start.or(limits[0]), reach.end.or(limits[1])];
        Ok(Walked {
            branch: Some(Raw {
                uncertain,
                ..raw(&zoned, range.lo(), range.hi(), false, limits)?
            }),
            singular,
            tails,
        })
    }

    /// The open branch of `open` (the open trace of a loop) over [t0, t1], one period from a singular point of the loop
    /// around to it, where the pieces of the closed loop end (see [`Search::branch_with`]): both ends at that point,
    /// as far as the pieces of the open trace reach towards it each way.
    ///
    /// # Errors
    /// Those of [`raw`].
    ///
    /// # Cost
    /// The pieces of the open trace over the period, one way built anew.
    fn around_from(&self, open: &Arc<TracedBranch>, t0: f64, t1: f64) -> Result<Walked, IntersectionError> {
        let Some(range) = open.domain(t0, t1).range.filter(|r| !is_sliver(r.lo(), r.hi())) else {
            return Ok(Walked::default());
        };
        let singular_at = |t: f64| End {
            singular: Some(open.eval(t)),
            ..End::at(t)
        };
        let Some([start, end]) = regular_about_seed(open, [singular_at(range.lo()), singular_at(range.hi())]) else {
            return Err(IntersectionError::NotConverged(open.eval(0.0)));
        };
        let singular = [(1, end.singular), (0, start.singular)]
            .into_iter()
            .filter_map(|(index, p)| p.map(|p| (index, p)))
            .collect();
        if !takes_a_step(start.t, end.t) {
            // The regular part about the seed is no longer than the parameter resolution: no branch, as for a walk
            // that takes no step, and the seed lies at the singular point.
            return Ok(Walked {
                singular,
                ..Walked::default()
            });
        }
        // The loop ends where its pieces do, not where a zone preset for its guide lies ([`zones_at_ends`]).
        let zones = zones_at_ends(open, open.touch_zones(), (start.t, end.t));
        let curve = if zones == open.touch_zones() {
            Arc::clone(open)
        } else {
            Arc::new(open.with_touch_zones(zones))
        };
        Ok(Walked {
            branch: Some(raw(&curve, start.t, end.t, false, [None, None])?),
            singular,
            tails: Vec::new(),
        })
    }

    /// Reads the guide of `curve` in `direction` until it leaves the parameter ranges of the region or ends. The
    /// curve reaches only as far as its pieces: where those of a span of the guide cannot be built (the corrector
    /// finds no exact point between two of its nodes, e.g. on the rim of a surface that is not continued beyond it),
    /// the curve ends at the last node before which every exact point was found, where its domain ends as at a
    /// singular point, and so does the walk ([`Search::cut`]). The ends of the branch are parameters of the curve, so
    /// the walk follows the domain of the curve, not the guide alone; the domain is asked only where the walk stops
    /// short of a loop, up to the step it stops in, not up to the end of the chunk of that step.
    ///
    /// Where the place at which a step leaves a range cannot be found, tracing gives up: the step becomes an undecided
    /// region ([`UncertainReason::Tracing`], over both of its nodes), and the branch ends at the node before it, on the
    /// rim of the region ([`Search::exit`]).
    fn walk(&self, curve: &TracedBranch, direction: Direction) -> Stop {
        // The end fixed for the zone of touch in this direction, with the length of the zone, if it lies within the
        // ranges: a crossing on their rim.
        let end = match direction {
            Direction::Behind => curve.touch_zones()[0],
            Direction::Ahead => curve.touch_zones()[1],
        }
        .and_then(|z| z.end.map(|e| (e, z.length)))
        .filter(|(e, _)| self.within_ranges(e));
        for k in 0.. {
            let chunk = curve
                .guide_chunk(direction, k)
                .expect("a chunk follows every chunk that does not end the branch");
            for w in chunk.nodes().windows(2) {
                if end.is_some_and(|(e, length)| within_bound(w[0].position.dist(e.position), length)) {
                    // Within the zone of the crossing the branch ends at: a bound that passes there passes the
                    // crossing, which lies on it within the tolerance, and is one with it.
                    continue;
                }
                if let Some(stop) = self.exit(curve, direction, k, (&w[0], &w[1])) {
                    return stop;
                }
            }
            let last = chunk.nodes()[chunk.nodes().len() - 1];
            // Back at the seed, which the chunk says: the reason Loop alone is also the end of the range of a surface
            // after a period, a bound like any other.
            if chunk.closes() {
                return Stop::Loop;
            }
            match chunk.limit() {
                None => {}
                Some(limit) => {
                    if let Some((end, at)) = self.cut(curve, direction, k, last.t) {
                        return Stop::Singular(end, at);
                    }
                    return match limit {
                        DomainLimit::Singular => Stop::Singular(last.t, last.position),
                        _ => Stop::Boundary {
                            t: last.t,
                            bound: last.t,
                            limit: Some(limit),
                        },
                    };
                }
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// Where `curve` ends in `direction` before `until`, a node of chunk `k` of its guide, t and the point, a singular
    /// end of the walk: where its domain ends ([`CurveEval::domain`]), at the first node of a chunk up to `k` none of
    /// whose pieces can be built, or within a chunk at the end of the pieces before the first exact point that cannot
    /// be found. The point is the guide node at the first node of a chunk, else the curve at the end of its pieces.
    /// Empty where the curve reaches `until`. An end within a chunk ends the walk as one at the start of a chunk does,
    /// unless the walk leaves the ranges before it.
    ///
    /// # Cost
    /// The pieces up to `until`, built if they are not yet, none beyond the span of the guide that ends there; on an
    /// end within a chunk one evaluation.
    fn cut(&self, curve: &TracedBranch, direction: Direction, k: usize, until: f64) -> Option<(f64, Vec3)> {
        let chunk = |j: usize| {
            curve
                .guide_chunk(direction, j)
                .expect("the chunks up to the one the walk reads exist")
        };
        let domain = curve.domain(
            smaller_exact(until, 0.0, "a node of the guide and the seed at 0, in either order"),
            larger_exact(until, 0.0, "a node of the guide and the seed at 0, in either order"),
        );
        let reach = domain
            .range
            .expect("the request holds the seed, which lies on the branch");
        let (t, limit) = match direction {
            Direction::Ahead => (reach.hi(), domain.end),
            Direction::Behind => (reach.lo(), domain.start),
        };
        limit?;
        let first = (0..=k).map(chunk).map(|c| c.nodes()[0]).find(|first| {
            compare_exact(
                first.t,
                t,
                "the first node of a chunk and the end of the domain, which the domain takes from that node",
            ) == Ordering::Equal
        });
        Some((t, first.map_or_else(|| curve.eval(t), |f| f.position)))
    }

    /// How the walk of `curve` in `direction` ends in its step from the node `from` to the node `to` of chunk `k` of
    /// its guide, if it does (`pcurves` its curves in both parameter planes): where it first leaves the parameter
    /// ranges ([`Search::leaving`]), runs into an undecided region found so far ([`Search::region_entry`]), or where
    /// its pieces end ([`Search::cut`]), whichever comes first. Empty where the step stays within the ranges and the
    /// pieces.
    ///
    /// The point where the branch leaves a range is a parameter of the curve: where a coordinate of one of its curves
    /// in the parameter planes reaches a bound, the first such place along the walk over all bounds of both ranges, on
    /// the curve itself, whose pieces are built over the step for that. Where a point of the hints `through` lies there
    /// the branch ends at it instead ([`Search::exit_at_hint`]); where the isolation of that place gives up, tracing
    /// gives up: the step becomes an undecided region ([`UncertainReason::Tracing`], over both of its nodes), and the
    /// branch ends at the node before it, on the rim of the region. A branch that runs into an undecided region ends
    /// on its rim, at the foot of the point of the corrector with the side of its rectangle as condition, or at the
    /// node before the step where the corrector finds none.
    ///
    /// The place is the first one on the curve, not on the straight way between the nodes: a step is bounded by the
    /// turn of its tangent in space, not by the bend of (u, v), so the order of the crossings of the straight way can
    /// differ from that of the curve. A stretch beyond a bound that lies within the tolerance of it in space
    /// ([`shallow`] at its middle) does not leave the range, at the start of the step (a seed beyond a bound up to the
    /// tolerance) or between its nodes; a stretch that reaches the end of the step does, however shallow
    /// ([`first_exit`]).
    ///
    /// The bound at a pole. Where the range of a surface ends at a pole ([`DomainLimit::Pole`]), the bound is
    /// one point in space, which a branch cannot pass beyond: it runs through the pole or by it, and beyond the pole it
    /// comes back into the range at another u. The bound is no exit, however the curve lies in (u, v): near the pole u
    /// turns fast, and the piece of the guide between two nodes, a curve in (u, v), cuts across the pole where the
    /// branch goes around it. A branch that runs through the pole ends there by its march, whose step reaches the pole
    /// as a node (a step onto a pole of [`pm_geometry::IntersectionCurve`]). The corrector is not asked with the bound
    /// as condition at the pole, where it is singular.
    ///
    /// # Cost
    /// The Bézier points of the piece of the guide per side ([`Search::reaches_over`]), which decide almost every step;
    /// only where they reach over a bound or the step enters a region, the pieces of the curve over the step (which
    /// the branch needs anyway, as far as it reaches) and per bound of a bounded direction the isolation of its places.
    /// At an exit one correction on the rim and at most one projection onto the step.
    fn exit(
        &self,
        curve: &TracedBranch,
        direction: Direction,
        k: usize,
        (from, to): (&GuideNode, &GuideNode),
    ) -> Option<Stop> {
        let entry = self.region_entry(from, to);
        if entry.is_none() && !self.reaches_over(from, to) {
            return None;
        }
        let mut cut = self.cut(curve, direction, k, to.t);
        let ascending = compare_exact(
            from.t,
            to.t,
            "parameters of neighbouring nodes of the guide, ordered by the walk",
        ) != Ordering::Greater;
        let step = if ascending { (from.t, to.t) } else { (to.t, from.t) };
        // The part of the step the pieces reach; none where they end at its start.
        let Some(mut reach) = step_before_end(direction, step, cut.map_or(to.t, |(end, _)| end)) else {
            return cut.map(|(end, at)| Stop::Singular(end, at));
        };
        // The data of the step, as the branch will carry them: its pieces as NURBS curves over the part the pieces
        // reach.
        let step_data = loop {
            match curve.curves(reach.0, reach.1, [DomainLimit::EndOfData; 2]) {
                Ok(data) => break data,
                // The step runs through a point at which the surfaces touch (see [`Search::branch_with`]) or at which a
                // surface continued beyond its range folds, where a piece is not regular: the curve ends at the node of
                // that piece on the side of the walk, a singular point, unless the pieces before it leave a range.
                Err(NurbsError::Singular(at)) => {
                    let (lo, hi) = curve.piece_around(at.x);
                    let near = match direction {
                        Direction::Ahead => lo,
                        Direction::Behind => hi,
                    };
                    cut = Some((near, curve.eval(near)));
                    match step_before_end(direction, reach, near) {
                        Some(before)
                            if !equal_exact(&before, &reach, "ends of parts of one step, nodes of its pieces") =>
                        {
                            reach = before;
                        }
                        _ => return cut.map(|(end, at)| Stop::Singular(end, at)),
                    }
                }
                Err(_) => {
                    let step = [from.point(), to.point()];
                    return Some(Stop::Uncertain(
                        from.t,
                        self.undecided_over(&step, UncertainReason::Tracing),
                    ));
                }
            }
        };
        let whole = Curve::Nurbs(Arc::new(step_data.curve));
        let pcurves = step_data.pcurves.map(|c| PCurve::Nurbs2(Arc::new(c)));
        let Ok(bound) = self.leaving(&pcurves, direction, reach) else {
            // The isolation of the places where the curve reaches a bound gives up: tracing gives up, and the step is
            // an undecided region.
            let step = [from.point(), to.point()];
            return Some(Stop::Uncertain(
                from.t,
                self.undecided_over(&step, UncertainReason::Tracing),
            ));
        };
        let earlier = |t: f64, than: f64| {
            let order = compare_exact(
                t,
                than,
                "parameters of one curve, the earlier of which along the walk ends it; on a tie the bound",
            );
            match direction {
                Direction::Ahead => order == Ordering::Less,
                Direction::Behind => order == Ordering::Greater,
            }
        };
        if let Some((f, side, axis, value, region)) = entry {
            let t = from.t + (to.t - from.t) * f;
            // The entry lies within the step; the pieces reach it unless they end before it.
            let reached = match direction {
                Direction::Ahead => compare_exact(
                    t,
                    reach.1,
                    "the entry of a region and the end of the pieces, of one curve",
                ),
                Direction::Behind => compare_exact(
                    reach.0,
                    t,
                    "the entry of a region and the end of the pieces, of one curve",
                ),
            } != Ordering::Greater;
            if reached && bound.is_none_or(|exit| earlier(t, exit.at)) {
                let start = GuidePoint {
                    position: from.position + (to.position - from.position) * f,
                    uv_a: from.uv_a + (to.uv_a - from.uv_a) * f,
                    uv_b: from.uv_b + (to.uv_b - from.uv_b) * f,
                };
                let condition = Condition::Parameter { side, axis, value };
                return Some(match self.pair.correct_with(start, condition) {
                    Ok(q) => Stop::Uncertain(project(&whole, q.position, reach.0, reach.1).0, region),
                    Err(_) => Stop::Uncertain(from.t, region),
                });
            }
        }
        if let Some(RangeExit {
            at: t,
            beyond,
            side,
            index,
        }) = bound
        {
            let q = GuidePoint {
                position: whole.eval(t),
                uv_a: pcurves[0].eval(t),
                uv_b: pcurves[1].eval(t),
            };
            let i = side.index();
            let rim = RimLine::at_bound(side, self.uv(side), SurfaceSide::ALL[index]);
            // Near a shallow exit, the fit error across the rim can move the exit many tolerances
            // along the branch. A start on the rim solves the equations of both Surfaces. Locate that
            // crossing on this step too, retaining the fitted end for the PCurves. Only extend the
            // recognition of starts into the same excursion, with both parameter places verified.
            let axis = rim.axis.other();
            let (pu, pv) = self.pair.surface(side).periods();
            let value =
                [pu, pv][axis.index()].map_or(rim.at, |p| unroll(rim.at, q.uv(side).component(axis.index()), p));
            let condition = Condition::Parameter { side, axis, value };
            let crossing = self.pair.correct_with(q, condition).ok().and_then(|point| {
                if q.position.coincides(point.position, self.tol) {
                    return Some(t);
                }
                let (lo, hi) = Range::spanning(t, beyond).ends();
                let (at, gap) = project_from(&whole, point.position, lo, hi, t);
                (classify(gap, self.tol) == Comparison::Within
                    && self.at_places(&point, pcurves[0].eval(at), pcurves[1].eval(at)))
                .then_some(at)
            });
            return Some(Stop::Boundary {
                t: self.exit_at_hint(&whole, &q, rim, reach).unwrap_or(t),
                bound: crossing.unwrap_or(t),
                limit: self.limits[i][index],
            });
        }
        cut.map(|(end, at)| Stop::Singular(end, at))
    }

    /// True if the piece of the guide from `from` to `to` may leave a parameter range of the region: the convex hull
    /// of its Bézier points in the parameter plane of a side ([`GuideNode::uv_piece`]) reaches over a bound that bounds
    /// a branch there, compared exactly, a bound at a pole aside (see [`Search::exit`]). Where it does not, the branch
    /// stays within the ranges over the step, as far as the guide tells; its pieces are not built for that.
    ///
    /// # Cost
    /// O(degree) per side and bound, no evaluation.
    fn reaches_over(&self, from: &GuideNode, to: &GuideNode) -> bool {
        [Side::A, Side::B].into_iter().enumerate().any(|(i, side)| {
            let range = self.uv(side);
            let piece = from.uv_piece(to, side);
            (0..2).filter(|&axis| self.bounded[i][axis]).any(|axis| {
                [
                    (range.min.component(axis), 2 * axis, Ordering::Less),
                    (range.max.component(axis), 2 * axis + 1, Ordering::Greater),
                ]
                .into_iter()
                .filter(|&(_, index, _)| self.limits[i][index] != Some(DomainLimit::Pole))
                .any(|(bound, _, beyond)| {
                    piece.iter().any(|p| {
                        compare_exact(
                            p.component(axis),
                            bound,
                            "a Bézier point of the piece against a bound, whose hull bounds the piece: the bound is \
                             the decision",
                        ) == beyond
                    })
                })
            })
        })
    }

    /// Where the branch with the curves `pcurves` in both parameter planes first leaves the parameter ranges over `(lo,
    /// hi)` read in `direction`: the first excursion ([`RangeExit`], index as in `limits`). Per side and
    /// direction that bounds a branch, the parts in which the coordinate lies within its bounds ([`within`], a bound at
    /// a pole none, the curve resolved to the tolerance along it), and the first stretch beyond them along the walk
    /// that leaves ([`first_exit`]); the earliest of all. Empty where the curve stays within.
    ///
    /// # Errors
    /// [`SolveError`] where the isolation of a place does not converge ([`within`]).
    ///
    /// # Cost
    /// Per bounded direction of each side the isolation of the places of its coordinate at its bounds over the
    /// pieces of the step, and an evaluation of the surface per stretch beyond them.
    fn leaving(
        &self,
        pcurves: &[PCurve; 2],
        direction: Direction,
        (lo, hi): (f64, f64),
    ) -> Result<Option<RangeExit>, SolveError> {
        let ahead = matches!(direction, Direction::Ahead);
        let mut first: Option<RangeExit> = None;
        for (i, side) in [Side::A, Side::B].into_iter().enumerate() {
            let (surface, range, pcurve) = (self.pair.surface(side), self.uv(side), &pcurves[i]);
            let (pu, pv) = surface.periods();
            for (axis, period) in [(0, pu), (1, pv)] {
                let (lower, upper) = (2 * axis, 2 * axis + 1);
                let pole = |index: usize| self.limits[i][index] == Some(DomainLimit::Pole);
                if !self.bounded[i][axis] || (pole(lower) && pole(upper)) {
                    continue;
                }
                // A bound at a pole bounds nothing (see `exit`); the coordinate across a pole cannot pass it, so its
                // period does not matter there.
                let bounds = (
                    if pole(lower) {
                        f64::NEG_INFINITY
                    } else {
                        range.min.component(axis)
                    },
                    if pole(upper) {
                        f64::INFINITY
                    } else {
                        range.max.component(axis)
                    },
                );
                let period = period.filter(|_| !pole(lower) && !pole(upper));
                // The parameter of the curve is its length in space: resolved to the tolerance, with which the exit is
                // decided.
                let parts = within(pcurve, lo, hi, axis, bounds, period, self.tol)?;
                let shallow = |t: f64| shallow(pcurve, surface, t, axis, bounds, period, self.tol);
                let Some((t, beyond)) = first_exit(&parts, (lo, hi), ahead, shallow) else {
                    continue;
                };
                let index = if beyond_upper(pcurve.eval(beyond).component(axis), bounds, period) {
                    upper
                } else {
                    lower
                };
                let earlier = |at: f64| {
                    let order = compare_exact(
                        t,
                        at,
                        "places of one curve at two bounds, the earlier of which along the walk is the exit; on a tie \
                         the bound found first",
                    );
                    if ahead {
                        order == Ordering::Less
                    } else {
                        order == Ordering::Greater
                    }
                };
                if first.is_none_or(|exit| earlier(exit.at)) {
                    first = Some(RangeExit {
                        at: t,
                        beyond,
                        side,
                        index,
                    });
                }
            }
        }
        Ok(first)
    }

    /// Where the straight way from `from` to `to` in both parameter planes first enters an undecided region found so
    /// far from outside it: the fraction of the step, the side, the parameter and its value of the side of the
    /// rectangle it crosses there (the later of its entries into both rectangles of the region), and the index of the
    /// region. Empty where it enters none, or `from` lies in one already. The straight way, not the curve: a branch
    /// that clips a corner of a region between two nodes passes it.
    ///
    /// # Cost
    /// O(regions), without an evaluation.
    fn region_entry(&self, from: &GuideNode, to: &GuideNode) -> Option<(f64, Side, ParameterAxis, f64, usize)> {
        let order = |x: f64, y: f64| {
            compare_exact(
                x,
                y,
                "fractions of a step against the rectangle of an undecided region, a choice of the march: the \
                 rectangle is the decision",
            )
        };
        // The fractions over which the straight way in one plane lies in `rect`, with the parameter and the value of
        // the side through which it enters (none where it starts inside).
        let slab = |x0: Vec2, x1: Vec2, rect: Box2| -> Option<Slab> {
            let (mut enter, mut leave, mut crossed) = (0.0, 1.0, None);
            for line in ParameterAxis::ALL {
                let k = line.index();
                let (c0, c1) = (x0.component(k), x1.component(k));
                let (lo, hi) = (rect.min.component(k), rect.max.component(k));
                match order(c0, c1) {
                    Ordering::Equal => {
                        if order(c0, lo) == Ordering::Less || order(c0, hi) == Ordering::Greater {
                            return None;
                        }
                    }
                    rising => {
                        let (into, out) = if rising == Ordering::Less { (lo, hi) } else { (hi, lo) };
                        let (t_in, t_out) = ((into - c0) / (c1 - c0), (out - c0) / (c1 - c0));
                        if order(t_in, enter) == Ordering::Greater {
                            enter = t_in;
                            crossed = Some((line, into));
                        }
                        if order(t_out, leave) == Ordering::Less {
                            leave = t_out;
                        }
                    }
                }
            }
            (order(enter, leave) != Ordering::Greater).then_some((enter, leave, crossed))
        };
        let mut first: Option<(f64, Side, ParameterAxis, f64, usize)> = None;
        for (k, r) in self.uncertain.borrow().iter().enumerate() {
            let (Some((in_a, out_a, crossed_a)), Some((in_b, out_b, crossed_b))) =
                (slab(from.uv_a, to.uv_a, r.uv_a), slab(from.uv_b, to.uv_b, r.uv_b))
            else {
                continue;
            };
            let (f, crossed) = if order(in_a, in_b) == Ordering::Less {
                (in_b, crossed_b.map(|(axis, value)| (Side::B, axis, value)))
            } else {
                (in_a, crossed_a.map(|(axis, value)| (Side::A, axis, value)))
            };
            // Inside both rectangles from the start, or out of one before it is in the other.
            let Some((side, axis, value)) = crossed else {
                continue;
            };
            if order(f, out_a) == Ordering::Greater || order(f, out_b) == Ordering::Greater {
                continue;
            }
            if first.is_none_or(|x| order(f, x.0) == Ordering::Less) {
                first = Some((f, side, axis, value, k));
            }
        }
        first
    }

    /// The poles that bound the two search ranges. A parameter along a collapsed side comes from `p`.
    /// Each pole costs one Surface evaluation.
    fn range_poles(&self, p: GuidePoint) -> impl Iterator<Item = (&'s Surface, Vec3)> + '_ {
        [(Side::A, self.a), (Side::B, self.b)]
            .into_iter()
            .enumerate()
            .flat_map(move |(i, (side, surface))| {
                let (range, at) = (self.uv(side), p.uv(side));
                let bounds = [range.min.x, range.max.x, range.min.y, range.max.y];
                bounds
                    .into_iter()
                    .enumerate()
                    .filter(move |&(index, _)| self.limits[i][index] == Some(DomainLimit::Pole))
                    .map(move |(index, bound)| {
                        let pole = at.with_component(index / 2, bound);
                        (surface, surface.eval(pole.x, pole.y))
                    })
            })
    }

    /// True if `p` lies within the tolerance of a pole that ends the range of one of the surfaces.
    fn at_pole(&self, p: &GuidePoint) -> bool {
        self.range_poles(*p)
            .any(|(_, pole)| pole.coincides(p.position, self.tol))
    }

    /// A spherical pole inside the crossing zone that lies on both patches with parallel normals.
    /// The longitude at the pole is free. The last regular candidate still supplies the second order.
    fn crossing_pole(&self, p: GuidePoint, radius: f64) -> Option<GuidePoint> {
        self.range_poles(p).find_map(|(surface, pole)| {
            if !matches!(surface, Surface::Sphere(_)) || !pole.coincides(p.position, radius) {
                return None;
            }
            let at = self.through(pole);
            (self.meets(&at) && self.tangent(&at).is_none()).then_some(at)
        })
    }

    /// For a branch leaving the range at `q` on `rim`, the foot of the nearest hint on `curve` in the
    /// step `(lo, hi)`. Only hints from `through` count that lie within the tolerance of the branch
    /// there and of the bound (its foot on the surface moved onto the bound). That hint is the event where the rim
    /// of the face crosses the other surface, which a branch ends at.
    ///
    /// # Cost
    /// Per point of the hints a distance; unless one lies within the tolerance of `q`, for those within the step an
    /// evaluation of the surface, and for those on the bound a projection onto the curve.
    fn exit_at_hint(&self, curve: &Curve, q: &GuidePoint, rim: RimLine, (lo, hi): (f64, f64)) -> Option<f64> {
        if self.through.iter().any(|p| p.position.coincides(q.position, self.tol)) {
            // The point of the exit is that hint within the tolerance: the branch ends there anyway.
            return None;
        }
        let chord = curve.eval(lo).dist(curve.eval(hi));
        let surface = self.pair.surface(rim.side);
        self.through
            .iter()
            // Within the step: no farther from q than the chord of the step by more than the tolerance.
            .filter(
                |p| match compare_with_tolerance(p.position.dist(q.position), chord, self.tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
            )
            .filter(|p| {
                let on = rim.uv_at(p.uv(rim.side).component(rim.axis.index()));
                surface.eval(on.x, on.y).coincides(p.position, self.tol)
            })
            .filter_map(|p| {
                let (t, distance) = project(curve, p.position, lo, hi);
                (classify(distance, self.tol) == Comparison::Within).then_some((p.position.dist(q.position), t))
            })
            .min_by(|x, y| {
                compare_exact(
                    x.0,
                    y.0,
                    "distances of hints to the point of exit, the nearest of which is taken; on a tie the first",
                )
            })
            .map(|(_, t)| t)
    }

    /// The fold point near `p`: where a fold of a blend surface of the pair ([`BlendSurface::fold_places`]) passes the
    /// place v of `p` on its circle, if that point lies within the zone of a junction on a fold ([`FOLD_ZONE_FACTOR`]
    /// times the minimum size) of the position of `p`. v is the place on the circle at the parameter u of `p` nearest
    /// to its position ([`pm_geometry::SectionCircle::nearest_place`]); the fold point is where a fold place equals v,
    /// at the u* found from u by [`fold_crossing`], on the circle at u*, or a fold place at u itself (a fold that runs
    /// along the circles, where v crosses no fold place), the one nearest to the position of `p`. Near a fold S_u
    /// vanishes, so the circles of neighbouring u nearly coincide and the u of a candidate there is known only to a
    /// hundredth (it is what a projection made of it), while the fold places move along the circle by tens of
    /// millimetres per unit of u. The rule takes v from the position and u from
    /// the fold, so it depends neither on where a projection put the parameters nor on whether the rate is resolved
    /// there. Empty where neither surface is a blend, no fold place is found, or the fold point lies beyond the zone.
    ///
    /// # Cost
    /// Per blend surface of the pair the circle at u, and the fold places at the u of [`fold_crossing`], three
    /// evaluations of the fit each.
    fn fold_near(&self, p: &GuidePoint) -> Option<Vec3> {
        let zone = FOLD_ZONE_FACTOR * MIN_FEATURE_FACTOR * self.tol;
        [Side::A, Side::B].into_iter().find_map(|side| {
            let Surface::Blend(blend) = self.pair.surface(side) else {
                return None;
            };
            let uv = p.uv(side);
            let v = blend.circle(uv.x).nearest_place(p.position);
            // The fold places at u itself, where a fold runs along the circles and no crossing of v is found, and at
            // the u where a fold place crosses v.
            let mut folds: Vec<Vec3> = match blend.fold_places(uv.x) {
                WaveZeros::None => Vec::new(),
                WaveZeros::Touch(t) => vec![blend.circle(uv.x).at(t)],
                WaveZeros::Two(a, b) => vec![blend.circle(uv.x).at(a), blend.circle(uv.x).at(b)],
            };
            folds.extend(
                fold_crossing(blend, uv.x, v, blend.span_widths(uv.x, uv.y).x).map(|at| blend.circle(at).at(v)),
            );
            folds
                .into_iter()
                .filter(|fold| within_bound(fold.dist(p.position), zone))
                .min_by(|x, y| {
                    compare_exact(
                        x.dist(p.position),
                        y.dist(p.position),
                        "distances of fold points from a candidate, the nearest of which; a tie keeps the first",
                    )
                })
        })
    }

    /// The singular points of the candidates, see the module: points `Touching` and `Junction`, or the end of the
    /// search that [`Search::settled`] makes its result (a region where the pieces overlap, an undecided region where
    /// nothing explains a touch along a curve). Candidates nearer than the tolerance merge, and those in the zone of a
    /// crossing or of an isolated touch merge into it. Where the continued surfaces lie on each other across the
    /// region, a candidate is what the pieces share ([`Search::shared_pieces`]): an overlap, the touches along common
    /// rims, or the corners that lie on the other piece, given once as points `Touching`. Where two branches cross,
    /// the half branches without a traced branch are traced from a seed beside the crossing, and every branch that
    /// ends there or passes it ends in the point `Junction`, with a zone of touch at that end; new branches can bring
    /// new candidates, so the candidates form a queue. An end in the zone of a crossing resolved before that does not
    /// come to lie at its point ends short of it ([`end_short_of_junction`]).
    /// Where the second order leaves the end of a branch undecided, the branch may still turn round in a point of the
    /// hints on a crest whose band is not decided: then the least gap along that crest tells it, and the branch ends in
    /// that point `Junction` ([`Search::ended_in_turn`]).
    /// The touches along the rims of the region are looked for once, where a candidate needs one to explain it, unless
    /// `rims_searched` says that a candidate at the bottom of the subdivision had them looked for already
    /// ([`Search::bottom_touch`]).
    ///
    /// A candidate on a fold of a surface ([`Search::fold_near`]: a fold of a blend surface passes within
    /// [`FOLD_ZONE_FACTOR`] times the minimum size of its point) is resolved before every other one, as a point
    /// `Junction`, before its second order and its parameters are asked: the branches that run into the fold end
    /// there, and every candidate within the zone of the fold point is one with it. The point of the junction is the
    /// candidate nearest to the fold point, with its feet on both surfaces found anew from its position. On a fold the
    /// surface has no normal and no second fundamental form, so Q there is not used.
    fn singular_points(
        &self,
        candidates: Vec<Candidate>,
        branches: &mut Vec<Raw>,
        touches: &mut Vec<Raw>,
        hints: &Hints,
        zones: &[KnownTouch],
        mut rims_searched: bool,
    ) -> Result<Vec<IntersectionPoint>, IntersectionError> {
        let mut merged: Vec<Candidate> = Vec::new();
        for c in candidates {
            merge(&mut merged, c, self.tol);
        }
        let (mut queue, elsewhere): (Vec<Candidate>, Vec<Candidate>) =
            merged.into_iter().partition(|c| self.fold_near(&c.point).is_some());
        queue.extend(elsewhere);
        let fold_zone = FOLD_ZONE_FACTOR * MIN_FEATURE_FACTOR * self.tol;
        let capsules: Vec<&Capsule> = zones.iter().filter_map(KnownTouch::capsule).collect();
        let mut points: Vec<IntersectionPoint> = Vec::new();
        // The junctions resolved, crossings and junctions on a fold: their point, the radius of their zone and the
        // index of their point.
        let mut crossings: Vec<(Vec3, f64, usize)> = Vec::new();
        // The crossings of branches among them, by the index of their point.
        let mut crossed: Vec<usize> = Vec::new();
        // The branches that go, removed once every candidate is resolved: the candidates refer to branches by index.
        let mut dropped: Vec<usize> = Vec::new();
        // Whether the corners the pieces share where the surfaces lie on each other are points of the result already:
        // they are what the pieces share, not what one candidate is, and are given once.
        let mut corners_given = false;
        let mut next = 0;
        while next < queue.len() {
            let mut c = queue[next].clone();
            next += 1;
            if let Some(&(_, _, junction)) = crossings
                .iter()
                .find(|(x, radius, _)| within_bound(x.dist(c.point.position), *radius))
            {
                // Within the zone of a crossing already resolved: one of its half branches ends here, as the ends
                // resolved with it do.
                let x = &points[junction];
                let p = GuidePoint {
                    position: x.position,
                    uv_a: x.uv_a,
                    uv_b: x.uv_b,
                };
                for &(b, end) in &c.ends {
                    if !end_at_junction(&mut branches[b], end, junction, p, self.tol) {
                        end_short_of_junction(&mut branches[b], end, junction);
                    }
                }
                continue;
            }
            if let Some(capsule) = capsules.iter().find(|k| k.contains(c.point.position)) {
                // In a capsule the surfaces meet only in the touch about its point: the candidates in it are one
                // isolated touch, at the point of the hints `touching` it was built from. No branch ends there.
                let mut j = next;
                while j < queue.len() {
                    if capsule.contains(queue[j].point.position) {
                        c.ends.extend(queue.remove(j).ends);
                    } else {
                        j += 1;
                    }
                }
                let p = self
                    .touching_hint(hints, capsule.centre, |x| capsule.contains(x))
                    .unwrap_or(c.point);
                if !c.ends.is_empty() {
                    // Branches end in an isolated touch: no singular point explains them.
                    self.undecided_at(&p, &c.ends, branches);
                    continue;
                }
                points.push(p.as_result(PointKind::Touching));
                continue;
            }
            if zones.iter().any(|zone| zone.explains(c.point.position)) {
                // In the zone of the end of a known branch: the end, which is known.
                if !c.ends.is_empty() {
                    self.step_classify(
                        &c.point,
                        "Uncertain",
                        "a branch ends in the zone of the end of a known one",
                    );
                    self.undecided_at(&c.point, &c.ends, branches);
                }
                continue;
            }
            if let Some(fold) = self.fold_near(&c.point) {
                // On a fold of a surface the branches end where the march loses their rate: the candidates within the
                // zone of the fold point are one junction, whatever their second order and their parameters say (see
                // [`Search::singular_points`]).
                let mut nearest = c.point.position;
                let mut j = next;
                while j < queue.len() {
                    let x = queue[j].point.position;
                    if within_bound(x.dist(fold), fold_zone) {
                        let nearer = compare_exact(
                            x.dist(fold),
                            nearest.dist(fold),
                            "distances of candidates from a fold point, the nearest of which is the junction; a tie \
                             keeps the first",
                        ) == Ordering::Less;
                        if nearer {
                            nearest = x;
                        }
                        c.ends.extend(queue.remove(j).ends);
                    } else {
                        j += 1;
                    }
                }
                let p = self.through(nearest);
                if c.ends.is_empty() {
                    self.step_classify(&p, "none", "on a fold of a surface, and no branch ends here");
                    continue;
                }
                if !self.meets(&p) {
                    self.step_classify(
                        &p,
                        "Uncertain",
                        "branches end on a fold the other surface does not meet",
                    );
                    self.undecided_at(&p, &c.ends, branches);
                    continue;
                }
                self.step_classify(&p, "Junction", "branches end on a fold of a surface");
                for &(b, end) in &c.ends {
                    branches[b].ends[end] = Some(points.len());
                }
                crossings.push((p.position, fold_zone, points.len()));
                points.push(p.as_result(PointKind::Junction));
                continue;
            }
            let p = c.point;
            if !self.meets(&p) {
                self.step_classify(&p, "Uncertain", "the surfaces do not meet at the candidate");
                self.undecided_at(&p, &c.ends, branches);
                continue;
            }
            // Where the normals are not parallel the surfaces cross cleanly: no singular point, whatever the second
            // order there says, and a candidate without a branch ending there falls away. Where a branch ends the
            // candidate is the node it stopped at, in the zone of what stopped it, which the critical point near it
            // need not reach. A pole stays: the branches through it meet there in the parameter plane, whatever the
            // normals do.
            if c.ends.is_empty() && !self.may_be_singular(&p) && !self.at_pole(&p) {
                self.step_classify(&p, "none", "the normals are not parallel: the surfaces cross here");
                continue;
            }
            let (l1, l2) = self.separation(&p);
            let (w1, w2) = self.widths(l1, l2);
            // Half the space of the region lies in the zone of the touch along an eigenvector of Q: the surfaces stay
            // within the tolerance of each other by their second order across the region that way (w ≥ D).
            let (flat1, flat2) = (self.flat_across(l1), self.flat_across(l2));
            // At a pole a surface has no second order to tell: the parameter along the pole does not move the point,
            // and the eigenvalues there are flat whatever the other surface does. A surface through the pole ends the
            // branches that run into it there; a surface lying on the first shows elsewhere.
            if flat1 && flat2 && self.at_pole(&p) {
                self.step_classify(&p, "at a pole", "no second order: the branches end at the pole");
                for &(b, end) in &c.ends {
                    branches[b].limits[end] = Some(DomainLimit::Pole);
                }
                continue;
            }
            // Both eigenvalues flat: the continued surfaces lie on each other across the region, and the candidate,
            // whose place on them their second order does not fix, is what the pieces share
            // ([`Search::shared_pieces`]).
            if flat1 && flat2 {
                match self.shared_at(&p)? {
                    Shared::Region => {
                        self.step_classify(
                            &p,
                            "Coincident",
                            "both eigenvalues flat across the region, and the pieces overlap: the surfaces lie on each \
                             other",
                        );
                        return Err(IntersectionError::Coincident(p.position));
                    }
                    // The touches along the common rims, below.
                    Shared::Rims => {}
                    Shared::Corners(corners) => {
                        if !c.ends.is_empty() {
                            // Branches end where the pieces share at most corners: nothing resolves them.
                            self.step_classify(&p, "Uncertain", "branches end where the pieces share only corners");
                            self.undecided_at(&p, &c.ends, branches);
                        } else if corners.is_empty() {
                            self.step_classify(
                                &p,
                                "none",
                                "both eigenvalues flat across the region, and the pieces share no point: the surfaces \
                                 lie on each other beyond them",
                            );
                        } else if !corners_given {
                            corners_given = true;
                            for corner in corners {
                                let q = self
                                    .touching_hint(hints, corner.position, |x| x.coincides(corner.position, self.tol))
                                    .unwrap_or(corner);
                                self.step_classify(
                                    &q,
                                    "Touching",
                                    "both eigenvalues flat across the region, and the pieces share a corner only",
                                );
                                points.push(q.as_result(PointKind::Touching));
                            }
                        }
                        continue;
                    }
                }
            }
            // A singular point in the zone of a touch belongs to it, whatever its second order says: beside the curve
            // along which the surfaces touch they lie within the tolerance, and Q there is that of the touch, nearly
            // singular, its small eigenvalue of either sign.
            let mut on_touch = self.on_touch(&p, w2, touches, hints);
            if flat1 && !on_touch && !rims_searched {
                rims_searched = true;
                let before = touches.len();
                self.region_touches(touches)?;
                self.touch_branches(&touches[before..], branches)?;
                on_touch = self.on_touch(&p, w2, touches, hints);
            }
            if flat1
                && !flat2
                && !on_touch
                && c.ends.is_empty()
                && let Some(q) = self.opposite_rim_touch(&p, w2)
            {
                if !points
                    .iter()
                    .any(|x| x.position.coincides(q.position, self.tol) && self.at_places(&q, x.uv_a, x.uv_b))
                {
                    self.step_classify(
                        &q,
                        "Touching",
                        "the flat direction leaves one of the ranges each way at a common endpoint",
                    );
                    points.push(q.as_result(PointKind::Touching));
                }
                continue;
            }
            if flat1 && !on_touch {
                if self.ended_in_turn(&c, (&mut queue, next), branches, &mut points) {
                    continue;
                }
                self.step_classify(
                    &p,
                    "Tangential",
                    "one eigenvalue flat across the region, and no known curve explains the touch",
                );
                return Err(IntersectionError::Tangential(p.position));
            }
            if on_touch {
                self.step_classify(
                    &p,
                    "on a touch",
                    "a known curve of touch passes the zone: no point of its own",
                );
                // On a curve along which the surfaces touch: no isolated point. Branches that end here change from
                // crossing to touching.
                if !c.ends.is_empty() {
                    for &(b, end) in &c.ends {
                        branches[b].ends[end] = Some(points.len());
                    }
                    points.push(p.as_result(PointKind::Junction));
                }
                continue;
            }
            // Neither eigenvalue is flat across the region (above), each beyond the curvature 2 · tol / D² at which
            // its zone covers it: the sign of their product is decided.
            if compare_exact(
                l1 * l2,
                0.0,
                "eigenvalues, each beyond the curvature at which its zone covers the region: the sign of their product",
            ) == Ordering::Less
            {
                // The candidates in the zone of the crossing are one with it; its point is the one where the normals
                // are nearest to parallel.
                let radius = 2.0 * self.zone_radius(&p);
                let mut j = next;
                while j < queue.len() {
                    if within_bound(queue[j].point.position.dist(p.position), radius) {
                        let other = queue.remove(j);
                        let more_parallel = compare_exact(
                            self.sine(&other.point),
                            self.sine(&c.point),
                            "sines at candidates, the nearest to parallel of which is the point; on a tie the first",
                        ) == Ordering::Less;
                        if more_parallel && self.meets(&other.point) {
                            c.point = other.point;
                        }
                        c.ends.extend(other.ends);
                    } else {
                        j += 1;
                    }
                }
                let confirmed = self
                    .touching_hint(hints, p.position, |x| within_bound(x.dist(p.position), radius))
                    .or_else(|| self.on_known_branch(hints, &c.point, radius));
                let p = if let Some(known) = confirmed {
                    c.point = known;
                    known
                } else {
                    self.crossing_pole(c.point, radius).unwrap_or(c.point)
                };
                self.step_classify(&p, "Junction", "Q indefinite: two branches cross, four half directions");
                // A crossing that cannot be resolved leaves the branches as they were traced, and the regions its
                // half branches found go with it: the crossing is one undecided region.
                let (kept, found) = (branches.clone(), self.uncertain.borrow().len());
                let resolved = match self.crossing(&c, p, radius, &crossings, branches, points.len()) {
                    Ok(resolved) => resolved,
                    Err(IntersectionError::NotConverged(_)) => {
                        *branches = kept;
                        self.uncertain.borrow_mut().truncate(found);
                        if self.ended_in_turn(&c, (&mut queue, next), branches, &mut points) {
                            continue;
                        }
                        self.step_classify(&p, "Uncertain", "the crossing cannot be resolved");
                        self.undecided_at(&p, &c.ends, branches);
                        continue;
                    }
                    Err(e) => return Err(e),
                };
                // A crossing all of whose half branches start beyond the ranges, with no branch ending at it, is a
                // point the regions share and nothing else: on no branch, as a point where the surfaces touch.
                if resolved.isolated {
                    self.step_classify(
                        &p,
                        "Touching",
                        "every half branch of the crossing starts beyond the ranges: the regions meet in the point alone",
                    );
                }
                crossings.push((p.position, radius, points.len()));
                crossed.push(points.len());
                points.push(p.as_result(if resolved.isolated {
                    PointKind::Touching
                } else {
                    PointKind::Junction
                }));
                for [from, to] in resolved.moved {
                    for e in queue[next..].iter_mut().flat_map(|q| q.ends.iter_mut()) {
                        if *e == from {
                            *e = to;
                        }
                    }
                }
                for extra in resolved.extra {
                    merge(&mut queue, extra, self.tol);
                }
                dropped.extend(resolved.dropped);
                continue;
            }
            // The candidates in the zone of an isolated touch are one with it (see the module); its point is the one
            // where the surfaces are nearest, or the point of the hints `touching` in it. The zone only where
            // candidates or such points are left to hold.
            if next < queue.len() || !hints.touching.is_empty() {
                let zone = self.zone_of_touch(&p, w1);
                let mut j = next;
                while j < queue.len() {
                    if zone.holds(queue[j].point.position) {
                        let other = queue.remove(j);
                        let nearer = compare_exact(
                            self.gap(&other.point),
                            self.gap(&c.point),
                            "gaps at candidates, the nearest of which is the point; on a tie the first",
                        ) == Ordering::Less;
                        if nearer {
                            c.point = other.point;
                        }
                        c.ends.extend(other.ends);
                    } else {
                        j += 1;
                    }
                }
                if let Some(hint) = self.touching_hint(hints, p.position, |x| zone.holds(x)) {
                    c.point = hint;
                }
            }
            let p = c.point;
            if !c.ends.is_empty() {
                if self.ended_in_turn(&c, (&mut queue, next), branches, &mut points) {
                    continue;
                }
                self.step_classify(&p, "Uncertain", "Q definite, but a branch ends here");
                self.undecided_at(&p, &c.ends, branches);
                continue;
            }
            self.step_classify(&p, "Touching", "Q definite: an isolated touch");
            // A closed branch in the ball of radius w₂ about the point, or with every sample in its zone (where the
            // second order keeps the surfaces within the tolerance, the ellipse with the half axes w₁ and w₂), is a cut
            // shallower than the tolerance: the touch itself. The zone, because about a touch whose eigenvalues differ
            // the loop of a cut reaches out to w₁ along the flatter direction, beyond the ball (a sphere into a
            // cylinder by 0.9 tolerances gave the loop and the point).
            let zone = self.zone_of_touch(&p, w1);
            dropped.extend((0..branches.len()).filter(|&i| {
                let r = &branches[i];
                r.closed
                    && (r
                        .curve
                        .bounding_box(r.t0, r.t1)
                        .corners()
                        .iter()
                        .all(|x| within_bound(x.dist(p.position), w2))
                        || (0..LOOP_SAMPLES)
                            .all(|k| zone.holds(r.curve.eval(r.t0 + (r.t1 - r.t0) * k as f64 / LOOP_SAMPLES as f64))))
            }));
            points.push(p.as_result(PointKind::Touching));
        }
        let mut index = 0;
        branches.retain(|_| {
            let keep = !dropped.contains(&index);
            index += 1;
            keep
        });
        self.run_into_crossings(&crossed, &points, branches);
        Ok(points)
    }

    /// Lets every end of `branches` at one of the crossings `crossed`, indices of `points`, run into it along the half
    /// direction it leaves it along ([`into_crossing`]): the last points tracing finds beside a crossing are those of
    /// the noise by which the surfaces miss each other there. Done once every candidate is resolved, since resolving
    /// one may trace a branch again.
    ///
    /// # Cost
    /// As for [`into_crossing`] per end at a crossing.
    fn run_into_crossings(&self, crossed: &[usize], points: &[IntersectionPoint], branches: &mut [Raw]) {
        for r in branches {
            for end in 0..2 {
                let Some(x) = r.ends[end].filter(|j| crossed.contains(j)).map(|j| &points[j]) else {
                    continue;
                };
                let p = GuidePoint {
                    position: x.position,
                    uv_a: x.uv_a,
                    uv_b: x.uv_b,
                };
                if let Some(ended) = into_crossing([self.a, self.b], r, end, &p, self.tol) {
                    *r = ended;
                }
            }
        }
    }

    /// Ends branches whose ends the second order leaves undecided in the turn in whose zone they lie
    /// ([`Search::turn_in_hint`]): those that end at the candidate `c` and at the candidates of `queue` from `next` on
    /// in that zone, which are one with it and leave the queue. The point of the turn is then a point `Junction` of
    /// `points`, and each of the ends lies in it exactly.
    ///
    /// The second order says nothing in such a turn. The least gap along the crest leaves zero there to the third
    /// order: the eigenvalue of Q along the crest is that of rounding in the point itself, and beside it, where a
    /// guide stops, it has the sign of the side the guide stopped on. Neither tells how the branch ends, but the gap
    /// along the crest does.
    ///
    /// The branch that turns round has two arms, one on each side of the crest at the border of the zone below the band
    /// ([`Crest::arms`]). An arm that reaches that border within the ranges and that no branch holds yet is traced from
    /// there ([`Search::arm_of_turn`]), and where its other end runs into a singular point it joins the queue. An arm
    /// that leaves the ranges within the zone is one with the turn.
    ///
    /// False, with nothing changed, where the candidate lies in the zone of no such turn, no branch ends in the zone
    /// or one that ends at the candidate ends beyond it, the guide of a branch does not run into the point
    /// ([`end_in_zone`]), and where an arm within the ranges is not traced or lies on a branch that ends elsewhere.
    ///
    /// # Cost
    /// That of [`Search::turn_in_hint`]; where the candidate lies in a turn, the two root searches across the crest at
    /// the border of its zone, a clone of the branches, per end the guide of its branch towards the turn and the data
    /// of the branch built anew, and the tracing of an arm that is missing.
    fn ended_in_turn(
        &self,
        c: &Candidate,
        (queue, next): (&mut Vec<Candidate>, usize),
        branches: &mut Vec<Raw>,
        points: &mut Vec<IntersectionPoint>,
    ) -> bool {
        let Some(HintTurn { crest, point, turn }) = self.turn_in_hint(&c.point) else {
            return false;
        };
        let crests = self.crests.borrow();
        let found = &crests[crest];
        let one: Vec<usize> = (next..queue.len())
            .filter(|&j| found.holds(&queue[j].point, turn.zone))
            .collect();
        let of_one = one.iter().flat_map(|&j| &queue[j].ends);
        let ends: Vec<(usize, usize)> = c.ends.iter().chain(of_one).copied().collect();
        let in_zone = |&(b, end): &(usize, usize)| found.holds(&end_point(&branches[b], end), turn.zone);
        if ends.is_empty() || !ends.iter().all(in_zone) {
            return false;
        }
        // A candidate that comes to a turn resolved before ends in the point it has.
        let junction = points
            .iter()
            .position(|x| x.kind == PointKind::Junction && x.position.coincides(point.position, self.tol))
            .unwrap_or(points.len());
        let zone = CrestStop {
            point,
            reach: self.reaches(&point).1,
            joined: true,
        }
        .zone();
        let mut ended = branches.clone();
        if !ends
            .iter()
            .all(|&(b, end)| end_in_zone(&mut ended[b], end, junction, zone, self.tol))
        {
            return false;
        }
        let Some(arms) = found.crest.arms(turn.below()) else {
            return false;
        };
        let mut others = Vec::new();
        for arm in arms.into_iter().map(|uv| self.beside(found, uv)) {
            if !self.within_ranges(&arm) {
                continue;
            }
            let Some(seed) = self.seed(&arm) else {
                return false;
            };
            let on_seed =
                |r: &Raw| foot_on_raw(r, seed.position, self.tol).is_some_and(|t| self.at_places_of(&seed, r, t));
            if ended.iter().any(|r| r.ends.contains(&Some(junction)) && on_seed(r)) {
                continue;
            }
            if ended.iter().any(on_seed) {
                return false;
            }
            let Some((mut raw, end, singular)) = self.arm_of_turn(found, &turn, seed, zone) else {
                return false;
            };
            raw.ends[end] = Some(junction);
            others.extend(singular.map(|at| Candidate {
                point: self.critical_near(at),
                ends: vec![(ended.len(), 1 - end)],
            }));
            ended.push(raw);
        }
        *branches = ended;
        for j in one.into_iter().rev() {
            queue.remove(j);
        }
        for other in others {
            merge(queue, other, self.tol);
        }
        self.step_classify(
            &point,
            "Junction",
            "a branch turns round here: the gap along the crest changes its sign",
        );
        if junction == points.len() {
            points.push(point.as_result(PointKind::Junction));
        }
        true
    }

    /// The arm of the turn `turn` on the crest `found` through `seed`, a point of both surfaces at the border of its
    /// zone below the band, traced with the end towards the turn led into the point fixed for `zone`: the branch, that
    /// end (0 its start, 1 its end), and the singular point its other end runs into, where it does. None where the
    /// guide from the seed does not run into the point fixed, comes back to the seed, or cannot be traced.
    ///
    /// # Preconditions
    /// The end of `zone` is fixed.
    ///
    /// # Cost
    /// That of [`Search::branch_with`].
    fn arm_of_turn(
        &self,
        found: &FoundCrest<'_>,
        turn: &MeasuredTurn,
        seed: GuidePoint,
        zone: TouchZone,
    ) -> Option<(Raw, usize, Option<Vec3>)> {
        // The turn lies ahead where the guide runs up a crest whose gap rises, or down one whose gap falls.
        let end = usize::from(turn.rises != self.runs_back_along(found, &seed)?);
        let mut preset = [None, None];
        preset[end] = Some(zone);
        let Walked { branch, singular, .. } = self.branch_with(seed, preset).ok()?;
        let raw = branch.filter(|r| !r.closed)?;
        if !ended_in(Some(zone), end_point(&raw, end).position, self.tol) {
            return None;
        }
        let other = singular.iter().find(|&&(e, _)| e != end).map(|&(_, at)| at);
        Some((raw, end, other))
    }

    /// Whether a known branch accounts for this candidate. Outside the search ranges,
    /// even a transverse branch accounts for a point within the combined tolerances
    /// at the same places on both Surfaces. A projected foot within both ranges
    /// can still be a separate crossing.
    ///
    /// A curve along which the surfaces are known to touch counts within `reach` of `p` (the distance across
    /// which they stay within the tolerance of each other around `p`), or within the tolerance and its deviation: a
    /// tangential branch of the hints `known` over its range, or a touch along a rim, beyond each end at which the
    /// range of its surface ends along the line over the extent of that line in the region (a whole period, or the
    /// range of the line grown by the diagonal of the space of the region). The reach, because the critical point of
    /// the distance of two surfaces touching along a curve lies anywhere in the band around it in which they stay
    /// within the tolerance; the extent, because a touch along a rim ends where the range of its own surface ends,
    /// while the surfaces touch on along the line, and a singular point found by the subdivision there lies up to the
    /// minimum size beyond that end. The grown range stays within the domain of the curve: the contact curve of a
    /// blend surface ends where the blend has no cross section. A touch is not continued beyond an end inside the range
    /// of its line: there the touch itself ends.
    fn on_touch(&self, candidate: &GuidePoint, reach: f64, touches: &[Raw], hints: &Hints) -> bool {
        let p = candidate.position;
        let grow = self.region.space.diagonal();
        // Within the reach (a bound of the zone) or within the tolerance and the deviation of the curve (the sum of
        // the tolerances of both).
        let near = |distance: f64, deviation: f64| {
            within_bound(distance, reach) || classify(distance, self.tol + deviation) == Comparison::Within
        };
        hints.known.iter().any(|k| {
            let (t, distance) = project(&k.curve, p, k.t0, k.t1);
            if self.touches_along(k) {
                return near(distance, k.tolerance());
            }
            match classify(distance, self.tol + k.tolerance()) {
                Comparison::Less | Comparison::Within => {
                    let beyond =
                        !self.region.uv_a.contains(candidate.uv_a) || !self.region.uv_b.contains(candidate.uv_b);
                    beyond
                        && self.at_places(candidate, k.pcurve_a.eval(t), k.pcurve_b.eval(t))
                        && !self.within_ranges(candidate)
                }
                Comparison::Greater => false,
            }
        }) || touches.iter().any(|r| {
            let ends = self.ends_with_its_range(r);
            let (t0, t1) = match r.curve.period() {
                Some(period) if ends[0] && ends[1] => (r.t0, r.t0 + period),
                Some(_) => (r.t0, r.t1),
                None => {
                    let along = grow / r.curve.derivative(r.t0).length();
                    let grown = r
                        .curve
                        .domain(
                            if ends[0] { r.t0 - along } else { r.t0 },
                            if ends[1] { r.t1 + along } else { r.t1 },
                        )
                        .range
                        .expect("the range of the touch lies in the domain of its curve");
                    (grown.lo(), grown.hi())
                }
            };
            near(project(&r.curve, p, t0, t1).1, r.deviation)
        })
    }

    /// Per end of the touch `r` (its start, its end): whether the range of the surface it is a parameter line of ends
    /// there along that line, within the resolution of the parameter. A touch that is no parameter line of either
    /// surface (the curve of a crest inside a range) ends with its curve at both: true for both.
    ///
    /// # Cost
    /// O(1).
    fn ends_with_its_range(&self, r: &Raw) -> [bool; 2] {
        let line =
            [(Side::A, &r.pcurve_a), (Side::B, &r.pcurve_b)]
                .into_iter()
                .find_map(|(side, pcurve)| match pcurve {
                    PCurve::Line2(line) => Some((side, line.direction())),
                    _ => None,
                });
        let Some((side, direction)) = line else {
            return [true, true];
        };
        // A parameter line runs along one parameter at the rate one: that parameter is the parameter of the touch.
        let axis = [ParameterAxis::U, ParameterAxis::V]
            .into_iter()
            .find(|axis| same_parameter(direction.component(axis.index()), 1.0));
        let Some(axis) = axis else {
            return [true, true];
        };
        let range = self.uv(side);
        [
            same_parameter(r.t0, range.min.component(axis.index())),
            same_parameter(r.t1, range.max.component(axis.index())),
        ]
    }

    /// The point of the hints `touching` nearest to `p` among those `holds` is true for, with its feet on both
    /// surfaces: the point of the singular point at `p` whose zone `holds` describes (see the module). Empty where no
    /// such point lies in the zone.
    ///
    /// # Cost
    /// Per point of the hints `touching` one test of `holds`.
    fn touching_hint(&self, hints: &Hints, p: Vec3, holds: impl Fn(Vec3) -> bool) -> Option<GuidePoint> {
        hints
            .touching
            .iter()
            .map(|&h| self.through[h])
            .filter(|t| holds(t.position))
            .min_by(|x, y| {
                compare_exact(
                    x.position.dist(p),
                    y.position.dist(p),
                    "distances of hints to the point, the nearest of which is taken; on a tie the first",
                )
            })
    }

    /// The point of a branch the caller knows (the hints `known`) that passes within `radius` of the candidate `p` of
    /// a crossing, at its foot nearest to `p`, with its parameters on both surfaces unrolled next to those of `p`:
    /// the point of the crossing where one of the branches that cross is known. The nearest where several pass;
    /// empty where none does, and for a known branch along which the surfaces touch, which no branch crosses. A
    /// crossing through which a known branch passes lies on that branch, and the branches that end at the crossing end
    /// on it, a traced one with its end fixed there.
    ///
    /// # Cost
    /// Per known branch one projection onto its curve, and three evaluations for the nearest.
    fn on_known_branch(&self, hints: &Hints, p: &GuidePoint, radius: f64) -> Option<GuidePoint> {
        hints
            .known
            .iter()
            .filter(|k| k.contact == Contact::Transversal)
            .map(|k| (k, project(&k.curve, p.position, k.t0, k.t1)))
            .filter(|&(_, (_, distance))| within_bound(distance, radius))
            .min_by(|x, y| {
                compare_exact(
                    x.1.1,
                    y.1.1,
                    "distances of known branches from the point, the nearest of which is taken; on a tie the first",
                )
            })
            .map(|(k, (t, _))| GuidePoint {
                position: k.curve.eval(t),
                uv_a: self.a.unrolled(k.pcurve_a.eval(t), p.uv_a),
                uv_b: self.b.unrolled(k.pcurve_b.eval(t), p.uv_b),
            })
    }

    /// The largest length s₀ of the half directions of a crossing at `p`, see [`Search::crossing_directions`]; the
    /// tolerance where there are none.
    fn zone_radius(&self, p: &GuidePoint) -> f64 {
        largest_exact(
            self.crossing_directions(p).iter().map(|&(_, length)| length),
            self.tol,
            "lengths of the halves, the largest of which is the radius; a tie changes nothing",
        )
    }

    /// [`crossing_directions`] at `p` of the surfaces of the search.
    fn crossing_directions(&self, p: &GuidePoint) -> Vec<(Vec3, f64)> {
        crossing_directions([self.a, self.b], p, self.tol)
    }

    /// Resolves the crossing of the candidate `c` into the point `Junction` with the index `junction`: assigns the
    /// branches that end at it or pass it to its half directions (one to one, see [`CrossingAt::claimed`]), traces
    /// the half branches still missing from a seed at s₀ along them, and lets every branch end there, a traced end
    /// with its zone of touch. `radius` is the radius within which candidates are one with the crossing; `crossings`
    /// are those resolved before, with their point, radius and index.
    /// Returns the candidates at the other ends of the new branches and the ends of branches that moved to another
    /// branch, which the caller follows in the candidates still to come.
    ///
    /// A branch passes the crossing within its reach w₁ ([`Search::reaches`]), not only within the tolerance: where
    /// the surfaces miss each other at the crossing by a gap within the tolerance, tracing follows an arm of the
    /// hyperbola around the crossing, which passes it within its own uncertainty. Such a branch is replaced by its two
    /// halves, each traced from its seed at s₀ with the end towards the crossing fixed there ([`TouchZone::end`]), so
    /// that both end in the crossing exactly; the same holds for the half branches still missing.
    ///
    /// An end within `radius` of the crossing that does not come to lie at its point ([`end_at_junction`]) and was not
    /// traced towards it with its end fixed there yet is traced anew with that end fixed at the crossing
    /// ([`Search::replace_meeting`]); an end that no tracing brings to the crossing ends short of it
    /// ([`end_short_of_junction`]). A half branch whose seed lies beyond the ranges of the region starts nothing (see
    /// [`Search::within_ranges`]), and one that stays within `radius` of the crossing is one with it, unless it joins it
    /// to another point of the hints ([`Search::joins_to_hint`]). A branch that leaves a range within `radius` of
    /// the crossing ends at it, and a half branch whose seed lies within the radius of a crossing resolved before starts
    /// nothing. The pieces of a branch split at the crossing within the tolerance end there as they are, without the
    /// zone of touch of their guide (see [`split_at`]).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the crossing has no four half directions, the surfaces stay within the
    /// tolerance of each other by their second order across the region every way (they touch there to a higher order,
    /// e.g. two copies of a surface that meet where both leave one plane with no curvature: the signs of Q are those
    /// of rounding, and its half directions are none of the surfaces), a seed beside it is not found, or a half of a
    /// branch that passes it, traced from its seed, does not end there; the errors of tracing.
    fn crossing(
        &self,
        c: &Candidate,
        p: GuidePoint,
        radius: f64,
        crossings: &[(Vec3, f64, usize)],
        branches: &mut Vec<Raw>,
        junction: usize,
    ) -> Result<Resolved, IntersectionError> {
        // The directions and reach use the regular chart, even when the common end is a pole.
        let halves = self.crossing_directions(&c.point);
        let (_, steepest) = self.separation(&c.point);
        if halves.is_empty() || self.flat_across(steepest) {
            return Err(IntersectionError::NotConverged(p.position));
        }
        let at = CrossingAt {
            stopped: &c.ends,
            point: p,
            halves,
            radius,
            reach: self.reaches(&c.point).0,
        };
        let (halves, reach, fixed) = (&at.halves, at.reach, at.fixed());
        // The directions in which the ends at the crossing leave it.
        let mut leaving: Vec<Vec3> = Vec::with_capacity(halves.len());
        // The ends at the crossing, (branch, end).
        let mut ending: Vec<(usize, usize)> = c.ends.clone();
        let mut out = Resolved::default();
        // The branches that passed the crossing as they were traced, before their halves replaced them: a seed of a
        // half branch on one of them lies on a half traced already, whose curve ends at the crossing along its tangent
        // and may run farther from the seed than the tolerance within the zone.
        let mut passed: Vec<Raw> = Vec::new();
        for &(b, end) in &c.ends {
            if let Some(d) = self.away(&branches[b], end, p.position) {
                leaving.push(d);
            }
        }
        // Branches that pass the crossing, split there so that both pieces end at it, and branches that leave a range
        // within its radius, which end at it.
        for b in 0..branches.len() {
            if c.ends.iter().any(|&(x, _)| x == b) {
                continue;
            }
            let r = branches[b].clone();
            let (t, distance) = project(&r.curve, p.position, r.t0, r.t1);
            // The foot is a measured parameter: within the parameter resolution of an end it lies at that end.
            let at_start = compare_parameters(t, r.t0) != Comparison::Greater;
            let at_end = compare_parameters(t, r.t1) != Comparison::Less;
            let meets = if !r.closed && (at_start || at_end) {
                let end = usize::from(at_end);
                if !within_bound(distance, radius)
                    || r.ends[end].is_some()
                    || r.limits[end].is_some()
                    || r.uncertain[end].is_some()
                {
                    continue;
                }
                Meets::RunsInto(end)
            } else if !within_bound(distance, reach) {
                continue;
            } else {
                Meets::Passes(t)
            };
            // The pieces with their ends at the crossing, and whether they are the two sides of a split.
            let (pieces, split): (Vec<(usize, usize)>, bool) = match (meets, &r.traced) {
                // Within the tolerance: the pieces end there already.
                (Meets::RunsInto(end), _) if classify(distance, self.tol) == Comparison::Within => {
                    (vec![(b, end)], false)
                }
                (Meets::Passes(t), _) if classify(distance, self.tol) == Comparison::Within => {
                    (split_at(branches, b, t, junction, &mut out.moved), true)
                }
                (_, Some(curve)) => {
                    let zones = curve.touch_zones();
                    passed.push(r.clone());
                    (self.replace_meeting(branches, b, meets, zones, &at, &mut out)?, false)
                }
                _ => continue,
            };
            for (x, end) in pieces {
                if split
                    && !r.closed
                    && c.ends
                        .iter()
                        .any(|&(i, e)| self.same_half(&branches[x], end, &branches[i], e))
                {
                    out.dropped.push(x);
                    continue;
                }
                if let Some(d) = self.away(&branches[x], end, p.position) {
                    leaving.push(d);
                }
                // The pieces of a split end at the junction already (see [`split_at`]).
                if !split {
                    ending.push((x, end));
                }
            }
        }
        // The half branches whose seeds lie beyond the ranges of the region.
        let mut beyond = 0;
        // The half branches nobody traced: from a seed at s₀ along them, the end towards the crossing fixed there.
        for (k, &(d, length)) in halves.iter().enumerate() {
            if at.claimed(&leaving)[k] {
                continue;
            }
            // A half on which the corrector finds no point of both surfaces at s₀ is no branch: the directions of a
            // crossing are those of its second order alone, and beside a blend that ends near a touch of its support
            // the surfaces part before s₀ (r = 1 of a round beside a round of 11 on a revolved part).
            let Ok(seed) = self.seed_beside(&p, (d, length)) else {
                continue;
            };
            if !self.within_ranges(&seed) {
                beyond += 1;
                continue;
            }
            if crossings
                .iter()
                .any(|&(x, r, _)| within_bound(x.dist(seed.position), r))
                || branches
                    .iter()
                    .chain(&passed)
                    .any(|r| classify(project(&r.curve, seed.position, r.t0, r.t1).1, self.tol) == Comparison::Within)
            {
                continue;
            }
            // The crossing lies against the direction of the half branch: ahead (end 1) where the tangent of the
            // branch at the seed points against it.
            // The seed lies on the half, whose branch runs along it: the tangent is d or −d. Perpendicular to it
            // within the angular resolution the branch does not run along the half, and no end towards the crossing
            // is known.
            let preset = match self.tangent(&seed).map(|x| classify(x.dot(d), ANGULAR_RESOLUTION)) {
                Some(Comparison::Less) => [None, Some(fixed)],
                Some(Comparison::Greater) => [Some(fixed), None],
                Some(Comparison::Within) | None => [None, None],
            };
            let Walked {
                branch: walked,
                singular,
                ..
            } = self.branch_with(seed, preset)?;
            // A walk without a step is no half of the crossing.
            let Some(raw) = walked else {
                continue;
            };
            if at.holds(&raw) && !self.joins_to_hint(&raw, p.position) {
                continue;
            }
            let b = branches.len();
            branches.push(raw);
            for (end, q) in singular {
                let at_crossing = match compare_with_tolerance(q.dist(p.position), 2.0 * length, self.tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                if at_crossing {
                    ending.push((b, end));
                    if let Some(d) = self.away(&branches[b], end, p.position) {
                        leaving.push(d);
                    }
                } else {
                    out.extra.push(Candidate {
                        point: self.critical_near(q),
                        ends: vec![(b, end)],
                    });
                }
            }
        }
        out.isolated = ending.is_empty() && beyond == halves.len();
        for (b, end) in ending {
            if end_at_junction(&mut branches[b], end, junction, p, self.tol) {
                continue;
            }
            // The end stopped short of the crossing. Within its radius, and not traced towards it with the end fixed
            // there yet, its branch runs into the crossing farther than the tolerance, as one found by its foot does:
            // it is traced anew with that end fixed there.
            let zones = branches[b].traced.as_ref().map(|curve| curve.touch_zones());
            let runs_into = zones.is_some_and(|zones| zones[end].is_none_or(|zone| zone.end != Some(p)))
                && within_bound(end_point(&branches[b], end).position.dist(p.position), radius);
            let pieces = match zones {
                Some(zones) if runs_into => {
                    self.replace_meeting(branches, b, Meets::RunsInto(end), zones, &at, &mut out)?
                }
                _ => vec![(b, end)],
            };
            for (x, e) in pieces {
                if !end_at_junction(&mut branches[x], e, junction, p, self.tol) {
                    end_short_of_junction(&mut branches[x], e, junction);
                }
            }
        }
        Ok(out)
    }

    /// Replaces the branch `b`, which meets the crossing `at` farther than the tolerance (see [`Search::crossing`];
    /// `zones` the zones of its curve), by its parts between the places where it meets the crossing
    /// ([`Search::passes`]), each traced from its seed with every end at the crossing fixed there and the zone of an
    /// end of the branch kept; a closed branch by its parts from the crossing around to it. A part that stays within
    /// the radius of the crossing is one with it and goes (a branch that starts at the rim of a range within the zone
    /// of a crossing on that rim); a branch without a part beyond the radius goes whole. The first part takes the
    /// place of the branch, the others come last, the end 1 of the branch recorded in `out.moved`; the candidates at
    /// other singular ends without a point go to `out.extra`. Returns the ends at the crossing, (branch, end).
    ///
    /// The result holds where no part has an end at another junction from a split ([`split_at`]): such a part is
    /// traced anew from its seed past that end to the end of its guide, and keeps the junction of the end it had. A
    /// part traced anew that takes over a junction of the part it replaces ends at that junction; an end that no
    /// junction holds yet may move.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if a seed is not found, a part traced from it does not end at the
    /// crossing, or it does not end at the junction it takes over from the part it replaces; the errors of tracing.
    fn replace_meeting(
        &self,
        branches: &mut Vec<Raw>,
        b: usize,
        meets: Meets,
        zones: [Option<TouchZone>; 2],
        at: &CrossingAt<'_>,
        out: &mut Resolved,
    ) -> Result<Vec<(usize, usize)>, IntersectionError> {
        let r = branches[b].clone();
        let p = at.point;
        // The parts, with the ends at the crossing.
        let parts: Vec<(Raw, [bool; 2])> = match meets {
            Meets::RunsInto(end) => {
                let mut at_crossing = [false; 2];
                at_crossing[end] = true;
                vec![(r.clone(), at_crossing)]
            }
            Meets::Passes(t) => {
                // The stops with whether they lie at the crossing: all but the ends of an open branch.
                let mut stops: Vec<(f64, bool)> = self.passes(&r, t, at).iter().map(|&t| (t, true)).collect();
                if !r.closed {
                    stops.insert(0, (r.t0, false));
                    stops.push((r.t1, false));
                }
                consecutive_stops(&stops, r.closed.then_some(r.t1 - r.t0))
                    .into_iter()
                    .map(|[(t0, a), (t1, b)]| {
                        let deviation = if r.closed {
                            r.deviation
                        } else {
                            r.deviation_of_part(t0, t1)
                        };
                        let part = Raw {
                            t0,
                            t1,
                            closed: false,
                            deviation,
                            ..r.clone()
                        };
                        (part, [a, b])
                    })
                    .collect()
            }
        };
        // Per part: the piece, its ends at the crossing, its other singular ends.
        let mut built: Vec<Rebuilt> = Vec::with_capacity(parts.len());
        for (part, at_crossing) in parts {
            if at.holds(&part) {
                continue;
            }
            // The seed on the part itself, beyond the radius of the crossing where the surfaces cut across: its first
            // node there from an end at the crossing, or else its other end. In a zone of touch of its curve that end
            // is the foot of the guide on a, within the tolerance of b and no point of both surfaces: the seed is that
            // foot pulled onto both, as the seed of every start point is, and none where they do not cut across there.
            let end = usize::from(!at_crossing[0]);
            if matches!(meets, Meets::Passes(_))
                && !at_crossing[1 - end]
                && at
                    .stopped
                    .iter()
                    .any(|&(i, e)| self.same_half(&part, end, &branches[i], e))
            {
                continue;
            }
            let seed = match self.node_away(&part, end, p.position, at.radius) {
                Some(node) => node.point(),
                None => {
                    let Some(curve) = &part.traced else {
                        unreachable!("a branch that passes a crossing farther than the tolerance is traced");
                    };
                    let far = if end == 1 { part.t0 } else { part.t1 };
                    let not_found = || IntersectionError::NotConverged(part.curve.eval(far));
                    let exact = curve.exact(far).map_err(|_| not_found())?;
                    if curve.in_zone(far) {
                        self.seed(&exact).ok_or_else(not_found)?
                    } else {
                        exact
                    }
                }
            };
            // A seed on a piece rebuilt at this crossing already would trace that piece again: two branches that join
            // the crossing to another one through both their zones, where every node lies within one of them.
            if out.rebuilt.iter().any(|&x| {
                // Both ends of a loop can need rebuilding. Only a different branch can cover this one.
                if x == b {
                    return false;
                }
                let other = &branches[x];
                classify(project(&other.curve, seed.position, other.t0, other.t1).1, self.tol) == Comparison::Within
            }) {
                continue;
            }
            let preset = [0, 1].map(|e| if at_crossing[e] { Some(at.fixed()) } else { zones[e] });
            let Walked {
                branch: walked,
                singular,
                ..
            } = self.branch_with(seed, preset)?;
            // A part whose guide takes no step from its seed does not end at the crossing.
            let Some(mut piece) = walked else {
                return Err(IntersectionError::NotConverged(p.position));
            };
            // A part that comes back around its loop to the crossing runs from the crossing once around to it: both its
            // ends lie there.
            // Open, it carries the data of the loop over that range, bounded at both ends, not its periodic data.
            let (singular, fixed_at) = if piece.closed {
                let (t, _) = project(&piece.curve, p.position, piece.t0, piece.t1);
                let period = piece.t1 - piece.t0;
                let traced = piece.traced.clone().expect("a loop traced from a seed is traced");
                piece = data_of(&traced, t, t + period, false, [None, None])
                    .map_err(|_| IntersectionError::NotConverged(p.position))?;
                (vec![(0, p.position), (1, p.position)], [true; 2])
            } else {
                (singular, at_crossing)
            };
            // At an end away from the crossing the piece takes the place of the part, and with it the junction that end
            // lies at: it ends where the part did. A piece that ends elsewhere is another stretch of the intersection
            // than the one that ends at that junction, and the crossing is not resolved this way.
            for e in (0..2).filter(|&e| !fixed_at[e] && r.ends[e].is_some()) {
                let (was, is) = (end_point(&part, e).position, end_point(&piece, e).position);
                if !is.coincides(was, self.tol + part.deviation + piece.deviation) {
                    return Err(IntersectionError::NotConverged(p.position));
                }
            }
            let (near, far): (Vec<_>, Vec<_>) = singular
                .into_iter()
                .partition(|&(e, q)| fixed_at[e] && q.coincides(p.position, self.tol));
            // An end towards the crossing that runs into another singular point instead (an arc of the loop from one
            // point where the surfaces touch to the next) is an arc of the intersection as well: it ends at that point,
            // which is resolved as every candidate is.
            let at_crossing = [0, 1].map(|e| near.iter().any(|&(x, _)| x == e));
            piece.ends = [0, 1].map(|e| if at_crossing[e] || fixed_at[e] { None } else { r.ends[e] });
            built.push((piece, at_crossing, far));
        }
        if built.is_empty() {
            out.dropped.push(b);
            return Ok(Vec::new());
        }
        let mut ends = Vec::with_capacity(2 * built.len());
        for (k, (piece, at_crossing, far)) in built.into_iter().enumerate() {
            let index = if k == 0 {
                branches[b] = piece;
                b
            } else {
                branches.push(piece);
                branches.len() - 1
            };
            if index != b && !r.closed && !at_crossing[1] {
                out.moved.push([(b, 1), (index, 1)]);
            }
            if !out.rebuilt.contains(&index) {
                out.rebuilt.push(index);
            }
            for (e, q) in far {
                if branches[index].ends[e].is_none() {
                    out.extra.push(Candidate {
                        point: self.critical_near(q),
                        ends: vec![(index, e)],
                    });
                }
            }
            ends.extend((0..2).filter(|&e| at_crossing[e]).map(|e| (index, e)));
        }
        Ok(ends)
    }

    /// The parameters at which the branch `r` passes the crossing `at`, ascending: `t`, its foot nearest to the
    /// crossing, and every other foot within the reach farther along the branch than the radius of the crossing from
    /// the others (t is the length of the guide), found by projecting onto the stretches between them; on a closed
    /// branch over the period from t. Every place where the branch passes counts, not only the nearest: a closed branch
    /// through both loops of a figure eight passes the crossing twice.
    ///
    /// # Cost
    /// One projection per stretch: two more than places.
    fn passes(&self, r: &Raw, t: f64, at: &CrossingAt<'_>) -> Vec<f64> {
        let (lo, hi) = if r.closed { (t, t + (r.t1 - r.t0)) } else { (r.t0, r.t1) };
        let mut found = vec![t];
        let mut stretches = vec![(lo, t), (t, hi)];
        while let Some((a, b)) = stretches.pop() {
            let (from, to) = (a + at.radius, b - at.radius);
            if compare_exact(
                from,
                to,
                "the ends of a stretch less the radius at both, empty where they meet: a bound of the search",
            ) != Ordering::Less
            {
                continue;
            }
            let (s, distance) = project(&r.curve, at.point.position, from, to);
            // The foot is a measured parameter: within the parameter resolution of an end of the stretch it lies at
            // that end, where the projection stopped, and passes nothing inside.
            if !within_bound(distance, at.reach)
                || compare_parameters(s, from) != Comparison::Greater
                || compare_parameters(s, to) != Comparison::Less
            {
                continue;
            }
            found.push(s);
            stretches.push((a, s));
            stretches.push((s, b));
        }
        found.sort_by(|x, y| {
            compare_exact(
                *x,
                *y,
                "parameters along the branch, sorted exactly; places closer than the radius are not found",
            )
        });
        found
    }

    /// The seed of a half branch of the crossing at `p` along the half direction `d` with its zone s₀ (see
    /// [`Search::crossing_directions`]): the point at s₀ along it, pulled onto both surfaces in the plane across it.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the corrector fails there.
    fn seed_beside(&self, p: &GuidePoint, (d, length): (Vec3, f64)) -> Result<GuidePoint, IntersectionError> {
        let near = p.position + d * length;
        let uv_a = self.pair.foot(Side::A, near, p.uv_a).unwrap_or(p.uv_a);
        let uv_b = self.pair.foot(Side::B, near, p.uv_b).unwrap_or(p.uv_b);
        self.pair
            .correct(near, d, uv_a, uv_b)
            .map_err(|_| IntersectionError::NotConverged(near))
    }

    /// Whether a half of a trace passing a crossing covers a branch that stopped there. Their other
    /// ends must agree in space and on both Surfaces, with the same end conditions. A regular seed
    /// inside the half must lie on the stopped branch at the same places on both Surfaces.
    ///
    /// # Cost
    /// Two end evaluations, then a correction and a projection only for matching ends.
    fn same_half(&self, half: &Raw, end: usize, stopped: &Raw, at: usize) -> bool {
        let (far, other) = (1 - end, 1 - at);
        if half.traced.is_none()
            || stopped.traced.is_none()
            || half.contact != Contact::Transversal
            || stopped.contact != Contact::Transversal
            || half.ends[far] != stopped.ends[other]
            || half.limits[far] != stopped.limits[other]
            || half.uncertain[far] != stopped.uncertain[other]
        {
            return false;
        }
        let (p, q) = (end_point(half, far), end_point(stopped, other));
        if !p.position.coincides(q.position, half.deviation + stopped.deviation) || !self.at_places(&p, q.uv_a, q.uv_b)
        {
            return false;
        }
        let t = (half.t0 + half.t1) / 2.0;
        let middle = GuidePoint {
            position: half.curve.eval(t),
            uv_a: half.pcurve_a.eval(t),
            uv_b: half.pcurve_b.eval(t),
        };
        let Some(seed) = self.seed(&middle) else {
            return false;
        };
        self.at_places(&middle, seed.uv_a, seed.uv_b)
            && foot_on_raw(stopped, seed.position, self.tol).is_some_and(|s| self.at_places_of(&seed, stopped, s))
    }

    /// The unit direction in which the piece `r` leaves the point `p` at its end `end` (0 its start, 1 its end):
    /// towards the first node of its guide inside the piece farther than the tolerance from `p`
    /// ([`Search::node_away`]); the middle of the piece if no node lies there.
    fn away(&self, r: &Raw, end: usize, p: Vec3) -> Option<Vec3> {
        let q = self
            .node_away(r, end, p, self.tol)
            .map_or_else(|| r.curve.eval((r.t0 + r.t1) / 2.0), |n| n.position);
        (q - p).normalized()
    }

    /// The node of the guide of the piece `r` inside it, farther than `beyond` from `p`, that comes first from its end
    /// `end` (0 its start, 1 its end), without evaluating its pieces, which are not built in a zone of touch yet; none
    /// if no node lies there.
    fn node_away(&self, r: &Raw, end: usize, p: Vec3, beyond: f64) -> Option<GuideNode> {
        let curve = r.traced.as_ref()?;
        self.node_away_on(curve, (r.t0, r.t1), end, p, beyond)
    }

    /// [`Search::node_away`] on the branch `curve` over the range `r` (its ends in the order of the piece).
    ///
    /// # Cost
    /// The chunks of the guide up to the range, built as far as they are not yet; no piece is built.
    fn node_away_on(&self, curve: &TracedBranch, r: (f64, f64), end: usize, p: Vec3, beyond: f64) -> Option<GuideNode> {
        let (from, to) = if end == 0 { (r.0, r.1) } else { (r.1, r.0) };
        let mut best: Option<(f64, GuideNode)> = None;
        let period = curve.period();
        for direction in [Direction::Ahead, Direction::Behind] {
            for k in 0.. {
                let Some(chunk) = curve.guide_chunk(direction, k) else {
                    break;
                };
                for n in chunk.nodes() {
                    let t = period.map_or(n.t, |q| pm_geometry::representative_from(n.t, r.0, q));
                    let inside = compare_exact(
                        (t - from) * (to - from),
                        0.0,
                        "parameters of the guide and ends of a piece on its curve",
                    ) == Ordering::Greater
                        && compare_exact(
                            (to - t) * (to - from),
                            0.0,
                            "parameters of the guide and ends of a piece on its curve",
                        ) != Ordering::Less;
                    // Farther than `beyond` (the tolerance, or the radius of a crossing); within it the node lies at p.
                    let away = classify(n.position.dist(p), beyond) == Comparison::Greater;
                    let nearer = best.is_none_or(|(b, _)| {
                        compare_exact(
                            (t - from).abs(),
                            b,
                            "parameters of nodes from the end, the nearest of which is taken; on a tie the first",
                        ) == Ordering::Less
                    });
                    if inside && away && nearer {
                        best = Some(((t - from).abs(), *n));
                    }
                }
                let last = chunk.nodes()[chunk.nodes().len() - 1].t;
                let past = match direction {
                    Direction::Ahead => {
                        compare_exact(
                            last,
                            larger_exact(r.0, r.1, "parameters of the guide and ends of a piece on its curve"),
                            "parameters of the guide and ends of a piece on its curve",
                        ) != Ordering::Less
                    }
                    Direction::Behind => {
                        compare_exact(
                            last,
                            smaller_exact(r.0, r.1, "parameters of the guide and ends of a piece on its curve"),
                            "parameters of the guide and ends of a piece on its curve",
                        ) != Ordering::Greater
                    }
                };
                if chunk.limit().is_some() || chunk.closes() || (period.is_none() && past) {
                    break;
                }
            }
        }
        best.map(|(_, n)| n)
    }

    /// The zone of the isolated touch at `p`, whose larger reach ([`Search::reaches`]) is `w1`.
    ///
    /// # Preconditions
    /// Q is defined at `p` (its eigenvalues classified it as an isolated touch); `w1` is its larger reach.
    fn zone_of_touch(&self, p: &GuidePoint, w1: f64) -> ZoneOfTouch {
        let (axes, q) = self
            .second_order(p)
            .expect("the second order at an isolated touch is defined: it classified the touch");
        ZoneOfTouch {
            centre: p.position,
            axes,
            q,
            reach: w1,
            tol: self.tol,
        }
    }

    /// [`second_order`] at `p` of the surfaces of the search.
    #[allow(clippy::type_complexity)]
    fn second_order(&self, p: &GuidePoint) -> Option<([Vec3; 2], [f64; 3])> {
        second_order([self.a, self.b], p)
    }

    /// How far the surfaces stay within the tolerance of each other from `p` along both eigenvectors of Q (see
    /// [`Search::separation`]): w_i = √(2 · tol / |λ_i|) ([`second_order_reach`]), infinite where λ_i is zero;
    /// w₁ ≥ w₂.
    fn reaches(&self, p: &GuidePoint) -> (f64, f64) {
        let (l1, l2) = self.separation(p);
        self.widths(l1, l2)
    }

    /// [`Search::reaches`] from the eigenvalues of [`Search::separation`], for whoever has them already: the second
    /// order at a point costs an evaluation of both surfaces.
    fn widths(&self, l1: f64, l2: f64) -> (f64, f64) {
        (second_order_reach(l1, self.tol), second_order_reach(l2, self.tol))
    }

    /// The eigenvalues (λ₁, λ₂), |λ₁| ≤ |λ₂|, of Q at `p` (see [`Search::second_order`]); zero where it is not
    /// defined.
    fn separation(&self, p: &GuidePoint) -> (f64, f64) {
        let Some((_, [q11, q12, q22])) = self.second_order(p) else {
            return (0.0, 0.0);
        };
        let eigen = SymmetricEigen2::new(q11, q12, q22);
        eigen.by_magnitude()
    }
}

/// True if an end of a branch traced with the zone `zone` for it, which came to the singular point `p`, ended in the
/// point fixed for that zone: `p` is that point within the tolerance `tol`. False without a zone or a fixed end, and
/// where the guide stopped elsewhere, not having run into the point ([`TouchZone::end`]).
fn ended_in(zone: Option<TouchZone>, p: Vec3, tol: f64) -> bool {
    zone.and_then(|zone| zone.end)
        .is_some_and(|fixed| p.coincides(fixed.position, tol))
}

/// The sign of a rate measured along a guide, for a choice between two ways that both hold: `Equal` only for zero
/// itself.
fn side_of(rate: f64) -> Ordering {
    compare_exact(
        rate,
        0.0,
        "the sign of a rate that chooses which end of a guide is which; a zero takes the first",
    )
}

/// True if the parameter `s` along a crest, at some turn of its `period` where the crest was followed across a seam,
/// lies in the stretch `stretch` of it.
fn crest_holds(period: Option<f64>, s: f64, (s0, s1): (f64, f64)) -> bool {
    let turns = match period {
        Some(p) => vec![s - p, s, s + p],
        None => vec![s],
    };
    turns.into_iter().any(|s| {
        compare_exact(s, s0, "a parameter along a crest against the start of a stretch of it") != Ordering::Less
            && compare_exact(s, s1, "a parameter along a crest against the end of a stretch of it") != Ordering::Greater
    })
}

/// Where a walk over the step [lo, hi] of a curve (`ahead`: from lo to hi, otherwise from hi to lo) leaves a range,
/// given the parts of the step in which a coordinate of the curve lies within its bounds (ascending, as [`within`]
/// gives them): the place where it enters the first stretch beyond them that leaves, and the middle of that stretch,
/// where it lies beyond. A stretch leaves if it reaches the end of the step, or if `shallow` does not hold at its
/// middle: a stretch beyond a bound within the tolerance of it in space, at the start of the step or between its
/// parts, does not leave. Empty where none leaves. A stretch at the end of the step leaves however shallow it is, as a
/// node of the guide beyond a bound by any amount does: the walk goes on from that node. A stretch at the start of the
/// step lies beyond only from a seed beyond a bound within the tolerance, from which the branch starts.
///
/// # Preconditions
/// lo ≤ hi; the parts are sorted, disjoint and lie in [lo, hi].
///
/// # Cost
/// One allocation for the stretches, and `shallow` once per stretch up to the first that leaves.
fn first_exit(
    parts: &[(f64, f64)],
    (lo, hi): (f64, f64),
    ahead: bool,
    shallow: impl Fn(f64) -> bool,
) -> Option<(f64, f64)> {
    let before = |x: f64, y: f64| {
        compare_exact(
            x,
            y,
            "the ends of the parts of a step and of the step, which the parts keep exactly",
        ) == Ordering::Less
    };
    let mut stretches: Vec<(f64, f64)> = Vec::with_capacity(parts.len() + 1);
    let mut from = lo;
    for &(x, y) in parts {
        if before(from, x) {
            stretches.push((from, x));
        }
        from = y;
    }
    if before(from, hi) {
        stretches.push((from, hi));
    }
    if !ahead {
        stretches.reverse();
    }
    stretches.into_iter().find_map(|(x, y)| {
        let middle = (x + y) / 2.0;
        // Where the walk enters the stretch and where it leaves it again.
        let (enter, leave) = if ahead { (x, y) } else { (y, x) };
        let at_end = compare_exact(
            leave,
            if ahead { hi } else { lo },
            "the end of a stretch and of the step, which the parts keep exactly",
        ) == Ordering::Equal;
        (at_end || !shallow(middle)).then_some((enter, middle))
    })
}

/// True if the coordinate `c` beyond the bounds `(lo, hi)` lies beyond the upper one, false beyond the lower one: the
/// nearer of the two, with a period that of hi and lo one period on, as [`shallow`] takes it. The nearer one, not the
/// side of c, since a curve along a bound leaves it by less than the rounding of c.
///
/// # Preconditions
/// `c` lies beyond the bounds (modulo the period) up to its rounding; one of the bounds is finite, with a period both.
fn beyond_upper(c: f64, (lo, hi): (f64, f64), period: Option<f64>) -> bool {
    let (upper, lower) = match period {
        None => ((c - hi).abs(), (c - lo).abs()),
        Some(p) => {
            let c = representative_from(c, lo, p);
            (c - hi, lo + p - c)
        }
    };
    compare_exact(
        upper,
        lower,
        "the ways to the two bounds, the nearer of which is the one crossed; on a tie either is as near",
    ) != Ordering::Greater
}

/// Of the zones of touch `zones` (behind, ahead) of `curve` those in which the ends of a branch on it lie, at `t0`
/// and at `t1` ([`TracedBranch::in_touch_zone`] of the curve with these zones); the others empty.
///
/// The zone of touch of a guide lies at its end, and a branch on the curve ends there or before it: where its walk
/// left the ranges, or where the pieces of the curve cannot be built further ([`Search::cut`]). An end short of the
/// zone has none. A curve that keeps a zone for such an end says of the branch what holds only of its guide, and
/// whoever ends the branch at a junction would fix a zone the branch does not reach ([`end_at_junction`]).
///
/// # Cost
/// The guide to its end in each direction with a zone, which the range of the zone needs.
fn zones_at_ends(curve: &TracedBranch, zones: [Option<TouchZone>; 2], (t0, t1): (f64, f64)) -> [Option<TouchZone>; 2] {
    let zoned = curve.with_touch_zones(zones);
    [(zones[0], Direction::Behind, t0), (zones[1], Direction::Ahead, t1)]
        .map(|(zone, direction, t)| zone.filter(|_| zoned.in_touch_zone(direction, t)))
}

/// sin θ of the normals of both surfaces at `p`: how far they are from touching.
fn sine([a, b]: [&Surface; 2], p: &GuidePoint) -> f64 {
    a.normal(p.uv_a.x, p.uv_a.y)
        .cross(b.normal(p.uv_b.x, p.uv_b.y))
        .length()
}

/// True if the point `p` of both surfaces with the tangent `tangent` of their intersection lies in a zone of touch at
/// the tolerance `tol`: where the band across the branch in which the surfaces lie within the tolerance, tol / sin θ (θ
/// the angle of their normals), is wider than the way to where their normals would be parallel, sin θ / c with c = |Q ·
/// x| the rate at which θ grows along the branch (Q of [`second_order`], x the tangent): sin² θ ≤ tol · c; or where
/// that band is wider than half of `extent`, the diagonal of the space in which the surfaces are looked at, beside a
/// curve along which they touch (there the tangent runs along the curve, where θ does not grow, and c vanishes). There
/// tangent and curvature of the intersection are not determined: what the surfaces give for them is the error of their
/// normals and of their second derivatives, on fitted surfaces any direction. At the distance s₀ of a crossing both
/// sides are equal.
///
/// # Cost
/// The second derivatives and the normals of both surfaces.
pub(crate) fn in_touch_zone(surfaces: [&Surface; 2], p: &GuidePoint, tangent: Vec3, tol: f64, extent: f64) -> bool {
    let Some(([e1, e2], [q11, q12, q22])) = second_order(surfaces, p) else {
        return true;
    };
    let sine = sine(surfaces, p);
    let (c, s) = (tangent.dot(e1), tangent.dot(e2));
    let rate = Vec2::new(q11 * c + q12 * s, q12 * c + q22 * s).length();
    // At the bound of the zone the band and the way to the touch are equal, and a point there lies alike on both sides
    // (at the distance s₀ of a crossing): the bound is the decision.
    compare_exact(
        sine * sine,
        tol * rate,
        "the band of a point against its way to the touch, equal at the bound of the zone: the bound is the decision",
    ) != Ordering::Greater
        || compare_exact(
            2.0 * tol,
            sine * extent,
            "the band of a point against half the space it is looked at in, a bound of the caller: the bound is the \
             decision",
        ) != Ordering::Less
}

/// The second order at `p` in an orthonormal basis (e₁, e₂) of the tangent plane of a: the entries (q₁₁, q₁₂,
/// q₂₂) of Q = σ · II_b − II_a, with σ the sign of n_a · n_b, see the module. Empty where a normal or a fundamental
/// form is not defined.
#[allow(clippy::type_complexity)]
pub(crate) fn second_order([a, b]: [&Surface; 2], p: &GuidePoint) -> Option<([Vec3; 2], [f64; 3])> {
    second_order_at([a, b], [p.uv_a, p.uv_b], None)
}

/// [`second_order`] from the second derivatives of the surfaces at `uvs`, in the basis `basis` of the tangent plane of
/// a, or one chosen there.
#[allow(clippy::type_complexity)]
fn second_order_at([a, b]: [&Surface; 2], uvs: [Vec2; 2], basis: Option<[Vec3; 2]>) -> Option<([Vec3; 2], [f64; 3])> {
    let da = a.derivatives(uvs[0].x, uvs[0].y, 2);
    let db = b.derivatives(uvs[1].x, uvs[1].y, 2);
    let (na, nb, fa, fb) = (
        da.normal()?,
        db.normal()?,
        da.fundamental_forms()?,
        db.fundamental_forms()?,
    );
    let [e1, e2] = basis.unwrap_or_else(|| {
        let e1 = na.any_perpendicular();
        [e1, na.cross(e1)]
    });
    let sigma = facing_sign(na, nb);
    let q = |x: Vec3, y: Vec3| {
        let (Some(xa), Some(ya), Some(xb), Some(yb)) = (
            da.parameters_of(x),
            da.parameters_of(y),
            db.parameters_of(x),
            db.parameters_of(y),
        ) else {
            return 0.0;
        };
        sigma * fb.second(xb, yb) - fa.second(xa, ya)
    };
    Some(([e1, e2], [q(e1, e1), q(e1, e2), q(e2, e2)]))
}

/// The half directions of a crossing at `p`: the directions x in the common tangent plane along which the difference of
/// the surfaces vanishes to second order, Q(x, x) = 0 for the indefinite Q of [`second_order`], in the order of their
/// angles about the normal of a; each with the length s₀ = √(tol / |Q · x|) at which the band where the surfaces lie
/// within the tolerance is as wide as the way from the crossing. With Q = m + r · cos(2φ − 2α) in the angle φ from e₁ (m
/// the mean of the eigenvalues, r half their difference, α the angle of the first eigenvector), the lines lie at
/// φ = α ± acos(−m / r) / 2.
///
/// Where lines run through `p` across which the second derivatives of a surface jump ([`sides_about`]), the difference
/// has a Q per pair of sides, and a direction counts by the Q of the sides it leads to. Four of them where the surfaces
/// are smooth, two lines each both ways. The difference changes its sign from one direction to the next, so a branch
/// that runs on through the crossing leaves along the direction half way round ([`crate::branch_through`]). Empty
/// where Q is not indefinite.
pub(crate) fn crossing_directions(surfaces: [&Surface; 2], p: &GuidePoint, tol: f64) -> Vec<(Vec3, f64)> {
    let sides = [sides_about(surfaces[0], p.uv_a), sides_about(surfaces[1], p.uv_b)];
    if sides.iter().all(|sides| sides.len() == 1) {
        // Smooth surfaces: one Q, and every direction counts.
        let Some(([e1, e2], q)) = second_order(surfaces, p) else {
            return Vec::new();
        };
        let halves: Vec<(f64, Vec3, f64)> = null_directions(q, tol)
            .into_iter()
            .map(|(angle, length)| {
                let (s, c) = sin_cos(angle);
                (atan2(s, c), e1 * c + e2 * s, length)
            })
            .collect();
        return in_order(halves);
    }
    let Some((basis, _)) = second_order(surfaces, p) else {
        return Vec::new();
    };
    let [e1, e2] = basis;
    let rates = [(surfaces[0], p.uv_a), (surfaces[1], p.uv_b)].map(|(s, uv)| s.derivatives(uv.x, uv.y, 1));
    // Whether the direction leads to the side of its surface with the signs.
    let leads = |k: usize, x: Vec3, signs: &[Option<f64>; 2]| {
        rates[k].parameters_of(x).is_some_and(|rate| {
            signs.iter().enumerate().all(|(axis, sign)| {
                sign.is_none_or(|sign| {
                    // Along the line itself the direction leads to both sides, whose Q agree along it.
                    let speed = rates[k].at(1 - axis, axis).length();
                    classify(rate.component(axis) * sign * speed, ANGULAR_RESOLUTION) != Comparison::Less
                })
            })
        })
    };
    let mut out: Vec<(f64, Vec3, f64)> = Vec::with_capacity(4);
    for (at_a, signs_a) in sides[0].clone() {
        for (at_b, signs_b) in sides[1].clone() {
            let Some((_, q)) = second_order_at(surfaces, [at_a, at_b], Some(basis)) else {
                continue;
            };
            for (angle, length) in null_directions(q, tol) {
                let (s, c) = sin_cos(angle);
                let x = e1 * c + e2 * s;
                let known = |y: &Vec3| x.is_same_direction_within(*y, length, tol);
                if leads(0, x, &signs_a) && leads(1, x, &signs_b) && !out.iter().any(|(_, y, _)| known(y)) {
                    out.push((atan2(s, c), x, length));
                }
            }
        }
    }
    in_order(out)
}

/// The sides of the lines about the place `uv` of `surface`, the foot of a crossing, across which the second
/// derivatives jump ([`Surface::smooth_sides`]). A line that passes within the linear resolution runs through the
/// crossing ([`Surface::on_joints_within`]): the foot is that of a measured point, known no better, and how the surface
/// leaves it beyond that distance both sides of the line tell.
///
/// # Cost
/// That of [`Surface::on_joints_within`] and of [`Surface::smooth_sides`].
pub(crate) fn sides_about(
    surface: &Surface,
    uv: Vec2,
) -> impl ExactSizeIterator<Item = (Vec2, [Option<f64>; 2])> + Clone {
    let on = surface.on_joints_within(uv, C1_JOINT_ORDER, LINEAR_RESOLUTION);
    surface.smooth_sides(on, C1_JOINT_ORDER)
}

/// The half directions `halves`, each with its angle and its length, in the order of their angles.
fn in_order(mut halves: Vec<(f64, Vec3, f64)>) -> Vec<(Vec3, f64)> {
    halves.sort_by_key(|&(angle, ..)| total_order_key(angle));
    halves.into_iter().map(|(_, x, length)| (x, length)).collect()
}

/// The angles of the four directions along which the indefinite form with the entries `q` vanishes, each with the
/// length s₀ ([`crossing_directions`]); none where it is not indefinite.
fn null_directions([q11, q12, q22]: [f64; 3], tol: f64) -> Vec<(f64, f64)> {
    let eigen = SymmetricEigen2::new(q11, q12, q22);
    let (mean, radius) = (eigen.mean(), eigen.radius());
    if compare_exact(
        mean.abs(),
        radius,
        "the mean against the radius of the eigenvalues: below it Q is indefinite and the arccosine defined, at \
         it an eigenvalue is zero and no branch crosses",
    ) != Ordering::Less
    {
        return Vec::new();
    }
    let axis = eigen.angle();
    let tilt = acos(-mean / radius) / 2.0;
    [axis + tilt, axis - tilt]
        .into_iter()
        .flat_map(|angle| {
            let (s, c) = sin_cos(angle);
            let length = sqrt(tol / Vec2::new(q11 * c + q12 * s, q12 * c + q22 * s).length());
            [(angle, length), (angle + std::f64::consts::PI, length)]
        })
        .collect()
}

/// The parameter of the foot of `p` on the branch `r` if `p` lies on it within the tolerance `tol` and the deviation
/// of the branch, the sum of the tolerances of both: by its projection onto the branch over its range ([`classify`] of
/// the distance is `Within`; a distance is not negative).
///
/// # Cost
/// One projection onto the curve of the branch.
fn foot_on_raw(r: &Raw, p: Vec3, tol: f64) -> Option<f64> {
    let (t, distance) = project(&r.curve, p, r.t0, r.t1);
    (classify(distance, tol + r.deviation) == Comparison::Within).then_some(t)
}

/// The point of the branch `r` at its end `end` (0 its start, 1 its end) on all three of its curves.
///
/// # Preconditions
/// The branch is longer than a point: its curves have pieces to evaluate.
fn end_point(r: &Raw, end: usize) -> GuidePoint {
    let t = if end == 0 { r.t0 } else { r.t1 };
    GuidePoint {
        position: r.curve.eval(t),
        uv_a: r.pcurve_a.eval(t),
        uv_b: r.pcurve_b.eval(t),
    }
}

/// Adds a candidate to the queue, or its ends to one within the tolerance.
fn merge(queue: &mut Vec<Candidate>, c: Candidate, tol: f64) {
    match queue
        .iter_mut()
        .find(|m| m.point.position.coincides(c.point.position, tol))
    {
        Some(m) => m.ends.extend(c.ends),
        None => queue.push(c),
    }
}

/// Ends the end `end` (0 its start, 1 its end) of the branch `r` in the point `Junction` with the index `junction` at
/// `p`, the point of a crossing, and tells whether it ends there. A traced end with a zone of touch ends exactly
/// there: the end of its zone is fixed at `p` and its data are built anew up to it, so that the curves of all branches
/// meet in the parameter planes too. An end without a zone, and an end of a branch that is not traced, ends there
/// where it lies at `p` within `tol` already. Otherwise false, and `r` stays as it was: only an end that lies at `p`
/// is recorded. Three kinds of ends do not come to lie there: an end without a zone away from `p`, whose walk ended
/// before its guide did; an end whose guide does not run into the point fixed for it, further from `p` than its zone
/// is long; and an end whose data up to the crossing are not regular. What the caller does with such an end, see
/// [`Search::crossing`].
///
/// # Preconditions
/// `end` is an end at which `r` runs into the crossing, where its guide stops: an end with a zone of touch lies in that
/// zone ([`TracedBranch::in_touch_zone`]). Not a place within the guide where a branch that passes the crossing within
/// the tolerance was split ([`split_at`]): the pieces of a split share the traced branch, whose zones lie at the ends
/// of its guide (see [`Search::crossing`]).
///
/// # Cost
/// One evaluation of the curve; where the zone is fixed here, the data of the branch built anew.
#[must_use]
fn end_at_junction(r: &mut Raw, end: usize, junction: usize, p: GuidePoint, tol: f64) -> bool {
    let there = |r: &Raw| {
        let t = if end == 0 { r.t0 } else { r.t1 };
        r.curve.eval(t).coincides(p.position, tol)
    };
    let zone = r.traced.as_ref().and_then(|curve| curve.touch_zones()[end]);
    let (Some(curve), Some(zone)) = (&r.traced, zone) else {
        let ends = there(r);
        if ends {
            r.ends[end] = Some(junction);
        }
        return ends;
    };
    let t = if end == 0 { r.t0 } else { r.t1 };
    assert!(
        curve.in_touch_zone([Direction::Behind, Direction::Ahead][end], t),
        "a branch ends at a junction with the zone of touch of its guide only at an end in that zone, not at a split \
         within the guide: end {end} at t = {t}"
    );
    if zone.end == Some(p) {
        // Traced towards the crossing with its end fixed there, unless its guide did not run into that point.
        let ends = there(r);
        if ends {
            r.ends[end] = Some(junction);
        }
        return ends;
    }
    end_in_zone(r, end, junction, TouchZone { end: Some(p), ..zone }, tol)
}

/// Ends the end `end` (0 its start, 1 its end) of the traced branch `r` in the point `Junction` with the index
/// `junction` at the end fixed for `zone`, and tells whether it lies there within `tol`: the guide is led into that
/// point ([`TouchZone::end`]) and the data of the branch are built anew up to it, its other end kept. Otherwise false,
/// and `r` stays as it was: the branch is not traced, its guide does not run into the point, or its data up to there
/// are not regular.
///
/// # Preconditions
/// The end of `zone` is fixed, on both surfaces within the tolerance. `end` is an end at which the guide of `r` stops,
/// not a place within the guide where a branch was split ([`split_at`]).
///
/// # Cost
/// The guide on that side traced anew, and the data of the branch.
#[must_use]
fn end_in_zone(r: &mut Raw, end: usize, junction: usize, zone: TouchZone, tol: f64) -> bool {
    let p = zone.end.expect("a branch is led into the point fixed for its zone");
    let Some(curve) = &r.traced else {
        return false;
    };
    let mut zones = curve.touch_zones();
    zones[end] = Some(zone);
    let zoned = Arc::new(curve.with_touch_zones(zones));
    // The guide ends at the point fixed for the zone: the domain on the side of `end` ends there, and on the other side
    // the piece keeps its end, so that nothing is traced beyond either.
    let request = if end == 0 {
        (f64::NEG_INFINITY, r.t1)
    } else {
        (r.t0, f64::INFINITY)
    };
    let reach = zoned
        .domain(request.0, request.1)
        .range
        .expect("the request holds the piece, which lies on the branch");
    let (t0, t1) = if end == 0 {
        (reach.lo(), r.t1)
    } else {
        (r.t0, reach.hi())
    };
    let Ok(mut zoned) = raw(&zoned, t0, t1, false, r.limits) else {
        return false;
    };
    if !end_point(&zoned, end).position.coincides(p.position, tol) {
        return false;
    }
    zoned.ends = r.ends;
    zoned.ends[end] = Some(junction);
    zoned.uncertain = r.uncertain;
    *r = zoned;
    true
}

/// Records the end `end` (0 its start, 1 its end) of the branch `r` at the point `Junction` with the index `junction`
/// as it stopped, short of that point: an end in the zone of a crossing that no tracing brings to its point
/// ([`end_at_junction`] is false, also for the branch traced anew with the end fixed there).
///
/// Not covered: the curve of such a branch does not end at the point it names as its end, but within the radius of
/// the crossing, where the surfaces lie within the tolerance of each other along its half directions. The caller of
/// the intersection finds such an end by its distance from its point.
///
/// # Cost
/// O(1).
fn end_short_of_junction(r: &mut Raw, end: usize, junction: usize) {
    r.ends[end] = Some(junction);
}

/// Splits the branch `b` at t, where it passes the crossing `Junction` with the index `junction` within the
/// tolerance: a closed one opens there, an open one keeps its piece up to t and the piece beyond comes last, with its
/// end 1 recorded in `moved`. The ends at t end at the junction as they are, not through [`end_at_junction`]: the
/// pieces share the traced branch, whose zones of touch lie at the ends of its guide, not at t. Returns them, (branch,
/// end).
///
/// The ends of a closed branch at t are its only ends: the result holds only where the loop passes no other junction
/// that is resolved already, which it would cover a second time beside the branches that end there.
///
/// # Preconditions
/// An open branch: t lies strictly within (t0, t1), beyond the parameter resolution of both ends. A closed one: t lies
/// in its domain.
///
/// # Cost
/// A clone of the branch; nothing traced.
fn split_at(
    branches: &mut Vec<Raw>,
    b: usize,
    t: f64,
    junction: usize,
    moved: &mut Vec<[(usize, usize); 2]>,
) -> Vec<(usize, usize)> {
    let r = branches[b].clone();
    assert!(
        r.closed
            || (compare_parameters(r.t0, t) == Comparison::Less && compare_parameters(t, r.t1) == Comparison::Less),
        "an open branch is split strictly within its range, got t = {t} in [{}, {}]",
        r.t0,
        r.t1
    );
    if r.closed {
        let period = r.t1 - r.t0;
        branches[b] = Raw {
            t0: t,
            t1: t + period,
            closed: false,
            ends: [Some(junction); 2],
            ..r
        };
        return vec![(b, 0), (b, 1)];
    }
    branches[b] = Raw {
        t1: t,
        limits: [r.limits[0], None],
        ends: [r.ends[0], Some(junction)],
        uncertain: [r.uncertain[0], None],
        deviation: r.deviation_of_part(r.t0, t),
        ..r.clone()
    };
    branches.push(Raw {
        t0: t,
        limits: [None, r.limits[1]],
        ends: [Some(junction), r.ends[1]],
        uncertain: [None, r.uncertain[1]],
        deviation: r.deviation_of_part(t, r.t1),
        ..r
    });
    let beyond = branches.len() - 1;
    moved.push([(b, 1), (beyond, 1)]);
    vec![(b, 1), (beyond, 0)]
}

/// The side P of the blend surface where the way along the cross sections applies (see the module [`sections`]), with
/// the signed distance of the other side X ([`sections::Distance::of`] over its range in `region`): one side a blend
/// surface whose bend the bound of its speed bounds ([`pm_geometry::SectionProfile::bend_within_speed`]: a circle or a
/// chord, not a conic), the other one with a signed distance for it. Of two blend surfaces, P is the one with fewer
/// spans over its range, on a tie a, and X the other; where that one has no signed distance (a radius that varies, or a
/// tube that is not proven, [`pm_geometry::BlendSurface::on_its_tube`]), the other way round; where the tube of the
/// other one is proven on the first level of the proof and that of X is not, the other way round as well; where neither
/// has one, no side. Without a reported touch the general search handles two blends that share a ball
/// ([`tubes_touch`]) or have a known transverse cut with an independent space Curve. It tests both parameter rectangles directly
/// without locating the feet of the cut on the tube for each section. The tube of X is proven within
/// the space of the region grown by twice
/// the tolerance `tol`: a cell of P counts within the tolerance of the space, and X within the tolerance of the cell.
///
/// The proofs of both tubes on their first level ([`pm_geometry::BlendSurface::on_its_tube`] without halvings) come
/// before either whole proof, so that a tube proven by the cells of its spans is X even where the other one has more
/// spans; where the first level fails for both, the whole proofs follow.
///
/// # Cost
/// The spans of both blends over their ranges, and the proof of the tube of X ([`sections::Distance::of`]) for one or
/// both.
fn sections_side<'s>(
    a: &'s Surface,
    b: &'s Surface,
    region: &SearchRegion,
    reported: Option<Contact>,
    tol: f64,
) -> Option<(Side, sections::Distance<'s>)> {
    let space = region.space.expanded(2.0 * tol);
    match (a, b) {
        (Surface::Blend(blend_a), Surface::Blend(blend_b)) => {
            match reported {
                Some(Contact::Transversal) => return None,
                Some(Contact::Tangential) => {}
                None if tubes_touch(blend_a, blend_b, region, tol) => return None,
                None => {}
            }
            let spans = |s: &Surface, range: Box2| s.spans(range).0.len();
            let order = if spans(b, region.uv_b) < spans(a, region.uv_a) {
                [Side::B, Side::A]
            } else {
                [Side::A, Side::B]
            };
            // The proofs on their first level for both sides first, then the whole proofs.
            [0, TUBE_PROOF_HALVINGS].into_iter().find_map(|halvings| {
                order.into_iter().find_map(|p| {
                    let (own, x, range) = if p == Side::A {
                        (blend_a, b, region.uv_b)
                    } else {
                        (blend_b, a, region.uv_a)
                    };
                    if !own.profile().bend_within_speed() {
                        return None;
                    }
                    sections::Distance::of(x, range, &space, halvings).map(|d| (p, d))
                })
            })
        }
        (Surface::Blend(blend), other) if blend.profile().bend_within_speed() => {
            sections::Distance::of(other, region.uv_b, &space, TUBE_PROOF_HALVINGS).map(|d| (Side::A, d))
        }
        (other, Surface::Blend(blend)) if blend.profile().bend_within_speed() => {
            sections::Distance::of(other, region.uv_a, &space, TUBE_PROOF_HALVINGS).map(|d| (Side::B, d))
        }
        _ => None,
    }
}

/// True if the blend surfaces `a` and `b` have one constant radius, equal within the minimum size (with the tolerance
/// `tol`), and their curves of centres over their ranges in `region` come within that minimum size plus the difference
/// of the radii of each other ([`pm_geometry::BlendSurface::centres_within`]): they share a ball. Two blends of one
/// radius that share a ball, at the corner of a mitre or at the joint of a chain, have that ball's sphere on both
/// tubes; their surfaces touch where their circles of that ball cross, or along the whole circle where both are the
/// same. False where a radius varies or the radii differ: two tubes of different radii touch only where their curves
/// of centres have a common perpendicular as long as the sum or the difference of the radii, which this rule does not
/// seek; the way along the cross sections takes such a pair and resolves its touches by the zones found at the bottom.
///
/// A pair for which this holds takes the general way, unless the caller reports the touches: a reported touch is a
/// zone of the search ([`KnownTouch`]), in which a cell of the way along the cross sections is dropped before its rims
/// are searched. A caller that reports touches reports all it knows of the pair; one that reports only some leaves the
/// way slower, not wrong.
///
/// # Cost
/// The test of the curves of centres, a few pairs of parts per level about each place where they meet.
fn tubes_touch(a: &BlendSurface, b: &BlendSurface, region: &SearchRegion, tol: f64) -> bool {
    let (Some(ra), Some(rb)) = (a.tube_radius(), b.tube_radius()) else {
        return false;
    };
    let (difference, min_size) = ((ra - rb).abs(), MIN_FEATURE_FACTOR * tol);
    // A difference of two radii against the minimum size: within it the tubes have one radius.
    let one_radius = match classify(difference, min_size) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    let range = |uv: Box2| Range::new(uv.min.x, uv.max.x);
    one_radius && a.centres_within(range(region.uv_a), b, range(region.uv_b), difference + min_size, tol)
}

/// How often the span of the fit is halved for the first step of the search for the u at which a fold place lies at a
/// place of the circle ([`fold_crossing`]): 2⁻²⁰ of a span, far below the hundredth of u by which a projection puts a
/// candidate off along a fold, for spans of millimetres to metres; the steps double from there to the span, about 20
/// evaluations of the fold places where no fold crosses. Depends on nothing else.
const FOLD_SEARCH_HALVINGS: usize = 20;

/// The u near `u` at which a fold place of `blend` ([`BlendSurface::fold_places`]) lies at the place `v` of the circle:
/// the root of g(w), the fold place at w less v (unrolled next to v), on the branch of the fold places nearest to v at
/// u. The bracket grows from u on both sides, the first step the span `span` of the fit at u over
/// 2^[`FOLD_SEARCH_HALVINGS`], doubling up to the span; the root then by [`Roots::find_in`] to the parameter
/// resolution, with the slope of the bracket as its rough derivative. Empty where the blend does not fold at u, no
/// bracket is found within the span, or the fold places vanish inside it. A bracket across the place opposite to v,
/// where g jumps by a turn, gives a u whose fold point lies far from the point at v; the caller compares the distance.
/// The bracket stays within the data of the fit ([`BlendSurface::held_at_ends`]), beyond which the surface has no fold
/// places.
///
/// # Preconditions
/// u lies within the data of the fit.
///
/// # Cost
/// The fold places at u, at most 2 · [`FOLD_SEARCH_HALVINGS`] more for the bracket, and those of the refinement, three
/// evaluations of the fit each.
fn fold_crossing(blend: &BlendSurface, u: f64, v: f64, span: f64) -> Option<f64> {
    let places = |w: f64| match blend.fold_places(w) {
        WaveZeros::None => None,
        WaveZeros::Touch(t) => Some([t, t]),
        WaveZeros::Two(a, b) => Some([a, b]),
    };
    let offset = |t: f64| unroll(t, v, TAU) - v;
    let at_u = places(u)?;
    let branch = match compare_exact(
        offset(at_u[0]).abs(),
        offset(at_u[1]).abs(),
        "angles of the fold places from a place, the nearer of which is the branch; a tie the first",
    ) {
        Ordering::Less | Ordering::Equal => 0,
        Ordering::Greater => 1,
    };
    let data = blend.held_at_ends(Box2::unbounded());
    let within = |w: f64| Range::new(data.min.x, data.max.x).holds(w) == Placement::Within;
    let g = |w: f64| places(w).map(|b| offset(b[branch]));
    let g0 = g(u)?;
    let mut step = span;
    for _ in 0..FOLD_SEARCH_HALVINGS {
        step /= 2.0;
    }
    while compare_exact(
        step,
        span,
        "a step doubled up to the span it was halved from, the same values",
    ) != Ordering::Greater
    {
        for w in [u - step, u + step] {
            if !within(w) {
                continue;
            }
            let Some(gw) = g(w) else {
                continue;
            };
            if Roots::brackets(g0, gw) {
                let (lo, hi, glo, ghi) = if compare_exact(w, u, "two parameters, ordered") == Ordering::Less {
                    (w, u, gw, g0)
                } else {
                    (u, w, g0, gw)
                };
                let slope = (ghi - glo) / (hi - lo);
                return Roots::find_in(|t| (g(t).unwrap_or(f64::NAN), slope), lo, hi, 0.0).ok();
            }
        }
        step *= 2.0;
    }
    None
}

/// The ends of the part of the walk from `ends[0]` to `ends[1]` about the seed of `open` (at t = 0) whose data are
/// regular: where the guide runs through a point at which the surfaces touch (their normals parallel there, so that the
/// tangent n_a × n_b of the node beyond it points back), the piece there is no regular curve, and the part ends at the
/// node of that piece on the side of the seed, a singular point, which the search resolves as every crossing of
/// branches (the part beyond it is traced from beside the crossing). Empty where the seed itself lies in such a piece.
/// A part no longer than the parameter resolution ([`takes_a_step`]) is not asked: it comes back as it is, and its
/// caller takes it for no branch.
///
/// # Preconditions
/// ends[0].t ≤ 0 ≤ ends[1].t, within the domain of `open`.
///
/// # Cost
/// The proof of regularity of the pieces of the part once per piece cut off ([`TracedBranch::first_unproven`]).
fn regular_about_seed(open: &TracedBranch, ends: [End; 2]) -> Option<[End; 2]> {
    let [mut start, mut end] = ends;
    while takes_a_step(start.t, end.t)
        && let Some(at) = open.first_unproven(start.t, end.t)
    {
        let (lo, hi) = open.piece_around(at);
        let side = |t: f64| compare_exact(t, 0.0, "a node of the guide against the seed at exactly 0");
        let singular_at = |t: f64| End {
            singular: Some(open.eval(t)),
            ..End::at(t)
        };
        if side(lo) != Ordering::Less {
            end = singular_at(lo);
        } else if side(hi) != Ordering::Greater {
            start = singular_at(hi);
        } else {
            return None;
        }
    }
    Some([start, end])
}

/// True if a walk about its seed from t0 to t1 takes a step: its ends lie apart by more than the parameter resolution
/// ([`compare_parameters`]). Within it they are one parameter: a walk that takes no step from its seed, or a part
/// about it cut down to no length, whose data would be the whole piece about it ([`TracedBranch::curves`]), no branch.
///
/// # Preconditions
/// t0 ≤ t1 but for the parameter resolution.
///
/// # Cost
/// O(1).
fn takes_a_step(t0: f64, t1: f64) -> bool {
    match compare_parameters(t0, t1) {
        Comparison::Less => true,
        Comparison::Within => false,
        Comparison::Greater => panic!("the ends of a walk lie in their order, got {t0} after {t1}"),
    }
}

/// The branch over [t0, t1] as data: where `closed`, the periodic data of a closed branch over its period
/// ([`TracedBranch::curves`]); otherwise open data bounded at each end by the reason of a surface whose range ends
/// there (`limits`), elsewhere by the end of the data, the branch going on beyond the region, also for a part of a
/// closed branch ([`TracedBranch::open_curves`]); with the tracer for the search that may trace it again. Its deviation
/// is that of its pieces over the range ([`TracedBranch::deviation_over`]), at least the linear resolution like that of
/// a closed form.
///
/// # Preconditions
/// t0 < t1 in the domain of `curve`; `closed` for a closed branch over [0, period], otherwise at most a period long.
///
/// # Errors
/// [`IntersectionError::NotConverged`] at the start of the range where the regularity of the data cannot be proven
/// ([`data_of`]).
fn raw(
    curve: &Arc<TracedBranch>,
    t0: f64,
    t1: f64,
    closed: bool,
    limits: [Option<DomainLimit>; 2],
) -> Result<Raw, IntersectionError> {
    data_of(curve, t0, t1, closed, limits).map_err(|_| IntersectionError::NotConverged(curve.eval(t0)))
}

/// [`raw`], with the failure of the data as the error of the NURBS curves.
///
/// # Errors
/// [`NurbsError::Singular`] at the place where a piece of the range is not proven regular ([`TracedBranch::curves`]).
fn data_of(
    curve: &Arc<TracedBranch>,
    t0: f64,
    t1: f64,
    closed: bool,
    limits: [Option<DomainLimit>; 2],
) -> Result<Raw, NurbsError> {
    let limits_of_data = limits.map(|l| l.unwrap_or(DomainLimit::EndOfData));
    let data = if closed {
        curve.curves(t0, t1, limits_of_data)?
    } else {
        curve.open_curves(t0, t1, limits_of_data)?
    };
    let [a, b] = data.pcurves;
    Ok(Raw {
        curve: Curve::Nurbs(Arc::new(data.curve)),
        pcurve_a: PCurve::Nurbs2(Arc::new(a)),
        pcurve_b: PCurve::Nurbs2(Arc::new(b)),
        t0,
        t1,
        closed,
        contact: Contact::Transversal,
        limits,
        ends: [None, None],
        uncertain: [None, None],
        deviation: floored_tolerance(curve.deviation_over(t0, t1)),
        traced: Some(Arc::clone(curve)),
    })
}

/// A traced branch prepared for the question whether a point lies on it, within the tolerance and the deviation of its
/// pieces, as the projection onto it decides. A branch traced here keeps the chords between the nodes of its guide over
/// its range, each with the parameters of its ends, in a tree of their boxes: a point within `tol + deviation` of the
/// branch between two nodes lies within Δt / 2 + `tol + deviation` of their chord (Δt the length of the guide between
/// them, so every point of it lies within Δt / 2 of a node), and only there is it projected: once per run of
/// neighbouring chords within reach, onto the branch along the run, from the parameter of its foot on the nearest
/// chord. A branch of a closed form is projected onto as a whole, which is cheap.
///
/// # Cost
/// Per chord two points, its parameters and a box; the guide is traced over the range of the branch already.
enum Known {
    /// The branch is projected onto as a whole.
    Whole,
    /// The chords of the guide.
    Chords { chords: Vec<Chord>, tree: BoxTree },
}

/// A chord of the guide of a branch: its ends and their parameters.
struct Chord {
    a: Vec3,
    b: Vec3,
    t: (f64, f64),
}

impl Known {
    /// The branch `raw` prepared for points within `tol` of it.
    fn of(raw: &Raw, tol: f64) -> Known {
        let Some(curve) = &raw.traced else {
            return Known::Whole;
        };
        let mut nodes: Vec<GuideNode> = Vec::new();
        for (direction, beyond) in [(Direction::Ahead, raw.t1), (Direction::Behind, raw.t0)] {
            let past = |t: f64| match direction {
                Direction::Ahead => {
                    compare_exact(t, beyond, "parameters of the guide and ends of a piece on its curve")
                        != Ordering::Less
                }
                Direction::Behind => {
                    compare_exact(t, beyond, "parameters of the guide and ends of a piece on its curve")
                        != Ordering::Greater
                }
            };
            let mut k = 0;
            while let Some(chunk) = curve.guide_chunk(direction, k) {
                nodes.extend_from_slice(chunk.nodes());
                // A chunk that reaches beyond the end of the range in its direction is the last one needed.
                if chunk.nodes().iter().any(|n| past(n.t)) {
                    break;
                }
                k += 1;
            }
        }
        nodes.sort_by(|x, y| compare_exact(x.t, y.t, "parameters of the guide and ends of a piece on its curve"));
        // The same node, read from both directions at the seed.
        nodes.dedup_by(|x, y| {
            compare_exact(x.t, y.t, "parameters of the guide and ends of a piece on its curve") == Ordering::Equal
        });
        let limit = tol + raw.deviation;
        let chords: Vec<Chord> = nodes
            .windows(2)
            .filter(|w| {
                compare_exact(
                    w[1].t,
                    raw.t0,
                    "parameters of the guide and ends of a piece on its curve",
                ) == Ordering::Greater
                    && compare_exact(
                        w[0].t,
                        raw.t1,
                        "parameters of the guide and ends of a piece on its curve",
                    ) == Ordering::Less
            })
            .map(|w| Chord {
                a: w[0].position,
                b: w[1].position,
                t: Range::new(w[0].t, w[1].t).inner_ends(Range::new(raw.t0, raw.t1)),
            })
            .collect();
        if chords.is_empty() {
            return Known::Whole;
        }
        let boxes = chords
            .iter()
            .map(|c| Box3::from_points([c.a, c.b]).expanded(Known::reach(c, limit)))
            .collect();
        Known::Chords {
            tree: BoxTree::new(boxes),
            chords,
        }
    }

    /// How far a point within `limit` of the branch between the ends of `chord` can lie from the chord.
    fn reach(chord: &Chord, limit: f64) -> f64 {
        (chord.t.1 - chord.t.0) / 2.0 + limit
    }

    /// True if `p` lies within `tol` and the deviation of the pieces of the branch `raw`, which this was prepared for,
    /// at a foot whose parameter on the branch `at` accepts (the places of the start there, see
    /// [`Search::at_places`]).
    ///
    /// # Cost
    /// A query of the tree and a projection onto the branch along each run of chords near `p`, usually one; `at` per
    /// foot within reach.
    fn holds(&self, raw: &Raw, p: Vec3, tol: f64, at: impl Fn(f64) -> bool) -> bool {
        let limit = tol + raw.deviation;
        match self {
            Known::Whole => foot_on_raw(raw, p, tol).is_some_and(at),
            Known::Chords { chords, tree } => {
                // The chords within reach, in runs of neighbours: one projection per run, onto the branch along all
                // of it, from the foot on its nearest chord.
                let near: Vec<(usize, f64)> = tree
                    .query(&Box3::from_point(p))
                    .into_iter()
                    .map(|i| (i, p.dist_to_segment(chords[i].a, chords[i].b)))
                    .filter(|&(i, d)| {
                        compare_exact(
                            d,
                            Known::reach(&chords[i], limit),
                            "a distance against the reach of a chord, a bound that holds every point within the \
                             tolerance of the branch: one at it is projected",
                        ) != Ordering::Greater
                    })
                    .collect();
                near.chunk_by(|x, y| y.0 == x.0 + 1).any(|run| {
                    let (nearest, _) = run.iter().fold(run[0], |m, &x| {
                        match compare_exact(
                            x.1,
                            m.1,
                            "distances to chords, the nearest of which; on a tie the first",
                        ) {
                            Ordering::Less => x,
                            Ordering::Equal | Ordering::Greater => m,
                        }
                    });
                    let c = &chords[nearest];
                    let share = p.segment_parameter(c.a, c.b);
                    // Clamped to the chord: at a share of 1 the rounding of the interpolation can step past its end.
                    let start = clamp_exact(
                        c.t.0 + (c.t.1 - c.t.0) * share,
                        c.t.0,
                        c.t.1,
                        "a parameter clamped to its chord, whose ends are the bounds",
                    );
                    let (lo, hi) = (chords[run[0].0].t.0, chords[run[run.len() - 1].0].t.1);
                    // A distance, not negative: within the tolerance and the deviation it lies on the branch.
                    let (t, distance) = project_from(&raw.curve, p, lo, hi, start);
                    classify(distance, limit) == Comparison::Within && at(t)
                })
            }
        }
    }
}

/// The range on `surface` over which the distance from it is measured about the range `uv` of a search, `reach` around
/// it, to tell how the surface goes on beyond a rim: cut to the domain. A blend surface keeps its range, whose domain
/// costs its fits.
fn around(surface: &Surface, uv: Box2, reach: f64) -> Box2 {
    if matches!(surface, Surface::Blend(_)) {
        uv
    } else {
        surface.principal_region(uv.expanded(reach))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

    use std::sync::Arc;

    use pm_geometry::{Cylinder, ExtrusionSurface, Frame, KnotVector, NurbsCurve, NurbsSurface, Plane, Sphere, Torus};
    use pm_numerics::{Box3, UpperBound};
    use pm_numerics::{acos, asin, atan2, cbrt, sin_cos};

    use super::*;
    use crate::surface_test_support::{TOL, frame, on_both, region};
    use crate::{BranchEnds, GeometricAlgorithmsSurface, IntersectionBranch, SurfaceIntersection};

    #[test]
    fn the_step_before_the_end_of_a_curve_is_cut_at_that_end_and_empty_where_the_curve_ends_before_it() {
        // Ahead the curve ends at its largest parameter, behind at its smallest.
        assert_eq!(step_before_end(Direction::Ahead, (0.0, 5e5), 0.03), Some((0.0, 0.03)));
        assert_eq!(step_before_end(Direction::Ahead, (2.0, 3.0), 10.0), Some((2.0, 3.0)));
        assert_eq!(step_before_end(Direction::Ahead, (2.0, 3.0), 2.0), None);
        assert_eq!(step_before_end(Direction::Ahead, (2.0, 3.0), 1.0), None);
        assert_eq!(
            step_before_end(Direction::Behind, (-5e5, 0.0), -0.03),
            Some((-0.03, 0.0))
        );
        assert_eq!(
            step_before_end(Direction::Behind, (-3.0, -2.0), -10.0),
            Some((-3.0, -2.0))
        );
        assert_eq!(step_before_end(Direction::Behind, (-3.0, -2.0), -2.0), None);
        assert_eq!(step_before_end(Direction::Behind, (-3.0, -2.0), -1.0), None);
    }

    /// [`traced`] by the general way of the search for start points also where a side has a signed distance: the
    /// general case against which the implicit way is tested.
    fn traced_generally(
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<Geometry, IntersectionError> {
        let Some(mut search) = Search::new(a, b, region, hints, tol) else {
            return Ok(Geometry::default());
        };
        search.set_way(Way::General);
        search.traced(hints)
    }

    /// A torus (R = 3, r = 1) about z and a cylinder of radius 2 about the parallel axis through (2, 0, 0): the
    /// cylinder touches the outside of the tube at (4, 0, 0), where their intersection, a figure eight, crosses itself.
    fn figure_eight() -> (Surface, Surface, SearchRegion) {
        figure_eight_with_gap(0.0)
    }

    /// [`figure_eight`] with the radius of the cylinder `gap` larger: for a gap within the tolerance the surfaces miss
    /// each other at (4, 0, 0) by it, and their intersection near it is a hyperbola.
    fn figure_eight_with_gap(gap: f64) -> (Surface, Surface, SearchRegion) {
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(2.0, 0.0, 0.0), Vec3::Z), 2.0 + gap));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -3.0), Vec2::new(TAU, 3.0)),
            uv_b: Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI)),
            space: Box3::new(Vec3::new(-5.0, -5.0, -2.0), Vec3::new(5.0, 5.0, 2.0)),
        };
        (cylinder, torus, region)
    }

    #[test]
    fn the_candidates_about_an_isolated_touch_are_one_point_where_the_surfaces_are_nearest() {
        // A torus (R = 5, r = 1) about z over a patch about its outer equator and the plane x = 6, which touches it at
        // (6, 0, 0): the suspicious leaves about the touch give candidates farther apart than the tolerance, some along
        // the equator beyond w₂ = √(2 · tol / 1) (1 the curvature of the tube against the flat plane). Both ways
        // report one point `Touching` there, the candidate where the surfaces are nearest, within w₂ of the touch.
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 5.0, 1.0));
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(6.0, 0.0, 0.0), Vec3::X)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5)),
            uv_b: Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0)),
            space: Box3::new(Vec3::new(5.5, -2.0, -2.0), Vec3::new(6.5, 2.0, 2.0)),
        };
        let touch = Vec3::new(6.0, 0.0, 0.0);
        let implicit = traced(&torus, &plane, &region, &Hints::default(), TOL).expect("a touch");
        let general = traced_generally(&torus, &plane, &region, &Hints::default(), TOL).expect("a touch");
        for x in [implicit, general] {
            assert!(x.branches.is_empty());
            assert_eq!(x.points.len(), 1, "{:?}", x.points);
            assert_eq!(x.points[0].kind, PointKind::Touching);
            assert!(x.points[0].position.dist(touch) <= sqrt(2.0 * TOL), "{:?}", x.points[0]);
        }
        // The zone reaches w₁ = √(2 · tol · 6) ≈ 0.011 along the equator, whose curvature is 1/6, and w₂ ≈ 0.0045
        // along the tube.
        let search = Search::new(&torus, &plane, &region, &Hints::default(), TOL).expect("a search");
        let at = GuidePoint {
            position: touch,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
        };
        let zone = search.zone_of_touch(&at, search.reaches(&at).0);
        assert!(zone.holds(Vec3::new(6.0, 0.006, 0.0)));
        assert!(zone.holds(Vec3::new(6.0, 0.0, 0.004)));
        assert!(!zone.holds(Vec3::new(6.0, 0.0, 0.006)));
        assert!(!zone.holds(Vec3::new(6.0, 0.012, 0.0)));
        // Along the normal the tangent plane sees no offset: beyond w₁ all the same.
        assert!(!zone.holds(Vec3::new(7.0, 0.0, 0.0)));
    }

    #[test]
    fn surfaces_touching_in_a_region_below_the_minimum_size_meet_in_no_branch() {
        // A plane parallel to the axis of a torus (R = 74.6, r = 20) touches its outer equator at (94.6, 0, 0), where
        // they stay within the tolerance over a few hundredths of a millimetre. Over the box of that point grown by
        // the tolerance, as the boxes of two faces meeting at a corner give it, nothing is to be found but the point,
        // which the caller has; over a wide region the same surfaces touch there, in points without a branch.
        let (major, minor) = (74.6, 20.0);
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let touch = Vec3::new(major + minor, 0.0, 0.0);
        let plane = Surface::Plane(Plane::new(frame(touch, Vec3::X)));
        let region = |half: f64| SearchRegion {
            uv_a: Box2::new(Vec2::new(-PI, -PI), Vec2::new(PI, PI)),
            uv_b: Box2::new(Vec2::new(-half, -half), Vec2::new(half, half)),
            space: Box3::new(touch - Vec3::new(half, half, half), touch + Vec3::new(half, half, half)),
        };
        let at_corner = Hints {
            through: vec![touch],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = torus
            .intersect(&plane, &region(TOL), &at_corner, TOL)
            .expect("no search below the minimum size");
        assert!(x.branches.is_empty(), "{:?}", x.branches);
        assert_eq!(x.points.len(), 1);
        assert_eq!((x.points[0].kind, x.points[0].hint), (PointKind::Touching, Some(0)));
        let wide = torus
            .intersect(&plane, &region(1.0), &Hints::default(), TOL)
            .expect("an isolated touch");
        assert!(wide.branches.is_empty(), "{:?}", wide.branches);
        // Within the zone of the touch, √(2 · tol · 94.6) ≈ 0.044 along the equator.
        let zone = sqrt(2.0 * TOL * (major + minor));
        assert!(!wide.points.is_empty());
        for p in &wide.points {
            assert_eq!(p.kind, PointKind::Touching);
            assert!(p.position.dist(touch) <= zone, "{p:?}");
        }
    }

    #[test]
    fn a_branch_ends_where_it_leaves_the_range_between_two_nodes_of_its_guide() {
        // A plane parallel to the axis of a torus (R = 26.37, r = 18) cuts the circle on top of the tube at x = ±7.83;
        // between these points the section dips beyond the top (v > π/2) by up to 0.07 in v, within one step of the
        // guide, which follows the turn of the tangent in space. Over the outer upper quarter of the tube (v up to
        // π/2) the intersection is the two arcs from those points down to the equator, each once.
        let (major, minor, gap) = (26.37, 18.0, 25.18);
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, -gap, 0.0), Vec3::Y)));
        let crossing = sqrt(major * major - gap * gap);
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(PI, 0.0), Vec2::new(TAU, PI / 2.0)),
            uv_b: Box2::new(Vec2::new(-60.0, -60.0), Vec2::new(60.0, 60.0)),
            space: Box3::new(Vec3::new(-50.0, -30.0, -1.0), Vec3::new(50.0, -20.0, 20.0)),
        };
        let hints = Hints {
            through: vec![Vec3::new(-crossing, -gap, minor), Vec3::new(crossing, -gap, minor)],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = torus.intersect(&plane, &region, &hints, TOL).expect("traced");
        on_both(&torus, &plane, &x);
        assert_eq!(x.branches.len(), 2, "{:?}", x.branches);
        for b in &x.branches {
            for k in 0..=16 {
                let t = b.t0 + (b.t1 - b.t0) * k as f64 / 16.0;
                let v = b.pcurve_a.eval(t).y;
                assert!(v <= PI / 2.0 + TOL, "within the range of v, got {v} at {t}");
            }
            let heights = [b.curve.eval(b.t0).z, b.curve.eval(b.t1).z];
            assert!(
                heights.iter().any(|&z| (z - minor).abs() <= TOL),
                "from the top: {heights:?}"
            );
            assert!(heights.iter().any(|&z| z.abs() <= TOL), "to the equator: {heights:?}");
        }
    }

    #[test]
    fn a_branch_that_leaves_a_range_along_a_rim_ends_at_the_hint_on_the_rim() {
        // A spindle torus (the round of an arc edge) and a cylinder of radius 82 whose rim, a generator along y,
        // touches the torus where its range ends at the meridian y = −33.79 (the blend there continues as a cylinder
        // the generator lies on): their intersection runs along the rim within the tolerance over 0.04 mm. The event
        // of the rim against the torus is the first hint, the second the end of the branch on a plane of the cut.
        // From the second, the branch reaches the rim of the cylinder 1.25·10⁻⁴ from the first by the corrector:
        // it ends at the first instead, and no second branch starts there.
        let torus = Surface::Torus(Torus::new(
            Frame::from_axes(
                Vec3::new(30.999999999999996, -33.789669954351666, 16.67350155462033),
                Vec3::new(0.0, -0.35657264768146535, 0.9342675992056183),
                Vec3::new(0.0, 0.9342675992056183, 0.35657264768146535),
                Vec3::new(-1.0, -0.0, 0.0),
            ),
            11.000000000000014,
            18.0,
        ));
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::from_axes(
                Vec3::new(117.29151276667874, 67.9508390880766, 7.695809246393786),
                Vec3::new(-0.9110657164877762, 0.0, 0.41226115538650365),
                Vec3::new(-0.41226115538650365, 0.0, -0.9110657164877762),
                Vec3::new(0.0, -1.0, 0.0),
            ),
            82.14621237674321,
        ));
        let region = SearchRegion {
            uv_a: Box2::new(
                Vec2::new(5.649533274380793, -FRAC_PI_2),
                Vec2::new(6.647782129560237, 0.0),
            ),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(0.8370658694171179, 114.0)),
            space: Box3::new(
                Vec3::new(35.14528038993553, -46.04918091192339, 22.63300671138379),
                Vec3::new(42.45093493090415, -33.78964995435167, 41.56152167145505),
            ),
        };
        let hints = Hints {
            through: vec![
                Vec3::new(42.45091493090415, -33.789669954351666, 41.56150167145505),
                Vec3::new(41.43587357133315, -46.049160911923394, 39.22234109039064),
            ],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let tol = 2.0 * TOL;
        let x = torus.intersect(&cylinder, &region, &hints, tol).expect("traced");
        on_both(&torus, &cylinder, &x);
        assert_eq!(x.branches.len(), 1, "{:?}", x.branches);
        let BranchEnds::Open(s, e) = x.branches[0].ends else {
            panic!("an open branch");
        };
        let mut hints: Vec<Option<usize>> = vec![x.points[s].hint, x.points[e].hint];
        hints.sort();
        assert_eq!(hints, [Some(0), Some(1)], "from hint to hint: {:?}", x.points);
    }

    #[test]
    fn two_branches_that_cross_end_at_the_crossing_with_zones_of_touch() {
        let (cylinder, torus, region) = figure_eight();
        let x = cylinder
            .intersect(&torus, &region, &Hints::default(), TOL)
            .expect("the crossing is resolved");
        on_both(&cylinder, &torus, &x);
        let junctions: Vec<usize> = (0..x.points.len())
            .filter(|&i| x.points[i].kind == PointKind::Junction)
            .collect();
        assert_eq!(junctions.len(), 1, "{:?}", x.points);
        let j = junctions[0];
        // The surfaces lie within the tolerance over the zone s₀ = √(tol / c) around the crossing (c = 5 here, the rate
        // at which their normals turn apart along a branch): the junction lies there, on both within the tolerance.
        let zone = sqrt(TOL / 5.0);
        let p = &x.points[j];
        assert!(p.position.dist(Vec3::new(4.0, 0.0, 0.0)) <= zone, "{:?}", p.position);
        assert!(torus.eval(p.uv_b.x, p.uv_b.y).dist(cylinder.eval(p.uv_a.x, p.uv_a.y)) <= TOL);
        let ends: usize = x
            .branches
            .iter()
            .map(|b| match b.ends {
                BranchEnds::Open(s, e) => usize::from(s == j) + usize::from(e == j),
                BranchEnds::Closed => 0,
            })
            .sum();
        assert_eq!(ends, 4, "four half branches end at the crossing: {:?}", x.branches);
        for b in &x.branches {
            assert!(matches!(b.curve, Curve::Nurbs(_)), "traced");
            assert!(
                b.deviation <= TOL,
                "within the tolerance also in the zone: {}",
                b.deviation
            );
        }
    }

    #[test]
    fn surfaces_that_miss_each_other_at_a_crossing_within_the_tolerance_cross_there() {
        // The cylinder of the figure eight a tenth of the tolerance wider or narrower: the arms of the hyperbola pass
        // the crossing at the distance of its vertex, within its reach. The same as the exact crossing (the special
        // case): one junction there, four half branches end at it, every branch on both surfaces.
        let gap = TOL / 10.0;
        for g in [-gap, 0.0, gap] {
            let (cylinder, torus, region) = figure_eight_with_gap(g);
            let x = cylinder
                .intersect(&torus, &region, &Hints::default(), TOL)
                .expect("the crossing is resolved");
            on_both(&cylinder, &torus, &x);
            let junctions: Vec<usize> = (0..x.points.len())
                .filter(|&i| x.points[i].kind == PointKind::Junction)
                .collect();
            assert_eq!(junctions.len(), 1, "{g}: {:?}", x.points);
            let j = junctions[0];
            let zone = sqrt(TOL / 5.0);
            assert!(x.points[j].position.dist(Vec3::new(4.0, 0.0, 0.0)) <= zone, "{g}");
            let ends: usize = x
                .branches
                .iter()
                .map(|b| match b.ends {
                    BranchEnds::Open(s, e) => usize::from(s == j) + usize::from(e == j),
                    BranchEnds::Closed => 0,
                })
                .sum();
            assert_eq!(ends, 4, "{g}: four half branches end at the crossing: {:?}", x.branches);
            for b in &x.branches {
                assert!(b.deviation <= TOL, "{g}: {}", b.deviation);
            }
        }
    }

    #[test]
    fn a_branch_traced_into_a_crossing_beside_the_hints_ends_at_it_on_both_surfaces() {
        // The round of a convex edge, a torus (R = 37, r = 2) about the axis through (40, −72) parallel to z over the
        // inner upper quarter of its tube, and the plane x = 5, which touches the inner equator at (5, −72, 3): their
        // intersection crosses itself there. With the points of the hints on it at both sides of the crossing, the
        // guide from (5, −73.23, 3.29) ran into the crossing, and the exact point between two of its nodes was pulled
        // onto the arm that leaves it; before, the pieces ended at a node beyond the crossing on the other arm, and
        // the branch ended 0.013 off the plane. Every branch lies on both surfaces, on the exact section of the plane
        // (ρ − 37)² + (z − 3)² = 4 with ρ the distance from the axis, and the branches chain the hints with the
        // crossing, the same with and without the crossing given as touching.
        let axis = Vec3::new(40.0, -72.0, 3.0);
        let (major, minor) = (37.0, 2.0);
        let torus = Surface::Torus(Torus::new(frame(axis, Vec3::Z), major, minor));
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(5.0, 0.0, 0.0), Vec3::X)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(PI - 0.2, FRAC_PI_2), Vec2::new(PI + 0.4, PI)),
            uv_b: Box2::new(Vec2::new(-130.0, -130.0), Vec2::new(130.0, 130.0)),
            space: Box3::new(Vec3::new(4.0, -112.0, 0.0), Vec3::new(6.0, -60.0, 6.0)),
        };
        let crossing = Vec3::new(5.0, -72.0, 3.0);
        // The points of the section at y = −73.23 and y = −67.98, each side of the crossing.
        let section = |y: f64| {
            let off = sqrt(35.0 * 35.0 + (y + 72.0) * (y + 72.0)) - major;
            Vec3::new(5.0, y, 3.0 + sqrt(minor * minor - off * off))
        };
        let through = vec![section(-73.229986), crossing, section(-67.980287)];
        for touching in [vec![1], Vec::new()] {
            let hints = Hints {
                through: through.clone(),
                known: Vec::new(),
                touching: touching.clone(),
                ..Hints::default()
            };
            let x = torus.intersect(&plane, &region, &hints, TOL).expect("traced");
            on_both(&torus, &plane, &x);
            for b in &x.branches {
                assert!(b.deviation <= TOL, "{touching:?}: {b:?}");
                for k in 0..=16 {
                    let p = b.curve.eval(b.t0 + (b.t1 - b.t0) * k as f64 / 16.0);
                    let rho = (p.xy() - axis.xy()).length();
                    let off = Vec2::new(rho - major, p.z - axis.z).length() - minor;
                    assert!(
                        (p.x - 5.0).abs() <= TOL && off.abs() <= TOL,
                        "{touching:?}: {p:?} off the section"
                    );
                }
            }
            // From the rim at y = −84 over the hints to the rim at y = −64.9, divided at each hint.
            assert_eq!(x.branches.len(), 4, "{touching:?}: {:?}", x.branches);
            for (i, hint) in through.iter().enumerate() {
                let ends: usize = x
                    .branches
                    .iter()
                    .map(|b| {
                        usize::from(b.curve.eval(b.t0).dist(*hint) <= TOL)
                            + usize::from(b.curve.eval(b.t1).dist(*hint) <= TOL)
                    })
                    .sum();
                assert_eq!(ends, 2, "{touching:?}: two branches end at hint {i}: {:?}", x.branches);
            }
        }
    }

    #[test]
    fn the_half_branches_of_a_crossing_on_the_rim_of_a_range_end_at_it() {
        // The figure eight with the range of the cylinder ending at the height of its crossing, from above and from
        // below: two of the four half branches lie in the region, each from the rim of the ranges into the crossing.
        // The same for the surfaces that touch there exactly (the special case) and for those that miss each other
        // within the tolerance, where the arms of the hyperbola stop short of the crossing: every branch ends at the
        // junction, and its curve ends at the point of the junction. Before, with a gap of a fifth to a third of the
        // tolerance, a branch was recorded at the junction with its end 1.2·10⁻³ to 5.4·10⁻³ away.
        for g in [-TOL / 3.0, -TOL / 5.0, 0.0, TOL / 5.0, TOL / 4.0, TOL / 3.0] {
            for above in [true, false] {
                let (cylinder, torus, mut region) = figure_eight_with_gap(g);
                if above {
                    region.uv_a.min.y = 0.0;
                } else {
                    region.uv_a.max.y = 0.0;
                }
                let x = cylinder
                    .intersect(&torus, &region, &Hints::default(), TOL)
                    .expect("the crossing is resolved");
                on_both(&cylinder, &torus, &x);
                assert!(x.uncertain.is_empty(), "{g}, {above}: {:?}", x.uncertain);
                let junctions: Vec<usize> = (0..x.points.len())
                    .filter(|&i| x.points[i].kind == PointKind::Junction)
                    .collect();
                assert_eq!(junctions.len(), 1, "{g}, {above}: {:?}", x.points);
                let j = junctions[0];
                assert!(
                    x.points[j].position.dist(Vec3::new(4.0, 0.0, 0.0)) <= sqrt(TOL / 5.0),
                    "{g}, {above}"
                );
                assert_eq!(x.branches.len(), 2, "{g}, {above}: {:?}", x.branches);
                for b in &x.branches {
                    let BranchEnds::Open(start, end) = b.ends else {
                        panic!("{g}, {above}: a half branch is open");
                    };
                    assert!(start == j || end == j, "{g}, {above}: it ends at the junction");
                    for (t, k) in [(b.t0, start), (b.t1, end)] {
                        let off = b.curve.eval(t).dist(x.points[k].position);
                        assert!(off <= TOL, "{g}, {above}: an end lies {off} from its point");
                    }
                }
            }
        }
    }

    #[test]
    fn branches_that_leave_a_range_beside_a_crossing_within_the_tolerance_end_in_it() {
        // The surfaces miss each other at the crossing by far less than the tolerance, and the range ends beside it:
        // both arms of the hyperbola pass the crossing and leave the range within the tolerance of it. They end in it,
        // and nothing there is undecided.
        for g in [-TOL / 1e3, -TOL / 1e4, TOL / 1e4, TOL / 1e3] {
            for rim in [-TOL / 2.0, 0.0, TOL / 2.0] {
                let (cylinder, torus, mut region) = figure_eight_with_gap(g);
                region.uv_a.min.y = rim;
                let x = cylinder
                    .intersect(&torus, &region, &Hints::default(), TOL)
                    .expect("the crossing is resolved");
                on_both(&cylinder, &torus, &x);
                assert!(x.uncertain.is_empty(), "{g}, {rim}: {:?}", x.uncertain);
                assert_eq!(x.branches.len(), 2, "{g}, {rim}: {:?}", x.branches);
                let at_crossing = |k: usize| {
                    x.points[k].kind == PointKind::Junction
                        && x.points[k].position.dist(Vec3::new(4.0, 0.0, 0.0)) <= sqrt(TOL / 5.0)
                };
                for b in &x.branches {
                    let BranchEnds::Open(start, end) = b.ends else {
                        panic!("{g}, {rim}: a half branch is open");
                    };
                    assert!(at_crossing(start) || at_crossing(end), "{g}, {rim}: {:?}", x.points);
                }
            }
        }
    }

    /// The point of the figure eight on its branch through (4, 0, 0) at y = `y` (z > 0): exactly on both surfaces.
    fn on_the_figure_eight(y: f64) -> Vec3 {
        let x = 2.0 + sqrt(4.0 - y * y);
        let off = sqrt(x * x + y * y) - 3.0;
        Vec3::new(x, y, sqrt(1.0 - off * off))
    }

    #[test]
    fn the_points_of_the_hints_have_the_feet_of_a_projection_over_the_ranges_asked_whether_or_not_the_search_cut_them()
    {
        // The feet the search finds at its start are the projections the intersection would make: over the ranges
        // asked, the same where the search keeps them, and projected anew where it cut a range to one period.
        let (cylinder, torus, region) = figure_eight();
        let wider = SearchRegion {
            uv_b: Box2::new(Vec2::new(0.0, -PI), Vec2::new(1.5 * TAU, PI)),
            ..region
        };
        let hints = Hints {
            through: vec![
                on_the_figure_eight(1.0),
                on_the_figure_eight(-1.5),
                Vec3::new(4.0, 0.0, 0.0),
            ],
            ..Hints::default()
        };
        for region in [region, wider] {
            let x = cylinder.intersect(&torus, &region, &hints, TOL).expect("decided");
            for (i, &p) in hints.through.iter().enumerate() {
                let point = x
                    .points
                    .iter()
                    .find(|q| q.hint == Some(i))
                    .expect("a point of the hints");
                assert_eq!(point.uv_a, surface_distance::project(&cylinder, p, region.uv_a).0);
                assert_eq!(point.uv_b, surface_distance::project(&torus, p, region.uv_b).0);
            }
        }
    }

    /// The point `Junction` of `x` at which four ends of branches meet, if there is one.
    fn junction_of_four(x: &SurfaceIntersection) -> Option<usize> {
        (0..x.points.len()).find(|&j| {
            let ends: usize = x
                .branches
                .iter()
                .map(|b| match b.ends {
                    BranchEnds::Open(s, e) => usize::from(s == j) + usize::from(e == j),
                    BranchEnds::Closed => 0,
                })
                .sum();
            x.points[j].kind == PointKind::Junction && ends == 4
        })
    }

    /// The graph z = `c` · y³ and a cylinder of radius 1 along the y axis whose lowest line lies `gap` above the
    /// ground, with the region over |x| ≤ `x` < 0.98, |y| ≤ `y`. They cut in 1 + `gap` − √(1 − x²) = `c` · y³: without
    /// a gap in the two arms of a cusp whose point is the origin, with one in a curve that turns round on x = 0 at y =
    /// ∛(`gap` / `c`). The least gap across the y axis is `gap` − `c` · y³: that of a circular blend beyond the contact
    /// curve of a curvature-continuous one on their common support.
    fn cut_of_a_cubic_graph(c: f64, gap: f64, (x, y): (f64, f64)) -> (Surface, Surface, SearchRegion) {
        let (across, along) = (vec![-x, 0.0, x], vec![-y, 0.0, y]);
        let (rising, _) = NurbsSurface::fit(across, along, [false; 2], |x, y| Ok(Vec3::new(x, y, c * y * y * y)))
            .expect("a smooth graph");
        let axis = Frame::new(Vec3::new(0.0, 0.0, 1.0 + gap), Vec3::Y, -Vec3::Z).expect("not parallel");
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-x, -y), Vec2::new(x, y)),
            uv_b: Box2::new(Vec2::new(-1.4, -y), Vec2::new(1.4, y)),
            space: Box3::new(Vec3::new(-x, -y, -1.0), Vec3::new(x, y, 1.0)),
        };
        (
            Surface::Nurbs(Arc::new(rising)),
            Surface::Cylinder(Cylinder::new(axis, 1.0)),
            region,
        )
    }

    /// Half the width in x of the cut of [`cut_of_a_cubic_graph`] without a gap at the height `height`.
    fn half_width_at(height: f64) -> f64 {
        sqrt(height * (2.0 - height))
    }

    /// Asserts that the cut `x` of [`cut_of_a_cubic_graph`] is the two arms of the cusp, each from the origin, the
    /// first point of the hints, to the rim y = `rim`, where it has the height `height`.
    fn two_arms_of_a_cusp(x: &SurfaceIntersection, rim: f64, height: f64) {
        assert_eq!(x.branches.len(), 2, "the two arms: {:?}", x.points);
        for arm in &x.branches {
            let BranchEnds::Open(s, e) = arm.ends else {
                panic!("an arm ends in the point of the cusp");
            };
            let ends = [(s, arm.t0), (e, arm.t1)];
            let Some(&(_, t)) = ends.iter().find(|(k, _)| x.points[*k].hint == Some(0)) else {
                panic!("an arm ends in the point of the hints: {:?}", x.points);
            };
            assert!(arm.curve.eval(t).coincides(Vec3::ZERO, TOL), "{:?}", arm.curve.eval(t));
            let far = ends.iter().find(|(k, _)| x.points[*k].hint != Some(0)).expect("an end");
            let p = arm.curve.eval(far.1);
            assert!(
                (p.y - rim).abs() < TOL && (p.x.abs() - half_width_at(height)).abs() < TOL,
                "{p:?}"
            );
        }
        // The point of the cusp is one: no other beside it.
        let beside = x.points.iter().filter(|p| p.position.length() < 0.1).count();
        assert_eq!(beside, 1, "{:?}", x.points);
    }

    #[test]
    fn a_cut_whose_gap_leaves_zero_to_the_third_order_turns_round_in_the_point_of_the_hints() {
        // The least gap is zero to 10⁻⁸ over 5 thousandths on either side of the origin.
        const C: f64 = 0.05;
        let (rising, round, region) = cut_of_a_cubic_graph(C, 0.0, (0.97, 2.0));
        let hints = Hints {
            through: vec![Vec3::ZERO],
            ..Hints::default()
        };
        for x in [
            rising.intersect(&round, &region, &hints, TOL).expect("resolved"),
            rising
                .intersect_through(&round, &region, &hints, TOL)
                .expect("resolved"),
        ] {
            on_both(&rising, &round, &x);
            two_arms_of_a_cusp(&x, 2.0, 8.0 * C);
        }
    }

    #[test]
    fn arms_traced_from_afar_end_in_the_turn_of_a_crest_like_those_traced_from_beside_it() {
        // The cut is wide where the crest looks for the branches beside it, in the middle of the stretch below the
        // band: beyond what it explains there. Each arm is traced from its other end, a point of the hints, as the cut
        // of two blends is from its other corner.
        const C: f64 = 0.4;
        let (rising, round, region) = cut_of_a_cubic_graph(C, 0.0, (0.97, 1.2));
        let height = C * 1.2 * 1.2 * 1.2;
        let far = |x: f64| Vec3::new(x, 1.2, height);
        let hints = Hints {
            through: vec![Vec3::ZERO, far(half_width_at(height)), far(-half_width_at(height))],
            ..Hints::default()
        };
        for x in [
            rising.intersect(&round, &region, &hints, TOL).expect("resolved"),
            rising
                .intersect_through(&round, &region, &hints, TOL)
                .expect("resolved"),
        ] {
            on_both(&rising, &round, &x);
            two_arms_of_a_cusp(&x, 1.2, height);
        }
    }

    #[test]
    fn the_arms_of_a_cusp_run_into_the_turn_on_their_side_of_the_crest() {
        // The cut of many graphs, as far from the origin as a part reaches: there a coordinate rounds to 4·10⁻¹⁵. The
        // guide of every arm stops at another distance before the turn. Where that is some hundred thousandths, the
        // surfaces are parallel up to the rounding, and the tangent and the curvature of the last node are noise. Led
        // into the turn with them, an arm would run across the crest, on which the two arms meet only in the turn.
        const GRAPHS: u32 = 100;
        const FLATTEST: f64 = 0.05;
        const STEEPEST: f64 = 0.4;
        const RIM: f64 = 1.2;
        // The last stretch before the turn, longer than the last piece of such a guide, and the places looked at.
        const STRETCH: f64 = 1e-3;
        const PLACES: u32 = 400;
        let turn = Vec3::new(13.4, 10.0, 24.5);
        let place = pm_numerics::Transform::from_translation(turn);
        for k in 0..GRAPHS {
            let c = FLATTEST + (STEEPEST - FLATTEST) * f64::from(k) / f64::from(GRAPHS);
            let (rising, round, mut region) = cut_of_a_cubic_graph(c, 0.0, (0.97, RIM));
            let (rising, round) = (rising.transformed(&place), round.transformed(&place));
            region.space = Box3::new(region.space.min + turn, region.space.max + turn);
            let height = c * RIM * RIM * RIM;
            let far = |x: f64| turn + Vec3::new(x, RIM, height);
            let hints = Hints {
                through: vec![turn, far(half_width_at(height)), far(-half_width_at(height))],
                ..Hints::default()
            };
            let x = rising.intersect(&round, &region, &hints, TOL).expect("resolved");
            assert_eq!(x.branches.len(), 2, "the two arms for c = {c}: {:?}", x.points);
            for arm in &x.branches {
                let (from, to) = if arm.curve.eval(arm.t0).coincides(turn, TOL) {
                    (arm.t0, arm.t1)
                } else {
                    (arm.t1, arm.t0)
                };
                let side = (arm.curve.eval(to).x - turn.x).signum();
                for i in 0..=PLACES {
                    let way = STRETCH * f64::from(i) / f64::from(PLACES);
                    let beside = (arm.curve.eval(from + way * (to - from).signum()).x - turn.x) * side;
                    assert!(
                        beside > -LINEAR_RESOLUTION,
                        "c = {c}: {beside} beyond the crest, {way} before the turn"
                    );
                }
            }
        }
    }

    #[test]
    fn both_arms_of_a_turn_are_found_where_the_range_ends_close_beside_the_crest() {
        // The range of the graph ends 0.003 beside the crest on one side, as the band of a round is searched a little
        // beyond its contact curve: the short arm leaves it within the zone of the turn. The long one leaves it on the
        // other side before the middle of the stretch below the band, y = 3, where the crest looks for the branches
        // beside it. Both run through the point of the hints; a second one at the far end of the long arm adds none.
        const C: f64 = 0.2;
        const BEYOND: f64 = 0.003;
        const END: f64 = 1.15;
        let (rising, round, whole) = cut_of_a_cubic_graph(C, 0.0, (0.97, 6.0));
        let height = C * END * END * END;
        let wide = half_width_at(height);
        for (range, far, near) in [((-BEYOND, wide), wide, -BEYOND), ((-wide, BEYOND), -wide, BEYOND)] {
            let mut region = whole;
            (region.uv_a.min.x, region.uv_a.max.x) = range;
            let far = Vec3::new(far, END, height);
            for through in [vec![Vec3::ZERO], vec![Vec3::ZERO, far]] {
                let hints = Hints {
                    through,
                    ..Hints::default()
                };
                for x in [
                    rising.intersect(&round, &region, &hints, TOL).expect("resolved"),
                    rising
                        .intersect_through(&round, &region, &hints, TOL)
                        .expect("resolved"),
                ] {
                    on_both(&rising, &round, &x);
                    // The other end of the arm that has one end in the turn.
                    let outer: Vec<Vec3> = x
                        .branches
                        .iter()
                        .map(|arm| {
                            let [p, q] = [arm.t0, arm.t1].map(|t| arm.curve.eval(t));
                            if p.coincides(Vec3::ZERO, TOL) { q } else { p }
                        })
                        .collect();
                    assert_eq!(
                        outer.len(),
                        2,
                        "the two arms, {range:?}, {:?}: {outer:?}",
                        hints.through
                    );
                    assert!(outer.iter().any(|p| p.coincides(far, TOL)), "the long arm: {outer:?}");
                    assert!(
                        outer.iter().any(|p| (p.x - near).abs() < TOL),
                        "the short arm: {outer:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_guide_that_passes_a_turn_within_the_tolerance_of_a_point_of_the_hints_runs_on() {
        // The surfaces miss each other at the point of the hints by half the tolerance, and it lies in the zone of the
        // turn. The graph is so steep there that the guide runs round the turn, 2.2 thousandths from the point: the
        // sine of the angle between the surfaces is 0.007 in the turn, where they would count as touching up to 0.003.
        const C: f64 = 500.0;
        const GAP: f64 = TOL / 2.0;
        const RIM: f64 = 0.08;
        let (rising, round, region) = cut_of_a_cubic_graph(C, GAP, (0.7, RIM));
        let hints = Hints {
            through: vec![Vec3::ZERO],
            ..Hints::default()
        };
        let x = rising.intersect(&round, &region, &hints, TOL).expect("resolved");
        on_both(&rising, &round, &x);
        assert_eq!(x.branches.len(), 1, "one curve round the turn: {:?}", x.points);
        let cut = &x.branches[0];
        let ends = [cut.t0, cut.t1].map(|t| cut.curve.eval(t));
        assert!(
            ends.iter().all(|p| (p.y - RIM).abs() < TOL) && ends[0].x * ends[1].x < 0.0,
            "from rim to rim: {ends:?}"
        );
        let turn = cbrt(GAP / C);
        let nearest = lowest_along(cut);
        assert!((nearest - turn).abs() < turn / 100.0, "{nearest} against {turn}");
    }

    #[test]
    fn a_cut_that_turns_round_beyond_the_tolerance_of_a_point_of_the_hints_is_not_led_into_it() {
        // The surfaces miss each other at the point of the hints by twice the tolerance. The cut turns round 0.07 from
        // it, too flat for a guide: both arms end there, where the least gap is zero, and none comes nearer.
        const C: f64 = 0.05;
        const GAP: f64 = 2.0 * TOL;
        let (rising, round, region) = cut_of_a_cubic_graph(C, GAP, (0.97, 2.0));
        let hints = Hints {
            through: vec![Vec3::ZERO],
            ..Hints::default()
        };
        let x = rising.intersect(&round, &region, &hints, TOL).expect("resolved");
        on_both(&rising, &round, &x);
        assert_eq!(x.branches.len(), 2, "two arms: {:?}", x.points);
        let turn = cbrt(GAP / C);
        for arm in &x.branches {
            let nearest = lowest_along(arm);
            assert!((nearest - turn).abs() < turn / 100.0, "{nearest} against {turn}");
        }
    }

    #[test]
    fn a_cut_that_leaves_a_range_on_a_crest_ends_in_the_zero_of_the_gap_and_not_in_a_point_of_the_hints() {
        // The range of the graph ends on the line along which the gap is least: the cut leaves it there, where the gap
        // is zero. The point of the hints lies on the same rim, within the tolerance of the cylinder, and the zero
        // 0.043 beyond it in the flat graph, 0.0036 in the steep one. The search for the zero ends where the gap is
        // small enough, which in the flat graph leaves its place open by more than the tolerance.
        const NO_GAP: f64 = TOL / 1000.0;
        for (c, gap, rim) in [(0.05, 0.4 * TOL, 2.0), (47.0, 0.22 * TOL, 0.2)] {
            let (rising, round, mut region) = cut_of_a_cubic_graph(c, gap, (0.9, rim));
            region.uv_a.min.x = 0.0;
            let hints = Hints {
                through: vec![Vec3::ZERO],
                ..Hints::default()
            };
            for x in [
                rising.intersect(&round, &region, &hints, TOL).expect("resolved"),
                rising
                    .intersect_through(&round, &region, &hints, TOL)
                    .expect("resolved"),
            ] {
                on_both(&rising, &round, &x);
                assert_eq!(x.branches.len(), 1, "one curve from rim to rim: {:?}", x.points);
                let cut = &x.branches[0];
                let BranchEnds::Open(s, e) = cut.ends else {
                    panic!("the curve ends on the rims");
                };
                let ends = [(s, cut.t0), (e, cut.t1)].map(|(k, t)| (x.points[k].position, cut.curve.eval(t)));
                assert!(
                    ends.iter().all(|(point, end)| point.coincides(*end, TOL)),
                    "each end in its point: {ends:?}"
                );
                let in_the_zero = |end: Vec3| end.x.abs() < TOL && (gap - c * end.y * end.y * end.y).abs() < NO_GAP;
                assert!(
                    ends.iter().any(|(_, end)| in_the_zero(*end)),
                    "in the zero of the gap: {ends:?}"
                );
            }
        }
    }

    /// The coefficients of the graphs of [`cusp_beside_a_gap_that_curves_back`]: λ, e and c.
    const CUSP: [f64; 3] = [0.3247, 0.54, 0.0788];

    /// The graphs z = −(λ · x² / 2 + e · x³) over −1 ≤ x ≤ `beyond` and z = c · y³, with the region over |y| ≤ 2. They
    /// cut in the two arms of a cusp whose point is the origin ([`on_cusp`]), that at x > 0 as far as its range
    /// reaches. Across the y axis the gap curves back at x = −λ / 6e = −0.1, within the ribbon about the crest: it is
    /// not convex there, and the band of the crest is not decided. Along the axis the gap leaves zero to the third
    /// order, so the second order in the origin is that of rounding.
    fn cusp_beside_a_gap_that_curves_back(beyond: f64) -> (Surface, Surface, SearchRegion) {
        let [bend, back, rise] = CUSP;
        let along = vec![-2.0, 0.0, 2.0];
        let square = |x: f64, y: f64| Ok(Vec3::new(x, y, -(bend * x * x / 2.0 + back * x * x * x)));
        let cubic = |x: f64, y: f64| Ok(Vec3::new(x, y, rise * y * y * y));
        let (square, _) =
            NurbsSurface::fit(vec![-1.0, -0.5, beyond], along.clone(), [false; 2], square).expect("a smooth graph");
        let (cubic, _) = NurbsSurface::fit(vec![-1.0, 0.0, 1.0], along, [false; 2], cubic).expect("a smooth graph");
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(beyond, 2.0)),
            uv_b: Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(1.0, 2.0)),
            space: Box3::new(Vec3::new(-1.0, -2.0, -1.0), Vec3::new(1.0, 2.0, 1.0)),
        };
        (
            Surface::Nurbs(Arc::new(square)),
            Surface::Nurbs(Arc::new(cubic)),
            region,
        )
    }

    /// The point at `x` on the cut of [`cusp_beside_a_gap_that_curves_back`]: λ · x² / 2 + e · x³ = −c · y³.
    fn on_cusp(x: f64) -> Vec3 {
        let [bend, back, rise] = CUSP;
        let height = -(bend * x * x / 2.0 + back * x * x * x);
        Vec3::new(x, cbrt(height / rise), height)
    }

    /// What runs through the points `through` of the cut `cut` of two surfaces, asked in both orders of the two.
    fn through_in_both_orders(cut: &(Surface, Surface, SearchRegion), through: &[Vec3]) -> [SurfaceIntersection; 2] {
        let (a, b, region) = cut;
        let swapped = SearchRegion {
            uv_a: region.uv_b,
            uv_b: region.uv_a,
            space: region.space,
        };
        let hints = Hints {
            through: through.to_vec(),
            ..Hints::default()
        };
        let found = [
            a.intersect_through(b, region, &hints, TOL).expect("no failure"),
            b.intersect_through(a, &swapped, &hints, TOL).expect("no failure"),
        ];
        on_both(a, b, &found[0]);
        on_both(b, a, &found[1]);
        found
    }

    #[test]
    fn a_cut_ends_in_the_point_of_the_hints_in_whose_turn_it_stops_beside_a_crest_with_an_undecided_band() {
        // At the border of the zone of the turn the arms lie 0.0078 beside the crest: that at x > 0 leaves a range of
        // 0.002 and 0.004 within the zone, and is traced from the border in one of 0.01 and 0.02.
        for (beyond, arms) in [(0.002, 1), (0.004, 1), (0.01, 2), (0.02, 2)] {
            let cut = cusp_beside_a_gap_that_curves_back(beyond);
            for x in through_in_both_orders(&cut, &[Vec3::ZERO, on_cusp(-0.05)]) {
                let told = || format!("beyond {beyond}: {:?}, {:?}", x.points, x.uncertain);
                assert!(x.uncertain.is_empty(), "{}", told());
                // The far ends of the branches that end in the turn, in the point of the hints itself.
                let mut far: Vec<Vec3> = Vec::new();
                for branch in &x.branches {
                    let BranchEnds::Open(s, e) = branch.ends else {
                        panic!("no closed branch: {}", told());
                    };
                    let ends = [(s, branch.t0), (e, branch.t1)].map(|(k, t)| (x.points[k].hint, branch.curve.eval(t)));
                    if let Some(k) = ends.iter().position(|(hint, _)| *hint == Some(0)) {
                        assert!(ends[k].1.coincides(Vec3::ZERO, TOL / 1000.0), "{ends:?}");
                        far.push(ends[1 - k].1);
                    }
                }
                far.sort_by(|p, q| p.x.total_cmp(&q.x));
                let wanted = [on_cusp(-0.05), on_cusp(beyond)];
                assert_eq!(far.len(), arms, "{}", told());
                assert!(
                    far.iter().zip(&wanted).all(|(p, q)| p.coincides(*q, TOL)),
                    "{far:?} against {wanted:?}"
                );
                // The rest is the cut from the second point of the hints to the rim.
                assert_eq!(x.branches.len(), arms + 1, "{}", told());
            }
        }
    }

    #[test]
    fn a_cut_beside_a_crest_with_an_undecided_band_does_not_end_in_a_point_of_the_hints_on_a_rim() {
        // The range of the one graph ends on the crest: the cut leaves it there, and does not turn round. In both
        // orders the end stays undecided, as the band leaves it.
        let cut = cusp_beside_a_gap_that_curves_back(0.0);
        for x in through_in_both_orders(&cut, &[Vec3::ZERO, on_cusp(-0.05)]) {
            assert!(!x.uncertain.is_empty(), "{:?}", x.points);
        }
    }

    #[test]
    fn the_turn_in_a_point_of_the_hints_holds_its_zone_alone_and_is_where_the_normals_are_nearest_to_parallel() {
        let (a, b, region) = cusp_beside_a_gap_that_curves_back(0.004);
        let rise = CUSP[2];
        let on_axis = |y: f64| Vec3::new(0.0, y, rise * y * y * y);
        // Within the zone both points lie on both surfaces to a billionth of a millimetre.
        let hints = Hints {
            through: vec![on_axis(0.002), Vec3::ZERO],
            ..Hints::default()
        };
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("the ranges overlap");
        let turn = |p: Vec3| search.turn_in_hint(&search.through(p));
        assert!(turn(Vec3::ZERO).is_none(), "no crest is known yet");
        assert!(
            !search.seek_crest_through(&search.through(Vec3::ZERO)),
            "a crest whose band is not decided"
        );
        let half = cbrt(TOL / rise);
        for y in [-0.99 * half, -0.5 * half, 0.0, 0.5 * half, 0.99 * half] {
            let turn = turn(on_axis(y)).expect("within the zone");
            assert_eq!(turn.point.position, Vec3::ZERO, "from {y}");
        }
        for y in [-1.01 * half, 1.01 * half] {
            assert!(turn(on_axis(y)).is_none(), "beyond the zone, at {y}");
        }
        // Along the crest within the zone, but far beside what the crest explains.
        assert!(turn(Vec3::new(-0.5, 0.0, 0.0)).is_none());
    }

    /// The least y among places along a branch of [`cut_of_a_cubic_graph`], its ends among them.
    fn lowest_along(branch: &IntersectionBranch) -> f64 {
        (0..=4096)
            .map(|k| {
                branch
                    .curve
                    .eval(branch.t0 + (branch.t1 - branch.t0) * f64::from(k) / 4096.0)
                    .y
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// What [`Search::zones_at_turns`] of `search` says with `zones` of the branch `branch` of
    /// [`cut_of_a_cubic_graph`] from its end `from` on a rim up to the place at which it first comes down to the height
    /// `y`, as if its guide had stopped there.
    fn asked_at_turns(
        search: &Search,
        branch: &Raw,
        from: usize,
        y: f64,
        zones: [Option<TouchZone>; 2],
    ) -> Option<[Option<TouchZone>; 2]> {
        const PLACES: u32 = 4096;
        let ends = [branch.t0, branch.t1];
        let at = |part: f64| ends[from] + (ends[1 - from] - ends[from]) * part;
        let below = |part: f64| branch.curve.eval(at(part)).y < y;
        let step = 1.0 / f64::from(PLACES);
        let first = (1..=PLACES)
            .map(|k| f64::from(k) * step)
            .find(|&part| below(part))
            .expect("the branch comes down to that height");
        let (mut above, mut beyond) = (first - step, first);
        for _ in 0..40 {
            let middle = above + (beyond - above) / 2.0;
            if below(middle) {
                beyond = middle;
            } else {
                above = middle;
            }
        }
        let mut stopped = branch.clone();
        if from == 0 {
            stopped.t1 = at(above);
        } else {
            stopped.t0 = at(above);
        }
        let singular = [(1 - from, end_point(&stopped, 1 - from).position)];
        search.zones_at_turns(&stopped, zones, &singular)
    }

    #[test]
    fn a_guide_stopped_within_the_zone_of_a_turn_is_led_into_it_and_one_stopped_beyond_it_is_not() {
        let (rising, round, region) = cut_of_a_cubic_graph(0.05, 0.0, (0.97, 2.0));
        let hints = Hints {
            through: vec![Vec3::ZERO],
            ..Hints::default()
        };
        let search = Search::new(&rising, &round, &region, &hints, TOL).expect("the ranges overlap");
        let found = search.on_its_way(|| search.traced(&hints)).expect("resolved");
        let turn = {
            let turns = search.crest_turns.borrow();
            assert_eq!(turns.len(), 1, "{turns:?}");
            turns[0]
        };
        // The border of the zone on the side of the arms, where the least gap is the tolerance.
        let border = {
            let crests = search.crests.borrow();
            let crest = &crests[turn.crest];
            [turn.zone.0, turn.zone.1]
                .map(|s| search.beside(crest, crest.crest.at(s)).position.y)
                .into_iter()
                .fold(0.0, f64::max)
        };
        assert!((border - cbrt(TOL / 0.05)).abs() < 1e-3, "{border}");
        for arm in &found.branches {
            // The end towards the turn is the one with the lesser y.
            let end = usize::from(arm.curve.eval(arm.t1).y < arm.curve.eval(arm.t0).y);
            let asked = |y: f64, zones: [Option<TouchZone>; 2]| asked_at_turns(&search, arm, 1 - end, y, zones);
            let led = asked(0.99 * border, [None, None]).expect("led into the turn")[end].expect("at that end");
            assert!(
                led.end.expect("a fixed end").position.coincides(Vec3::ZERO, TOL),
                "{led:?}"
            );
            assert!(asked(1.01 * border, [None, None]).is_none(), "beyond the zone");
            // An end that is fixed already stays where it is.
            assert!(asked(0.99 * border, [Some(led), Some(led)]).is_none());
        }
    }

    #[test]
    fn a_guide_stopped_within_the_zone_of_a_turn_in_which_the_surfaces_cross_is_not_led_into_it() {
        // The cut of the guide that runs round its turn, where the surfaces cross at a sine of 0.007. A guide that
        // stops beside the turn was stopped by something else, on either side of it.
        const C: f64 = 500.0;
        const GAP: f64 = TOL / 2.0;
        let (rising, round, region) = cut_of_a_cubic_graph(C, GAP, (0.7, 0.08));
        let hints = Hints::default();
        let search = Search::new(&rising, &round, &region, &hints, TOL).expect("the ranges overlap");
        let found = search.on_its_way(|| search.traced(&hints)).expect("resolved");
        assert_eq!(found.branches.len(), 1, "one curve round the turn");
        // The guide passes the turn, so that nothing asked for the crest along the lowest line of the cylinder.
        assert!(search.crests.borrow().is_empty());
        assert!(search.seek_crest_at(Vec3::ZERO), "a crest with a decided band");
        let (mut touches, mut starts, mut candidates) = (Vec::new(), Vec::new(), Vec::new());
        search
            .crest_results(&hints, &[], &mut touches, &mut starts, &mut candidates)
            .expect("what the crest gives");
        // Between the turn and the border of its zone, where the least gap is the tolerance.
        let (turn, border) = (cbrt(GAP / C), cbrt((GAP + TOL) / C));
        let stop = turn + (border - turn) / 2.0;
        {
            let (turns, crests) = (search.crest_turns.borrow(), search.crests.borrow());
            let [found] = turns.as_slice() else {
                panic!("one turn: {turns:?}");
            };
            let crest = &crests[found.crest];
            let y = |s: f64| search.beside(crest, crest.crest.at(s)).position.y;
            assert!((y(found.at) - turn).abs() < turn / 100.0, "{}", y(found.at));
            let ends = [y(found.zone.0), y(found.zone.1)];
            assert!(
                ends.iter().any(|&y| y > stop) && ends.iter().any(|&y| y < stop),
                "{ends:?}"
            );
        }
        for from in 0..2 {
            assert!(asked_at_turns(&search, &found.branches[0], from, stop, [None, None]).is_none());
        }
    }

    #[test]
    fn a_point_of_the_hints_touching_in_the_zone_of_a_crossing_is_the_crossing() {
        // The figure eight crosses itself at (4, 0, 0), with the zone s₀ = √(tol / 5) there. A point of the hints on a
        // branch half that zone from the crossing (farther than the tolerance) is a point of its own beside the
        // crossing; given as `touching`, it is the crossing, at which the four halves end exactly.
        let (cylinder, torus, region) = figure_eight();
        let zone = sqrt(TOL / 5.0);
        // Along the branch the offset in y is 2 / √5 of the way from the crossing.
        let near = on_the_figure_eight(zone / 2.0 * 2.0 / sqrt(5.0));
        assert!(
            near.dist(Vec3::new(4.0, 0.0, 0.0)) > 10.0 * TOL,
            "beyond the tolerance: {near:?}"
        );
        let free = Hints {
            through: vec![near],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = cylinder.intersect(&torus, &region, &free, TOL).expect("resolved");
        let j = junction_of_four(&x).expect("the crossing");
        assert_eq!(
            x.points[j].hint, None,
            "the crossing is a point of its own: {:?}",
            x.points
        );
        let touching = Hints {
            touching: vec![0],
            ..free
        };
        let x = cylinder.intersect(&torus, &region, &touching, TOL).expect("resolved");
        on_both(&cylinder, &torus, &x);
        let j = junction_of_four(&x).expect("the crossing");
        assert_eq!(x.points[j].hint, Some(0), "the hint is the crossing: {:?}", x.points);
        assert_eq!(x.points[j].position, near);
        let junctions = x.points.iter().filter(|p| p.kind == PointKind::Junction).count();
        assert_eq!(junctions, 1, "no second point beside it: {:?}", x.points);
    }

    #[test]
    fn a_point_of_the_hints_touching_at_a_crossing_changes_nothing_there() {
        // The special case of the hint at the crossing itself: the same branches and points as without `touching`.
        let (cylinder, torus, region) = figure_eight();
        let free = Hints {
            through: vec![Vec3::new(4.0, 0.0, 0.0)],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let touching = Hints {
            touching: vec![0],
            ..free.clone()
        };
        let (x, y) = (
            cylinder.intersect(&torus, &region, &free, TOL).expect("resolved"),
            cylinder.intersect(&torus, &region, &touching, TOL).expect("resolved"),
        );
        assert_eq!(x.branches.len(), y.branches.len());
        assert_eq!(x.points.len(), y.points.len());
        for (p, q) in x.points.iter().zip(&y.points) {
            assert_eq!((p.kind, p.hint), (q.kind, q.hint));
            assert!(p.position.dist(q.position) <= TOL, "{p:?} {q:?}");
        }
        assert_eq!(junction_of_four(&y), Some(0), "{:?}", y.points);
    }

    #[test]
    fn a_point_of_the_hints_touching_in_the_zone_of_an_isolated_touch_is_the_touch() {
        // A torus (R = 5, r = 1) touching the plane x = 6 at (6, 0, 0): the zone of the touch reaches w₂ = √(2 · tol)
        // along z. A point of the plane a third of that away, on both within the tolerance, given as `touching`, is
        // the point `Touching`; without it, the hint is a point of its own beside the touch.
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 5.0, 1.0));
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(6.0, 0.0, 0.0), Vec3::X)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.5, -0.5), Vec2::new(0.5, 0.5)),
            uv_b: Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0)),
            space: Box3::new(Vec3::new(5.5, -2.0, -2.0), Vec3::new(6.5, 2.0, 2.0)),
        };
        let near = Vec3::new(6.0, 0.0, sqrt(2.0 * TOL) / 3.0);
        assert!(near.dist(Vec3::new(6.0, 0.0, 0.0)) > TOL);
        let free = Hints {
            through: vec![near],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = torus.intersect(&plane, &region, &free, TOL).expect("a touch");
        assert!(x.branches.is_empty());
        assert_eq!(x.points.len(), 2, "the hint beside the touch: {:?}", x.points);
        let touching = Hints {
            touching: vec![0],
            ..free
        };
        let x = torus.intersect(&plane, &region, &touching, TOL).expect("a touch");
        assert!(x.branches.is_empty());
        assert_eq!(x.points.len(), 1, "{:?}", x.points);
        assert_eq!((x.points[0].kind, x.points[0].hint), (PointKind::Touching, Some(0)));
        assert_eq!(x.points[0].position, near);
    }

    #[test]
    fn the_ends_at_a_crossing_take_its_half_directions_one_to_one() {
        // A shallow crossing: the halves of each side 15° apart. Two arms towards a nearby rim leave it between the
        // halves of that side, both nearer to the one at +7.5°: the nearest half alone would give both that one.
        let (s, c) = sin_cos(7.5_f64.to_radians());
        let halves = vec![
            (Vec3::new(c, s, 0.0), 1.0),
            (Vec3::new(-c, -s, 0.0), 1.0),
            (Vec3::new(c, -s, 0.0), 1.0),
            (Vec3::new(-c, s, 0.0), 1.0),
        ];
        let at = CrossingAt {
            stopped: &[],
            point: GuidePoint {
                position: Vec3::ZERO,
                uv_a: Vec2::ZERO,
                uv_b: Vec2::ZERO,
            },
            halves,
            radius: 2.0,
            reach: 1.0,
        };
        let leaving = |degrees: f64| {
            let (s, c) = sin_cos(degrees.to_radians());
            Vec3::new(-c, s, 0.0)
        };
        // Both arms leave towards −x, between the halves there (at ±7.5°): at 2.6° and at 1°.
        let rim = [leaving(2.6), leaving(1.0)];
        assert_eq!(at.claimed(&rim), vec![false, true, false, true]);
        // Ends that leave along the halves, as at an exact crossing: each takes its nearest (the special case).
        let along: Vec<Vec3> = at.halves.iter().map(|h| h.0).collect();
        for k in 0..4 {
            let mut claimed = vec![false; 4];
            claimed[k] = true;
            assert_eq!(at.claimed(&along[k..=k]), claimed);
        }
        assert_eq!(at.claimed(&along), vec![true; 4]);
        assert_eq!(at.claimed(&[]), vec![false; 4]);
    }

    /// The solved radius of a revolved semicircle, less than a thousandth of the resolution above
    /// the diameter of the transverse bore.
    const SOLVED_RADIUS: f64 = 50.00000000343208;

    /// A pair of lobes crossing near the south pole. The axis of the bore moves by `shift` along y.
    fn polar_lobes(shift: f64) -> (Surface, SurfaceIntersection) {
        let sphere = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, -Vec3::Y).expect("perpendicular axes"),
            SOLVED_RADIUS,
        ));
        let radius = 25.0;
        let length = 4.0 * radius;
        let axis = Frame::new(Vec3::new(-length, shift, -radius), Vec3::X, Vec3::Y).expect("perpendicular axes");
        let cylinder = Surface::Cylinder(Cylinder::new(axis, radius));
        let tol = 2.0 * TOL;
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2)),
            uv_b: Box2::new(Vec2::new(-TAU, 0.0), Vec2::new(TAU, 2.0 * length)),
            space: Box3::new(
                Vec3::new(-SOLVED_RADIUS - tol, -radius - tol, -2.0 * radius - tol),
                Vec3::new(SOLVED_RADIUS + tol, radius + tol, tol),
            ),
        };
        let x = sphere
            .intersect(&cylinder, &region, &Hints::default(), tol)
            .expect("both lobes");
        assert!(x.uncertain.is_empty());
        (sphere, x)
    }

    #[test]
    fn two_rounds_of_one_plane_meet_in_one_branch_up_to_the_crossing_of_their_rims() {
        // A round of 7.5 along y and the round of 0.5 about a boss, both tangent to the plane z = 25.5: their rims on
        // it cross at an angle of 21°, where the surfaces touch. The branch within both rounds ends there, and nothing
        // else runs beside it.
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::from_axes(
                Vec3::new(-26.046367377920852, 34.0, 18.0),
                Vec3::new(-0.688354575693754, 0.0, 0.7253743710122877),
                Vec3::new(0.7253743710122877, 0.0, 0.688354575693754),
                Vec3::Y,
            ),
            7.5,
        ));
        let torus = Surface::Torus(Torus::new(
            Frame::from_axes(Vec3::new(-25.5, -0.5, 25.0), Vec3::Y, -Vec3::X, Vec3::Z),
            1.5,
            0.5,
        ));
        let rim = 0.7592182246175333;
        let region = SearchRegion {
            uv_a: Box2 {
                min: Vec2::new(-rim, -68.0),
                max: Vec2::new(rim, 0.0),
            },
            uv_b: Box2 {
                min: Vec2::new(0.0, FRAC_PI_2),
                max: Vec2::new(FRAC_PI_2, PI),
            },
            space: Box3 {
                min: Vec3::new(-27.0, -0.5, 25.0),
                max: Vec3::new(-26.046367377920852, 1.0, 25.5),
            }
            .expanded(TOL),
        };
        let crossing = Vec3::new(-26.046367377920852, 0.8969547910880635, 25.5);
        let hints = Hints {
            through: vec![crossing, Vec3::new(-26.807154015785112, -0.5, 25.461313804662502)],
            touching: vec![0],
            ..Hints::default()
        };
        let x = cylinder
            .intersect(&torus, &region, &hints, TOL)
            .expect("the crossing is resolved");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        assert_eq!(x.branches.len(), 1, "{:?}", x.points);
        on_both(&cylinder, &torus, &x);
    }

    #[test]
    fn a_loop_rebuilt_at_both_ends_of_a_crossing_does_not_cover_itself() {
        let (_, x) = polar_lobes(TOL);
        assert!(x.points.iter().any(|p| p.kind == PointKind::Junction));
        assert_eq!(x.branches.len(), 2);
        let tol = 2.0 * TOL;
        for tip in [Vec3::X * SOLVED_RADIUS, -Vec3::X * SOLVED_RADIUS] {
            assert!(
                x.branches.iter().any(|b| project(&b.curve, tip, b.t0, b.t1).1 < tol),
                "{tip:?}"
            );
        }
    }

    #[test]
    fn both_lobes_reach_the_pole_when_it_is_the_point_of_tangency() {
        let (sphere, x) = polar_lobes(0.0);
        let pole = -Vec3::Z * SOLVED_RADIUS;
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].kind, PointKind::Junction);
        assert!(x.points[0].position.coincides(pole, TOL));
        assert_eq!(x.branches.len(), 2);
        for b in &x.branches {
            assert_eq!(b.ends, BranchEnds::Open(0, 0));
            for t in [b.t0, b.t1] {
                assert!(b.curve.eval(t).coincides(pole, TOL));
                let uv = b.pcurve_a.eval(t);
                assert!(sphere.eval(uv.x, uv.y).coincides(pole, TOL));
            }
        }
    }

    #[test]
    fn the_curve_of_viviani_crosses_itself_where_the_cylinder_touches_the_sphere() {
        // A sphere of radius 2 about the origin, a cylinder of radius 1 about the z-parallel axis through (1, 0, 0):
        // (1 + cos t, sin t, 2 sin(t / 2)), crossing itself at (2, 0, 0).
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0), Vec3::Z), 1.0));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -3.0), Vec2::new(TAU, 3.0)),
            uv_b: Box2::new(Vec2::new(0.0, -PI / 2.0), Vec2::new(TAU, PI / 2.0)),
            space: Box3::new(Vec3::new(-3.0, -3.0, -3.0), Vec3::new(3.0, 3.0, 3.0)),
        };
        let x = cylinder
            .intersect(&sphere, &region, &Hints::default(), TOL)
            .expect("the crossing is resolved");
        on_both(&cylinder, &sphere, &x);
        let junctions: Vec<&IntersectionPoint> = x.points.iter().filter(|p| p.kind == PointKind::Junction).collect();
        assert_eq!(junctions.len(), 1, "{:?}", x.points);
        let length: f64 = x
            .branches
            .iter()
            .map(|b| b.curve.length(b.t0, b.t1).expect("the length converges"))
            .sum();
        // The length of the closed form as a polygon of 4096 points, whose chords miss it by about 10⁻⁷.
        let exact = |t: f64| {
            let (s, c) = sin_cos(t);
            Vec3::new(1.0 + c, s, 2.0 * sin_cos(t / 2.0).0)
        };
        let samples = 4096;
        let reference: f64 = (0..samples)
            .map(|i| {
                let (t0, t1) = (
                    2.0 * TAU * i as f64 / samples as f64,
                    2.0 * TAU * (i + 1) as f64 / samples as f64,
                );
                exact(t0).dist(exact(t1))
            })
            .sum();
        // Every branch ends exactly at the junction, which lies within the zone of the crossing (s₀ = √(tol / c), c =
        // 1/2 here): the length differs from the closed form by at most the way to the crossing on each of the four
        // ends.
        let junction = junctions[0].position;
        let crossing = Vec3::new(2.0, 0.0, 0.0);
        assert!(junction.dist(crossing) <= sqrt(TOL / 0.5));
        let mut at_junction = 0;
        for b in &x.branches {
            for t in [b.t0, b.t1] {
                let d = b.curve.eval(t).dist(junction);
                if d < 1.0 {
                    assert!(d <= TOL, "an end at the junction: {d}");
                    at_junction += 1;
                }
            }
        }
        assert_eq!(at_junction, 4);
        let slack = 4.0 * junction.dist(crossing);
        assert!(
            (length - reference).abs() <= slack + 1e-5,
            "{length} against {reference}"
        );
        for b in &x.branches {
            for i in 0..=16 {
                let t = if i == 16 {
                    b.t1
                } else {
                    b.t0 + (b.t1 - b.t0) * i as f64 / 16.0
                };
                let p = b.curve.eval(t);
                let off = ((p.x - 1.0) * (p.x - 1.0) + p.y * p.y - 1.0).abs() + (p.length() - 2.0).abs();
                assert!(off <= 4.0 * TOL, "{p:?} lies on both");
            }
        }
    }

    #[test]
    fn a_branch_through_the_pole_of_a_sphere_ends_there() {
        // A cylinder of radius 0.9 about the z-parallel axis through (0.9, 0, 0) contains the axis of the sphere of
        // radius 2: both loops of the intersection run through a pole, where u of the sphere is not determined.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.9, 0.0, 0.0), Vec3::Z), 0.9));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -3.0), Vec2::new(TAU, 3.0)),
            uv_b: Box2::new(Vec2::new(0.0, -PI / 2.0), Vec2::new(TAU, PI / 2.0)),
            space: Box3::new(Vec3::new(-3.0, -3.0, -3.0), Vec3::new(3.0, 3.0, 3.0)),
        };
        let x = cylinder
            .intersect(&sphere, &region, &Hints::default(), TOL)
            .expect("traced through the poles");
        on_both(&cylinder, &sphere, &x);
        assert_eq!(x.branches.len(), 2);
        let poles = x
            .points
            .iter()
            .filter(|p| p.kind == PointKind::Boundary(Some(DomainLimit::Pole)))
            .count();
        assert_eq!(poles, 4, "each loop ends at its pole on both sides: {:?}", x.points);
        for p in &x.points {
            assert!(
                p.position.dist(Vec3::new(0.0, 0.0, 2.0)) < TOL || p.position.dist(Vec3::new(0.0, 0.0, -2.0)) < TOL
            );
        }
        for b in &x.branches {
            // Near the pole u of the pcurve on the sphere runs on smoothly: the meridian along which the loop arrives.
            let u = |t: f64| b.pcurve_b.eval(t).x;
            let step = (b.t1 - b.t0) / 1000.0;
            assert!(
                (u(b.t0) - u(b.t0 + step)).abs() < 1e-2,
                "u at the pole continues the curve"
            );
            assert!(
                (u(b.t1) - u(b.t1 - step)).abs() < 1e-2,
                "u at the pole continues the curve"
            );
        }
    }

    /// The node at θ of the circle where the plane x = −`offset` cuts the sphere of radius 10 about z, θ = 0 nearest to
    /// its lower pole: (−offset, ρ·sin θ, −ρ·cos θ) with ρ = √(100 − offset²), t = ρ·θ its arc length. The rates and
    /// accelerations on the plane are exact; those on the sphere, (u, v) = (atan2(y, x), asin(z / 10)), are central
    /// differences of the exact (u, v) over [`POLE_DIFFERENCE`].
    fn node_by_the_pole(plane: &Surface, offset: f64, theta: f64) -> GuideNode {
        let rho = sqrt(100.0 - offset * offset);
        let at = |th: f64| {
            let (s, c) = sin_cos(th);
            Vec3::new(-offset, rho * s, -rho * c)
        };
        let on_sphere = |th: f64| {
            let p = at(th);
            Vec2::new(pm_geometry::unroll(atan2(p.y, p.x), PI, TAU), asin(p.z / 10.0))
        };
        let h = POLE_DIFFERENCE;
        let (before, here, after) = (on_sphere(theta - h), on_sphere(theta), on_sphere(theta + h));
        let (s, c) = sin_cos(theta);
        let tangent = Vec3::new(0.0, c, s);
        let curvature = Vec3::new(0.0, -s, c) * (1.0 / rho);
        let Surface::Plane(p) = plane else {
            panic!("a plane");
        };
        let (fx, fy) = (p.frame().x(), p.frame().y());
        GuideNode {
            t: rho * theta,
            position: at(theta),
            tangent,
            curvature,
            uv_a: plane.uv_of(at(theta), Vec2::ZERO).expect("a plane"),
            uv_b: here,
            rate_a: Vec2::new(tangent.dot(fx), tangent.dot(fy)),
            rate_b: (after - before) * (1.0 / (2.0 * h * rho)),
            accel_a: Vec2::new(curvature.dot(fx), curvature.dot(fy)),
            accel_b: (after - here * 2.0 + before) * (1.0 / (h * h * rho * rho)),
        }
    }

    /// The step of the central differences of (u, v) on the sphere in [`node_by_the_pole`], in radians of θ: small
    /// against the distance of the nodes from the pole over the radius (3·10⁻³), large against the rounding of the
    /// arc tangent.
    const POLE_DIFFERENCE: f64 = 1e-6;

    #[test]
    fn a_step_by_the_pole_of_a_sphere_does_not_leave_its_range() {
        // Planes 0.01, 0.005 and 0.002 from the lower pole of the sphere and steps of their circles that pass the pole
        // between nodes 0.4 or 0.1 and 0.03 to 0.007 mm beside it, as the round of r = 96 beside a sphere took one: u
        // turns by up to 3 over the step, the piece of the guide in (u, v) dips 0.002 to 0.01 below v = −π/2, where
        // the branch goes around the pole, and the corrector on that bound did not converge. No exit.
        for (offset, from, to) in [(0.01, -0.04, 0.003), (0.005, -0.04, 0.001), (0.002, -0.01, 0.0005)] {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(-offset, 0.0, 0.0), Vec3::X)));
            let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
            let search =
                Search::new(&plane, &sphere, &region(&plane, &sphere), &Hints::default(), TOL).expect("a search");
            let (a, b) = (
                node_by_the_pole(&plane, offset, from),
                node_by_the_pole(&plane, offset, to),
            );
            let lowest = a
                .uv_piece(&b, Side::B)
                .iter()
                .map(|p| p.y)
                .fold(f64::INFINITY, f64::min);
            assert!(
                lowest < -FRAC_PI_2,
                "the piece dips below the pole at {offset}: {lowest}"
            );
            assert!(!search.reaches_over(&a, &b), "at {offset}");
        }
    }

    /// The wedge of a bilinear patch from the pole at the origin to the line from `a` to `b`, u along the wedge.
    fn wedge(a: Vec3, b: Vec3) -> Surface {
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::ZERO, a, b];
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular"),
        ))
    }

    #[test]
    fn a_surface_through_the_pole_of_a_patch_cuts_it_up_to_the_pole() {
        let patch = wedge(Vec3::new(1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.2));
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Y)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
            uv_b: Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0)),
            space: Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        let x = patch
            .intersect(&plane, &region, &Hints::default(), TOL)
            .expect("no failure at the pole");
        assert_eq!(x.branches.len(), 1, "{x:?}");
        let b = &x.branches[0];
        let ends = [b.curve.eval(b.t0), b.curve.eval(b.t1)];
        assert!(ends.iter().any(|p| p.length() <= TOL), "from the pole: {ends:?}");
    }

    #[test]
    fn a_singular_point_may_lie_where_surfaces_touch_and_not_where_they_cross() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
        let point = |plane: &Surface, position: Vec3| {
            let region = region(plane, &sphere);
            GuidePoint {
                position,
                uv_a: surface_distance::project(plane, position, region.uv_a).0,
                uv_b: surface_distance::project(&sphere, position, region.uv_b).0,
            }
        };
        let across = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let search =
            Search::new(&across, &sphere, &region(&across, &sphere), &Hints::default(), TOL).expect("a search");
        assert!(
            !search.may_be_singular(&point(&across, Vec3::new(10.0, 0.0, 0.0))),
            "they cross"
        );
        let touching = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 10.0), Vec3::Z)));
        let search =
            Search::new(&touching, &sphere, &region(&touching, &sphere), &Hints::default(), TOL).expect("a search");
        assert!(
            search.may_be_singular(&point(&touching, Vec3::new(0.0, 0.0, 10.0))),
            "they touch"
        );
    }

    #[test]
    fn a_step_through_the_pole_of_a_sphere_ends_at_the_pole() {
        // The plane through the poles: the march of each half of the great circle steps onto the poles it runs
        // through, and the branches end there, at the poles themselves, on the bounds v = ±π/2 of the sphere, with
        // their curves on the sphere along the meridian they arrive on. A step through the pole is no exit of a range.
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::X)));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
        let search = Search::new(&plane, &sphere, &region(&plane, &sphere), &Hints::default(), TOL).expect("a search");
        let from = node_by_the_pole(&plane, 0.0, -0.04);
        let to = node_by_the_pole(&plane, 0.0, 0.003);
        assert!(!search.reaches_over(&from, &to));
        let x = traced(&plane, &sphere, &region(&plane, &sphere), &Hints::default(), TOL).expect("traced");
        assert_eq!(x.branches.len(), 2);
        for b in &x.branches {
            assert_eq!(b.limits, [Some(DomainLimit::Pole); 2]);
            for t in [b.t0, b.t1] {
                let p = b.curve.eval(t);
                assert!(
                    p.x.abs() < TOL && p.y.abs() < TOL && (p.z.abs() - 10.0).abs() < TOL,
                    "{p:?}"
                );
                // On the pole: its node is the end of the data exactly, which the basis functions of the B-spline
                // evaluate within their rounding.
                assert!(
                    same_parameter(b.pcurve_b.eval(t).y.abs(), FRAC_PI_2),
                    "on the pole: {:?}",
                    b.pcurve_b.eval(t)
                );
            }
            for k in 0..=16 {
                let t = b.t0 + (b.t1 - b.t0) * f64::from(k) / 16.0;
                let uv = b.pcurve_b.eval(t);
                assert!(
                    sphere.eval(uv.x, uv.y).dist(b.curve.eval(t)) < 2.0 * pm_numerics::FIT_ACCURACY,
                    "on the sphere at {t}"
                );
            }
        }
    }

    /// A sphere of radius 10 about z and a cylinder of radius 50 about an axis along x at `at` along the direction
    /// 30° from z towards y: the cylinder cuts a cap off the sphere around that direction, 5 from its centre (from
    /// outside the cylinder for `at` = 55, from inside for `at` = −45, the direction n_a × n_b reversed). The cap
    /// holds the pole, so their intersection, a loop, winds once around z. The range of the sphere is [lo, hi] in u.
    fn cap_around_the_pole(lo: f64, hi: f64, at: f64) -> (Surface, Surface, SearchRegion) {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
        let (sine, cosine) = sin_cos(PI / 6.0);
        let axis = Vec3::new(0.0, sine, cosine) * at;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(axis, Vec3::X), 50.0));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(lo, -FRAC_PI_2), Vec2::new(hi, FRAC_PI_2)),
            uv_b: Box2::new(Vec2::new(0.0, -20.0), Vec2::new(TAU, 20.0)),
            space: Box3::new(Vec3::new(-11.0, -11.0, -11.0), Vec3::new(11.0, 11.0, 11.0)),
        };
        (sphere, cylinder, region)
    }

    #[test]
    fn a_loop_over_a_range_of_one_period_is_closed_however_its_end_rounds() {
        // From lo = 5.542037194078969 the width of [lo, lo + 2π] rounds to one ulp below 2π: the range is one period
        // all the same, and the loop that winds around it is closed, traced either way round (a and b swapped reverse
        // the direction n_a × n_b, and so does the other side of the cylinder). From lo = 0 the width is exact.
        for lo in [0.0, 5.542037194078969] {
            for at in [55.0, -45.0] {
                let (sphere, cylinder, region) = cap_around_the_pole(lo, lo + TAU, at);
                for (a, b, region) in [(&sphere, &cylinder, region), (&cylinder, &sphere, region.swapped())] {
                    let x = traced(a, b, &region, &Hints::default(), TOL).expect("a transversal loop");
                    assert_eq!(x.branches.len(), 1, "from {lo} at {at}: {} branches", x.branches.len());
                    assert!(x.branches[0].closed, "from {lo} at {at}: the loop is closed");
                    assert!(x.points.is_empty(), "from {lo} at {at}: {:?}", x.points);
                }
            }
        }
    }

    #[test]
    fn the_exit_of_a_step_is_the_first_stretch_beyond_the_parts_that_leaves() {
        let (deep, shallow) = (|_: f64| false, |_: f64| true);
        assert_eq!(
            first_exit(&[(0.0, 1.0)], (0.0, 1.0), true, deep),
            None,
            "inside throughout"
        );
        // A stretch beyond at the end of the step leaves however shallow; one between parts only where it is deep.
        assert_eq!(first_exit(&[(0.0, 0.6)], (0.0, 1.0), true, shallow), Some((0.6, 0.8)));
        assert_eq!(
            first_exit(&[(0.0, 0.3), (0.5, 1.0)], (0.0, 1.0), true, deep),
            Some((0.3, 0.4))
        );
        assert_eq!(first_exit(&[(0.0, 0.3), (0.5, 1.0)], (0.0, 1.0), true, shallow), None);
        // At the start (from a seed beyond a bound up to the tolerance) likewise: it leaves at the start where deep.
        assert_eq!(first_exit(&[(0.2, 1.0)], (0.0, 1.0), true, shallow), None);
        assert_eq!(first_exit(&[(0.2, 1.0)], (0.0, 1.0), true, deep), Some((0.0, 0.1)));
        assert_eq!(
            first_exit(&[], (0.0, 1.0), true, shallow),
            Some((0.0, 0.5)),
            "beyond throughout"
        );
        // Behind, the walk starts at the upper end.
        assert_eq!(first_exit(&[(0.4, 1.0)], (0.0, 1.0), false, shallow), Some((0.4, 0.2)));
        assert_eq!(
            first_exit(&[(0.0, 0.3), (0.5, 1.0)], (0.0, 1.0), false, deep),
            Some((0.5, 0.4))
        );
        assert_eq!(first_exit(&[(0.0, 0.3), (0.5, 1.0)], (0.0, 1.0), false, shallow), None);
    }

    #[test]
    fn a_coordinate_beyond_the_bounds_is_beyond_the_nearer_one_modulo_the_period() {
        assert!(beyond_upper(3.5, (1.0, 3.0), None));
        assert!(!beyond_upper(0.5, (1.0, 3.0), None));
        assert!(beyond_upper(5.0, (f64::NEG_INFINITY, 3.0), None), "a pole below");
        assert!(!beyond_upper(-5.0, (1.0, f64::INFINITY), None), "a pole above");
        // A curve along a bound leaves it by less than the rounding of its coordinate, which then lies on the bound.
        assert!(beyond_upper(3.0, (1.0, 3.0), None));
        assert!(!beyond_upper(1.0, (1.0, 3.0), None));
        // [1, 3] modulo 2π: 3.5 lies nearer to 3, 6.5 and 0.5 (6.78 one period on) nearer to 1 + 2π.
        assert!(beyond_upper(3.5, (1.0, 3.0), Some(TAU)));
        assert!(!beyond_upper(6.5, (1.0, 3.0), Some(TAU)));
        assert!(!beyond_upper(0.5, (1.0, 3.0), Some(TAU)));
    }

    #[test]
    fn a_loop_over_a_range_short_of_a_period_comes_back_either_way_round() {
        // The range of the sphere falls short of a period by 10⁻⁹, more than the parameter resolution, and the seed
        // lies 10⁻⁸ below it on the loop, 10⁻⁷ from the range in space, within the tolerance. The bound of a periodic
        // coordinate is read modulo the period, so the seed lies within the range one period on, and the gap of 10⁻⁹
        // between both ends of the range is a stretch beyond a bound within the tolerance: no walk leaves the range,
        // and either way round the branch is the loop over the whole period. Before, the walk that went below u = 0
        // left the range at once, and only the other one came back.
        const SHORT: f64 = 1e-9;
        const BELOW: f64 = 1e-8;
        for at in [55.0, -45.0] {
            let (sphere, cylinder, whole) = cap_around_the_pole(0.0, TAU, at);
            let (_, _, short) = cap_around_the_pole(0.0, TAU - SHORT, at);
            for (a, b, whole, short, side) in [
                (&sphere, &cylinder, whole, short, Side::A),
                (&cylinder, &sphere, whole.swapped(), short.swapped(), Side::B),
            ] {
                let x = traced(a, b, &whole, &Hints::default(), TOL).expect("a transversal loop");
                let loop_ = &x.branches[0];
                let search = Search::new(a, b, &short, &Hints::default(), TOL).expect("the ranges overlap");
                let (uv_a, uv_b) = (loop_.pcurve_a.eval(loop_.t0), loop_.pcurve_b.eval(loop_.t0));
                let start = GuidePoint {
                    position: loop_.curve.eval(loop_.t0),
                    uv_a,
                    uv_b,
                };
                let condition = Condition::Parameter {
                    side,
                    axis: ParameterAxis::U,
                    value: -BELOW,
                };
                let seed = search
                    .pair
                    .correct_with(start, condition)
                    .expect("the loop crosses u = −10⁻⁸");
                assert!(
                    search.within_ranges(&seed),
                    "the seed lies within the tolerance of the range"
                );
                let open = TracedBranch::new(search.pair.clone(), seed, false);
                assert!(
                    search.walk(&open, Direction::Ahead).end().is_none(),
                    "at {at}, {side:?}: the walk ahead comes back"
                );
                let Walked {
                    branch: raw, singular, ..
                } = search.branch_with(seed, [None, None]).expect("a transversal loop");
                let raw = raw.expect("a branch");
                assert!(raw.closed, "at {at}, {side:?}: the loop is closed");
                assert!(singular.is_empty());
                let period = loop_.t1 - loop_.t0;
                assert!(
                    (raw.t1 - raw.t0 - period).abs() <= TOL,
                    "at {at}, {side:?}: {} against the loop of {period}",
                    raw.t1 - raw.t0
                );
            }
        }
    }

    #[test]
    fn a_branch_that_touches_a_bound_from_outside_is_no_branch() {
        // The cone of radius 2 at v = 0 about z, from its apex up to v = 0, and the plane x = 2: their intersection,
        // a hyperbola, touches the circle at v = 0 from outside at (2, 0, 0), and within the ranges it is that one
        // point. The cone and the plane are straight along a generator, so that the second order there would take
        // the point for a touch along a line.
        let cone = pm_geometry::Cone::new(frame(Vec3::ZERO, Vec3::Z), 2.0, 0.5);
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(2.0, 0.0, 0.0), Vec3::X)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            uv_b: Box2::new(Vec2::new(0.0, cone.apex_v()), Vec2::new(TAU, 0.0)),
            space: Box3::new(Vec3::new(-3.0, -3.0, -5.0), Vec3::new(3.0, 3.0, 5.0)),
        };
        let x = traced(&plane, &Surface::Cone(cone), &region, &Hints::default(), TOL).expect("no singular point");
        assert!(x.branches.is_empty(), "{:?}", x.branches.len());
    }

    #[test]
    fn a_branch_below_the_minimum_size_is_kept_between_two_points_of_the_hints() {
        // The plane x = 1 cuts a ball of radius 2 in a circle, and of it a strip of the plane no wider than half the
        // minimum size keeps an arc from rim to rim. Alone it is a point of the rims; between two places the caller
        // knows on it, it is the branch that joins them.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(1.0, 0.0, 0.0), Vec3::X)));
        let r = sqrt(3.0);
        let length = MIN_FEATURE_FACTOR * TOL / 2.0;
        let on_circle = |way: f64| Vec3::new(1.0, r * sin_cos(way / r).1, r * sin_cos(way / r).0);
        let (from, to) = (on_circle(0.0), on_circle(length));
        let image = |p: Vec3| {
            plane
                .project(p, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0)))
                .0
        };
        let strip = [r - 0.5, r + 0.5].map(|y| [0.0, to.z].map(|z| image(Vec3::new(1.0, y, z))));
        let region = SearchRegion {
            uv_a: Box2::from_points(strip.into_iter().flatten()),
            uv_b: Box2::new(Vec2::new(-PI, -FRAC_PI_2), Vec2::new(PI, FRAC_PI_2)),
            space: Box3::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(1.5, 2.0, 1.0)),
        };
        let count = |through: Vec<Vec3>| {
            let hints = Hints {
                through,
                ..Hints::default()
            };
            let x = traced(&plane, &sphere, &region, &hints, TOL).expect("no singular point");
            x.branches.len()
        };
        assert_eq!(count(vec![from, to]), 1, "from hint to hint");
        assert_eq!(count(vec![from]), 0, "one hint is that point");
        assert_eq!(count(vec![]), 0);
        // A hint beyond the end of the branch is no place on it.
        assert_eq!(count(vec![from, on_circle(2.0 * length)]), 0);
    }

    #[test]
    fn a_half_branch_within_the_zone_of_a_crossing_is_kept_up_to_a_point_of_the_hints() {
        // The figure eight in the quarter of its ranges about the half branch from the crossing towards y > 0, z > 0,
        // along (0, 2, 1). It leaves them beyond the place s₀ = √(2 · tol) from which it is traced, but within the
        // radius in which a branch is one with the crossing: it is, unless the caller knows a place on it, where the
        // rim of a face crosses the branch.
        let (cylinder, torus, mut region) = figure_eight();
        let rim = on_the_figure_eight(1.2 * sqrt(2.0 * TOL) * 2.0 / sqrt(5.0));
        region.uv_a = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, rim.z));
        let crossing = Vec3::new(4.0, 0.0, 0.0);
        let count = |through: Vec<Vec3>| {
            let hints = Hints {
                through,
                ..Hints::default()
            };
            let x = cylinder.intersect(&torus, &region, &hints, TOL);
            let x = x.expect("the crossing is resolved");
            assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
            on_both(&cylinder, &torus, &x);
            x.branches.len()
        };
        assert_eq!(count(vec![crossing]), 0);
        assert_eq!(count(vec![crossing, rim]), 1);
    }

    /// A ruled NURBS surface between an arc of a cubic in the plane y = −3 (v = 0) and the same arc in y = 0 (v = 1),
    /// linear in v, as files write the side of an extruded spline.
    fn ruled() -> Surface {
        let knots = |degree: usize, inner: &[f64]| {
            let mut k = vec![0.0; degree + 1];
            k.extend_from_slice(inner);
            k.extend(std::iter::repeat_n(1.0, degree + 1));
            Arc::new(pm_geometry::KnotVector::new(degree, k, false).expect("valid knots"))
        };
        let arc = [
            Vec3::new(10.0, 0.0, -5.0),
            Vec3::new(12.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 6.0),
            Vec3::new(4.0, 0.0, 9.0),
            Vec3::new(-2.0, 0.0, 8.0),
        ];
        let mut points = Vec::new();
        for p in arc {
            for y in [-3.0, 0.0] {
                points.push(p + Vec3::new(0.0, y, 0.0));
            }
        }
        let weights = vec![1.0; points.len()];
        let nurbs = pm_geometry::NurbsSurface::new(knots(3, &[0.5]), knots(1, &[]), points, weights)
            .expect("a regular surface");
        Surface::Nurbs(Arc::new(nurbs))
    }

    #[test]
    fn a_plane_through_the_rim_of_a_ruled_nurbs_surface_meets_it_along_the_rim() {
        // The plane y = −3 holds the rim v = 0 of the ruled surface, which it cuts across: every branch runs along the
        // rim, on both surfaces, and the walk along it ends where the curve ends.
        let side = ruled();
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, -3.0, 0.0), Vec3::Y)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-30.0, -30.0), Vec2::new(30.0, 30.0)),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)),
            space: Box3::new(Vec3::new(-20.0, -5.0, -20.0), Vec3::new(20.0, 2.0, 20.0)),
        };
        let x = plane
            .intersect(&side, &region, &Hints::default(), TOL)
            .expect("the rim is traced");
        assert!(!x.branches.is_empty());
        on_both(&plane, &side, &x);
        for b in &x.branches {
            for k in 0..=8 {
                let t = b.t0 + (b.t1 - b.t0) * k as f64 / 8.0;
                assert!(b.pcurve_b.eval(t).y.abs() <= TOL, "on the rim at {t}: {b:?}");
            }
        }
    }

    #[test]
    fn a_point_of_the_hints_beyond_the_ranges_starts_no_branch() {
        // The plane z = 1 over |x|, |y| ≤ 1 and the cylinder of radius 2 about z: their circle lies beyond the range of
        // the plane, and so does the point of the hints on it.
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)),
            uv_b: Box2::new(Vec2::new(0.0, -5.0), Vec2::new(TAU, 5.0)),
            space: Box3::new(Vec3::new(-3.0, -3.0, -5.0), Vec3::new(3.0, 3.0, 5.0)),
        };
        let hints = Hints {
            through: vec![Vec3::new(2.0, 0.0, 1.0)],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = traced(&plane, &cylinder, &region, &hints, TOL).expect("nothing to trace");
        assert!(x.branches.is_empty(), "{:?}", x.branches.len());
    }

    /// Two tori about parallel axes along y through (0, ·, 20) and (0, ·, 8), with the same circle of tube (radius 2
    /// about the origin, in the plane x = 0) at u = 0 with the same v: they touch along it and turn away from it about
    /// their axes, the second faster. The search region: u over [0, `u`] on both and v over the ranges given.
    fn tori_on_one_tube(u: f64, v_a: (f64, f64), v_b: (f64, f64)) -> (Surface, Surface, SearchRegion) {
        let torus = |height: f64| {
            let f = Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Y, -Vec3::Z).expect("not parallel");
            Surface::Torus(Torus::new(f, height, 2.0))
        };
        let (a, b) = (torus(20.0), torus(8.0));
        let uv_a = Box2::new(Vec2::new(0.0, v_a.0), Vec2::new(u, v_a.1));
        let uv_b = Box2::new(Vec2::new(0.0, v_b.0), Vec2::new(u, v_b.1));
        let space = a.bounding_box(uv_a).intersection(&b.bounding_box(uv_b)).expanded(TOL);
        (a, b, SearchRegion { uv_a, uv_b, space })
    }

    /// The common circle of the tube of [`tori_on_one_tube`] over v in [v0, v1] as a known tangential branch, with
    /// its ends as the points of the hints.
    fn known_tube(a: &Surface, (v0, v1): (f64, f64)) -> Hints {
        let curve = a.parameter_line(ParameterAxis::V, 0.0).expect("a circle of the tube");
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
        Hints {
            through: vec![curve.eval(v0), curve.eval(v1)],
            known: vec![crate::IntersectionBranch {
                curve,
                pcurve_a: line.clone(),
                pcurve_b: line,
                t0: v0,
                t1: v1,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Tangential,
                deviation: LINEAR_RESOLUTION,
            }],
            touching: Vec::new(),
            ..Hints::default()
        }
    }

    #[test]
    fn a_tangent_generator_ends_at_one_point_only_between_opposite_rims() {
        // The plane x = 1 and the unit cylinder touch along (1, 0, z).
        // The plane covers positive z. Vary how much of z the cylinder covers.
        let plane_frame = Frame::new(Vec3::X, Vec3::X, Vec3::Y).expect("a frame");
        let plane = Surface::Plane(Plane::new(plane_frame));
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let cylinder = Surface::Cylinder(Cylinder::new(axis, 1.0));
        let ends = |lo, hi, through: Vec<Vec3>| {
            let region = SearchRegion {
                uv_a: Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 1.0)),
                uv_b: Box2::new(Vec2::new(-1.0, lo), Vec2::new(1.0, hi)),
                space: Box3::new(Vec3::new(0.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)),
            };
            let hints = Hints {
                through,
                ..Hints::default()
            };
            let search = Search::new(&plane, &cylinder, &region, &hints, TOL).expect("two regular surfaces");
            let at = search.through(Vec3::X);
            let across = search.reaches(&at).1;
            search.opposite_rim_touch(&at, across).map(|p| p.position)
        };
        assert_eq!(ends(-1.0, 0.0, vec![Vec3::X, Vec3::X]), Some(Vec3::X));
        assert_eq!(ends(-1.0, 0.0, Vec::new()), None);
        assert_eq!(ends(-1.0, 1.0, vec![Vec3::X]), None);
        assert_eq!(ends(0.0, 1.0, vec![Vec3::X]), None);
    }

    #[test]
    fn a_transverse_rim_accounts_only_for_candidates_beyond_the_ranges_within_its_tolerance() {
        // The two unit squares share the x axis. A slight tilt keeps a nearby point
        // close to both planes even when it is beyond the two squares.
        const TILT: f64 = 0.1;
        const PAIR: f64 = 2.0 * LINEAR_RESOLUTION;
        let plane = |n| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, n, Vec3::X).expect("a frame")));
        let a = plane(Vec3::Z);
        let b = plane((Vec3::Z + Vec3::Y * TILT).normalized().expect("nonzero"));
        let square = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let region = SearchRegion {
            uv_a: square,
            uv_b: square,
            space: Box3::new(-Vec3::Z, Vec3::new(1.0, 1.0, 1.0)),
        };
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let hints = Hints {
            through: vec![Vec3::ZERO, Vec3::X],
            known: vec![crate::IntersectionBranch {
                curve: Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
                pcurve_a: line.clone(),
                pcurve_b: line,
                t0: 0.0,
                t1: 1.0,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Transversal,
                deviation: LINEAR_RESOLUTION,
            }],
            ..Hints::default()
        };
        let search = Search::new(&a, &b, &region, &hints, PAIR).expect("two patches");
        let accounted_for = |y| {
            let uv = Vec2::new(0.5, y);
            let point = GuidePoint {
                position: a.eval(uv.x, uv.y),
                uv_a: uv,
                uv_b: uv,
            };
            search.on_touch(&point, 1.0, &[], &hints)
        };
        let gap = PAIR + LINEAR_RESOLUTION / 2.0;
        assert!(accounted_for(-gap));
        assert!(!accounted_for(gap));
        assert!(!accounted_for(-LINEAR_RESOLUTION));
        assert!(!accounted_for(-2.0 * gap));
    }

    #[test]
    fn tori_on_one_tube_whose_ranges_meet_on_it_in_a_point_touch_there_only() {
        // The ranges meet on the tube at v = 0 only: the surfaces touch along the tube, but within the ranges just in
        // that point, which is no failure; beside it the second torus turns away to the inside of the first.
        let (a, b, region) = tori_on_one_tube(0.5, (0.0, 1.0), (-1.0, 0.0));
        let x = a
            .intersect(&b, &region, &Hints::default(), TOL)
            .expect("the touch along the rim explains the point");
        assert!(
            x.branches.iter().all(|br| br.contact == Contact::Tangential),
            "{:?}",
            x.branches
        );
    }

    #[test]
    fn a_blend_touching_its_support_along_a_contact_curve_off_its_rims_touches_there_only() {
        // The round between the front plane y = 0 and the top plane z = 10, its radius growing from 1 to 3 along x in
        // [0, 10], touches the front plane along x ↦ (x, 0, 9 − x / 5) at v = −v_c. A face of the front plane up to
        // z = 7 meets the round on that contact curve only at x = 10, the corner of both ranges.
        use crate::surface_test_support::{growing_blend, plane};
        let (blend, front) = (growing_blend(), plane(Vec3::ZERO, -Vec3::Y));
        let Surface::Blend(b) = &blend else {
            unreachable!("a blend surface")
        };
        let (contact, _, _) = b.contact_pcurves(SupportSide::Left, 0.0, 10.0).expect("cross sections");
        let v_c = -contact.eval(5.0).y;
        let intersect = |v0: f64| {
            let uv_a = Box2::new(Vec2::new(0.0, v0), Vec2::new(10.0, v_c));
            let uv_b = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(10.0, 7.0));
            // Each box grown before they meet, as the intersection of two faces does: the boxes touch at z = 7, where
            // a rounding of the box of the round can part them.
            let space = blend
                .bounding_box(uv_a)
                .expanded(TOL)
                .intersection(&front.bounding_box(uv_b).expanded(TOL));
            blend.intersect(&front, &SearchRegion { uv_a, uv_b, space }, &Hints::default(), TOL)
        };
        // The special case: the range of the round ends at the contact curve, a rim of the region carries the touch.
        let on_rim = intersect(-v_c).expect("the touch along the rim explains the corner");
        // The general case: the range of the round reaches beyond the contact curve, as the box of a face of a round
        // whose cross section spans a different angle along the edge does; no rim carries the touch, its contact
        // curve does. Before, the corner failed as `Tangential`, and the touch about its end looked beyond the domain
        // of the contact curve.
        let beyond = intersect(-v_c - 0.2).expect("the touch along the contact curve explains the corner");
        assert_eq!(
            on_rim.branches.len(),
            beyond.branches.len(),
            "{on_rim:?} against {beyond:?}"
        );
        assert!(
            beyond.branches.iter().all(|br| br.contact == Contact::Tangential),
            "{beyond:?}"
        );
        assert_eq!(
            on_rim.points.len(),
            beyond.points.len(),
            "{on_rim:?} against {beyond:?}"
        );
    }

    #[test]
    fn a_known_touch_along_the_tube_is_kept_and_nothing_is_found_beside_it() {
        // Within |v| ≤ 0.5 and u ≤ 0.5 on the second torus the tori meet only along the tube: its circles of the tube
        // are moved towards its axis against those of the first by up to about 0.7 there, and cross them near v = ±π/2.
        let (a, b, region) = tori_on_one_tube(0.5, (-1.0, 1.0), (-0.5, 0.5));
        let hints = known_tube(&a, (-0.5, 0.5));
        let x = a
            .intersect(&b, &region, &hints, TOL)
            .expect("the strip holds the touch");
        assert_eq!(x.branches.len(), 1, "{:?}", x.branches);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
    }

    #[test]
    fn a_branch_beside_a_known_touch_is_found() {
        // The circles of the tube of the second torus (ρ_b = 8 + 2 · cos v from its axis) turn into the tube of the
        // first and leave it on its inner side, where their distance from the axis of the first, √(ρ_b² + 144 + 24 ·
        // ρ_b · cos u), falls to 20 − 2 · cos v: a branch across |v| ≤ 0.5 at u ≈ 1.2, cut in two where the range of
        // the first ends at v = ±3 on its inner side, mirror images in y, beside the known touch.
        let (a, b, region) = tori_on_one_tube(1.5, (-3.0, 3.0), (-0.5, 0.5));
        let hints = known_tube(&a, (-0.5, 0.5));
        let x = a
            .intersect(&b, &region, &hints, TOL)
            .expect("the strip holds the touch");
        on_both(&a, &b, &x);
        assert_eq!(x.branches.len(), 3, "{:?}", x.branches);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
        let (_, c) = sin_cos(0.5);
        let rho = 8.0 + 2.0 * c;
        let inner = 20.0 - 2.0 * c;
        let expected = acos((inner * inner - rho * rho - 144.0) / (24.0 * rho));
        for br in &x.branches[1..] {
            assert_eq!(br.contact, Contact::Transversal);
            let on_rim = [br.t0, br.t1]
                .map(|t| br.pcurve_b.eval(t))
                .into_iter()
                .find(|uv| (uv.y.abs() - 0.5).abs() < 1e-9)
                .expect("an end on the rim v = ±0.5 of the second torus");
            assert!((on_rim.x - expected).abs() < 1e-6, "{on_rim:?} against u = {expected}");
        }
        let side = |br: &crate::IntersectionBranch| br.curve.eval((br.t0 + br.t1) / 2.0).y;
        assert!(
            side(&x.branches[1]) * side(&x.branches[2]) < 0.0,
            "one branch on each side"
        );
    }

    #[test]
    fn a_strip_holds_boxes_within_its_radius_and_away_from_its_ends() {
        // The line along x over [0, 10], 1 wide on [0, 5] and 0.25 wide on [5, 10].
        let strip = Strip::new(
            Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
            vec![(0.0, 1.0), (2.5, 1.0), (5.0, 1.0), (7.5, 0.25), (10.0, 0.25)],
        );
        let cube = |x: f64, y: f64, half: f64| {
            Box3::new(
                Vec3::new(x - half, y - half, -half),
                Vec3::new(x + half, y + half, half),
            )
        };
        assert!(strip.holds(&cube(2.0, 0.3, 0.1)));
        assert!(
            !strip.holds(&cube(2.0, 0.9, 0.1)),
            "beyond the radius less half the diagonal"
        );
        assert!(!strip.holds(&cube(8.0, 0.3, 0.1)), "where the strip is narrower");
        assert!(!strip.holds(&cube(5.1, 0.3, 0.1)), "between a wide and a narrow sample");
        assert!(!strip.holds(&cube(0.05, 0.0, 0.1)), "at the end of the range");
    }

    #[test]
    fn a_strip_keeps_the_points_of_its_samples_and_holds_a_box_as_with_the_curve_evaluated_per_box() {
        // A circle of radius 2 over most of a turn, with radii that change from sample to sample, so that the samples
        // within half the diagonal of a foot narrow the strip there.
        let circle = Curve::Circle(pm_geometry::Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let samples: Vec<(f64, f64)> = (0..=24)
            .map(|k| {
                let t = 6.0 * f64::from(k) / 24.0;
                (t, 0.2 + 0.15 * f64::from(k % 3))
            })
            .collect();
        let strip = Strip::new(circle.clone(), samples.clone());
        for (&(t, _), point) in samples.iter().zip(&strip.points) {
            assert_eq!(*point, circle.eval(t));
        }
        // The general case: the radii gathered with the curve evaluated at every sample for the box.
        let reference = |b: &Box3| {
            let half = b.diagonal() / 2.0;
            let (t0, t1) = (samples[0].0, samples[samples.len() - 1].0);
            let (t, distance) = project(&circle, b.center(), t0, t1);
            if !is_longer_than(&circle, t0.min(t), t0.max(t), half)
                || !is_longer_than(&circle, t1.min(t), t1.max(t), half)
            {
                return false;
            }
            let foot = circle.eval(t);
            let radius = samples
                .windows(2)
                .filter(|w| Range::new(w[0].0, w[1].0).holds(t) == Placement::Within)
                .flat_map(|w| [w[0].1, w[1].1])
                .chain(
                    samples
                        .iter()
                        .filter(|&&(s, _)| circle.eval(s).dist(foot) <= half)
                        .map(|&(_, r)| r),
                )
                .fold(f64::INFINITY, f64::min);
            distance + half <= radius
        };
        let mut held = 0;
        for i in 0..40 {
            let (s, c) = sin_cos(TAU * f64::from(i) / 40.0);
            for (radial, half) in [(1.9, 0.05), (2.1, 0.08), (2.0, 0.2), (2.3, 0.02), (1.6, 0.1)] {
                let at = Vec3::new(c * radial, s * radial, 0.0);
                let b = Box3::new(at - Vec3::new(half, half, half), at + Vec3::new(half, half, half));
                assert_eq!(
                    strip.holds(&b),
                    reference(&b),
                    "a box about {at:?} of half width {half}"
                );
                held += usize::from(strip.holds(&b));
            }
        }
        assert!(held > 0, "some boxes lie in the strip");
    }

    /// The rounds of radius 1 of two edges on the floor z = 0 that meet at the origin at a kink of `angle`: a torus
    /// (R = 20) about the vertical axis through (0, 20, 0), whose tube touches the floor along the circle through the
    /// origin with the tangent x there (the round of an arc), and a cylinder about the line through (0, 0, 1) turned by
    /// `angle` from x about z (the round of a line). Each over its quarter turn about the line on which it touches the
    /// floor and about 5 along its edge. They touch at the origin, where their intersection crosses itself; the smaller
    /// the angle, the closer their normals stay to each other around it (the eigenvalues of Q there are ±sin(angle)).
    fn rounds_at_a_kink(angle: f64) -> (Surface, Surface, SearchRegion) {
        let along = Frame::new(Vec3::new(0.0, 20.0, 1.0), Vec3::Z, -Vec3::Y).expect("not parallel");
        let torus = Surface::Torus(Torus::new(along, 20.0, 1.0));
        let (s, c) = sin_cos(angle);
        let across = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::new(c, s, 0.0), -Vec3::Z).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(across, 1.0));
        let uv_a = Box2::new(Vec2::new(-0.25, -0.75 * PI), Vec2::new(0.25, -0.25 * PI));
        let uv_b = Box2::new(Vec2::new(-PI / 4.0, -5.0), Vec2::new(PI / 4.0, 5.0));
        let space = torus
            .bounding_box(uv_a)
            .intersection(&cylinder.bounding_box(uv_b))
            .expanded(TOL);
        (torus, cylinder, SearchRegion { uv_a, uv_b, space })
    }

    #[test]
    fn a_shallow_crossing_given_by_the_hints_is_resolved_within_the_limit_of_pairs() {
        // At a kink of 15° the normal cones about the crossing separate only for pieces smaller than about a quarter
        // of their distance from it, which cost the general way more pairs than the limit; the ball about the point
        // of the hints holds them, and without a hint the general way finds that ball itself about the pair it marks
        // as a candidate of a tangency: the same junction with four half branches, within the limit.
        let (a, b, region) = rounds_at_a_kink(15f64.to_radians());
        let general = traced_generally(&a, &b, &region, &Hints::default(), TOL).expect("the ball found by the search");
        assert_eq!(general.branches.len(), 4, "{:?}", general.branches.len());
        assert_eq!(general.points.len(), 1, "{:?}", general.points);
        assert_eq!(general.points[0].kind, PointKind::Junction);
        // Where the critical point lies, within the zone of the crossing: there the surfaces lie within the
        // tolerance of each other, and the solver stops.
        let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("the ranges overlap");
        let at = search.critical_near(Vec3::ZERO);
        assert!(
            general.points[0].position.length() <= search.zone_radius(&at),
            "{:?}",
            general.points[0]
        );
        // The implicit way subdivides the torus alone (the cylinder enters by its distance), in one parameter plane
        // instead of pairs of two: it reaches the crossing as a suspicious leaf within the limit even without the
        // point of the hints.
        let implicit = traced(&a, &b, &region, &Hints::default(), TOL).expect("within the limit of pieces");
        assert_eq!(implicit.branches.len(), 4, "{:?}", implicit.branches.len());
        assert_eq!(implicit.points.len(), 1, "{:?}", implicit.points);
        assert_eq!(implicit.points[0].kind, PointKind::Junction);
        let hints = Hints {
            through: vec![Vec3::ZERO],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let x = a.intersect(&b, &region, &hints, TOL).expect("the crossing is resolved");
        on_both(&a, &b, &x);
        // The point of the hints is the junction, at which the branches end.
        assert_eq!(x.points[0].kind, PointKind::Junction, "{:?}", x.points);
        let ends: usize = x
            .branches
            .iter()
            .map(|br| match br.ends {
                BranchEnds::Open(s, e) => usize::from(s == 0) + usize::from(e == 0),
                BranchEnds::Closed => 0,
            })
            .sum();
        assert_eq!(ends, 4, "four half branches end at the crossing: {:?}", x.branches);
    }

    #[test]
    fn the_ball_about_a_crossing_reaches_beyond_its_zone_and_there_is_no_zone_about_a_touch_along_a_curve() {
        let (a, b, region) = rounds_at_a_kink(15f64.to_radians());
        let hints = Hints {
            through: vec![Vec3::new(0.0, 0.0, 1e-3)],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("the ranges overlap");
        let zones = search.point_zones(&hints);
        assert_eq!(zones.len(), 1);
        let (point, KnownTouch::Ball(ball)) = zones[0].clone() else {
            panic!("a ball: {:?}", zones[0].1);
        };
        assert!(
            point.position.length() <= TOL,
            "at the critical point: {:?}",
            point.position
        );
        assert!(
            ball.radius > 10.0 * search.zone_radius(&point),
            "{} against the zone {}",
            ball.radius,
            search.zone_radius(&point)
        );
        // The torus on the plane z = 0 touches it along its bottom circle (v = −π/2): Q has an eigenvalue zero along
        // the circle, a strip's case.
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            uv_b: region.uv_a,
            space: region.space,
        };
        let search = Search::new(&plane, &a, &region, &hints, TOL).expect("the ranges overlap");
        assert!(search.point_zones(&hints).is_empty());
        // Nor a capsule where the caller gives the point as touching: the circle bends away from the null direction,
        // but the valley across it is the circle, along which the surfaces never part.
        let touching = Hints {
            touching: vec![0],
            ..hints
        };
        assert!(search.point_zones(&touching).is_empty());
    }

    /// The round of the edge of a unit box between its side y = 0 and its top z = 1 as a patch, quadratic both ways,
    /// that ends touching both planes: (u, v² R(u), 1 − (1 − v)² R(u)) over [0, 1]², with the width
    /// R(u) = 0.5 + 0.4 u (1 − u) of the round. Its rim v = 1 lies in the top, its rim v = 0 in the side.
    fn round_patch() -> Surface {
        // The widths at the control points along the edge: R(u) in the Bernstein basis.
        let widths = [0.5, 0.7, 0.5];
        let points = widths
            .iter()
            .enumerate()
            .flat_map(|(i, &r)| {
                let x = i as f64 / 2.0;
                [Vec3::new(x, 0.0, 1.0 - r), Vec3::new(x, 0.0, 1.0), Vec3::new(x, r, 1.0)]
            })
            .collect();
        let quadratic = std::sync::Arc::new(
            pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"),
        );
        let patch = pm_geometry::NurbsSurface::new(quadratic.clone(), quadratic, points, Vec::new()).expect("regular");
        Surface::Nurbs(std::sync::Arc::new(patch))
    }

    /// The side of a pocket sunk 0.5 into a cone along its normals: the ruled surface between a cubic on the cone 0.5
    /// inside and the same cubic, in the parameter plane, on the cone itself, with a knot of both at the middle of u. A
    /// cone inside crosses the offset of that side in one curve from its first ruling to its last. The leaves of the
    /// offset beside the rulings at the knot and at the end have no patch there, so the rulings are searched along the
    /// exact line: over a line of constant u the sections, curves on cones, are asked for the bounds of their
    /// derivatives at a single parameter. Without them the rulings stayed undecided.
    #[test]
    fn a_cone_cuts_the_offset_of_a_wall_between_curves_on_cones_with_no_ruling_left_undecided() {
        use pm_geometry::{
            Cone, LoftBlend, LoftSection, LoftSurface, NurbsCurve2, OffsetSurface, SectionMap, SurfaceCurve,
        };
        let half_angle = 0.1;
        let cone = |depth: f64| {
            let radius = 10.0 - depth / sin_cos(half_angle).1;
            Surface::Cone(Cone::new(Frame::WORLD, radius, half_angle))
        };
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = [(0.0, 0.0), (0.0, -0.3), (0.05, -0.8), (0.1, -1.0), (0.13, -1.0)];
        let points = points.map(|(u, v)| Vec2::new(u, v - 24.0)).to_vec();
        let along = PCurve::Nurbs2(Arc::new(
            NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let section = |depth: f64| {
            let map = SectionMap::Affine {
                t_start: 0.0,
                t_end: 1.0,
            };
            let curve = SurfaceCurve::new(cone(depth), along.clone());
            LoftSection::new(Curve::Surface(Arc::new(curve)), map)
        };
        let side = LoftSurface::new(vec![section(0.5), section(0.0)], LoftBlend::new(&[0.0, 1.0]));
        let wall = OffsetSurface::on(Surface::Loft(Arc::new(side)), -0.5).expect("a side carries an offset");
        let (inside, wall) = (cone(0.25), Surface::Offset(Arc::new(wall)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-PI, -36.0), Vec2::new(PI, 0.0)),
            uv_b: Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, -36.0), Vec3::new(10.0, 10.0, 0.0)),
        };
        let x = inside
            .intersect(&wall, &region, &Hints::default(), 2.0 * TOL)
            .expect("one crossing");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        on_both(&inside, &wall, &x);
        assert_eq!(x.branches.len(), 1, "{:?}", x.points);
        let BranchEnds::Open(start, end) = x.branches[0].ends else {
            panic!("a branch across the wall, got {:?}", x.branches[0].ends);
        };
        let mut rulings = [start, end].map(|i| x.points[i].uv_b.x);
        rulings.sort_by(f64::total_cmp);
        assert!(
            same_parameter(rulings[0], 0.0) && same_parameter(rulings[1], 1.0),
            "from the first ruling to the last, got {rulings:?}"
        );
    }

    /// A cylinder of radius 2 whose top line is the axis of a cone (half angle 55.8°, its apex 4.75 above its base of
    /// radius 7) passes through the apex: it cuts the nappe below the apex in one loop that leaves the apex along one
    /// line of the cone and comes back to it along another. The apex is a pole of the cone, and the branch ends on it
    /// at both ends: nothing is left to explain a shortest step before it. A hole of library part 00039440, whose
    /// search failed there as a touch along a curve nobody knew.
    #[test]
    fn a_branch_through_the_apex_of_a_cone_ends_on_the_apex_at_both_ends() {
        use pm_geometry::{Cone, Cylinder};
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::from_axes(Vec3::new(0.0, 100.0, -2.0), Vec3::X, Vec3::Z, -Vec3::Y),
            2.0,
        ));
        let half_angle = 0.9742953442750695;
        let cone = Surface::Cone(Cone::new(
            Frame::from_axes(Vec3::new(0.0, 85.0, 0.0), Vec3::Z, Vec3::X, -Vec3::Y),
            7.0,
            half_angle,
        ));
        // The apex: where the radius 7 has run out along the axis, at the slant length 7 / sin of the half angle.
        let (sin, cos) = sin_cos(half_angle);
        let apex = Vec3::new(0.0, 85.0 + 7.0 * cos / sin, 0.0);
        let slant = 7.0 / sin;
        let tol = 2.0 * TOL;
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-TAU, 0.0), Vec2::new(TAU, 100.01)),
            uv_b: Box2::new(Vec2::new(-FRAC_PI_2, -slant), Vec2::new(3.0 * FRAC_PI_2, 0.0)),
            space: Box3::new(
                Vec3::new(-2.0 - tol, 85.0 - tol, -4.0 - tol),
                Vec3::new(2.0 + tol, apex.y + tol, tol),
            ),
        };
        let x = cylinder
            .intersect(&cone, &region, &Hints::default(), tol)
            .expect("the loop through the apex");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        on_both(&cylinder, &cone, &x);
        assert_eq!(x.branches.len(), 1, "{:?}", x.points);
        let BranchEnds::Open(start, end) = x.branches[0].ends else {
            panic!("a branch from the apex to the apex, got {:?}", x.branches[0].ends);
        };
        for point in [start, end].map(|i| &x.points[i]) {
            assert_eq!(point.kind, PointKind::Boundary(Some(DomainLimit::Pole)));
            assert!(point.position.dist(apex) <= tol, "{:?}", point.position);
        }
        // The loop reaches the bottom of the cylinder, 4 below the axis of the cone.
        let lowest = (0..=64)
            .map(|k| {
                let branch = &x.branches[0];
                branch
                    .curve
                    .eval(branch.t0 + (branch.t1 - branch.t0) * f64::from(k) / 64.0)
                    .z
            })
            .fold(0.0, f64::min);
        assert!((lowest + 4.0).abs() < 1e-2, "{lowest}");
    }

    /// A cylinder of radius 2.5 beside the axis of a torus (R = 3.5, r = 1) by `offset` along y, and the tip of their
    /// lens near x: on the axis it would touch the inner equator of the torus all round; beside it, it enters the tube
    /// on the side of y by up to the offset and stays clear of it on the other. The surfaces cross in a lens about the
    /// half of the equator on the side of y, as high as √(2 · offset) at its middle, with its tips at the two points
    /// of the equator the cylinder still passes through, near ±x. The gap along the equator is −offset · sin of the
    /// angle from x: it crosses zero at a tip, a turn of the band of the crest along the equator, at a slope of
    /// offset / 2.5 along the equator, and stays within the tolerance for tol / offset of a radian about it.
    fn cylinder_off_the_axis_of_a_torus(offset: f64) -> (Surface, Surface, Vec3) {
        use pm_geometry::Cylinder;
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.5, 1.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, offset, 0.0), Vec3::Z), 2.5));
        // The tip near x: the point of the equator (radius 2.5) at the distance 2.5 from the axis of the cylinder,
        // where 2.5 · sin of its angle is half the offset.
        let y = offset / 2.0;
        let tip = Vec3::new(sqrt(2.5 * 2.5 - y * y), y, 0.0);
        (torus, cylinder, tip)
    }

    #[test]
    fn a_lens_too_flat_at_its_tip_for_a_guide_ends_both_its_sides_in_the_turn_of_its_crest() {
        const OFFSET: f64 = 5e-4;
        let (torus, cylinder, tip) = cylinder_off_the_axis_of_a_torus(OFFSET);
        let hints = Hints {
            through: vec![tip],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        // The cylinder from an angle of −1.3 about its axis, the torus about its inner equator at v = π. The tip lies
        // at the angle −OFFSET / 5 of the cylinder.
        let region = |to: f64| SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.8, PI - 1.0), Vec2::new(3.6, PI + 1.0)),
            uv_b: Box2::new(Vec2::new(-1.3, -1.0), Vec2::new(to, 1.0)),
            space: Box3::new(Vec3::new(-4.0, -4.0, -2.0), Vec3::new(4.0, 4.0, 2.0)),
        };
        // The range of the cylinder cut off 5 · 10⁻⁴ of a radian beyond the tip, within the zone of the turn: what
        // the range holds of the lens lies within the tolerance of both surfaces, and the surfaces touch there in
        // the tip. A fillet of library part 00772675, whose search failed there.
        let cut = torus
            .intersect(&cylinder, &region(-OFFSET / 5.0 + 5e-4), &hints, TOL)
            .expect("the touch in the tip");
        assert!(
            cut.branches.is_empty() && cut.uncertain.is_empty(),
            "{:?}",
            cut.branches.len()
        );
        assert_eq!(cut.points.len(), 1);
        assert_eq!((cut.points[0].kind, cut.points[0].hint), (PointKind::Touching, Some(0)));
        // Over a range that holds a part of the lens: its two sides, each from the rim of the range into the tip,
        // joined there.
        let wide = torus
            .intersect(&cylinder, &region(1.3), &hints, TOL)
            .expect("both sides of the lens");
        assert!(wide.uncertain.is_empty(), "{:?}", wide.uncertain);
        on_both(&torus, &cylinder, &wide);
        assert_eq!(wide.branches.len(), 2);
        let at_tip: Vec<usize> = (0..wide.points.len())
            .filter(|&i| wide.points[i].position.dist(tip) <= TOL)
            .collect();
        assert_eq!(at_tip.len(), 1, "{:?}", wide.points);
        let junction = &wide.points[at_tip[0]];
        assert_eq!((junction.kind, junction.hint), (PointKind::Junction, Some(0)));
        let mut sides = Vec::new();
        for branch in &wide.branches {
            let BranchEnds::Open(start, end) = branch.ends else {
                panic!("a side of the lens is open");
            };
            assert!(
                (start == at_tip[0]) != (end == at_tip[0]),
                "one end in the tip: {start}, {end}"
            );
            let middle = branch.curve.eval((branch.t0 + branch.t1) / 2.0);
            sides.push(middle.z);
        }
        assert!(
            sides[0] * sides[1] < 0.0,
            "one side above the equator and one below: {sides:?}"
        );
        // The general case: an offset a hundred times as large, whose lens a guide passes at its tip (the gap passes
        // the tip at a slope of 0.02, above √(tol · curvature across)). The branch runs round the tip, and is the
        // same curve there: through the tip, from below the equator to above it.
        let (torus, cylinder, tip) = cylinder_off_the_axis_of_a_torus(100.0 * OFFSET);
        let round = torus
            .intersect(
                &cylinder,
                &region(1.3),
                &Hints {
                    through: vec![tip],
                    ..hints
                },
                TOL,
            )
            .expect("the lens round its tip");
        assert!(round.uncertain.is_empty(), "{:?}", round.uncertain);
        on_both(&torus, &cylinder, &round);
        let through_tip = round
            .points
            .iter()
            .filter(|p| p.hint == Some(0) && p.position.dist(tip) <= TOL)
            .count();
        assert_eq!(through_tip, 1, "{:?}", round.points);
        let ends_at_tip: usize = round
            .branches
            .iter()
            .map(|b| match b.ends {
                BranchEnds::Open(s, e) => [s, e].iter().filter(|&&i| round.points[i].hint == Some(0)).count(),
                BranchEnds::Closed => 0,
            })
            .sum();
        assert_eq!(
            ends_at_tip,
            2,
            "the curve passes the tip, split there: {:?}",
            round.branches.len()
        );
    }

    /// The round of radius 2 of the edge of a box lies on the cylinder of that radius about its axis: over the range
    /// they share, the surfaces lie on each other, a region of the result. Points of the hints in the region change
    /// nothing of that: they are points of both surfaces, and no singular points of their own. A fillet of library
    /// part 00838448, whose round lay on a cylinder face of the part and was asked through the corners of its face,
    /// failed there as surfaces lying on each other.
    #[test]
    fn surfaces_that_lie_on_each_other_are_a_region_also_through_points_of_the_hints() {
        use pm_geometry::Cylinder;
        let round = crate::surface_test_support::box_blend();
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X, Vec3::Z).expect("not parallel"),
            2.0,
        ));
        // On the front y = 0 and on the top z = 10, where the round begins and ends across.
        let on = [Vec3::new(3.0, 0.0, 8.0), Vec3::new(7.0, 2.0, 10.0)];
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -FRAC_PI_2 / 2.0), Vec2::new(10.0, FRAC_PI_2 / 2.0)),
            uv_b: Box2::new(Vec2::new(-TAU - 0.2, 2.0), Vec2::new(-3.0 * FRAC_PI_2 + 0.2, 8.0)),
            space: Box3::new(Vec3::new(-1.0, -1.0, 7.0), Vec3::new(11.0, 3.0, 11.0)),
        };
        // The general case: nothing known.
        let alone = round
            .intersect(&cylinder, &region, &Hints::default(), TOL)
            .expect("a region");
        assert_eq!(
            (alone.regions.len(), alone.branches.len(), alone.points.len()),
            (1, 0, 0)
        );
        assert!(alone.uncertain.is_empty(), "{:?}", alone.uncertain);
        let hints = Hints {
            through: on.to_vec(),
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let through = round
            .intersect(&cylinder, &region, &hints, TOL)
            .expect("the same region");
        assert_eq!((through.regions.len(), through.branches.len()), (1, 0));
        assert!(through.uncertain.is_empty(), "{:?}", through.uncertain);
        assert_eq!(through.regions[0].orientation, alone.regions[0].orientation);
        let at_hints: Vec<Option<usize>> = through.points.iter().map(|p| p.hint).collect();
        assert_eq!(at_hints, vec![Some(0), Some(1)], "{:?}", through.points);
    }

    /// Two lofts from one circle of radius 3 to two circles of radius 1 a hundred below it and 5 apart (the numbers of
    /// library part 00184895, whose second loft could not be united with its first), with the common circle as the
    /// branch the caller knows: two tubes that lie within a few millimetres of each other over their whole length.
    fn lofts_from_one_circle() -> (Surface, Surface, SearchRegion, Hints) {
        use pm_geometry::{Circle, LoftBlend, LoftSection, LoftSurface, SectionMap};
        let circle = |c: Vec3, r: f64| Curve::Circle(Circle::new(frame(c, Vec3::Z), r));
        let top = circle(Vec3::new(-40.0, 0.0, 100.0), 3.0);
        let loft = |c: Vec3, (t_start, t_end): (f64, f64), length: f64| {
            let sections = vec![
                LoftSection::new(
                    top.clone(),
                    SectionMap::Affine {
                        t_start: TAU,
                        t_end: 0.0,
                    },
                ),
                LoftSection::new(circle(c, 1.0), SectionMap::Affine { t_start, t_end }),
            ];
            Surface::Loft(Arc::new(LoftSurface::new(sections, LoftBlend::new(&[0.0, length]))))
        };
        let (length_a, length_b) = (105.1655038655226, 103.72820028370725);
        let a = loft(
            Vec3::new(-72.45583495888444, 2.5302135109312918, 0.0),
            (6.211943677275375, -0.07124162990421112),
            length_a,
        );
        let b = loft(
            Vec3::new(-67.45888082378897, 2.355716027418789, 0.0),
            (6.20599810400334, -0.07718720317624594),
            length_b,
        );
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.01133845755317886, 0.0), Vec2::new(1.0, length_a)),
            uv_b: Box2::new(Vec2::new(-0.012284724928938173, 0.0), Vec2::new(1.0, length_b)),
            space: Box3::new(
                Vec3::new(-71.45890082378898, -3.00002, -2e-5),
                Vec3::new(-36.99998, 6.355736027418789, 100.00002),
            ),
        };
        // The circle runs against u of both lofts, once around over its period.
        let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(-1.0 / TAU, 0.0)));
        let hints = Hints {
            through: Vec::new(),
            known: vec![crate::IntersectionBranch {
                curve: top,
                pcurve_a: line.clone(),
                pcurve_b: line,
                t0: 0.0,
                t1: TAU,
                ends: BranchEnds::Closed,
                contact: Contact::Transversal,
                deviation: LINEAR_RESOLUTION,
            }],
            touching: Vec::new(),
            ..Hints::default()
        };
        (a, b, region, hints)
    }

    /// The lofts of [`lofts_from_one_circle`] cross along the common circle at 2.7° at most and touch on it at two
    /// points, on either side of the plane through the axes of both; from one of those points a second branch runs
    /// down to where the tubes part, two thirds of the way down, and up again to the other.
    ///
    /// The general way lays out 17,879 pairs for it: the pieces of two surfaces that lie this close over their whole
    /// range part only once they are as small as the gap between them, and along the 140 of a crossing at 20° and less
    /// every leaf is half a millimetre long. The search ends within its limit, with no region left undecided.
    #[test]
    fn two_lofts_from_one_circle_cross_along_it_and_in_a_branch_between_the_points_where_they_touch_on_it() {
        let (a, b, region, hints) = lofts_from_one_circle();
        let x = a
            .intersect(&b, &region, &hints, 2.0 * TOL)
            .expect("two branches and two junctions");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        on_both(&a, &b, &x);
        let junctions: Vec<Vec3> = x
            .points
            .iter()
            .filter(|p| p.kind == PointKind::Junction)
            .map(|p| p.position)
            .collect();
        assert_eq!(
            (x.branches.len(), x.points.len(), junctions.len()),
            (2, 2, 2),
            "{:?}",
            x.points
        );
        // The junctions lie on the circle the caller knows, one on either side: the critical points the search finds
        // for them lie up to 4 · 10⁻⁵ beside it, as near as the zone of a crossing this flat places them.
        let top = &hints.known[0].curve;
        for p in &junctions {
            assert!(project(top, *p, 0.0, TAU).1 < 1e-9, "a junction off the circle: {p:?}");
        }
        assert!(junctions[0].y * junctions[1].y < 0.0, "{junctions:?}");
        // The circle as known, and the second branch from junction to junction through the lowest point it reaches.
        assert!(x.branches.iter().any(|br| br.ends == BranchEnds::Closed));
        let second = x
            .branches
            .iter()
            .find(|br| matches!(br.ends, BranchEnds::Open(_, _)))
            .expect("an open branch");
        let lowest = (0..=64)
            .map(|k| {
                second
                    .curve
                    .eval(second.t0 + (second.t1 - second.t0) * f64::from(k) / 64.0)
                    .z
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            (lowest - 33.4).abs() < 0.5,
            "the second branch reaches down to {lowest}"
        );
    }

    #[test]
    fn a_plane_beside_the_axis_cuts_a_loft_below_and_above_the_height_at_which_its_ring_is_a_segment() {
        // Between an ellipse of 31 by 26.35 and a circle of radius 15.5, 62 above it, the half width of the rings along y
        // falls by 0.175 per unit of height. Carried on beyond the circle it is 4.5 at z = 124.857, nothing at 150.571 and
        // 4.5 again, with the ring turned over, at 176.286. The plane 4.5 beside the axis cuts the loft in a curve that
        // comes from below, turns at the first of these heights and goes back, and in one from above that turns at the last.
        use pm_geometry::{Circle, Ellipse, LoftBlend, LoftSection, LoftSurface, SectionMap};
        let (major, minor, radius, top, beside) = (31.0, 26.35, 15.5, 62.0, 4.5);
        let whole = |curve: Curve| {
            LoftSection::new(
                curve,
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: TAU,
                },
            )
        };
        let foot = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let ring = Curve::Circle(Circle::new(frame(Vec3::Z * top, Vec3::Z), radius));
        let loft = Surface::Loft(Arc::new(LoftSurface::new(
            vec![whole(foot), whole(ring)],
            LoftBlend::new(&[0.0, top]),
        )));
        // The heights up to which the plane is asked, about three times that of the loft beyond either end.
        let (low, high) = (-186.26736002790372, 248.26736002790372);
        let narrowing = (minor - radius) / top;
        let turns = [(minor - beside) / narrowing, (minor + beside) / narrowing];
        let reach = high - top;
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, low), Vec2::new(0.0, high)),
            uv_b: Box2::new(Vec2::new(-high, -high), Vec2::new(high, high)),
            space: Box3::new(Vec3::new(-major, -minor, 0.0), Vec3::new(major, minor, top)).expanded(reach),
        };
        for side in [Vec3::Y, -Vec3::Y] {
            let plane = Surface::Plane(Plane::new(
                Frame::new(side * beside, side, Vec3::X).expect("not parallel"),
            ));
            let x = loft
                .intersect(&plane, &region, &Hints::default(), TOL)
                .expect("a curve below and one above");
            assert!(x.uncertain.is_empty(), "{side:?}: {:?}", x.uncertain);
            on_both(&loft, &plane, &x);
            let mut heights: Vec<(f64, f64)> = x
                .branches
                .iter()
                .map(|branch| {
                    let space = branch.curve.bounding_box(branch.t0, branch.t1);
                    (space.min.z, space.max.z)
                })
                .collect();
            heights.sort_by(|a, b| a.0.total_cmp(&b.0));
            let [below, above] = heights[..] else {
                panic!("{side:?}: {heights:?}");
            };
            let expected = [(low, turns[0]), (turns[1], high)];
            for ((from, to), (low, high)) in [below, above].into_iter().zip(expected) {
                assert!(
                    (from - low).abs() < 0.1 && (to - high).abs() < 0.1,
                    "{side:?}: {heights:?}"
                );
            }
        }
    }

    /// Two lofts from one circle of radius 40 at a height of 96 to two circles of radius 16.5 and 19.4 on the ground,
    /// 20 to either side of the axis of the first (the numbers of a part whose two lofts could not be united), with
    /// the common circle as the branch the caller knows. The sections of each loft are mapped onto each other with a
    /// turn, 27° and 46°, so that its rulings are skew and its parameter lines not perpendicular.
    fn twisted_lofts_from_one_circle() -> (Surface, Surface, SearchRegion, Hints) {
        use pm_geometry::{Circle, LoftBlend, LoftSection, LoftSurface, SectionMap};
        let circle = |c: Vec3, r: f64| Curve::Circle(Circle::new(frame(c, Vec3::Z), r));
        let top = circle(Vec3::new(0.0, 0.0, 96.0), 39.94962458024798);
        let section = |curve: &Curve, t_start: f64, t_end: f64| {
            LoftSection::new(curve.clone(), SectionMap::Affine { t_start, t_end })
        };
        let (length_a, length_b) = (98.06948463190498, 98.0732563492699);
        let a = Surface::Loft(Arc::new(LoftSurface::new(
            vec![
                section(&top, TAU, 0.0),
                section(
                    &circle(Vec3::new(0.0, 20.04055428293954, 0.0), 16.46981194027853),
                    5.818222067116484,
                    -0.46496324006310186,
                ),
            ],
            LoftBlend::new(&[0.0, length_a]),
        )));
        let b = Surface::Loft(Arc::new(LoftSurface::new(
            vec![
                section(
                    &circle(Vec3::new(0.0, -20.059003239184353, 0.0), 19.3542489399182),
                    0.0,
                    TAU,
                ),
                section(&top, 5.4799078985271965, 11.763093205706783),
            ],
            LoftBlend::new(&[0.0, length_b]),
        )));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.0740011980120665, 0.0), Vec2::new(1.0, length_a)),
            uv_b: Box2::new(
                Vec2::new(-0.8721544297389238, 0.0),
                Vec2::new(1.0000000000000002, length_b),
            ),
            space: Box3::new(
                Vec3::new(-56.41945652052651, -39.94964458024798, -2e-5),
                Vec3::new(56.41945652052651, 59.303893520166184, 96.00002),
            ),
        };
        // The circle runs against u of the first loft and with u of the second, once around over its period.
        let hints = Hints {
            through: Vec::new(),
            known: vec![crate::IntersectionBranch {
                curve: top,
                pcurve_a: PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(-1.0 / TAU, 0.0))),
                pcurve_b: PCurve::Line2(Line2::new(
                    Vec2::new(0.12784557026107624, length_b),
                    Vec2::new(1.0 / TAU, 0.0),
                )),
                t0: 0.0,
                t1: TAU,
                ends: BranchEnds::Closed,
                contact: Contact::Transversal,
                deviation: LINEAR_RESOLUTION,
            }],
            touching: Vec::new(),
            ..Hints::default()
        };
        (a, b, region, hints)
    }

    /// The lofts of [`twisted_lofts_from_one_circle`] cross along the common circle and touch on it at two points,
    /// one on either side; a second branch runs from one of them down around the lower end of what the tubes share
    /// and up to the other. Towards each of the two points they cross ever more flatly, and over the last tenth of a
    /// millimetre before it they lie within the tolerance of each other: a touch along the crest there, from the
    /// circle to the border of its band, where the branch ends in a junction with it.
    ///
    /// The branch is one, at both ends: it was traced from the start beside one of the two crests, with the end
    /// fixed for the border of the touch there given to the direction that runs away from it (the tangent of the
    /// branch against the parameter line along the crest, which on these skew rulings has the other sign than the rate
    /// of the parameter), and came back with a piece of 20 mm off the second loft by 0.37 mm and a second copy of
    /// itself from another start; at the other crest, which has no start of its own, it ran on through the touch.
    #[test]
    fn two_twisted_lofts_from_one_circle_cross_in_one_branch_that_ends_at_the_touches_beside_the_points_they_share() {
        let (a, b, region, hints) = twisted_lofts_from_one_circle();
        let x = a
            .intersect(&b, &region, &hints, 2.0 * TOL)
            .expect("the circle, a branch and two touches");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        on_both(&a, &b, &x);
        // No branch deviates by more than the band of a touch: the piece off the second loft deviated by 0.37.
        for br in &x.branches {
            assert!(br.deviation < 2.0 * 2.0 * TOL, "a branch deviates by {}", br.deviation);
        }
        let kinds = |contact: Contact, closed: bool| {
            x.branches
                .iter()
                .filter(|br| br.contact == contact && (br.ends == BranchEnds::Closed) == closed)
                .collect::<Vec<_>>()
        };
        assert_eq!(x.branches.len(), 4, "{:?}", x.points);
        assert_eq!(kinds(Contact::Transversal, true).len(), 1, "the circle");
        let (second, touches) = (kinds(Contact::Transversal, false), kinds(Contact::Tangential, false));
        assert_eq!((second.len(), touches.len()), (1, 2), "one branch between two touches");
        let ends = |br: &crate::IntersectionBranch| match br.ends {
            BranchEnds::Open(start, end) => [start, end],
            BranchEnds::Closed => unreachable!("an open branch"),
        };
        // The branch ends in two junctions, one on either side, and in each a touch ends with it.
        let junctions = ends(second[0]);
        assert!(
            junctions.iter().all(|&j| x.points[j].kind == PointKind::Junction),
            "{:?}",
            x.points
        );
        assert!(x.points[junctions[0]].position.x * x.points[junctions[1]].position.x < 0.0);
        let top = &hints.known[0].curve;
        for &j in &junctions {
            let touch: Vec<_> = touches.iter().filter(|br| ends(br).contains(&j)).collect();
            assert_eq!(touch.len(), 1, "one touch ends in junction {j}");
            // Its other end lies on the circle, in the point the lofts share, a tenth of a millimetre on.
            let [other] = ends(touch[0])
                .map(|e| x.points[e])
                .iter()
                .filter(|p| p.kind != PointKind::Junction)
                .copied()
                .collect::<Vec<_>>()[..]
            else {
                panic!("a touch from the circle to the junction: {:?}", x.points);
            };
            assert!(matches!(other.kind, PointKind::Boundary(_)), "{other:?}");
            assert!(
                project(top, other.position, 0.0, TAU).1 < 1e-6,
                "{other:?} off the circle"
            );
            let length = other.position.dist(x.points[j].position);
            assert!(length > 0.05 && length < 0.2, "a touch {length} long");
        }
        // Between them it runs down to where the tubes part, 6 above the ground.
        let lowest = (0..=64)
            .map(|k| {
                let br = second[0];
                br.curve.eval(br.t0 + (br.t1 - br.t0) * f64::from(k) / 64.0).z
            })
            .fold(f64::INFINITY, f64::min);
        assert!((lowest - 5.9).abs() < 0.1, "the second branch reaches down to {lowest}");
    }

    /// The second branch of [`twisted_lofts_from_one_circle`] traced from beside the point on the right where the
    /// lofts touch, with the border of the touch there fixed as the end of the direction that runs away from it, as a
    /// wrong reading of the directions once gave it: the guide that way runs down, around and up to the point on the
    /// left, 250 mm on, and ends there, where it stopped. That end is a singular point to classify, not the point
    /// fixed; the other direction, without a zone, runs through the touch into the point on the right.
    #[test]
    fn a_branch_with_an_end_fixed_where_its_guide_does_not_come_ends_where_the_guide_stops() {
        let (a, b, region, hints) = twisted_lofts_from_one_circle();
        let tol = 2.0 * TOL;
        let search = Search::new(&a, &b, &region, &hints, tol).expect("a region to search");
        let start = GuidePoint {
            position: Vec3::new(39.63395522354847, -1.2486749216862207, 94.90323396526372),
            uv_a: Vec2::new(0.005592297524922152, 1.120409164462123),
            uv_b: Vec2::new(0.12311374921067236, 96.9528040942908),
        };
        let seed = search.seed(&start).expect("the lofts cut across beside the touch");
        // The border of the touch along the crest there, 0.14 below the circle, and the points the lofts share.
        let border = GuidePoint {
            position: Vec3::new(39.89322744609389, -1.2893795743552834, 95.86807990301634),
            uv_a: Vec2::new(0.005211505911006875, 0.13476391587268177),
            uv_b: Vec2::new(0.12273689004021616, 97.93848193369874),
        };
        let shared = [-1.0, 1.0].map(|side| Vec3::new(side * 39.92918110558, -1.27788901394, 96.0));
        let zone = Some(TouchZone {
            length: 0.05,
            foot: 0.05,
            end: Some(border),
        });
        // The parameter along the first loft falls ahead, towards the border: the direction behind runs away from it.
        let node = search.pair.node(seed, 0.0).expect("a node at the seed");
        assert!(node.rate_a.x < 0.0, "{:?}", node.rate_a);
        let Walked {
            branch: walked,
            singular,
            ..
        } = search.branch_with(seed, [zone, None]).expect("a branch");
        let raw = walked.expect("the guide takes steps both ways");
        assert!(raw.deviation < 2.0 * tol, "the branch deviates by {}", raw.deviation);
        for (end, point) in [(0, shared[0]), (1, shared[1])] {
            let at = end_point(&raw, end).position;
            assert!(at.dist(point) < 1e-3, "end {end} at {at:?}");
            let stopped = singular
                .iter()
                .find(|&&(e, _)| e == end)
                .map(|&(_, p)| p)
                .expect("a singular point at the end");
            assert!(stopped.dist(point) < 1e-3, "end {end} stopped at {stopped:?}");
            assert!(!ended_in([zone, None][end], stopped, tol), "end {end}");
        }
        assert!(ended_in(zone, border.position, tol) && !ended_in(None, border.position, tol));
    }

    #[test]
    fn what_runs_through_a_point_is_the_branch_of_the_whole_search_through_it_and_nothing_else() {
        use crate::lying_tests::costed;
        // The plane z − y = 0.65 cuts the round patch where (1 − v)² + v² = 0.35 / R(u): in two branches along the
        // edge, one on each side of v = 1/2. At u = 0 the upper one passes v = (2 + √1.6) / 4.
        let patch = round_patch();
        let normal = Vec3::new(0.0, -1.0, 1.0).normalized().expect("not zero");
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 0.65), normal)));
        let v = (2.0 + sqrt(1.6)) / 4.0;
        let known = patch.eval(0.0, v);
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0)),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)),
            space: Box3::new(Vec3::new(-0.1, -0.1, 0.4), Vec3::new(1.1, 0.8, 1.1)),
        };
        let hints = Hints {
            through: vec![known],
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        // The general case: the whole search, both branches, the upper one from the known point.
        let (whole, searched) = costed(|| plane.intersect(&patch, &region, &hints, TOL).expect("two crossings"));
        assert!(whole.uncertain.is_empty(), "{:?}", whole.uncertain);
        assert_eq!(whole.branches.len(), 2);
        assert!(searched.subdivision_pairs > 0, "the region is searched");
        let upper = |x: &SurfaceIntersection| -> Vec<crate::IntersectionBranch> {
            x.branches
                .iter()
                .filter(|b| b.pcurve_b.eval((b.t0 + b.t1) / 2.0).y > 0.5)
                .cloned()
                .collect()
        };
        let general = upper(&whole);
        assert_eq!(general.len(), 1);
        // Through the point: that branch alone, the same curve, and no piece of the region searched.
        let (through, traced) = costed(|| {
            plane
                .intersect_through(&patch, &region, &hints, TOL)
                .expect("the crossing through the point")
        });
        assert!(through.uncertain.is_empty(), "{:?}", through.uncertain);
        assert_eq!(through.branches.len(), 1, "the branch through the point alone");
        assert_eq!(upper(&through).len(), 1);
        assert_eq!(traced.subdivision_pairs, 0, "nothing of the region is searched");
        let (special, general) = (&through.branches[0], &general[0]);
        assert_eq!(special.contact, Contact::Transversal);
        let start = special.curve.eval(special.t0).dist(known);
        let end = special.curve.eval(special.t1).dist(known);
        assert!(start.min(end) <= TOL, "it begins at the known point: {start}, {end}");
        const SAMPLES: usize = 16;
        for k in 0..=SAMPLES {
            let p = special
                .curve
                .eval(special.t0 + (special.t1 - special.t0) * k as f64 / SAMPLES as f64);
            let (_, off) = project(&general.curve, p, general.t0, general.t1);
            assert!(
                off <= 2.0 * TOL + special.deviation + general.deviation,
                "{off} at {p:?}"
            );
        }
        // A point at which the surfaces do not meet starts nothing.
        let beside = Hints {
            through: vec![Vec3::new(0.5, 0.5, 0.5)],
            ..hints.clone()
        };
        let nothing = plane
            .intersect_through(&patch, &region, &beside, TOL)
            .expect("answered");
        assert!(nothing.branches.is_empty() && nothing.uncertain.is_empty());
        // A touch along a curve through the points: the top z = 1 touches the patch along its rim v = 1, and the
        // touch through the two corners of that rim is the line of the least gap through them, one branch, as the
        // whole search gives it.
        let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)));
        let about_rim = SearchRegion {
            uv_b: Box2::new(Vec2::new(0.0, 0.9), Vec2::new(1.0, 1.0)),
            space: Box3::new(Vec3::new(-0.1, 0.3, 0.9), Vec3::new(1.1, 0.8, 1.1)),
            ..region
        };
        let corners = Hints {
            through: vec![Vec3::new(0.0, 0.5, 1.0), Vec3::new(1.0, 0.5, 1.0)],
            ..hints
        };
        let (touch, traced) = costed(|| {
            top.intersect_through(&patch, &about_rim, &corners, TOL)
                .expect("the touch through the corners")
        });
        assert!(touch.uncertain.is_empty(), "{:?}", touch.uncertain);
        assert_eq!(traced.subdivision_pairs, 0, "nothing of the region is searched");
        let between: Vec<_> = touch
            .branches
            .iter()
            .filter(
                |b| matches!(b.ends, BranchEnds::Open(s, e) if touch.points[s].hint.is_some() && touch.points[e].hint.is_some()),
            )
            .collect();
        assert_eq!(
            between.len(),
            1,
            "one branch between the corners: {:?}",
            touch.branches.len()
        );
        assert_eq!(between[0].contact, Contact::Tangential);
        let middle = between[0].curve.eval((between[0].t0 + between[0].t1) / 2.0);
        assert!(middle.dist(Vec3::new(0.5, 0.6, 1.0)) < TOL, "{middle:?}");
    }

    #[test]
    fn there_is_no_ball_about_a_touch_along_a_curve_whose_second_order_is_singular_but_for_rounding() {
        // A patch, quadratic both ways, that ends touching the plane z = 1 along its rim v = 1:
        // (u, v² R(u), 1 − (1 − v)² R(u)) with the width R(u) = 0.5 + 0.4 u (1 − u). At every point of the rim the
        // gradient of the gap vanishes and Q is singular along the rim, with an eigenvalue there that the evaluation
        // gives at some points as zero and at others as a last bit: −Q⁻¹ · g₀ has no value. No ball at any of them,
        // as for the eigenvalue zero itself (the torus on a plane), and the search goes on without one.
        let patch = round_patch();
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.5, -1.5), Vec2::new(1.5, 1.5)),
            uv_b: Box2::new(Vec2::new(0.0, 0.9), Vec2::new(1.0, 1.0)),
            space: Box3::new(Vec3::new(-0.1, 0.3, 0.9), Vec3::new(1.1, 0.8, 1.1)),
        };
        let corners = [Vec3::new(0.0, 0.5, 1.0), Vec3::new(1.0, 0.5, 1.0)];
        let hints = Hints {
            through: corners.to_vec(),
            known: Vec::new(),
            touching: Vec::new(),
            ..Hints::default()
        };
        let search = Search::new(&plane, &patch, &region, &hints, TOL).expect("the ranges overlap");
        // Points of the rim at parameters that are no binary fractions, so that the second order carries rounding.
        const SAMPLES: usize = 31;
        let mut rounded = 0;
        for k in 0..=SAMPLES {
            let uv = Vec2::new(k as f64 / SAMPLES as f64, 1.0);
            let position = patch.eval(uv.x, uv.y);
            let on_rim = GuidePoint {
                position,
                uv_a: surface_distance::project(&plane, position, region.uv_a).0,
                uv_b: uv,
            };
            let (l1, l2) = search.separation(&on_rim);
            assert!(l1.abs() < 1e-12 * l2.abs(), "singular along the rim: {l1} against {l2}");
            rounded += usize::from(l1 != 0.0);
            assert!(search.verified_ball(&on_rim, 1.0).is_none(), "no ball at u = {}", uv.x);
        }
        assert!(rounded > 0, "some eigenvalue is zero only but for rounding");
        assert!(search.point_zones(&hints).is_empty());
        // The whole search: the touch along the rim between the two corners, one branch.
        let x = plane.intersect(&patch, &region, &hints, TOL).expect("decided");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        let between: Vec<_> = x
            .branches
            .iter()
            .filter(|b| matches!(b.ends, BranchEnds::Open(s, e) if x.points[s].hint.is_some() && x.points[e].hint.is_some()))
            .collect();
        assert_eq!(
            between.len(),
            1,
            "one branch between the corners: {:?}",
            x.branches.len()
        );
        assert_eq!(between[0].contact, Contact::Tangential);
        let middle = between[0].curve.eval((between[0].t0 + between[0].t1) / 2.0);
        assert!(middle.dist(Vec3::new(0.5, 0.6, 1.0)) < TOL, "{middle:?}");
    }

    #[test]
    fn a_ball_from_beside_the_crossing_is_centred_where_its_second_order_vanishes() {
        // The general case: the ball about the exact critical point of the crossing of two rounds at a kink. From a
        // point beside it, inside the first circle (as a solver that stops at its target leaves it), the ball is
        // centred back at the crossing, within the third order of the offset, and reaches as far.
        let (a, b, region) = rounds_at_a_kink(15f64.to_radians());
        let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("the ranges overlap");
        let exact = search.critical_near(Vec3::new(0.0, 0.0, 1e-3));
        let ball = search.verified_ball(&exact, 10.0).expect("a ball about the crossing");
        let first = search.reaches(&exact).1.max(search.zone_radius(&exact));
        let beside = |offset: Vec3| {
            let position = exact.position + offset;
            GuidePoint {
                position,
                uv_a: surface_distance::project(&a, position, region.uv_a).0,
                uv_b: surface_distance::project(&b, position, region.uv_b).0,
            }
        };
        let off = beside(Vec3::new(0.3 * first, 0.2 * first, 0.0));
        let moved = search
            .verified_ball(&off, 10.0)
            .expect("a ball from beside the crossing");
        assert!(
            moved.centre.dist(ball.centre) < 0.05 * first,
            "{:?} against {:?}",
            moved.centre,
            ball.centre
        );
        // The circles about the moved centre are other circles, verified as far within a hundredth.
        assert!(
            (moved.radius - ball.radius).abs() < 0.01 * ball.radius,
            "{moved:?} against {ball:?}"
        );
        // Beyond the first circle the second order at the point says nothing about the centre: no ball.
        assert!(
            search
                .verified_ball(&beside(Vec3::new(5.0 * first, 0.0, 0.0)), 10.0)
                .is_none()
        );
    }

    /// A torus (R = 20, r = 3) about z and a cylinder of radius 60 below it whose axis runs along y through (20, 0,
    /// −63): the cylinder touches the bottom circle of the tube (v = −π/2) at (20, 0, −3), along the tangent of the
    /// circle there. Along that tangent both surfaces have the normal curvature zero, so Q has an eigenvalue zero; the
    /// surfaces part across it by their second order (1/3 + 1/60), along it by the fourth: in the valley between the
    /// tangent and the circle, y²/42 beside the tangent, by about 5·10⁻⁶ · y⁴, within the tolerance over about ±1.2
    /// along y and ±0.008 across. The ranges hold the touch with about ±2 around it.
    fn cylinder_on_a_flat_circle() -> (Surface, Surface, SearchRegion) {
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 20.0, 3.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(20.0, 0.0, -63.0), Vec3::Y), 60.0));
        let touch = Vec3::new(20.0, 0.0, -3.0);
        let whole = Box2::new(Vec2::new(-PI, -PI), Vec2::new(PI, PI));
        let on_torus = surface_distance::project(&torus, touch, whole).0;
        let on_cylinder =
            surface_distance::project(&cylinder, touch, Box2::new(Vec2::new(-PI, -10.0), Vec2::new(PI, 10.0))).0;
        let around = |uv: Vec2, du: f64, dv: f64| Box2::new(uv - Vec2::new(du, dv), uv + Vec2::new(du, dv));
        let region = SearchRegion {
            uv_a: around(on_torus, 0.1, 0.5),
            uv_b: around(on_cylinder, 0.03, 2.0),
            space: Box3::new(touch - Vec3::new(2.5, 2.5, 2.5), touch + Vec3::new(2.5, 2.5, 2.5)),
        };
        (torus, cylinder, region)
    }

    #[test]
    fn a_touch_along_whose_tangent_both_surfaces_are_flat_is_one_point_touching() {
        // Without the capsule about the point of the hints both ways exceed the limit of pairs in the zone of the
        // touch, where the normal cones never separate; with it, the touch is the point of the hints.
        let (torus, cylinder, region) = cylinder_on_a_flat_circle();
        let touch = Vec3::new(20.0, 0.0, -3.0);
        let hints = Hints {
            through: vec![touch],
            known: Vec::new(),
            touching: vec![0],
            ..Hints::default()
        };
        let search = Search::new(&torus, &cylinder, &region, &hints, TOL).expect("the ranges overlap");
        let zones = search.point_zones(&hints);
        let [(_, KnownTouch::Capsule(capsule))] = zones.as_slice() else {
            panic!("a capsule: {zones:?}");
        };
        assert!(
            capsule.along.cross(Vec3::Y).length() <= ANGULAR_RESOLUTION,
            "{:?}",
            capsule.along
        );
        assert!(
            capsule.reach.iter().all(|&r| r > 1.2) && capsule.radius > 1.2,
            "beyond the zone: {capsule:?}"
        );
        for x in [
            traced(&torus, &cylinder, &region, &hints, TOL),
            traced_generally(&torus, &cylinder, &region, &hints, TOL),
        ] {
            let x = x.expect("a touch");
            assert!(x.branches.is_empty(), "{:?}", x.branches);
            assert_eq!(x.points.len(), 1, "{:?}", x.points);
            assert_eq!(x.points[0].kind, PointKind::Touching);
            assert_eq!(x.points[0].position, touch);
        }
    }

    #[test]
    fn a_ball_holds_boxes_inside_it() {
        let ball = Ball {
            centre: Vec3::ZERO,
            radius: 1.0,
        };
        let cube = |x: f64, half: f64| Box3::new(Vec3::new(x - half, -half, -half), Vec3::new(x + half, half, half));
        assert!(ball.holds(&cube(0.5, 0.1)));
        assert!(
            !ball.holds(&cube(0.9, 0.1)),
            "its centre inside, but not half its diagonal from the sphere"
        );
        assert!(!ball.holds(&cube(0.0, 1.0)), "around the centre, larger than the ball");
    }

    #[test]
    fn a_capsule_holds_boxes_inside_it_with_flat_ends() {
        // Along x from −1 to 3 about the origin, of radius 0.5.
        let capsule = Capsule {
            centre: Vec3::ZERO,
            along: Vec3::X,
            reach: [1.0, 3.0],
            radius: 0.5,
        };
        let cube = |at: Vec3, half: f64| Box3::new(at - Vec3::new(half, half, half), at + Vec3::new(half, half, half));
        assert!(capsule.holds(&cube(Vec3::new(2.5, 0.0, 0.2), 0.1)));
        assert!(
            capsule.holds(&cube(Vec3::new(-0.7, 0.2, 0.0), 0.1)),
            "behind as far as its own reach"
        );
        assert!(
            !capsule.holds(&cube(Vec3::new(2.9, 0.0, 0.0), 0.1)),
            "its centre inside, but not half its diagonal from the flat end"
        );
        assert!(
            !capsule.holds(&cube(Vec3::new(1.0, 0.0, 0.45), 0.1)),
            "its centre inside, but not half its diagonal from the side"
        );
        assert!(capsule.contains(Vec3::new(3.0, 0.0, 0.5)), "a corner of the flat end");
        assert!(!capsule.contains(Vec3::new(3.1, 0.0, 0.0)), "beyond the flat end");
        assert!(!capsule.contains(Vec3::new(-1.1, 0.0, 0.0)), "beyond the end behind");
    }

    #[test]
    fn known_touches_hold_a_box_as_their_forms_do() {
        let ball = Ball {
            centre: Vec3::ZERO,
            radius: 1.0,
        };
        let capsule = Capsule {
            centre: Vec3::ZERO,
            along: Vec3::X,
            reach: [1.0, 3.0],
            radius: 0.5,
        };
        let line = Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X));
        let strip = Strip::new(line, vec![(-1.0, 0.5), (3.0, 0.5)]);
        for at in [
            Vec3::new(0.5, 0.0, 0.0),
            Vec3::new(2.5, 0.0, 0.0),
            Vec3::new(0.0, 0.7, 0.0),
        ] {
            let b = Box3::new(at - Vec3::new(0.1, 0.1, 0.1), at + Vec3::new(0.1, 0.1, 0.1));
            assert_eq!(KnownTouch::Ball(ball).holds(&b), ball.holds(&b));
            assert_eq!(KnownTouch::Capsule(capsule).holds(&b), capsule.holds(&b));
            assert_eq!(KnownTouch::Strip(strip.clone()).holds(&b), strip.holds(&b));
        }
    }

    #[test]
    fn a_strip_holds_a_small_box_near_its_curve_and_none_beyond_its_reach() {
        // The strip of radius 0.5 along a circle of radius 2 about z over [0, 2]: boxes about points
        // of the circle are held, boxes beyond the radius or beyond the box of the circle grown by it are not.
        let circle = Curve::Circle(pm_geometry::Circle::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let strip = Strip::new(circle.clone(), vec![(0.0, 0.5), (1.0, 0.5), (2.0, 0.5)]);
        let small = |at: Vec3| Box3::new(at - Vec3::new(0.01, 0.01, 0.01), at + Vec3::new(0.01, 0.01, 0.01));
        assert!(strip.holds(&small(circle.eval(1.0))));
        assert!(strip.holds(&small(circle.eval(1.0) * 1.1)));
        assert!(!strip.holds(&small(circle.eval(1.0) * 1.5)), "beyond the radius");
        assert!(!strip.holds(&small(Vec3::new(0.0, 0.0, 3.0))), "beyond the reach");
        assert!(!strip.holds(&small(Vec3::new(-5.0, 0.0, 0.0))), "beyond the reach");
        // The reach holds the curve over the range grown by the largest radius.
        for k in 0..=20 {
            let p = circle.eval(2.0 * f64::from(k) / 20.0);
            assert!(strip.reach.contains(p + Vec3::new(0.0, 0.0, 0.5)));
        }
    }

    /// The parameter range of a test surface: the band of a blend between its contacts, a quarter turn about its
    /// edge over the range of the edge grown by 1 on both sides; the unit square of a NURBS surface; that of
    /// [`crate::surface_test_support::region`] for the analytic ones.
    fn range_of(s: &Surface) -> Box2 {
        match s {
            Surface::Blend(b) => {
                let (t0, t1) = b.range();
                Box2::new(Vec2::new(t0 - 1.0, -PI / 4.0), Vec2::new(t1 + 1.0, PI / 4.0))
            }
            Surface::Nurbs(_) => Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)),
            _ => crate::surface_test_support::region(s, s).uv_a,
        }
    }

    /// The region of [`range_of`] on both, within ±20 in space.
    fn test_region(a: &Surface, b: &Surface) -> SearchRegion {
        SearchRegion {
            uv_a: range_of(a),
            uv_b: range_of(b),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        }
    }

    /// Every branch of `x` lies on a branch of `y` within the tolerance and the deviations of both, at 17 points;
    /// within [`SAME_SINGULAR_POINT`] of a singular point of `y` a point may lie anywhere: there the branches end at
    /// the point each way found, in the zone where the surfaces lie within the tolerance.
    fn branches_lie_on(x: &Geometry, y: &Geometry, tol: f64) {
        for br in &x.branches {
            for k in 0..=16 {
                // The last point at t1 itself: t0 + (t1 − t0) · 1 can round to beyond the range.
                let t = if k == 16 {
                    br.t1
                } else {
                    br.t0 + (br.t1 - br.t0) * k as f64 / 16.0
                };
                let p = br.curve.eval(t);
                let nearest = y
                    .branches
                    .iter()
                    .map(|o| project(&o.curve, p, o.t0, o.t1).1 - o.deviation)
                    .fold(f64::INFINITY, f64::min);
                let near_point = y.points.iter().any(|q| q.position.dist(p) <= SAME_SINGULAR_POINT);
                assert!(
                    nearest <= tol + br.deviation || near_point,
                    "{p:?} lies {nearest} from every other branch"
                );
            }
        }
    }

    /// The implicit way against the general way, its general case: the same number of branches, of each contact, and
    /// the same singular points by kind and place (within the zone of their touch, a few hundredths at most), every
    /// branch of each on one of the other within the tolerance. Returns the result of the implicit way.
    fn same_ways(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> Geometry {
        let mut search = Search::new(a, b, region, hints, tol).expect("the ranges overlap");
        let side = implicit_side(a, b).unwrap_or_else(|| panic!("a pair with an implicit side: {a} and {b}"));
        // A blend surface against an implicit one takes the way along the cross sections; here the implicit way.
        search.set_way(Way::Implicit(side));
        let implicit = search.traced(hints).expect("the implicit way");
        let general = traced_generally(a, b, region, hints, tol).expect("the general way");
        same_results(&implicit, &general, tol, &format!("{a} and {b}"));
        implicit
    }

    /// The way of the tubes against the general way, its general case, which needs the places `touch` where the tubes
    /// touch as hints to halve fewer pairs about them than its limit; returns the result of the way of the tubes, which
    /// has no hints.
    fn same_as_generally_for_tubes(
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        touch: &[Vec3],
        tol: f64,
    ) -> Geometry {
        let none = Hints::default();
        let search = Search::new(a, b, region, &none, tol).expect("the ranges overlap");
        assert!(
            matches!(search.way(), Way::Tubes(_)),
            "the way of the tubes for {a} and {b}"
        );
        let tubes = search.traced(&none).expect("the way of the tubes");
        let hints = Hints {
            through: touch.to_vec(),
            known: Vec::new(),
            touching: (0..touch.len()).collect(),
            ..Hints::default()
        };
        let general = traced_generally(a, b, region, &hints, tol).expect("the general way");
        same_results(&tubes, &general, tol, &format!("{a} and {b}"));
        tubes
    }

    /// The four places over and under (x, ±y) where tubes of the radius `r` about the z axis touch.
    fn touches_at(x: f64, y: f64, r: f64) -> [Vec3; 4] {
        [
            Vec3::new(x, y, r),
            Vec3::new(x, y, -r),
            Vec3::new(x, -y, r),
            Vec3::new(x, -y, -r),
        ]
    }

    fn torus_about_z(x: f64, y: f64, major: f64, minor: f64) -> Surface {
        Surface::Torus(Torus::new(frame(Vec3::new(x, y, 0.0), Vec3::Z), major, minor))
    }

    fn junctions(g: &Geometry) -> usize {
        g.points.iter().filter(|p| p.kind == PointKind::Junction).count()
    }

    #[test]
    fn two_tori_of_one_radius_in_one_plane_meet_as_the_general_way_finds() {
        let (a, b) = (torus_about_z(0.0, 0.0, 5.0, 1.0), torus_about_z(7.0, 0.0, 5.0, 1.0));
        let touch = touches_at(3.5, sqrt(25.0 - 3.5 * 3.5), 1.0);
        let x = same_as_generally_for_tubes(&a, &b, &region(&a, &b), &touch, TOL);
        // Two crossings of the middle circles, the tubes touching above and below each.
        assert_eq!(junctions(&x), 4);
    }

    #[test]
    fn a_torus_and_a_cylinder_of_one_radius_in_one_plane_meet_as_the_general_way_finds() {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(3.0, 0.0, 0.0), Vec3::Y), 1.0));
        let torus = torus_about_z(0.0, 0.0, 5.0, 1.0);
        for (a, b) in [(&cylinder, &torus), (&torus, &cylinder)] {
            let touch = touches_at(3.0, 4.0, 1.0);
            let x = same_as_generally_for_tubes(a, b, &region(a, b), &touch, TOL);
            for t in touch {
                assert!(
                    x.points
                        .iter()
                        .any(|p| p.kind == PointKind::Junction && p.position.dist(t) < 1e-3),
                    "a junction at {t:?}"
                );
            }
        }
    }

    #[test]
    fn a_range_cut_across_the_tubes_starts_the_branches_on_its_rims() {
        let (a, b) = (torus_about_z(0.0, 0.0, 5.0, 1.0), torus_about_z(7.0, 0.0, 5.0, 1.0));
        let mut cut = region(&a, &b);
        // A range of a about one crossing only, ending inside the conics, and the top half of b.
        cut.uv_a = Box2::new(Vec2::new(0.1, -PI), Vec2::new(1.2, PI));
        cut.uv_b = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, PI));
        let x = same_as_generally_for_tubes(&a, &b, &cut, &[], TOL);
        assert!(!x.branches.is_empty());
    }

    /// How near to a crossing of the way of the tubes the test takes a junction of the implicit way, or a region where
    /// it gave up, for that crossing: a micrometre, far below the radius of the tubes and the distance between
    /// crossings.
    const CROSSING_REACH: f64 = 1e-3;

    /// How many equal parts of a branch the test of the arcs of the mitre takes, whose fifteen inner ends it projects
    /// onto the others ([`each_arc_of_the_mitre_of_a_shallow_kink_is_one_branch_ending_at_its_junctions`]): sixteen.
    const MITRE_SAMPLES: u32 = 16;

    /// The mitre of [`the_mitre_of_a_shallow_kink_takes_no_subdivision_where_the_implicit_way_gives_up`] in the way of
    /// the tubes and in the implicit way: no branch lies over its whole length within the tolerance on another, and
    /// every end at a junction lies at its point.
    #[test]
    #[ignore = "a piece of a split is traced anew where it passes another junction and keeps the junction of its old \
                end, and a closed branch is split at only one of the junctions it passes"]
    fn each_arc_of_the_mitre_of_a_shallow_kink_is_one_branch_ending_at_its_junctions() {
        let a = torus_about_z(-22.225, 21.57617, 12.573, 2.032);
        let b = torus_about_z(-0.21907, 10.22975, 12.192, 2.032);
        let hints = Hints::default();
        let mut cut = region(&a, &b);
        cut.space = Box3::new(Vec3::new(-30.0, -5.0, -5.0), Vec3::new(10.0, 40.0, 5.0));
        let mut failures = Vec::new();
        for way in [None, Some(Side::A)] {
            let mut search = Search::new(&a, &b, &cut, &hints, TOL).expect("the ranges overlap");
            if let Some(side) = way {
                search.set_way(Way::Implicit(side));
            }
            let found = search.traced(&hints).expect("no failure");
            for (i, r) in found.branches.iter().enumerate() {
                for (j, other) in found.branches.iter().enumerate().filter(|&(j, _)| j != i) {
                    let on_other = (1..MITRE_SAMPLES).all(|k| {
                        let p = r
                            .curve
                            .eval(r.t0 + (r.t1 - r.t0) * f64::from(k) / f64::from(MITRE_SAMPLES));
                        project(&other.curve, p, other.t0, other.t1).1 <= TOL
                    });
                    if on_other {
                        failures.push(format!("{way:?}: branch {i} lies on branch {j}"));
                    }
                }
                for e in 0..2 {
                    if let Some(junction) = r.ends[e] {
                        let gap = end_point(r, e).position.dist(found.points[junction].position);
                        if gap > TOL {
                            failures.push(format!(
                                "{way:?}: end {e} of branch {i} lies {gap} from junction {junction}"
                            ));
                        }
                    }
                }
            }
        }
        assert!(failures.is_empty(), "{failures:#?}");
    }

    /// The rounds of two arcs that meet at a kink of 2.5°, with r = 2.032: the middle circles cross at that angle.
    #[test]
    fn the_mitre_of_a_shallow_kink_takes_no_subdivision_where_the_implicit_way_gives_up() {
        let a = torus_about_z(-22.225, 21.57617, 12.573, 2.032);
        let b = torus_about_z(-0.21907, 10.22975, 12.192, 2.032);
        let hints = Hints::default();
        let mut cut = region(&a, &b);
        cut.space = Box3::new(Vec3::new(-30.0, -5.0, -5.0), Vec3::new(10.0, 40.0, 5.0));
        let mut search = Search::new(&a, &b, &cut, &hints, TOL).expect("the ranges overlap");
        assert!(matches!(search.way(), Way::Tubes(_)));
        let found = search.traced(&hints).expect("the way of the tubes");
        assert_eq!(junctions(&found), 4);
        for r in &found.branches {
            for k in 0..=8 {
                let p = r.curve.eval(r.t0 + (r.t1 - r.t0) * f64::from(k) / 8.0);
                for s in [&a, &b] {
                    let d = surface_distance::project(s, p, Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI))).1;
                    assert!(d < 1e-4, "{p:?} lies {d} from {s}");
                }
            }
        }
        // The implicit way gives up at the limit of its pieces: the pieces still open are undecided regions. Its loops
        // run through the points where the tubes touch (z = ±r), where n_a × n_b reverses; the pieces end within the
        // shortest step before such a point, and the crossings resolve there: the arcs between them, from one such
        // point to the next or once around to the same, end at their crossings.
        // But for the crossings of one middle circle: the two on top lie 0.55 apart, and the branch between them runs
        // along the top, where the tubes stay close. A part of it traced anew from its seed is the arc around the tube
        // through the next crossing instead, which does not end where the part ended; such a crossing is not resolved,
        // and is an undecided region of its own (before, the arc took the junction of the part it did not end at).
        search.set_way(Way::Implicit(Side::A));
        let gave_up = search.traced(&hints).expect("undecided regions, no failure");
        assert!(!gave_up.uncertain.is_empty());
        assert!(
            gave_up
                .uncertain
                .iter()
                .all(|r| matches!(r.reason, UncertainReason::PairLimit | UncertainReason::Tracing)),
            "{:?}",
            gave_up.uncertain
        );
        assert!(gave_up.uncertain.iter().any(|r| r.reason == UncertainReason::PairLimit));
        // What is given holds: every end of a branch at a junction lies at it.
        for (i, r) in gave_up.branches.iter().enumerate() {
            for e in 0..2 {
                if let Some(junction) = r.ends[e] {
                    let gap = end_point(r, e).position.dist(gave_up.points[junction].position);
                    assert!(gap <= TOL, "end {e} of branch {i} lies {gap} from junction {junction}");
                }
            }
        }
        // Against the special case: every crossing of the way of the tubes is a junction of the implicit way, or lies
        // in a region where it gave up.
        for x in found.points.iter().filter(|p| p.kind == PointKind::Junction) {
            let junction = gave_up
                .points
                .iter()
                .any(|p| p.kind == PointKind::Junction && p.position.dist(x.position) < CROSSING_REACH);
            let given_up = gave_up
                .uncertain
                .iter()
                .any(|r| r.space.expanded(CROSSING_REACH).contains(x.position));
            assert!(junction || given_up, "the crossing {:?}", x.position);
        }
    }

    /// One branch of the result touches, along the circle of the tube of radius `r` about `centre`.
    fn holds_the_touch_circle(x: &Geometry, centre: Vec3, r: f64) {
        let touch: Vec<&Raw> = x.branches.iter().filter(|b| b.contact == Contact::Tangential).collect();
        assert_eq!(touch.len(), 1, "the touch along the circle of the tube");
        let b = touch[0];
        for k in 0..=8 {
            let t = b.t0 + (b.t1 - b.t0) * f64::from(k) / 8.0;
            assert!((b.curve.eval(t).dist(centre) - r).abs() < 1e-9);
        }
    }

    #[test]
    fn tubes_whose_middle_curves_touch_touch_along_the_circle_of_the_tube() {
        // A line tangent to the circle of a torus, as a round runs from a straight edge into an arc; in both orders.
        let torus = torus_about_z(0.0, 0.0, 5.0, 1.0);
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(5.0, 0.0, 0.0), Vec3::Y), 1.0));
        for (a, b) in [(&cylinder, &torus), (&torus, &cylinder)] {
            let search = Search::new(a, b, &region(a, b), &Hints::default(), TOL).expect("the ranges overlap");
            assert!(matches!(search.way(), Way::Tubes(_)));
            let x = search.traced(&Hints::default()).expect("the way of the tubes");
            holds_the_touch_circle(&x, Vec3::new(5.0, 0.0, 0.0), 1.0);
        }
        // Two arcs in an S, and an arc inside another.
        for (c, major) in [(10.0, 5.0), (3.0, 2.0)] {
            let (a, b) = (torus_about_z(0.0, 0.0, 5.0, 1.0), torus_about_z(c, 0.0, major, 1.0));
            let search = Search::new(&a, &b, &region(&a, &b), &Hints::default(), TOL).expect("the ranges overlap");
            assert!(matches!(search.way(), Way::Tubes(_)));
            let x = search.traced(&Hints::default()).expect("the way of the tubes");
            holds_the_touch_circle(&x, Vec3::new(5.0, 0.0, 0.0), 1.0);
        }
    }

    #[test]
    fn tubes_take_no_closed_start_points_off_their_position() {
        let is_tubes = |a: &Surface, b: &Surface| {
            let hints = Hints::default();
            Search::new(a, b, &region(a, b), &hints, TOL).is_some_and(|s| matches!(s.way(), Way::Tubes(_)))
        };
        let torus = torus_about_z(0.0, 0.0, 5.0, 1.0);
        // Of another radius, in another plane, about a tilted axis.
        assert!(!is_tubes(&torus, &torus_about_z(7.0, 0.0, 5.0, 1.2)));
        let lifted = Surface::Torus(Torus::new(frame(Vec3::new(7.0, 0.0, 0.5), Vec3::Z), 5.0, 1.0));
        assert!(!is_tubes(&torus, &lifted));
        let tilted = Surface::Torus(Torus::new(
            frame(Vec3::new(7.0, 0.0, 0.0), Vec3::new(0.0, 0.3, 1.0)),
            5.0,
            1.0,
        ));
        assert!(!is_tubes(&torus, &tilted));
        let across = Surface::Cylinder(Cylinder::new(frame(Vec3::new(3.0, 0.0, 0.0), Vec3::Z), 1.0));
        assert!(!is_tubes(&torus, &across));
    }

    /// Two results of the same intersection agree: the same number of branches of each contact, the same places of
    /// singular points by kind ([`singular_places`]), every branch of each on one of the other within the tolerance
    /// ([`branches_lie_on`]).
    fn same_results(x: &Geometry, y: &Geometry, tol: f64, case: &str) {
        let contacts = |g: &Geometry| {
            let mut c: Vec<bool> = g.branches.iter().map(|r| r.contact == Contact::Tangential).collect();
            c.sort();
            c
        };
        assert_eq!(contacts(x), contacts(y), "{case}: the branches by contact");
        let (places, others) = (singular_places(x), singular_places(y));
        assert_eq!(places.len(), others.len(), "{case}: {places:?} against {others:?}");
        for (kind, at) in &places {
            assert!(
                others
                    .iter()
                    .any(|(k, q)| k == kind && q.dist(*at) <= SAME_SINGULAR_POINT),
                "{case}: {kind:?} at {at:?} against {others:?}"
            );
        }
        branches_lie_on(x, y, tol);
        branches_lie_on(y, x, tol);
    }

    /// The places of the singular points of `g` with their kinds: points of one kind within [`SAME_SINGULAR_POINT`] of
    /// an earlier one are one place. Step 5 merges the candidates of a touch or a crossing within its zone, so that
    /// each way reports a singular point once; the places compare the ways by the geometry, not by their points.
    fn singular_places(g: &Geometry) -> Vec<(PointKind, Vec3)> {
        let mut places: Vec<(PointKind, Vec3)> = Vec::new();
        for p in &g.points {
            if !places
                .iter()
                .any(|(k, q)| *k == p.kind && q.dist(p.position) <= SAME_SINGULAR_POINT)
            {
                places.push((p.kind, p.position));
            }
        }
        places
    }

    /// How far apart the two ways may place a singular point: within the zone in which the surfaces lie within the
    /// tolerance around it, which is √(2 · tol / |λ|) wide (a few hundredths for the curvatures of the tests), where
    /// each way finds its critical point from a different start.
    const SAME_SINGULAR_POINT: f64 = 0.05;

    /// The pairs of the comparison of the implicit way with the general way.
    fn pairs_of_both_ways() -> Vec<(&'static str, Surface, Surface)> {
        use crate::surface_test_support::{growing_blend, rim_blend};
        let plane = |origin: Vec3, normal: Vec3| Surface::Plane(Plane::new(frame(origin, normal)));
        let unit = |v: Vec3| v.normalized().expect("not zero");
        vec![
            (
                "blend, perpendicular plane",
                growing_blend(),
                plane(Vec3::new(5.0, 0.0, 0.0), Vec3::X),
            ),
            (
                "blend, oblique plane",
                growing_blend(),
                plane(Vec3::new(5.0, 1.0, 9.0), unit(Vec3::new(1.0, 0.4, 0.3))),
            ),
            (
                "blend, cylinder",
                growing_blend(),
                Surface::Cylinder(Cylinder::new(frame(Vec3::new(5.0, 1.0, 0.0), Vec3::Z), 1.5)),
            ),
            (
                "blend, torus",
                growing_blend(),
                Surface::Torus(Torus::new(frame(Vec3::new(5.0, 1.0, 8.0), Vec3::Y), 2.5, 0.6)),
            ),
            (
                "blend, cone",
                growing_blend(),
                Surface::Cone(pm_geometry::Cone::new(
                    frame(Vec3::new(5.0, 1.0, 8.0), Vec3::Z),
                    1.0,
                    0.3,
                )),
            ),
            (
                "rim blend, plane through the axis",
                rim_blend(),
                plane(Vec3::ZERO, Vec3::new(-sin_cos(1.2).0, sin_cos(1.2).1, 0.0)),
            ),
            (
                "ruled nurbs, plane",
                ruled(),
                plane(Vec3::new(0.0, 0.0, 3.0), unit(Vec3::new(0.1, 0.0, 1.0))),
            ),
            (
                "torus, touching plane",
                Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0)),
                plane(Vec3::new(4.0, 0.0, 0.0), Vec3::X),
            ),
            (
                "cylinders of equal radius",
                Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 2.0)),
                Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Y), 2.0)),
            ),
            (
                "sphere, touching cylinder",
                Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0)),
                Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0), Vec3::Z), 1.0)),
            ),
        ]
    }

    #[test]
    fn the_implicit_way_finds_what_the_general_way_finds() {
        // Per pair the branches and the places of the singular points the cases are built for. The poles that the
        // branches of the sphere and the touching cylinder run through end those branches by their march, as a bound
        // of the range ends a branch: no singular points.
        let expected = [
            (1, 0),
            (1, 0),
            (2, 0),
            (2, 0),
            (2, 0),
            (1, 0),
            (1, 0),
            (0, 1),
            (4, 2),
            (4, 1),
        ];
        let pairs = pairs_of_both_ways();
        assert_eq!(pairs.len(), expected.len());
        for ((name, a, b), (branches, places)) in pairs.into_iter().zip(expected) {
            let x = same_ways(&a, &b, &test_region(&a, &b), &Hints::default(), TOL);
            assert_eq!(
                (x.branches.len(), singular_places(&x).len()),
                (branches, places),
                "{name}"
            );
        }
    }

    #[test]
    fn the_implicit_way_gives_the_same_with_the_points_and_the_touches_of_the_hints() {
        // A shallow crossing as a point of the hints, whose ball holds the pieces about it, against none: the same
        // junction within its zone and the same branches.
        for degrees in [15.0f64, 25.0] {
            let (a, b, region) = rounds_at_a_kink(degrees.to_radians());
            let hints = Hints {
                through: vec![Vec3::ZERO],
                known: Vec::new(),
                touching: Vec::new(),
                ..Hints::default()
            };
            let with = traced(&a, &b, &region, &hints, TOL).expect("with the point");
            let without = traced(&a, &b, &region, &Hints::default(), TOL).expect("without the point");
            same_results(&with, &without, TOL, &format!("a kink of {degrees}°"));
        }
        // A touch along the tube of two tori as a known branch: without it the implicit way spends its pieces along the
        // touch and then finds it along the rims of the second torus; with it the strip holds the pieces on it, and
        // both ways agree. Such tori take the way of the tubes, which knows the touch without the branch; the implicit
        // way is set here.
        // The implicit way also finds the touch along a rim of the second torus where it lies on the tube, which the
        // assembly with the hints replaces by the known branch: compared without the branches on it.
        for (u, v_a, v_b) in [(1.5, (-3.0, 3.0), (-0.5, 0.5)), (0.5, (-1.0, 1.0), (-0.5, 0.5))] {
            let (a, b, region) = tori_on_one_tube(u, v_a, v_b);
            let implicitly = |hints: &Hints| {
                let mut search = Search::new(&a, &b, &region, hints, TOL).expect("the ranges overlap");
                search.set_way(Way::Implicit(
                    implicit_side(&a, &b).expect("a pair with an implicit side"),
                ));
                search.traced(hints)
            };
            let found = implicitly(&Hints::default()).expect("the touches along the rims");
            assert!(
                found.branches.iter().any(|r| r.contact == Contact::Tangential),
                "{:?}",
                found.branches
            );
            let by_tubes = traced(&a, &b, &region, &Hints::default(), TOL).expect("the way of the tubes");
            assert!(by_tubes.branches.iter().any(|r| r.contact == Contact::Tangential));
            let hints = known_tube(&a, v_b);
            let beside = |mut g: Geometry| {
                g.branches.retain(|r| {
                    let middle = r.curve.eval((r.t0 + r.t1) / 2.0);
                    !hints
                        .known
                        .iter()
                        .any(|k| project(&k.curve, middle, k.t0, k.t1).1 <= TOL + r.deviation)
                });
                g
            };
            let implicit = beside(implicitly(&hints).expect("the implicit way"));
            let general = beside(traced_generally(&a, &b, &region, &hints, TOL).expect("the general way"));
            same_results(&implicit, &general, TOL, "tori on one tube");
        }
    }

    #[test]
    fn a_point_at_the_end_of_a_chord_is_held_by_its_branch() {
        // The parameters of the chord from kernel bug report 117: lo + (hi − lo) · 1 rounds to beyond hi.
        let (lo, hi) = (-0.6239111581735174, -0.11298004578946655);
        assert!(lo + (hi - lo) > hi, "the case needs the rounding past the end");
        let curve = Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X));
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let raw = Raw::exact(curve.clone(), line.clone(), line, (lo, hi), false, Contact::Transversal);
        let (a, b) = (curve.eval(lo), curve.eval(hi));
        let known = Known::Chords {
            chords: vec![Chord { a, b, t: (lo, hi) }],
            tree: BoxTree::new(vec![Box3::from_points([a, b]).expanded(TOL)]),
        };
        assert!(known.holds(&raw, b, TOL, |_| true));
        assert!(!known.holds(&raw, b + Vec3::Y, TOL, |_| true), "a point off the branch");
        // At a foot that is not the place of the point, as at a rim along which a surface meets itself.
        assert!(!known.holds(&raw, b, TOL, |_| false), "a point at another place");
    }

    #[test]
    fn a_branch_that_stops_where_a_surface_ends_after_a_period_stays_open() {
        // The rim blend over [0.5, 2] of the rim (the circle of radius 5 at z = 3, the cross section the circle of
        // radius 1 about r = 4, z = 2) ends once around from either end of its range, at u = 2 − 2π and 0.5 + 2π,
        // with the reason Loop; outside [0.5, 2] it covers the ring twice. The plane z = 2.5 cuts it in the circles
        // of radius 4 ± √0.75 about z: in the parameter plane of the blend two lines of one v each from end to end,
        // longer than a period. Wherever the search seeds them, at an end of the blend by itself or inside by a hint,
        // each branch runs from end to end and stays open; where it passes the point of its seed once around, at the
        // other u, it has not come back. Before, the end at a bound with the reason Loop was read as the return to
        // the seed, and so was the point of the seed once around: the branch was built closed, and its guide failed
        // the precondition of a closed one.
        let blend = crate::surface_test_support::rim_blend();
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 2.5), Vec3::Z)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-6.0, -PI), Vec2::new(8.0, PI)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
        };
        let (sin, cos) = sin_cos(1.0);
        let inside = |r: f64| Vec3::new(r * cos, r * sin, 2.5);
        let seeded = Hints {
            through: vec![inside(4.0 + sqrt(0.75)), inside(4.0 - sqrt(0.75))],
            ..Hints::default()
        };
        // The hints end the branches through them, so each line may come in two.
        let ends = (2.0 - TAU, 0.5 + TAU);
        for (hints, count) in [(Hints::default(), 2), (seeded, 4)] {
            let x = blend.intersect(&plane, &region, &hints, TOL).expect("traced");
            assert_eq!(x.branches.len(), count, "{:?}", x.branches);
            let (mut lo, mut hi, mut length) = (f64::INFINITY, f64::NEG_INFINITY, 0.0);
            for b in &x.branches {
                assert!(matches!(b.ends, BranchEnds::Open(..)), "{:?}", b.ends);
                let (u0, u1) = (b.pcurve_a.eval(b.t0).x, b.pcurve_a.eval(b.t1).x);
                (lo, hi, length) = (lo.min(u0.min(u1)), hi.max(u0.max(u1)), length + (u1 - u0).abs());
            }
            assert!(
                (lo - ends.0).abs() <= TOL && (hi - ends.1).abs() <= TOL,
                "from end to end of the blend, got [{lo}, {hi}] through {:?}",
                hints.through
            );
            assert!(
                (length - 2.0 * (ends.1 - ends.0)).abs() <= TOL,
                "each line once, got {length} through {:?}",
                hints.through
            );
            on_both(&blend, &plane, &x);
        }
    }

    /// A sphere of radius `radius` outside the blend surface `blend`, its centre on the normal of the blend at
    /// (u, v) at the distance `radius` + `gap` from that point: apart from the blend by `gap` where that is positive,
    /// cutting it as deep as −`gap` where it is negative.
    fn sphere_beside(blend: &Surface, (u, v): (f64, f64), radius: f64, gap: f64) -> Surface {
        let centre = blend.eval(u, v) + blend.normal(u, v) * (radius + gap);
        Surface::Sphere(Sphere::new(frame(centre, Vec3::Z), radius))
    }

    /// The pairs of the comparison of the way along the cross sections with the general way, each with the number of
    /// branches and of places of singular points it is built for.
    fn pairs_of_the_sections() -> Vec<(&'static str, Surface, Surface, usize, usize)> {
        use crate::surface_test_support::{channel_blend, crossing_blend, growing_blend, rim_blend};
        let plane = |origin: Vec3, normal: Vec3| Surface::Plane(Plane::new(frame(origin, normal)));
        let unit = |v: Vec3| v.normalized().expect("not zero");
        let rim = rim_blend();
        let channel = channel_blend();
        // A plane across the band of the channel at a quarter of its edge, tilted out of the plane of the cross section
        // there, which would hold the circle: it crosses both folds of the band, where tracing stops, so its curve
        // comes in three pieces that end on the folds.
        let (s, c) = sin_cos(PI / 4.0);
        let across_the_folds = plane(channel.eval(PI / 4.0, 0.0), unit(Vec3::new(-s, c, 0.0) + Vec3::Z * 0.3));
        let mut pairs = vec![(
            "folding channel, plane across its folds",
            channel,
            across_the_folds,
            3,
            0,
        )];
        pairs.extend(
            pairs_of_both_ways()
                .into_iter()
                .filter(|(_, a, _)| matches!(a, Surface::Blend(_)))
                .zip([1, 1, 2, 2, 2, 1])
                .map(|((name, a, b), branches)| (name, a, b, branches, 0)),
        );
        pairs.extend([
            (
                "rim blend, plane along",
                rim.clone(),
                plane(Vec3::new(0.0, 0.0, 2.5), Vec3::Z),
                1,
                0,
            ),
            (
                "rim blend, sphere cutting a loop out of the band",
                rim.clone(),
                sphere_beside(&rim, (1.2, 0.3), 0.8, -0.2),
                1,
                0,
            ),
            (
                "rim blend, sphere apart by three times the tolerance",
                rim.clone(),
                sphere_beside(&rim, (1.2, 0.3), 0.8, 3.0 * TOL),
                0,
                0,
            ),
            (
                "rim blend, sphere cutting three times the tolerance deep",
                rim.clone(),
                sphere_beside(&rim, (1.2, 0.3), 0.8, -3.0 * TOL),
                1,
                0,
            ),
            (
                "growing blend, spindle torus across",
                growing_blend(),
                Surface::Torus(Torus::new(frame(Vec3::new(5.0, -1.0, 9.0), Vec3::X), 1.0, 1.5)),
                1,
                0,
            ),
            (
                "rim blend, straight round below its top crossing its band",
                rim.clone(),
                crossing_blend(2.5),
                1,
                0,
            ),
            (
                "growing blend, rim blend moved into its band",
                growing_blend(),
                rim.transformed(&pm_numerics::Transform::from_translation(Vec3::new(5.0, -4.0, 6.5))),
                1,
                0,
            ),
        ]);
        pairs
    }

    #[test]
    fn a_known_transverse_cut_between_blends_takes_the_general_way_and_survives_it() {
        use crate::surface_test_support::{crossing_blend, rim_blend};
        let (rim, crossing) = (rim_blend(), crossing_blend(2.5));
        for (a, b) in [(&rim, &crossing), (&crossing, &rim)] {
            let region = test_region(a, b);
            let found = a
                .intersect(b, &region, &Hints::default(), TOL)
                .expect("a transverse cut");
            assert_eq!(found.branches.len(), 1);
            let hints = Hints {
                through: found.points.iter().map(|p| p.position).collect(),
                known: found.branches,
                ..Hints::default()
            };
            let search = Search::new(a, b, &region, &hints, TOL).expect("the ranges overlap");
            assert!(matches!(search.way(), Way::General));
            let cut = a.intersect(b, &region, &hints, TOL).expect("the known cut");
            assert_eq!(cut.branches.len(), 1);
            assert_eq!(cut.branches[0].curve, hints.known[0].curve);
            on_both(a, b, &cut);
        }
    }

    #[test]
    fn of_two_blends_the_one_with_fewer_spans_is_searched_and_the_other_enters_by_its_proven_tube() {
        use crate::surface_test_support::{channel_blend, crossing_blend, growing_blend, rim_blend};
        let way_with = |a: &Surface, b: &Surface, hints: &Hints| {
            let region = test_region(a, b);
            let search = Search::new(a, b, &region, hints, TOL).expect("the ranges overlap");
            match search.way() {
                Way::Sections(side, sections::Distance::BlendTube(..)) => Some(side),
                Way::Sections(..) | Way::Implicit(_) | Way::Tubes(_) => {
                    panic!("two blends have no other signed distance")
                }
                Way::General => None,
            }
        };
        let way = |a: &Surface, b: &Surface| way_with(a, b, &Hints::default());
        let spans = |s: &Surface| s.spans(test_region(s, s).uv_a).0.len();
        let (rim, crossing) = (rim_blend(), crossing_blend(2.5));
        // Both of constant radius and proven: the one with fewer spans is searched, whatever the order.
        let fewer = if spans(&crossing) < spans(&rim) {
            Side::B
        } else {
            Side::A
        };
        assert_eq!(way(&rim, &crossing), Some(fewer));
        assert_eq!(way(&crossing, &rim), Some(fewer.other()));
        // A radius that varies has no tube: the round of constant radius enters by its tube, the other is searched.
        let growing = growing_blend();
        assert_eq!(way(&growing, &rim), Some(Side::A));
        assert_eq!(way(&rim, &growing), Some(Side::B));
        // The channel folds within its range, so its tube is not proven: the other one enters, and against a radius
        // that varies neither does.
        let channel = channel_blend();
        let Surface::Blend(c) = &channel else {
            panic!("a blend surface");
        };
        assert!(!c.on_its_tube(
            range_of(&channel),
            &test_region(&channel, &channel).space,
            TUBE_PROOF_HALVINGS
        ));
        assert_eq!(way(&channel, &rim), Some(Side::A));
        assert_eq!(way(&rim, &channel), Some(Side::B));
        assert_eq!(way(&channel, &growing), None);
        // Two rounds of one radius of the same top: their tubes touch where their curves of centres cross, and the pair
        // takes the general way, whichever proves its tube.
        let touching = crossing_blend(3.0);
        assert_eq!(way(&rim, &touching), None);
        assert_eq!(way(&touching, &rim), None);
        // The same pair with its touch reported, the point of the top above the crossing of the curves of centres (the
        // circle of radius 4 and the line x = 1 at height 2): the zone of the touch is known, and the way applies.
        let reported = Hints {
            through: vec![Vec3::new(1.0, sqrt(15.0), 3.0)],
            known: Vec::new(),
            touching: vec![0],
            ..Hints::default()
        };
        let fewer = if spans(&touching) < spans(&rim) {
            Side::B
        } else {
            Side::A
        };
        assert_eq!(way_with(&rim, &touching, &reported), Some(fewer));
        assert_eq!(way_with(&touching, &rim, &reported), Some(fewer.other()));
        // A point of `through` that is not said to touch reports nothing.
        let plain = Hints {
            touching: Vec::new(),
            ..reported
        };
        assert_eq!(way_with(&rim, &touching, &plain), None);
    }

    /// The search for the blend [`crate::surface_test_support::box_blend`] over its band 0.21 rad beyond both contact
    /// curves against `b` over `uv_b`, within ±20 in space, and the cells or pairs of its subdivision.
    fn box_blend_counting(b: &Surface, uv_b: Box2) -> (Result<Geometry, IntersectionError>, u64) {
        let a = crate::surface_test_support::box_blend();
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0)),
            uv_b,
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        let (result, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || {
                Search::new(&a, b, &region, &Hints::default(), TOL)
                    .expect("the ranges overlap")
                    .traced(&Hints::default())
            },
        );
        let cells = record
            .expect("recorded")
            .counters
            .get(pm_trace::Counter::SubdivisionPairs);
        (result, cells)
    }

    #[test]
    fn a_blend_against_its_support_finds_the_touch_along_its_contact_curve_at_the_bottom() {
        // The candidates at the bottom lie in the flat valley across the contact curve, where the normals are not
        // parallel: classified there, they find the touch along the contact curve, whose strip ends the halving.
        let top = crate::surface_test_support::box_top();
        let (result, cells) = box_blend_counting(&top, Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(13.0, 6.0)));
        let x = result.expect("the touch along the contact curve explains the candidates");
        assert!(x.points.iter().all(|p| matches!(p.kind, PointKind::Boundary(_))));
        let [touch] = x.branches.as_slice() else {
            panic!("one branch, got {}", x.branches.len());
        };
        assert_eq!(touch.contact, Contact::Tangential);
        assert!((touch.t1 - touch.t0 - 10.0).abs() < 1e-9, "along the whole edge");
        for t in [touch.t0, (touch.t0 + touch.t1) / 2.0, touch.t1] {
            let p = touch.curve.eval(t);
            assert!(p.dist(Vec3::new(p.x, 2.0, 10.0)) < 1e-9, "{p:?} on the contact curve");
        }
        assert!(cells < (SUBDIVISION_MAX_PAIRS / 64) as u64, "{cells} cells");
    }

    /// A trough z = x² / 50 + tilt · y over the ground z = 0, and the region over x in [x0, 5] of the square of ±5.
    /// They meet in the parabola y = −x² / (50 · tilt) with its apex at the origin, on the lowest line x = 0 of the
    /// trough, along which the trough passes through the ground at the angle `tilt`.
    fn tilted_trough(tilt: f64, x0: f64) -> (Surface, Surface, SearchRegion) {
        let breaks = vec![-5.0, -2.5, 0.0, 2.5, 5.0];
        let (graph, _) = pm_geometry::NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, x * x / 50.0 + tilt * y))
        })
        .expect("smooth");
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(x0, -5.0), Vec2::new(5.0, 5.0)),
            uv_b: Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0)),
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let ground = Surface::Plane(pm_geometry::Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        (Surface::Nurbs(Arc::new(graph)), ground, region)
    }

    #[test]
    fn a_branch_that_comes_to_a_rim_where_the_surfaces_cross_too_flatly_for_a_seed_ends_there() {
        // Over the half x ≥ 0 the one arm of the parabola runs from the rim y = −5 to its apex on the rim x = 0, which
        // it meets at a right angle, where trough and ground cross at 10⁻⁵ to 3 · 10⁻⁴ rad: the whole range is a leaf
        // at once (its normals miss that of the ground by the tilt), the crossing of the rim at the apex is a start
        // without a seed, in the zone of a touch, and its second order is flat along the rim. It failed as a touch
        // along a curve nobody knows; the crest along the rim explains it: the gap crosses zero there, and the branch
        // beside it ends in that point.
        for tilt in [3e-4, 1e-4, 1e-5] {
            let (trough, ground, half) = tilted_trough(tilt, 0.0);
            let x = trough
                .intersect(&ground, &half, &Hints::default(), TOL)
                .unwrap_or_else(|e| panic!("tilt {tilt}: {e:?}"));
            assert!(x.uncertain.is_empty(), "tilt {tilt}: {:?}", x.uncertain);
            let [arm] = x.branches.as_slice() else {
                panic!("tilt {tilt}: one branch, got {}", x.branches.len());
            };
            assert_eq!(arm.contact, Contact::Transversal);
            let ends = [arm.curve.eval(arm.t0), arm.curve.eval(arm.t1)];
            let (apex, foot) = (Vec3::ZERO, Vec3::new(sqrt(250.0 * tilt), -5.0, 0.0));
            assert!(
                ends.iter().any(|e| e.dist(apex) < TOL) && ends.iter().any(|e| e.dist(foot) < TOL),
                "tilt {tilt}: {ends:?}"
            );
            // The general case: over the whole square the parabola runs through its apex, as one branch or as its
            // two arms joined there, and the arm over the half lies on it. But for the zone of the turn, where the
            // lowest line of the trough lies within the tolerance of the ground (|tilt · y| ≤ τ) and a branch is
            // determined only to the surfaces: there the arm lies on both.
            let (_, _, whole) = tilted_trough(tilt, -5.0);
            let general = trough
                .intersect(&ground, &whole, &Hints::default(), TOL)
                .expect("the parabola");
            assert!(general.uncertain.is_empty(), "tilt {tilt}: {:?}", general.uncertain);
            for k in 0..=16 {
                let p = arm.curve.eval(arm.t0 + (arm.t1 - arm.t0) * f64::from(k) / 16.0);
                let lift = p.x * p.x / 50.0 + tilt * p.y;
                assert!(
                    p.z.abs() < TOL && (p.z - lift).abs() < TOL,
                    "tilt {tilt}: off a surface at {p:?}"
                );
                if (tilt * p.y).abs() > TOL {
                    let off = general
                        .branches
                        .iter()
                        .map(|br| project(&br.curve, p, br.t0, br.t1).1)
                        .fold(f64::INFINITY, f64::min);
                    assert!(off < 2.0 * TOL, "tilt {tilt}: the arm {off} off the parabola at {p:?}");
                }
            }
        }
    }

    #[test]
    fn a_trough_that_stays_within_the_tolerance_along_the_rim_it_is_lowest_on_touches_along_that_rim() {
        // Tilted by 10⁻⁶ the lowest line rises by half the tolerance over the range: a touch along the whole rim.
        let (trough, ground, half) = tilted_trough(1e-6, 0.0);
        let x = trough
            .intersect(&ground, &half, &Hints::default(), TOL)
            .expect("a touch along the rim");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        let [touch] = x.branches.as_slice() else {
            panic!("one branch, got {}", x.branches.len());
        };
        assert_eq!(touch.contact, Contact::Tangential);
        let ends = [touch.curve.eval(touch.t0), touch.curve.eval(touch.t1)];
        for y in [-5.0, 5.0] {
            let end = Vec3::new(0.0, y, 1e-6 * y);
            assert!(ends.iter().any(|e| e.dist(end) < TOL), "{ends:?}");
        }
    }

    #[test]
    fn a_touch_that_dips_below_the_band_ends_in_a_junction_with_the_two_branches_beside_it() {
        // z = x² / 50 − 10⁻⁴ · max(y, 0)³ on the plane z = 0: for y ≤ 0 the surface lies on the plane along the line
        // x = 0; beyond, it dips into it, by the tolerance at y = 0.2^(1/3) ≈ 0.585, and cuts it in the two arms
        // x = ±√(0.005 · y³) from there on.
        let dip = |x: f64, y: f64| {
            let beyond = y.max(0.0);
            x * x / 50.0 - 1e-4 * beyond * beyond * beyond
        };
        let breaks = vec![-5.0, -2.5, 0.0, 2.5, 5.0];
        let (graph, _) = pm_geometry::NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, dip(x, y)))
        })
        .expect("smooth");
        let surface = Surface::Nurbs(Arc::new(graph));
        let plane = Surface::Plane(pm_geometry::Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0)),
            uv_b: Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0)),
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let x = traced(&surface, &plane, &region, &Hints::default(), TOL).expect("decided");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        // The place where the dip reaches the tolerance, the root of 10⁻⁴ · y³ = τ, by Newton from 1.
        let border = (0..40).fold(1.0, |y: f64, _| y - (1e-4 * y * y * y - TOL) / (3e-4 * y * y));
        let (touches, arms): (Vec<&Raw>, Vec<&Raw>) = x.branches.iter().partition(|b| b.contact == Contact::Tangential);
        let [touch] = touches.as_slice() else {
            panic!("one touch along the line, got {}", touches.len());
        };
        assert_eq!(arms.len(), 2, "two branches beside the crest");
        // The touch runs along x = 0 from the rim of the range to the border of the band.
        let (from, to) = (touch.curve.eval(touch.t0), touch.curve.eval(touch.t1));
        assert!(from.dist(Vec3::new(0.0, -5.0, 0.0)) < 1e-6, "{from:?}");
        assert!(to.dist(Vec3::new(0.0, border, dip(0.0, border))) < 1e-3, "{to:?}");
        // The touch and both arms end in one junction there.
        let junctions: Vec<usize> = (0..x.points.len())
            .filter(|&i| x.points[i].kind == PointKind::Junction)
            .collect();
        let [junction] = junctions.as_slice() else {
            panic!("one junction, got {:?}", x.points);
        };
        assert!(x.points[*junction].position.dist(to) < TOL, "{:?}", x.points[*junction]);
        let ends = x
            .branches
            .iter()
            .flat_map(|b| b.ends)
            .filter(|&e| e == Some(*junction))
            .count();
        assert_eq!(ends, 3, "the touch and both arms end at the junction");
        // Beyond the zone of the junction each arm lies on the curve x = ±√(0.005 · y³).
        for arm in arms {
            for k in 1..8 {
                let p = arm.curve.eval(arm.t0 + (arm.t1 - arm.t0) * f64::from(k) / 8.0);
                if p.y > 1.0 {
                    assert!((p.x.abs() - sqrt(0.005 * p.y * p.y * p.y)).abs() < 1e-4, "{p:?}");
                }
            }
        }
    }

    #[test]
    fn a_touch_of_two_patches_without_a_signed_distance_is_found_over_the_range_and_over_its_halves() {
        // A bilinear patch in the plane z = 0 and the cubic patch z = x² (x − 5) / 250 over [−10, 10] × [−10, 8]: they
        // touch along the line x = 0 and cross along x = 5. Neither has a signed distance, so the crest of the gap
        // lies on one and the gap is measured at the feet on the other; over each half of the range of the first,
        // where the crest ends at the feet on the rim of that half, the same.
        let knots = |degree: usize| {
            let mut k = vec![0.0; degree + 1];
            k.extend(vec![1.0; degree + 1]);
            Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
        };
        let flat = Surface::Nurbs(Arc::new(
            NurbsSurface::new(
                knots(1),
                knots(1),
                vec![
                    Vec3::new(-12.0, -12.0, 0.0),
                    Vec3::new(-12.0, 12.0, 0.0),
                    Vec3::new(12.0, -12.0, 0.0),
                    Vec3::new(12.0, 12.0, 0.0),
                ],
                Vec::new(),
            )
            .expect("regular"),
        ));
        // The Bézier points of x² (x − 5) / 250 over [−10, 10].
        let rows = [
            (-10.0, -6.0),
            (-10.0 / 3.0, 14.0 / 3.0),
            (10.0 / 3.0, -10.0 / 3.0),
            (10.0, 2.0),
        ];
        let mut points = Vec::new();
        for (x, z) in rows {
            for y in [-10.0, 8.0] {
                points.push(Vec3::new(x, y, z));
            }
        }
        let cubic = Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots(3), knots(1), points, Vec::new()).expect("regular"),
        ));
        // The range of the flat patch along y: all of it, and its halves at y = 0.
        for (name, v0, v1, (y0, y1)) in [
            ("whole", 0.05, 0.95, (-10.0, 8.0)),
            ("lower", 0.05, 0.5, (-10.0, 0.0)),
            ("upper", 0.5, 0.95, (0.0, 8.0)),
        ] {
            let region = SearchRegion {
                uv_a: Box2::new(Vec2::new(0.1, v0), Vec2::new(0.9, v1)),
                uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)),
                space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
            };
            let x = traced(&flat, &cubic, &region, &Hints::default(), TOL).expect("decided");
            assert!(x.uncertain.is_empty(), "{name}: {:?}", x.uncertain);
            let [touch] = x
                .branches
                .iter()
                .filter(|b| b.contact == Contact::Tangential)
                .collect::<Vec<_>>()[..]
            else {
                panic!("{name}: one touch along the line x = 0");
            };
            let [cut] = x
                .branches
                .iter()
                .filter(|b| b.contact == Contact::Transversal)
                .collect::<Vec<_>>()[..]
            else {
                panic!("{name}: one crossing along the line x = 5");
            };
            for (branch, at) in [(touch, 0.0), (cut, 5.0)] {
                let ends = [branch.curve.eval(branch.t0), branch.curve.eval(branch.t1)];
                let (low, high) = if ends[0].y < ends[1].y {
                    (ends[0], ends[1])
                } else {
                    (ends[1], ends[0])
                };
                assert!(low.dist(Vec3::new(at, y0, 0.0)) < 1e-6, "{name}: from {low:?}");
                assert!(high.dist(Vec3::new(at, y1, 0.0)) < 1e-6, "{name}: to {high:?}");
            }
        }
    }

    #[test]
    fn two_patches_that_touch_along_a_line_from_rim_to_rim_of_both_touch_along_it() {
        // z = 4 x² / 100 and z = −x² / 100 over the same square: they touch along x = 0, which runs from rim to rim of
        // both ranges, so the feet of the crest end where the range of the other patch ends, to the rounding of a
        // foot. The pieces at those ends lie within the least size of a feature of the end of the crest: they are
        // explained with it, and no pair at the bottom of the subdivision is left to fail as a touch nobody gave.
        let patch = |k: f64| {
            let knots_u = Arc::new(KnotVector::new(2, vec![0., 0., 0., 1., 1., 1.], false).expect("clamped"));
            let knots_v = Arc::new(KnotVector::new(1, vec![0., 0., 1., 1.], false).expect("clamped"));
            let mut points = Vec::new();
            for (x, z) in [(-10.0, k), (0.0, -k), (10.0, k)] {
                for y in [-10.0, 10.0] {
                    points.push(Vec3::new(x, y, z));
                }
            }
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(knots_u, knots_v, points, vec![1.0; 6]).expect("a valid patch"),
            ))
        };
        let (a, b) = (patch(4.0), patch(-1.0));
        let unit = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        let region = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space: Box3::new(Vec3::new(-60.0, -60.0, -60.0), Vec3::new(60.0, 60.0, 60.0)),
        };
        let x = traced(&a, &b, &region, &Hints::default(), TOL).expect("decided");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        let [touch] = &x.branches[..] else {
            panic!("one touch along the line, got {} branches", x.branches.len());
        };
        assert_eq!(touch.contact, Contact::Tangential);
        let ends = [touch.curve.eval(touch.t0), touch.curve.eval(touch.t1)];
        let (low, high) = if ends[0].y < ends[1].y {
            (ends[0], ends[1])
        } else {
            (ends[1], ends[0])
        };
        assert!(low.dist(Vec3::new(0.0, -10.0, 0.0)) < 1e-6 && high.dist(Vec3::new(0.0, 10.0, 0.0)) < 1e-6);
    }

    /// Surfaces that lie on each other give a region and nothing else, by the definition of a region
    /// ([`Search::seek_flat`]). A patch that is flat for x ≤ 0 and lifts off beyond lies on the plane z = 0 over that
    /// part: a region, whether the plane lies on the flat part, 0.9 tolerances above it or below it; lifted off the
    /// plane the patch crosses it at a flat angle within the rim of the region, which is no branch of its own. With
    /// the plane 1.5 tolerances above the flat part there is no region, and the crossing is a branch. And a patch
    /// fitted to a cylinder lies on that cylinder, though the fit is not the cylinder: a region, and nothing 1.5
    /// tolerances off it. The patch is small: over a patch of the size of the radius the certificate that the gap
    /// stays within the tolerance decides only pieces of hundredths of the radius, and their number is the cost.
    #[test]
    fn surfaces_that_lie_on_each_other_give_a_region_and_nothing_else() {
        let graph = |f: &dyn Fn(f64, f64) -> f64, breaks: Vec<f64>| {
            let (s, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y))))
                .expect("a smooth graph");
            Surface::Nurbs(Arc::new(s))
        };
        let breaks = || vec![-5.0, -2.5, 0.0, 2.5, 5.0];
        let lifting = graph(
            &|x, _| {
                let beyond = if x > 0.0 { x } else { 0.0 };
                0.00125 * beyond * beyond * beyond
            },
            breaks(),
        );
        let square = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
        let space = Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
        let asked = |a: &Surface, b: &Surface, uv_a: Box2, uv_b: Box2| {
            let region = SearchRegion { uv_a, uv_b, space };
            let x = traced(a, b, &region, &Hints::default(), TOL).expect("decided");
            assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
            (x.regions.len(), x.branches.len(), x.points.len())
        };
        for lift in [0.0, 0.9, -0.9] {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, lift * TOL), Vec3::Z)));
            assert_eq!(
                asked(&lifting, &plane, square, square),
                (1, 0, 0),
                "the plane {lift} tolerances above the flat part"
            );
        }
        let above = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 1.5 * TOL), Vec3::Z)));
        let (regions, branches, _) = asked(&lifting, &above, square, square);
        assert_eq!(
            (regions, branches),
            (0, 1),
            "the plane beyond the tolerance of the flat part"
        );

        // The cylinder of radius 8 about the line z = −8 along y, and a patch of 2 by 2 fitted to it about its top.
        let radius = 8.0;
        let arc = graph(
            &|x, _| pm_numerics::sqrt(radius * radius - x * x) - radius,
            vec![-1.0, 0.0, 1.0],
        );
        let patch = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        let around = Box2::new(Vec2::new(-PI, -10.0), Vec2::new(PI, 10.0));
        let cylinder = |r: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, -radius), Vec3::Y, Vec3::Z).expect("not parallel");
            Surface::Cylinder(Cylinder::new(frame, r))
        };
        assert_eq!(
            asked(&arc, &cylinder(radius), patch, around),
            (1, 0, 0),
            "on its cylinder"
        );
        assert_eq!(
            asked(&arc, &cylinder(radius - 1.5 * TOL), patch, around),
            (0, 0, 0),
            "beyond the tolerance of the cylinder"
        );
    }

    /// A patch of 12 by 12 fitted to the cylinder of radius 8 about the line z = −8 along y, as a face read from a
    /// file lies on the cylinder of another body: on its cylinder the search finds the region at once, the whole
    /// range one piece decided by the levels of its spans, where the certificate of the derivatives of the distance
    /// took 7,055 pieces of a quarter of a millimetre and 0.76 s; likewise nothing beside the cylinder 1.5 tolerances
    /// smaller (10,495 pieces before). Against the cylinder moved by 0.05 across it is the one line it crosses in.
    #[test]
    fn a_patch_fitted_to_a_cylinder_over_a_wide_area_is_decided_against_it_as_one_piece() {
        use crate::lying_tests::costed;
        let radius = 8.0;
        let breaks = vec![-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0];
        let (graph, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, sqrt(radius * radius - x * x) - radius))
        })
        .expect("a smooth graph");
        let arc = Surface::Nurbs(Arc::new(graph));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-6.0, -6.0), Vec2::new(6.0, 6.0)),
            uv_b: Box2::new(Vec2::new(-PI, -10.0), Vec2::new(PI, 10.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
        };
        let asked = |r: f64, shift: f64| {
            let frame = Frame::new(Vec3::new(shift, 0.0, -radius), Vec3::Y, Vec3::Z).expect("not parallel");
            let cylinder = Surface::Cylinder(Cylinder::new(frame, r));
            let (x, cost) = costed(|| traced(&arc, &cylinder, &region, &Hints::default(), TOL));
            let x = x.expect("decided");
            assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
            (
                (x.regions.len(), x.branches.len(), x.points.len()),
                cost.subdivision_pairs,
            )
        };
        assert_eq!(asked(radius, 0.0), ((1, 0, 0), 1), "on its cylinder");
        assert_eq!(
            asked(radius - 1.5 * TOL, 0.0),
            ((0, 0, 0), 1),
            "beyond the tolerance of the cylinder"
        );
        let (found, _) = asked(radius, 0.05);
        assert_eq!((found.0, found.1), (0, 1), "through the cylinder moved across");
    }

    /// What a piece of a patch is against a plane ([`Search::seek_flat`]), and where a region is sought beside a point
    /// of the band at which the curvatures differ ([`Search::beside_region`]). A patch that is flat for x ≤ 0 and
    /// lifts off as x³ beyond lies on the plane over its flat part, lies at the rim of that region where it has
    /// lifted off within the tolerance, and is apart further on. A trough that touches the plane along a line lies
    /// within the tolerance about that line with a curvature of its own: the zone of a touch, beside which no region
    /// is sought, on the line or off it. And a patch tilted through the plane crosses it.
    #[test]
    fn a_piece_lies_on_a_plane_at_the_rim_of_where_it_does_apart_from_it_or_none_of_these() {
        let graph = |f: &dyn Fn(f64, f64) -> f64| {
            let breaks = vec![-5.0, -2.5, 0.0, 2.5, 5.0];
            let (s, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| Ok(Vec3::new(x, y, f(x, y))))
                .expect("a smooth graph");
            Surface::Nurbs(Arc::new(s))
        };
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
        let square = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
        let region = SearchRegion {
            uv_a: square,
            uv_b: square,
            space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
        };
        let about = |x: f64, half: f64| Box2::new(Vec2::new(x - half, -half), Vec2::new(x + half, half));
        // Whether a region is sought and found beside the point (x, 0) of the patch, a point of the band.
        let beside = |search: &Search<'_>, surface: &Surface, x: f64| {
            let level = plane.implicit().expect("a signed distance");
            let gap = Gap::new(surface, Other::Distance(level), 1.0);
            let lies = gap
                .lies_at(Vec2::new(x, 0.0), None, square, region.space.diagonal(), TOL)
                .expect("a regular point");
            assert!(
                lies.in_band && !lies.equal,
                "a point of the band where the surfaces do not agree: {lies:?}"
            );
            search.beside_region(&gap, Side::A, Vec2::new(x, 0.0), &lies)
        };

        let lifting = graph(&|x, _| {
            let beyond = if x > 0.0 { x } else { 0.0 };
            0.00125 * beyond * beyond * beyond
        });
        let search = Search::new(&lifting, &plane, &region, &Hints::default(), TOL).expect("a search");
        assert_eq!(search.seek_flat(Side::A, about(-1.0, 0.25)), Flat::Lying);
        // At x = 0.05 the patch has lifted off by 0.16 tolerances, with a curvature that fades towards the region.
        assert_eq!(search.seek_flat(Side::A, about(0.05, 0.01)), Flat::Rim);
        assert!(beside(&search, &lifting, 0.05));
        // At x = 3.5 it stands 0.05 above the plane.
        assert_eq!(search.seek_flat(Side::A, about(3.5, 0.25)), Flat::Apart);

        let trough = graph(&|x, _| x * x / 50.0);
        let search = Search::new(&trough, &plane, &region, &Hints::default(), TOL).expect("a search");
        // Within 0.002 of the line the trough lies within a tenth of a tolerance of the plane.
        assert_eq!(search.seek_flat(Side::A, about(0.0, 0.002)), Flat::Open);
        assert_eq!(search.seek_flat(Side::A, about(0.003, 0.002)), Flat::Open);
        assert!(!beside(&search, &trough, 0.002), "beside the line of the touch");
        assert!(!beside(&search, &trough, 0.0), "on it");
        assert_eq!(search.seek_flat(Side::A, about(3.5, 0.25)), Flat::Apart);

        let tilted = graph(&|x, _| 1e-3 * x);
        let search = Search::new(&tilted, &plane, &region, &Hints::default(), TOL).expect("a search");
        assert_eq!(search.seek_flat(Side::A, about(0.0, 0.0005)), Flat::Open, "a crossing");
    }

    /// The touch of [`two_patches_that_touch_along_a_line_from_rim_to_rim_of_both_touch_along_it`], along x = 0 from
    /// y = −10 to 10, with the ranges cut so that the touch meets a rim: it ends where either patch ends, also where
    /// the rim of a patch turned about z crosses it at an angle; it runs along a rim of one patch inside the other, on
    /// the same side of both, or 10⁻³ inside the rim; and a rim beside the line changes nothing. Neither patch has a
    /// signed distance: the crest of the gap lies on one, the gap is measured at the feet on the other, and the crest
    /// ends where the feet leave that one. An end at the rim of the patch the feet lie on is found to the accuracy of
    /// a projection.
    #[test]
    fn a_touch_along_a_line_ends_where_either_patch_ends_and_runs_along_a_rim_of_one() {
        let patch = |k: f64| {
            let knots_u = Arc::new(KnotVector::new(2, vec![0., 0., 0., 1., 1., 1.], false).expect("clamped"));
            let knots_v = Arc::new(KnotVector::new(1, vec![0., 0., 1., 1.], false).expect("clamped"));
            let mut points = Vec::new();
            for (x, z) in [(-10.0, k), (0.0, -k), (10.0, k)] {
                for y in [-10.0, 10.0] {
                    points.push(Vec3::new(x, y, z));
                }
            }
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(knots_u, knots_v, points, vec![1.0; 6]).expect("a valid patch"),
            ))
        };
        let (a, b) = (patch(4.0), patch(-1.0));
        // A flat patch turned by 0.5 about z: its rims cross the line of the touch at an angle.
        let turn = pm_numerics::Transform::from_rotation(Vec3::Z, 0.5);
        let flat = patch(0.0).transformed(&turn);
        let unit = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        // Ranges in (u, v): x = 20 u − 10, y = 20 v − 10.
        let over = |u: (f64, f64), v: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        let whole = (0.0, 1.0);
        // Where the rims y′ = ±4 of the turned patch cross x = 0.
        let oblique = 4.0 / pm_numerics::cos(0.5);
        let cases = [
            ("b ends at y = 2", &b, unit, over(whole, (0.0, 0.6)), (-10.0, 2.0)),
            ("a ends at y = 2", &b, over(whole, (0.0, 0.6)), unit, (-10.0, 2.0)),
            ("b from y = −4 to 2", &b, unit, over(whole, (0.3, 0.6)), (-4.0, 2.0)),
            (
                "a to y = 2, b from y = −4",
                &b,
                over(whole, (0.0, 0.6)),
                over(whole, (0.3, 1.0)),
                (-4.0, 2.0),
            ),
            (
                "b ends at x = 3, beside the line",
                &b,
                unit,
                over((0.0, 0.65), whole),
                (-10.0, 10.0),
            ),
            (
                "a from its rim x = 0, b whole",
                &b,
                over((0.5, 1.0), whole),
                unit,
                (-10.0, 10.0),
            ),
            (
                "a whole, b from its rim x = 0",
                &b,
                unit,
                over((0.5, 1.0), whole),
                (-10.0, 10.0),
            ),
            (
                "both from their rims x = 0",
                &b,
                over((0.5, 1.0), whole),
                over((0.5, 1.0), whole),
                (-10.0, 10.0),
            ),
            (
                "a from x = −0.001, b whole",
                &b,
                over((0.49995, 1.0), whole),
                unit,
                (-10.0, 10.0),
            ),
            ("a flat patch turned about z", &flat, unit, unit, (-10.0, 10.0)),
            (
                "a part of the turned patch",
                &flat,
                unit,
                over((0.3, 0.8), (0.3, 0.7)),
                (-oblique, oblique),
            ),
        ];
        let space = Box3::new(Vec3::new(-60.0, -60.0, -60.0), Vec3::new(60.0, 60.0, 60.0));
        for (name, other, uv_a, uv_b, (y0, y1)) in cases {
            let region = SearchRegion { uv_a, uv_b, space };
            let x = traced(&a, other, &region, &Hints::default(), TOL).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            assert!(x.uncertain.is_empty(), "{name}: {:?}", x.uncertain);
            let [touch] = &x.branches[..] else {
                panic!("{name}: one touch along the line, got {} branches", x.branches.len());
            };
            assert_eq!(touch.contact, Contact::Tangential, "{name}");
            let ends = [touch.curve.eval(touch.t0), touch.curve.eval(touch.t1)];
            let (low, high) = if ends[0].y < ends[1].y {
                (ends[0], ends[1])
            } else {
                (ends[1], ends[0])
            };
            assert!(
                low.dist(Vec3::new(0.0, y0, 0.0)) < 1e-6 && high.dist(Vec3::new(0.0, y1, 0.0)) < 1e-6,
                "{name}: from {low:?} to {high:?}"
            );
        }
        // The curved patch turned about z meets the first one in the point both are level at: a touch in a point.
        let turned = b.transformed(&turn);
        let region = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space,
        };
        let x = traced(&a, &turned, &region, &Hints::default(), TOL).expect("decided");
        assert!(x.uncertain.is_empty() && x.branches.is_empty(), "{:?}", x.uncertain);
        let [point] = &x.points[..] else {
            panic!("one point, got {:?}", x.points);
        };
        assert_eq!(point.kind, PointKind::Touching);
        assert!(point.position.length() < 1e-6, "{:?}", point.position);
    }

    #[test]
    fn two_patches_that_share_a_rim_touch_along_it_and_nowhere_beside_it() {
        // Two patches side by side along the line x = 0, the second one bent down from it like the first bent up
        // (z = ±x² / 40, tangent along the line) and moved up by k tolerances: within the tolerance they touch along
        // the rim both ranges share, beyond it not at all, whichever way. No crest runs there: every point of one
        // patch has its foot beyond the rim of the other. The pairs of pieces on both sides of the rim are explained
        // by the touch along it, far from the limit of the pairs.
        let knots = |degree: usize| {
            let mut k = vec![0.0; degree + 1];
            k.extend(vec![1.0; degree + 1]);
            Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
        };
        // z = bend · x² / 40 over x from 0 to `to`, y from −5 to 5, lifted by `lift`: quadratic along x.
        let patch = |to: f64, bend: f64, lift: f64| {
            let mut points = Vec::new();
            for (x, z) in [(0.0, 0.0), (to / 2.0, 0.0), (to, bend * to * to / 40.0)] {
                for y in [-5.0, 5.0] {
                    points.push(Vec3::new(x, y, z + lift));
                }
            }
            Surface::Nurbs(Arc::new(
                NurbsSurface::new(knots(2), knots(1), points, Vec::new()).expect("regular"),
            ))
        };
        let unit = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        for (k, touches) in [(0.0, 1), (0.5, 1), (-0.5, 1), (3.0, 0), (-3.0, 0)] {
            let (left, right) = (patch(-10.0, 1.0, 0.0), patch(10.0, -1.0, k * TOL));
            let region = SearchRegion {
                uv_a: unit,
                uv_b: unit,
                space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
            };
            let (x, record) = pm_trace::Trace::record(
                pm_trace::TraceLevel::Spans,
                "Test".to_string(),
                pm_trace::monotonic_clock,
                || traced(&left, &right, &region, &Hints::default(), TOL),
            );
            let x = x.expect("decided");
            let pairs = record
                .expect("recorded")
                .counters
                .get(pm_trace::Counter::SubdivisionPairs);
            assert!(x.uncertain.is_empty(), "moved by {k}: {:?}", x.uncertain);
            assert_eq!(x.branches.len(), touches, "moved by {k}");
            for touch in &x.branches {
                assert_eq!(touch.contact, Contact::Tangential, "moved by {k}");
                let ends = [touch.curve.eval(touch.t0), touch.curve.eval(touch.t1)];
                assert!(ends.iter().all(|p| p.x.abs() < 1e-6), "moved by {k}: {ends:?}");
                assert!((ends[0].y - ends[1].y).abs() > 10.0 - 1e-6, "moved by {k}: {ends:?}");
            }
            assert!(
                pairs < (SUBDIVISION_MAX_PAIRS / 32) as u64,
                "moved by {k}: {pairs} pairs"
            );
        }
    }

    #[test]
    fn a_section_whose_curve_on_the_other_surface_lies_beside_the_curve_is_no_touch() {
        // Two planes on each other: the line x = 0 of a as a section on b with its curve in the parameter plane of b,
        // once as measured within the tolerance and once off by a millimetre, as a fit that followed other feet
        // gives it. Only the first is a touch along the line.
        let (a, b) = (
            Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z))),
            Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z))),
        );
        let range = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
        let region = SearchRegion {
            uv_a: range,
            uv_b: range,
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("the ranges overlap");
        let own = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(a.clone(), own.clone())));
        let section = |deviation: f64| crate::CurveSurfaceSection {
            t0: -1.0,
            t1: 1.0,
            pcurve: own.clone(),
            deviation,
            origin: crate::Origin::Within(Range::new(0.0, deviation)),
        };
        let mut touches = Vec::new();
        search.add_touch(Side::A, &curve, &own, &section(1.0), &mut touches);
        assert!(touches.is_empty());
        search.add_touch(Side::A, &curve, &own, &section(TOL / 2.0), &mut touches);
        assert_eq!(touches.len(), 1);
    }

    #[test]
    fn the_part_of_a_rim_that_faces_a_range_along_the_other_follows_the_places_of_the_touch() {
        let line = |side: Side| RimLine {
            side,
            axis: ParameterAxis::V,
            at: 0.0,
        };
        // The parameter along b falls from 3 to 1 while that along a rises from 0 to 4.
        let rim = CommonRim {
            lines: [line(Side::A), line(Side::B)],
            places: vec![[0.0, 3.0], [1.0, 2.5], [4.0, 1.0]],
        };
        assert_eq!(rim.facing(0, (0.0, 1.0)), Some((2.5, 3.0)));
        assert_eq!(rim.facing(0, (1.0, 4.0)), Some((1.0, 2.5)));
        assert_eq!(rim.facing(0, (0.5, 2.5)), Some((1.75, 2.75)));
        // From the side of b, along whose rim the places descend.
        assert_eq!(rim.facing(1, (2.5, 3.0)), Some((0.0, 1.0)));
        assert_eq!(rim.facing(1, (1.0, 2.5)), Some((1.0, 4.0)));
        assert_eq!(rim.facing(1, (1.75, 2.75)), Some((0.5, 2.5)));
        assert_eq!(rim.facing(1, (0.5, 2.0)), None);
        // Beyond the touch along a: nothing faces it.
        assert_eq!(rim.facing(0, (3.0, 4.5)), None);
        assert_eq!(rim.facing(0, (-0.5, 1.0)), None);
    }

    #[test]
    fn a_touch_along_a_curve_nobody_gives_is_found_along_the_crest_of_the_gap() {
        // A cylinder of radius 3 around the round of radius 2, 1 from its axis towards the edge: the round touches it
        // from inside along the line through the middle of its band, which no rim and no contact curve gives. The
        // crest of the gap across the band is that line, and the gap stays within the tolerance along all of it.
        let around = Surface::Cylinder(Cylinder::new(
            frame(Vec3::new(0.0, 2.0 + FRAC_1_SQRT_2, 8.0 - FRAC_1_SQRT_2), Vec3::X),
            3.0,
        ));
        let (result, cells) = box_blend_counting(&around, Box2::new(Vec2::new(1.9, -1.0), Vec2::new(2.8, 11.0)));
        let x = result.expect("the touch along the line is found");
        let [touch] = x.branches.as_slice() else {
            panic!("one branch, got {}", x.branches.len());
        };
        assert_eq!(touch.contact, Contact::Tangential);
        assert!((touch.t1 - touch.t0 - 10.0).abs() < 1e-9, "along the whole edge");
        for t in [touch.t0, (touch.t0 + touch.t1) / 2.0, touch.t1] {
            let p = touch.curve.eval(t);
            let on_line = Vec3::new(p.x, 2.0 - FRAC_1_SQRT_2 * 2.0, 8.0 + FRAC_1_SQRT_2 * 2.0);
            assert!(p.dist(on_line) < 1e-3, "{p:?} beside the line of touch");
        }
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        // The crest explains a ribbon of 8 zones to each side (against a curved surface the ribbon is not widened: the
        // enclosure of the curvature of the gap across loses the cancellation of its terms); beside it the cells are
        // halved until their boxes are thinner than the gap there, about 1,500 cells along this touch of 10 mm.
        assert!(cells < (SUBDIVISION_MAX_PAIRS / 32) as u64, "{cells} cells");
    }

    #[test]
    fn the_way_along_the_cross_sections_finds_what_the_general_way_finds() {
        for (name, blend, other, branches, places) in pairs_of_the_sections() {
            for (a, b) in [(blend.clone(), other.clone()), (other.clone(), blend.clone())] {
                let region = test_region(&a, &b);
                let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("the ranges overlap");
                let Way::Sections(side, distance) = search.way() else {
                    panic!("{name}: the way along the cross sections");
                };
                assert!(
                    search
                        .section_start_points(side, distance, &[], &Hints::default(), &mut FoundTouches::default())
                        .expect("no candidate fails the pair")
                        .expect("the rims")
                        .is_some(),
                    "{name}: the way does not decline"
                );
                let sections = search
                    .traced(&Hints::default())
                    .expect("the way along the cross sections");
                let general = traced_generally(&a, &b, &region, &Hints::default(), TOL).expect("the general way");
                same_results(&sections, &general, TOL, name);
                assert_eq!(
                    (sections.branches.len(), singular_places(&sections).len()),
                    (branches, places),
                    "{name}"
                );
            }
        }
    }
    #[test]
    fn a_candidate_near_a_fold_finds_the_fold_point_whatever_its_parameters_say() {
        use crate::surface_test_support::channel_blend;
        let blend = channel_blend();
        let Surface::Blend(b) = &blend else {
            panic!("a blend surface");
        };
        let u = PI / 4.0;
        let WaveZeros::Two(v, _) = b.fold_places(u) else {
            panic!("the channel folds");
        };
        // A point of the band beside the fold, 10⁻⁵ along the circle, and a plane through it across the band.
        let near = b.circle(u).at(v + 1e-5 / b.circle(u).x.length());
        let (s, c) = sin_cos(u);
        let normal = (Vec3::new(-s, c, 0.0) + Vec3::Z * 0.3).normalized().expect("not zero");
        let plane = Surface::Plane(Plane::new(frame(near, normal)));
        let region = test_region(&blend, &plane);
        let search = Search::new(&blend, &plane, &region, &Hints::default(), TOL).expect("the ranges overlap");
        let uv_b = surface_distance::project(&plane, near, region.uv_b).0;
        let fold = |du: f64, dv: f64| {
            search.fold_near(&GuidePoint {
                position: near,
                uv_a: Vec2::new(u + du, v + dv),
                uv_b,
            })
        };
        let exact = fold(0.0, 0.0).expect("a fold within the zone");
        let zone = FOLD_ZONE_FACTOR * MIN_FEATURE_FACTOR * TOL;
        assert!(exact.dist(near) <= zone);
        // Parameters off by ±10⁻⁵ in both, as a less or more accurate projection gives them: the same fold point.
        for (du, dv) in [(1e-5, 1e-5), (-1e-5, 1e-5), (1e-5, -1e-5), (-1e-5, -1e-5)] {
            let found = fold(du, dv).expect("a fold within the zone");
            assert!(found.dist(exact) <= TOL, "({du}, {dv}): {found:?} against {exact:?}");
        }
        // A point of the band a quarter turn away lies on no fold.
        let away = b.circle(u).at(v + FRAC_PI_2);
        let off = GuidePoint {
            position: away,
            uv_a: Vec2::new(u, v + FRAC_PI_2),
            uv_b: surface_distance::project(&plane, away, region.uv_b).0,
        };
        assert!(search.fold_near(&off).is_none());
    }

    /// A NURBS patch over [0, 1]² of degree (1, 2) with y = v and x from `left` at u = 0 to 1 at u = 1, z = `tilt`
    /// · x + `lift` + `bend` · (y − 0.5)².
    fn sheet(left: f64, tilt: f64, lift: f64, bend: f64) -> Surface {
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let quadratic = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        // (y − 0.5)² over [0, 1] has the Bernstein coefficients 1/4, −1/4, 1/4.
        let square = [0.25, -0.25, 0.25];
        let mut points = Vec::new();
        for i in 0..2 {
            for (j, s) in square.iter().enumerate() {
                let x = if i == 0 { left } else { 1.0 };
                points.push(Vec3::new(x, j as f64 / 2.0, tilt * x + lift + bend * s));
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(linear, quadratic, points, Vec::new()).expect("regular"),
        ))
    }

    /// The square [0, 1]² of the plane z = 0 as a NURBS patch with the parameters (x, y).
    fn floor() -> Surface {
        sheet(0.0, 0.0, 0.0, 0.0)
    }

    #[test]
    fn a_branch_that_crosses_a_rim_flatly_is_found_within_the_deviations_of_the_patches() {
        use pm_geometry::DeviationBounds;

        // The sheet z = x − d + (y − 0.5)² over x in [−1, 1] meets the floor over [0, 1]² in the parabola x = d −
        // (y − 0.5)², which dips across the rim x = 0 of the floor by d, a few tolerances, and crosses it flatly at y =
        // 0.5 ± √d, at a slope of 2√d (0.7°): over the floor the branch is the arc between those crossings.
        let d = 4.0 * TOL;
        let (a, b) = (floor(), sheet(-1.0, 1.0, -d, 1.0));
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let r = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space: Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        let search = Search::new(&a, &b, &r, &Hints::default(), TOL).expect("a search");
        let own = a.approximate(unit).expect("the exact patch");
        let rim = Rim {
            line: RimLine {
                side: Side::A,
                axis: ParameterAxis::V,
                at: 0.0,
            },
            t0: 0.0,
            t1: 1.0,
            other: unit,
        };
        let crossings = |other: &Approximation| {
            let mut starts = Vec::new();
            let piece = RimPiece {
                segment: own.patch.boundary(SurfaceSide::UMin),
                deviation: own.deviation.position.value(),
                extent: Box3::from_points(own.patch.hull()).diagonal(),
            };
            search.patch_rim_starts(rim, &piece, other, &mut ApproachBuffers::default(), &mut starts);
            starts.sort_by(|p, q| p.uv_a.y.total_cmp(&q.uv_a.y));
            starts
        };
        // The patch of the sheet lifted by twice d, with the deviation it then has: the lifted patch misses the rim,
        // the exact sheet crosses it, and the reach of the deviation finds both crossings on the exact surfaces.
        let lifted = sheet(-1.0, 1.0, d, 1.0).approximate(unit).expect("the exact patch");
        let deviating = Approximation {
            deviation: DeviationBounds {
                position: UpperBound::new(2.0 * d),
                ..DeviationBounds::EXACT
            },
            ..lifted
        };
        // Both crossings lie in one run of places, within the band of either: the start points are one or both, a
        // crossing perhaps twice (they merge with the other start points of the search).
        let starts = crossings(&deviating);
        assert!(!starts.is_empty(), "{starts:?}");
        for p in &starts {
            let y = if p.uv_a.y < 0.5 { 0.5 - sqrt(d) } else { 0.5 + sqrt(d) };
            assert!(
                p.uv_a.x.abs() < 1e-12 && (p.uv_a.y - y).abs() < 1e-6,
                "{p:?} at y = {y}"
            );
            assert!(b.eval(p.uv_b.x, p.uv_b.y).dist(p.position) < TOL);
        }
        // The lifted patch stays farther than the tolerance from the rim: without the deviation in the reach no place
        // of the rim comes near it, with it the places hold the crossings.
        let segment = own.patch.boundary(SurfaceSide::UMin);
        assert!(lifted.patch.approaches(&segment, TOL, TOL).is_empty());
        let near = lifted.patch.approaches(&segment, 2.0 * d + TOL, TOL);
        for y in [0.5 - sqrt(d), 0.5 + sqrt(d)] {
            assert!(near.iter().any(|p| p.t0 <= y && y <= p.t1), "{y} in {near:?}");
        }
        // The whole search finds such an arc where tracing can follow it: tracing from a seed on the rim takes no
        // step along an arc as shallow as the one above (its first step leaves the range again), so a deeper one,
        // 0.2 mm long and crossing at 11°.
        let deep = 0.01;
        let x = traced(&a, &sheet(-1.0, 1.0, -deep, 1.0), &r, &Hints::default(), TOL).expect("traced");
        assert_eq!(x.branches.len(), 1, "{x:?}");
    }

    /// U3: the floor against the sheet z = x − 0.5, whose branch is the line x = 0.5 across the floor, with a region
    /// over y in [0.4, 0.6] about the branch that the search is told it does not decide.
    #[test]
    fn a_branch_ends_at_the_rim_of_an_uncertain_region() {
        let (a, b) = (floor(), sheet(0.0, 1.0, -0.5, 0.0));
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let space = Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0));
        let r = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space,
        };
        let hints = Hints::default();
        let mut search = Search::new(&a, &b, &r, &hints, TOL).expect("the ranges overlap");
        search.set_way(Way::General);
        let undecided = Box2::new(Vec2::new(0.4, 0.4), Vec2::new(0.6, 0.6));
        search.undecided(undecided, undecided, space, UncertainReason::MinimumSize);
        let x = search.traced(&hints).expect("an intersection");
        assert_eq!(x.uncertain.len(), 1);
        assert_eq!(x.branches.len(), 2, "{x:?}");
        // Each branch ends at the region on the side of its rectangle it crosses, and at the range on the other end.
        let mut at_rim = Vec::new();
        for raw in &x.branches {
            let ends = [raw.t0, raw.t1].map(|t| raw.pcurve_a.eval(t));
            let k = raw
                .uncertain
                .iter()
                .position(Option::is_some)
                .expect("an end in the region");
            assert_eq!(raw.uncertain[k], Some(0));
            assert_eq!(raw.uncertain[1 - k], None);
            let y = ends[k].y;
            assert!((y - 0.4).abs() < 1e-9 || (y - 0.6).abs() < 1e-9, "the end at y = {y}");
            let far = ends[1 - k].y;
            assert!(
                far.abs() < 1e-9 || (far - 1.0).abs() < 1e-9,
                "the other end at y = {far}"
            );
            at_rim.push(y);
        }
        assert!(
            (at_rim[0] - at_rim[1]).abs() > 0.1,
            "one branch on each side: {at_rim:?}"
        );
        // Outside the region the same as the intersection over a range that leaves it out.
        let below = SearchRegion {
            uv_a: Box2::new(Vec2::ZERO, Vec2::new(1.0, 0.4)),
            ..r
        };
        let alone = traced_generally(&a, &b, &below, &hints, TOL).expect("an intersection");
        assert_eq!(alone.branches.len(), 1);
        let lower = x
            .branches
            .iter()
            .find(|raw| [raw.t0, raw.t1].iter().all(|&t| raw.pcurve_a.eval(t).y < 0.5))
            .expect("the branch below the region");
        let ends = |raw: &Raw| {
            let mut e = [raw.t0, raw.t1].map(|t| raw.curve.eval(t));
            e.sort_by(|p, q| p.y.total_cmp(&q.y));
            e
        };
        for (p, q) in ends(lower).iter().zip(ends(&alone.branches[0]).iter()) {
            assert!(p.dist(*q) < TOL, "{p:?} against {q:?}");
        }
    }

    #[test]
    fn a_pair_whose_oriented_boxes_part_is_no_leaf_though_its_normals_are_apart() {
        // The ramp z = x and the sheet z = 0.7 + x / 2 above it over x in [0, 1]: their boxes overlap (z in [0, 1]
        // and [0.7, 1.2]), their normals differ by 18°, so their cones are apart, and their oriented boxes part along
        // the normal of the ramp, the sheet lying 0.14 to 0.49 above it. The pair falls away at the root, and no rim is
        // searched.
        let (a, b) = (sheet(0.0, 1.0, 0.0, 0.0), sheet(0.0, 0.5, 0.7, 0.0));
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let r = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space: Box3::new(Vec3::new(-2.0, -2.0, -2.0), Vec3::new(2.0, 2.0, 2.0)),
        };
        let record = |f: &dyn Fn()| {
            let ((), record) = pm_trace::Trace::record(
                pm_trace::TraceLevel::Spans,
                "Test".to_string(),
                pm_trace::monotonic_clock,
                f,
            );
            record.expect("recorded").counters
        };
        let counters = record(&|| {
            let x = traced(&a, &b, &r, &Hints::default(), TOL).expect("traced");
            assert!(x.branches.is_empty());
        });
        assert_eq!(counters.get(pm_trace::Counter::SubdivisionPairs), 1);
        assert_eq!(counters.get(pm_trace::Counter::NewtonSolves), 0, "no rim was searched");
    }

    /// How near the cuts of the tests of a cut that touches an end of the data of a surface from within come to that
    /// end, from a hundredth of a micrometre down to a touch.
    const GAPS_TO_THE_END: [f64; 5] = [1e-5, 1e-7, 1e-9, 1e-11, 0.0];

    /// Places per piece of its data at which a curve in the parameter plane is evaluated on its surface: every piece,
    /// however short, so that the dip of a piece beyond an end is seen where an even spacing over the whole curve would
    /// miss it.
    const PLACES_PER_PIECE: usize = 32;

    /// What the cut of a test of a cut that touches an end of data gives for a gap within the target of the corrector
    /// ([`pm_numerics::CORRECTOR_TARGET`]), where the corrector of a step onto the end converges on it.
    enum WithinTheTarget {
        /// The cut, within the data.
        Cut,
        /// The whole region undecided ([`UncertainReason::Flat`]): the march steps onto the end where the cut only
        /// comes within the target of the corrector of it, the node there gets a rate out of the domain, the piece
        /// before it cannot be proven to lie in the domain, and the branch ends as singular, a touch nothing explains.
        /// No data beyond the end; the touch of a rim within the tolerance belongs to the band at the rim, which
        /// resolves it.
        Undecided,
    }

    /// The cuts of `surface` (a) with `cutter(gap)` over `region` for each of [`GAPS_TO_THE_END`], each touching the
    /// lower end of the data of a in its parameter `axis` (0 for u, 1 for v), at x = 0 in space, from within at the
    /// gap: one cut within the tolerance, and every point of its curve in the parameter plane of a within the parameter
    /// resolution of the end or inside it, on a where the curve in space is; evaluated on every piece of the data
    /// ([`PLACES_PER_PIECE`]). For a gap within the target of the corrector what `within` says. Every evaluation of a
    /// beyond the end on the way would be a violated precondition.
    fn cuts_touching_the_end_lie_in_it(
        surface: &Surface,
        cutter: impl Fn(f64) -> Surface,
        region: &SearchRegion,
        axis: usize,
        within: WithinTheTarget,
    ) {
        let end = region.uv_a.min.component(axis);
        for gap in GAPS_TO_THE_END {
            let x = surface.intersect(&cutter(gap), region, &Hints::default(), TOL);
            if gap <= pm_numerics::CORRECTOR_TARGET && matches!(within, WithinTheTarget::Undecided) {
                let x = x.unwrap_or_else(|e| panic!("{gap}: undecided at the touch, got {e:?}"));
                assert!(x.branches.is_empty() && x.points.is_empty(), "{gap}: {x:?}");
                let [undecided] = x.uncertain.as_slice() else {
                    panic!("{gap}: one undecided region, got {x:?}");
                };
                assert_eq!(undecided.reason, UncertainReason::Flat, "{gap}");
                assert_eq!(undecided.uv_a, region.uv_a, "{gap}: over the whole region");
                continue;
            }
            let x = x.unwrap_or_else(|e| panic!("a transversal cut at {gap}, got {e:?}"));
            let [cut] = x.branches.as_slice() else {
                panic!("one cut at {gap}, got {}", x.branches.len());
            };
            assert!(cut.deviation <= TOL, "{gap}: {}", cut.deviation);
            let PCurve::Nurbs2(data) = &cut.pcurve_a else {
                panic!("{gap}: the data of a branch, got {:?}", cut.pcurve_a);
            };
            let mut knots = data.knots().knots().to_vec();
            knots.dedup();
            for piece in knots.windows(2) {
                for k in 0..=PLACES_PER_PIECE {
                    let t = pm_numerics::part_bound(piece[0], piece[1], PLACES_PER_PIECE, k);
                    let uv = cut.pcurve_a.eval(t);
                    assert!(
                        uv.component(axis) >= end - pm_numerics::parameter_resolution_at(end),
                        "{gap}: {uv:?} at {t}"
                    );
                    assert!(surface.eval(uv.x, uv.y).dist(cut.curve.eval(t)) <= TOL, "{gap}: at {t}");
                }
            }
        }
    }

    /// The plane of the cuts of the tests of a cut that touches an end of data: through (1 + gap + 6α, 0, 0) with the
    /// normal (1, −α, α) for α = 1 / (2√2), which cuts the cylinder of radius 2 about the line y = 2, z = 8 along x in
    /// the ellipse x = gap + 1 + cos(θ + π/4), θ the angle about the line: within x ≥ 0, touching x = 0 at gap = 0.
    fn cut_of_the_round(gap: f64) -> Surface {
        let alpha = 1.0 / (2.0 * std::f64::consts::SQRT_2);
        Surface::Plane(Plane::new(frame(
            Vec3::new(1.0 + gap + 6.0 * alpha, 0.0, 0.0),
            Vec3::new(1.0, -alpha, alpha).normalized().expect("not zero"),
        )))
    }

    /// The straight quintic from `origin` along the unit `direction` over [0, `length`], bounded at both ends where its
    /// data end, as the data of an intersection.
    fn bounded_line(origin: Vec3, direction: Vec3, length: f64) -> Curve {
        let points: [Vec3; 6] = std::array::from_fn(|k| origin + direction * (length * k as f64 / 5.0));
        let curve = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, length], &[points], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        Curve::Nurbs(Arc::new(curve))
    }

    /// The length of the data of the surfaces of the tests of a cut that touches an end of data.
    const DATA_LENGTH: f64 = 10.0;

    #[test]
    fn a_cut_that_touches_the_end_of_the_data_of_a_blend_from_within_lies_in_them() {
        // The round of radius 2 about the line y = 2, z = 8 with data over u in [0, 10], cut in u = gap + 1 + cos(θ +
        // π/4) along the cross section, least at θ = 3π/4 in the middle of the round: the cut runs within the data and
        // touches their end u = 0 at gap = 0. Its quintic pieces have Bézier points up to 4·10⁻⁴ beyond the end while
        // their curve stays within; proven so, they are taken as they are, with the deviation of the cut, and every
        // point of the curve on the blend is one the blend evaluates.
        let blend = crate::surface_test_support::box_blend_without_window();
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -3.0), Vec2::new(DATA_LENGTH, 3.0)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        cuts_touching_the_end_lie_in_it(&blend, cut_of_the_round, &region, 0, WithinTheTarget::Cut);
    }

    #[test]
    fn a_cut_that_touches_the_end_of_the_spine_of_a_sweep_from_within_lies_in_it() {
        // The circle of radius 2 about the line y = 2, z = 8 swept along the data of that line over x in [0, 10]: the
        // whole cylinder of the round, its parameter v along the spine x, the angle u about it. The plane of the round
        // cuts it in the closed ellipse v = gap + 1 + cos(u + c), which touches the end v = 0 of the spine at gap = 0;
        // beyond it the spine is not evaluated. Within the target of the corrector the march steps onto the end, the
        // piece before cannot be proven in the domain, and the region is undecided at the touch: before the
        // surfaces on curves were held at the ends of their data, it came back with its curve on the sweep up to
        // 6.8·10⁻⁹ beyond the end of the spine.
        let axis = Frame::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X, Vec3::Y).expect("not parallel");
        let sweep = Surface::Sweep(Arc::new(pm_geometry::SweepSurface::new(
            Curve::Circle(pm_geometry::Circle::new(axis, 2.0)),
            bounded_line(Vec3::new(0.0, 2.0, 8.0), Vec3::X, DATA_LENGTH),
            Vec3::Z,
            0.0,
            pm_geometry::Twist::Rate(0.0),
        )));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, DATA_LENGTH)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        cuts_touching_the_end_lie_in_it(&sweep, cut_of_the_round, &region, 1, WithinTheTarget::Undecided);
    }

    #[test]
    fn a_cut_that_touches_the_end_of_the_profile_of_an_extrusion_from_within_lies_in_it() {
        // The data of a line along x over [0, 10] at y = 2, extruded along z: the plane y = 2 with u = x. The cylinder
        // of radius 1 about the line through (1 + gap, 0, 0) along y cuts it in the circle about u = 1 + gap, which
        // touches the end u = 0 of the profile at gap = 0; beyond it the profile is not evaluated.
        let extrusion = Surface::Extrusion(Arc::new(pm_geometry::ExtrusionSurface::new(
            bounded_line(Vec3::new(0.0, 2.0, 0.0), Vec3::X, DATA_LENGTH),
            Vec3::Z,
        )));
        let cylinder = |gap: f64| {
            let axis = Frame::new(Vec3::new(1.0 + gap, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
            Surface::Cylinder(Cylinder::new(axis, 1.0))
        };
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -3.0), Vec2::new(DATA_LENGTH, 3.0)),
            uv_b: Box2::new(Vec2::new(-20.0, -20.0), Vec2::new(20.0, 20.0)),
            space: Box3::new(Vec3::new(-20.0, -20.0, -20.0), Vec3::new(20.0, 20.0, 20.0)),
        };
        cuts_touching_the_end_lie_in_it(&extrusion, cylinder, &region, 0, WithinTheTarget::Cut);
    }
    #[test]
    fn a_walk_within_the_parameter_resolution_of_its_seed_takes_no_step_and_its_part_is_not_asked() {
        // The general case: ends apart by more than the resolution are a step; at one place, or a rounding apart, no
        // step.
        assert!(takes_a_step(-1.0, 1.0));
        assert!(!takes_a_step(0.0, 0.0));
        let beside = 0.0_f64.next_up();
        assert!(!takes_a_step(0.0, beside));
        // A part about the seed no longer than the resolution comes back as it is, and the pieces about it are not
        // proven for it: of the line where the plane y = 0 cuts the cylinder of radius 2 about z, nothing is built.
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let (plane, cylinder) = (
            Surface::Plane(Plane::new(
                Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel"),
            )),
            Surface::Cylinder(Cylinder::new(axis, 2.0)),
        );
        let position = Vec3::new(2.0, 0.0, 0.0);
        let uv = |s: &Surface| s.implicit().expect("analytic").uv_of(position, Vec2::ZERO);
        let seed = GuidePoint {
            position,
            uv_a: uv(&plane),
            uv_b: uv(&cylinder),
        };
        let open = TracedBranch::new(SurfacePair::new(plane, cylinder, Some(Side::A)), seed, false);
        let (part, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            || regular_about_seed(&open, [End::at(0.0), End::at(beside)]),
        );
        let Some([start, stop]) = part else {
            panic!("a part of no length comes back");
        };
        assert_eq!((start.t, stop.t), (0.0, beside));
        let steps = record.expect("recorded").counters.get(pm_trace::Counter::MarchingSteps);
        assert_eq!(steps, 0, "nothing traced for it");
    }

    #[test]
    #[should_panic(expected = "the ends of a walk lie in their order")]
    fn a_walk_whose_ends_lie_past_each_other_is_a_bug() {
        let _ = takes_a_step(1.0, -1.0);
    }

    /// The length of the zones of touch of [`lobe_into_its_crossing`]: 0.05, as in the tests of the march for this
    /// crossing, beyond the vertex of the hyperbola where the surfaces miss each other by a gap of 10⁻⁶.
    const LOBE_ZONE: f64 = 0.05;

    /// The index of the junction a branch of [`lobe_into_its_crossing`] is split at or ended at: any index, here one
    /// that no other end has.
    const LOBE_JUNCTION: usize = 7;

    /// The lobe of the figure eight where a cylinder of radius 2 about the parallel axis through (2, 0, 0) touches a
    /// torus (R = 3, r = 1) about z from outside at (4, 0, 0), traced from a point on it with zones of touch of
    /// [`LOBE_ZONE`] at both ends fixed at that crossing, as data over its whole domain; with that crossing.
    fn lobe_into_its_crossing() -> (Raw, GuidePoint) {
        let axis = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Surface::Torus(Torus::new(axis(Vec3::ZERO), 3.0, 1.0));
        let cylinder = Surface::Cylinder(Cylinder::new(axis(Vec3::new(2.0, 0.0, 0.0)), 2.0));
        let uv = |s: &Surface, p: Vec3| s.implicit().expect("analytic").uv_of(p, Vec2::ZERO);
        let crossing = Vec3::new(4.0, 0.0, 0.0);
        let end = GuidePoint {
            position: crossing,
            uv_a: uv(&cylinder, crossing),
            uv_b: uv(&torus, crossing),
        };
        // On the lobe at the angle 0.5 about the axis of the cylinder.
        let near = Vec3::new(3.755, 0.959, 0.483);
        let (uv_a, uv_b) = (uv(&cylinder, near), uv(&torus, near));
        let tangent = cylinder
            .normal(uv_a.x, uv_a.y)
            .cross(torus.normal(uv_b.x, uv_b.y))
            .normalized()
            .expect("the surfaces cut across");
        let pair = SurfacePair::new(cylinder, torus, Some(Side::A));
        let seed = pair
            .correct(near, tangent, uv_a, uv_b)
            .expect("the seed lies on both surfaces");
        let zone = Some(TouchZone {
            length: LOBE_ZONE,
            foot: LOBE_ZONE,
            end: Some(end),
        });
        let curve = Arc::new(TracedBranch::new(pair, seed, false).with_touch_zones([zone, zone]));
        let range = curve
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .expect("the lobe has a domain");
        let lobe = raw(&curve, range.lo(), range.hi(), false, [None, None]).expect("the data of the lobe are regular");
        (lobe, end)
    }

    /// The marching steps of `body`, which the trace counts.
    fn marching_steps<T>(body: impl FnOnce() -> T) -> (T, u64) {
        let (value, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "Test".to_string(),
            pm_trace::monotonic_clock,
            body,
        );
        let steps = record.expect("recorded").counters.get(pm_trace::Counter::MarchingSteps);
        (value, steps)
    }

    #[test]
    fn two_arcs_from_a_crossing_to_the_same_point_can_be_different_halves() {
        let (cylinder, torus, region) = figure_eight();
        let search = Search::new(&cylinder, &torus, &region, &Hints::default(), TOL).expect("a search");
        let (lobe, _) = lobe_into_its_crossing();
        let mid = (lobe.t0 + lobe.t1) / 2.0;
        let mut arcs = vec![lobe];
        split_at(&mut arcs, 0, mid, LOBE_JUNCTION, &mut Vec::new());
        assert!(search.same_half(&arcs[0], 0, &arcs[0], 0));
        assert!(search.same_half(&arcs[1], 1, &arcs[1], 1));
        assert!(!search.same_half(&arcs[0], 0, &arcs[1], 1));
        assert!(!search.same_half(&arcs[1], 1, &arcs[0], 0));
        let mut separate = arcs[0].clone();
        separate.ends[1] = None;
        assert!(!search.same_half(&arcs[0], 0, &separate, 0));
    }

    #[test]
    fn the_pieces_of_a_branch_split_at_a_crossing_end_there_with_the_traced_branch_and_its_zones() {
        // The lobe runs at both ends into the crossing where the surfaces touch, its zones fixed there; split in its
        // middle, where a branch passes another crossing within the tolerance: both pieces end at that crossing at t,
        // keep the traced branch with the zones at the ends of its guide, and nothing is traced again.
        let (lobe, _) = lobe_into_its_crossing();
        let traced = lobe.traced.clone().expect("traced");
        let zones = traced.touch_zones();
        let t = (lobe.t0 + lobe.t1) / 2.0;
        let mut branches = vec![lobe.clone()];
        let mut moved = Vec::new();
        let (ends, steps) = marching_steps(|| split_at(&mut branches, 0, t, LOBE_JUNCTION, &mut moved));
        assert_eq!(ends, vec![(0, 1), (1, 0)]);
        assert_eq!(moved, vec![[(0, 1), (1, 1)]]);
        assert_eq!((branches[0].t0, branches[0].t1), (lobe.t0, t));
        assert_eq!((branches[1].t0, branches[1].t1), (t, lobe.t1));
        assert_eq!(branches[0].ends, [None, Some(LOBE_JUNCTION)]);
        assert_eq!(branches[1].ends, [Some(LOBE_JUNCTION), None]);
        for piece in &branches {
            let shared = piece.traced.as_ref().expect("traced");
            assert!(Arc::ptr_eq(shared, &traced), "the pieces share the traced branch");
            assert_eq!(shared.touch_zones(), zones, "the zones stay at the ends of the guide");
        }
        assert_eq!(steps, 0, "nothing traced for the split");
    }

    #[test]
    fn a_branch_ends_at_a_junction_with_the_zone_of_its_guide_where_its_end_lies_in_that_zone() {
        // The end ahead of the lobe lies in its zone, fixed at the crossing: it ends at the junction there as it is,
        // and nothing is traced again.
        let (mut lobe, crossing) = lobe_into_its_crossing();
        let t1 = lobe.t1;
        let traced = lobe.traced.clone().expect("traced");
        assert!(traced.in_touch_zone(Direction::Ahead, t1));
        assert!(!traced.in_touch_zone(Direction::Ahead, (lobe.t0 + t1) / 2.0));
        let (ended, steps) = marching_steps(|| end_at_junction(&mut lobe, 1, LOBE_JUNCTION, crossing, TOL));
        assert!(ended);
        assert_eq!(lobe.ends, [None, Some(LOBE_JUNCTION)]);
        assert_eq!(lobe.t1, t1);
        assert_eq!(steps, 0);
    }

    #[test]
    fn an_end_without_a_zone_ends_at_a_junction_only_where_it_lies_there() {
        // The lobe without zones, as data over the middle half of its range: its end ahead has no zone and lies far
        // from the crossing. It does not end at a junction there and stays as it is; at a junction at its own end it
        // ends as it is. Nothing is traced for either.
        let (lobe, crossing) = lobe_into_its_crossing();
        let plain = Arc::new(lobe.traced.as_ref().expect("traced").with_touch_zones([None, None]));
        let (t0, t1) = (lobe.t0 / 2.0, lobe.t1 / 2.0);
        let middle = raw(&plain, t0, t1, false, [None, None]).expect("the middle of the lobe is regular");
        let mut away = middle.clone();
        let (ended, steps) = marching_steps(|| end_at_junction(&mut away, 1, LOBE_JUNCTION, crossing, TOL));
        assert!(!ended);
        assert_eq!(away.ends, [None, None]);
        assert_eq!((away.t0, away.t1), (t0, t1));
        assert_eq!(steps, 0);
        let own = end_point(&middle, 1);
        let mut there = middle;
        let (ended, steps) = marching_steps(|| end_at_junction(&mut there, 1, LOBE_JUNCTION, own, TOL));
        assert!(ended);
        assert_eq!(there.ends, [None, Some(LOBE_JUNCTION)]);
        assert_eq!((there.t0, there.t1), (t0, t1));
        assert_eq!(steps, 0);
    }

    #[test]
    fn an_end_whose_guide_does_not_run_into_the_point_fixed_for_it_does_not_end_there() {
        // The lobe with a zone ahead whose end is not fixed: its guide stops at the crossing. A junction four zones
        // above the crossing is no point the guide comes near: fixing the zone there moves nothing, the end stays at
        // the crossing, and the branch does not end at that junction. At the crossing itself it does.
        let (lobe, crossing) = lobe_into_its_crossing();
        let zone = Some(TouchZone {
            length: LOBE_ZONE,
            foot: LOBE_ZONE,
            end: None,
        });
        let open = Arc::new(lobe.traced.as_ref().expect("traced").with_touch_zones([None, zone]));
        let range = open
            .domain(lobe.t0 / 2.0, f64::INFINITY)
            .range
            .expect("the lobe has a domain");
        let half = raw(&open, range.lo(), range.hi(), false, [None, None]).expect("the data are regular");
        assert!(open.in_touch_zone(Direction::Ahead, half.t1));
        let beside = GuidePoint {
            position: crossing.position + Vec3::Z * (4.0 * LOBE_ZONE),
            ..crossing
        };
        let mut missed = half.clone();
        assert!(!end_at_junction(&mut missed, 1, LOBE_JUNCTION, beside, TOL));
        assert_eq!(missed.ends, [None, None]);
        assert_eq!((missed.t0, missed.t1), (half.t0, half.t1));
        let mut met = half;
        assert!(end_at_junction(&mut met, 1, LOBE_JUNCTION, crossing, TOL));
        assert_eq!(met.ends, [None, Some(LOBE_JUNCTION)]);
        assert!(met.curve.eval(met.t1).coincides(crossing.position, TOL));
    }

    #[test]
    #[should_panic(
        expected = "a branch ends at a junction with the zone of touch of its guide only at an end in that zone"
    )]
    fn ending_a_piece_of_a_split_with_the_zone_of_its_guide_is_a_bug() {
        // The piece behind the split ends at t within the guide; the zone ahead is that of the crossing the guide
        // runs into, not of the split.
        let (lobe, _) = lobe_into_its_crossing();
        let t = (lobe.t0 + lobe.t1) / 2.0;
        let split = GuidePoint {
            position: lobe.curve.eval(t),
            uv_a: lobe.pcurve_a.eval(t),
            uv_b: lobe.pcurve_b.eval(t),
        };
        let mut branches = vec![lobe];
        split_at(&mut branches, 0, t, LOBE_JUNCTION, &mut Vec::new());
        let _ = end_at_junction(&mut branches[0], 1, LOBE_JUNCTION, split, TOL);
    }

    #[test]
    fn a_start_beyond_the_point_of_the_hints_a_branch_ends_at_is_of_that_branch() {
        // A wall of a letter across a bore: its side, the extrusion of an arc, and the cylinder of the bore. The range of
        // the side reaches beyond the corner at the end of the arc by less than the tolerance across, where the branch
        // crosses it at a small angle: along the branch it reaches beyond the corner by more than the tolerance. The branch
        // ends in the corner, and the point where it leaves the range is a start on what it has beyond it.
        let arc = pm_geometry::Nurbs::bezier(vec![
            Vec3::new(40.6628515625, 0.0, 58.46142333984375),
            Vec3::new(41.0, 0.0, 58.46142333984375),
            Vec3::new(41.297800292968795, 0.0, 58.4059423828125),
        ])
        .expect("an arc");
        let side = Surface::Extrusion(Arc::new(pm_geometry::ExtrusionSurface::new(
            Curve::Nurbs(Arc::new(arc.clone())),
            -Vec3::Y,
        )));
        let radius = 41.91;
        let bore = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), radius));
        let corner = |u: f64| {
            let p = arc.eval(u);
            Vec3::new(p.x, -sqrt(radius * radius - p.x * p.x), p.z)
        };
        let corners = [corner(0.0), corner(1.0)];
        let tol = 2.0 * TOL;
        let speed = arc.derivative(1.0).length();
        for across in [0.0, 0.1 * tol, 0.3 * tol, 0.9 * tol] {
            let within = SearchRegion {
                uv_a: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0 + across / speed, 21.4)),
                uv_b: Box2::new(Vec2::new(-TAU, 0.0), Vec2::new(TAU, 94.0)),
                space: Box3::new(Vec3::new(40.0, -22.0, 58.0), Vec3::new(42.0, 1.0, 59.0)),
            };
            let hints = Hints {
                through: corners.to_vec(),
                ..Hints::default()
            };
            let x = traced(&side, &bore, &within, &hints, tol).expect("the side crosses the bore");
            assert_eq!(x.branches.len(), 1, "{across}: {:?}", x.branches);
            let branch = &x.branches[0];
            for (t, at) in [(branch.t0, corners[1]), (branch.t1, corners[0])] {
                assert!(
                    branch.curve.eval(t).coincides(at, tol),
                    "{across}: end at {:?}",
                    branch.curve.eval(t)
                );
            }
            assert!(
                x.points
                    .iter()
                    .all(|p| corners.iter().any(|c| c.coincides(p.position, tol)))
            );
        }
    }

    /// The heights of the Bézier points of a bicubic dome over [−10, 10]², whose summit (0, 0, 3.5625) is the middle
    /// of the patch: the pieces of one smooth surface for the tests of contact on the pieces.
    const DOME: [[f64; 4]; 4] = [
        [0.0, 2.0, 2.0, 0.0],
        [2.0, 5.0, 5.0, 2.0],
        [2.0, 5.0, 5.0, 2.0],
        [0.0, 2.0, 2.0, 0.0],
    ];

    /// The cubic Bézier curve with the points `c` restricted to [t0, t1] of its parameter, by de Casteljau.
    fn restricted(c: [Vec3; 4], t0: f64, t1: f64) -> [Vec3; 4] {
        let split = |c: [Vec3; 4], t: f64| {
            let lerp = |p: Vec3, q: Vec3| p + (q - p) * t;
            let (b1, b2, b3) = (lerp(c[0], c[1]), lerp(c[1], c[2]), lerp(c[2], c[3]));
            let (c1, c2) = (lerp(b1, b2), lerp(b2, b3));
            let d = lerp(c1, c2);
            ([c[0], b1, c1, d], [d, c2, b3, c[3]])
        };
        let right = split(c, t0).1;
        split(right, (t1 - t0) / (1.0 - t0)).0
    }

    /// The part of the dome ([`DOME`]) over [u0, u1] × [v0, v1] of its parameters, as a bicubic NURBS over [0, 1]²:
    /// another value of the same points.
    fn dome_part((u0, u1): (f64, f64), (v0, v1): (f64, f64)) -> Surface {
        let net: [[Vec3; 4]; 4] = std::array::from_fn(|i| {
            std::array::from_fn(|j| Vec3::new(20.0 * i as f64 / 3.0 - 10.0, 20.0 * j as f64 / 3.0 - 10.0, DOME[i][j]))
        });
        let rows: [[Vec3; 4]; 4] = std::array::from_fn(|i| restricted(net[i], v0, v1));
        let columns: [[Vec3; 4]; 4] = std::array::from_fn(|j| restricted(rows.map(|row| row[j]), u0, u1));
        let points = (0..4).flat_map(|i| (0..4).map(move |j| columns[j][i])).collect();
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid"));
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("regular"),
        ))
    }

    /// The search region of two pieces over [0, 1]² each: the common part of their boxes, as the intersection of two
    /// faces asks it.
    fn pieces_region(a: &Surface, b: &Surface) -> SearchRegion {
        let whole = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
        SearchRegion {
            uv_a: whole,
            uv_b: whole,
            space: a
                .bounding_box(whole)
                .expanded(TOL)
                .intersection(&b.bounding_box(whole).expanded(TOL)),
        }
    }

    #[test]
    fn diagonal_neighbours_on_one_surface_touch_in_their_common_corner_only() {
        // The quarters [0, 0.5]² and [0.5, 1]² of the dome share the summit H: the continuation of each beyond H is the
        // other, both eigenvalues of the second order of their gap are flat across the region, and contact is decided on
        // the pieces: no rim of one runs on the other, so they share the corner H, a point where they touch.
        let (a, b) = (dome_part((0.0, 0.5), (0.0, 0.5)), dome_part((0.5, 1.0), (0.5, 1.0)));
        let summit = Vec3::new(0.0, 0.0, 3.5625);
        for (a, b) in [(&a, &b), (&b, &a)] {
            let x = traced(a, b, &pieces_region(a, b), &Hints::default(), TOL).expect("decided");
            assert!(
                x.branches.is_empty() && x.regions.is_empty() && x.uncertain.is_empty(),
                "{x:?}"
            );
            assert_eq!(x.points.len(), 1, "{:?}", x.points);
            assert_eq!(x.points[0].kind, PointKind::Touching);
            assert!(
                x.points[0].position.coincides(summit, TOL),
                "{:?}",
                x.points[0].position
            );
        }
    }

    #[test]
    fn pieces_of_one_surface_that_overlap_lie_on_each_other_over_a_region_which_is_the_whole_result() {
        // [0, 0.75]² and [0.25, 1]² of the dome overlap over [0.25, 0.75]²: a point where the surfaces lie on each other
        // lies inside both ranges, so the pieces overlap, and the region is all the intersection says.
        let (a, b) = (dome_part((0.0, 0.75), (0.0, 0.75)), dome_part((0.25, 1.0), (0.25, 1.0)));
        for (a, b) in [(&a, &b), (&b, &a)] {
            let x = traced(a, b, &pieces_region(a, b), &Hints::default(), TOL).expect("decided");
            assert_eq!(x.regions.len(), 1, "{x:?}");
            assert_eq!(x.regions[0].orientation, crate::Orientation::Same);
            assert!(
                x.branches.is_empty() && x.points.is_empty() && x.uncertain.is_empty(),
                "{x:?}"
            );
        }
    }

    #[test]
    fn neighbours_on_one_surface_touch_along_their_common_rim() {
        // The halves u in [0, 0.5] and [0.5, 1] of the dome share the rim x = 0 of it: the touch along that rim, from
        // end to end, and nothing else, against the general case of the pieces that share a corner only (above).
        let (a, b) = (dome_part((0.0, 0.5), (0.0, 1.0)), dome_part((0.5, 1.0), (0.0, 1.0)));
        let ends = [Vec3::new(0.0, -10.0, 1.5), Vec3::new(0.0, 10.0, 1.5)];
        let x = traced(&a, &b, &pieces_region(&a, &b), &Hints::default(), TOL).expect("decided");
        assert!(x.regions.is_empty() && x.uncertain.is_empty(), "{x:?}");
        assert_eq!(x.branches.len(), 1, "{x:?}");
        let branch = &x.branches[0];
        assert_eq!(branch.contact, Contact::Tangential);
        for t in [branch.t0, (branch.t0 + branch.t1) / 2.0, branch.t1] {
            let p = branch.curve.eval(t);
            assert!(
                classify(p.x, TOL) == Comparison::Within,
                "the touch runs along x = 0: {p:?}"
            );
        }
        for end in [branch.curve.eval(branch.t0), branch.curve.eval(branch.t1)] {
            assert!(ends.iter().any(|e| e.coincides(end, TOL)), "{end:?}");
        }
    }

    #[test]
    fn the_ends_of_a_search_at_a_classification_are_its_results() {
        // A touch along a curve nobody gives is the whole region undecided; an overlap of the pieces is a region where
        // the surfaces lie on each other with the orientation at its place; every other failure passes.
        let (a, b) = (dome_part((0.0, 0.75), (0.0, 0.75)), dome_part((0.25, 1.0), (0.25, 1.0)));
        let region = pieces_region(&a, &b);
        let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("a region");
        let at = Vec3::new(0.0, 0.0, 3.5625);
        let flat = search
            .settled(Err(IntersectionError::Tangential(at)))
            .expect("a result");
        assert!(flat.branches.is_empty() && flat.points.is_empty() && flat.regions.is_empty());
        assert_eq!(flat.uncertain.len(), 1);
        let undecided = flat.uncertain[0];
        assert_eq!(undecided.reason, UncertainReason::Flat);
        assert_eq!(
            (undecided.uv_a, undecided.uv_b),
            (search.region.uv_a, search.region.uv_b)
        );
        let lying = search
            .settled(Err(IntersectionError::Coincident(at)))
            .expect("a result");
        assert_eq!(lying.regions.len(), 1);
        assert_eq!(lying.regions[0].orientation, crate::Orientation::Same);
        assert!(lying.branches.is_empty() && lying.points.is_empty() && lying.uncertain.is_empty());
        assert!(matches!(
            search.settled(Err(IntersectionError::NotConverged(at))),
            Err(IntersectionError::NotConverged(p)) if p == at
        ));
    }

    /// The sheet z = s³ over x and y in [−1, 1] with s = x, or s = y if `along_y`.
    fn cubic_sheet(along_y: bool) -> Surface {
        let cubic = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let linear = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
        // The Bernstein coefficients of s³ over [−1, 1].
        let cube = [-1.0, 1.0, -1.0, 1.0];
        let mut points = Vec::new();
        for (i, z) in cube.into_iter().enumerate() {
            for t in [-1.0, 1.0] {
                let s = -1.0 + 2.0 * i as f64 / 3.0;
                points.push(if along_y {
                    Vec3::new(t, s, z)
                } else {
                    Vec3::new(s, t, z)
                });
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::new(cubic), Arc::new(linear), points, Vec::new()).expect("regular"),
        ))
    }

    #[test]
    fn a_touch_of_third_order_is_no_crossing_of_two_branches() {
        // z = x³ and z = y³ touch the plane z = 0 at the origin without curvature and meet in the one curve x = y
        // through it: x³ − y³ = (x − y)(x² + xy + y²). A billionth beside the origin, on that curve, Q has the
        // eigenvalues ±6·10⁻⁹: indefinite, but its zones reach 40 far, beyond the region of 2 by 2, so that it tells
        // no direction in which a branch leaves.
        const BESIDE: f64 = 1e-9;
        let (a, b) = (cubic_sheet(false), cubic_sheet(true));
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let region = SearchRegion {
            uv_a: unit,
            uv_b: unit,
            space: Box3::new(Vec3::new(-1.0, -1.0, -1.0), Vec3::new(1.0, 1.0, 1.0)),
        };
        let search = Search::new(&a, &b, &region, &Hints::default(), TOL).expect("a search");
        let at = |s: f64| {
            let uv = Vec2::new(0.5 + s / 2.0, 0.5 + s / 2.0);
            GuidePoint {
                position: a.eval(uv.x, uv.y),
                uv_a: uv,
                uv_b: uv,
            }
        };
        let crossing_at = |p: GuidePoint| {
            let candidate = Candidate {
                point: p,
                ends: Vec::new(),
            };
            search.crossing(&candidate, p, search.zone_radius(&p), &[], &mut Vec::new(), 0)
        };
        let p = at(BESIDE);
        let halves = search.crossing_directions(&p);
        assert_eq!(halves.len(), 4, "Q is indefinite there: {halves:?}");
        assert!(halves.iter().all(|&(_, length)| length > 10.0), "{halves:?}");
        assert!(matches!(crossing_at(p), Err(IntersectionError::NotConverged(q)) if q == p.position));
    }

    #[test]
    fn a_known_touch_along_a_rim_of_both_ranges_drops_the_pairs_beside_it_as_a_found_one_does() {
        // The halves of the dome that share the rim x = 0, with that rim as a known branch along which they touch, as
        // the Boolean gives the edge of one face that lies on the other: the pairs on both sides of it hold nothing
        // but the touch, as when the touch is found along the rims (the general case, without the hint).
        let (a, b) = (dome_part((0.0, 0.5), (0.0, 1.0)), dome_part((0.5, 1.0), (0.0, 1.0)));
        let curve = a.parameter_line(ParameterAxis::V, 1.0).expect("a line of the patch");
        let rim = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::Y));
        let ends = [curve.eval(0.0), curve.eval(1.0)];
        let known = crate::IntersectionBranch {
            curve,
            pcurve_a: rim(1.0),
            pcurve_b: rim(0.0),
            t0: 0.0,
            t1: 1.0,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Tangential,
            deviation: 0.0,
        };
        let hints = Hints {
            through: ends.to_vec(),
            known: vec![known],
            ..Hints::default()
        };
        let region = pieces_region(&a, &b);
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("a region");
        assert_eq!(
            search.known_found(&hints).rims.len(),
            1,
            "the known touch runs along a rim of both ranges"
        );
        let with = a.intersect(&b, &region, &hints, TOL).expect("decided");
        let without = a.intersect(&b, &region, &Hints::default(), TOL).expect("decided");
        for x in [&with, &without] {
            assert!(x.uncertain.is_empty() && x.regions.is_empty(), "{x:?}");
            assert_eq!(x.branches.len(), 1, "{x:?}");
            assert_eq!(x.branches[0].contact, Contact::Tangential);
            for t in [x.branches[0].t0, x.branches[0].t1] {
                let end = x.branches[0].curve.eval(t);
                assert!(ends.iter().any(|e| e.coincides(end, TOL)), "{end:?}");
            }
        }
    }

    /// The Bézier curve with the control points (x, y) `points` at the height z = 0.
    fn outline(points: &[(f64, f64)]) -> Curve {
        let degree = points.len() - 1;
        let mut knots = vec![0.0; degree + 1];
        knots.extend(vec![1.0; degree + 1]);
        let knots = Arc::new(KnotVector::new(degree, knots, false).expect("valid knots"));
        let points = points.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve"),
        ))
    }

    /// The outline with a straight start along y: its curvature vanishes there and a wall along y meets it with a
    /// touch of third order.
    const RUNNING_OUT: [(f64, f64); 6] = [
        (0.0, 0.0),
        (0.0, 7.75),
        (0.0, 14.55),
        (6.7, 21.25),
        (13.5, 21.25),
        (21.25, 21.25),
    ];

    /// Two walls over `outline`, which they share at z = 0: a straight down over v [0, 25], b along (0, lean, 1) over
    /// the range `v` of its length, both over the ranges of the parameter `u`. With the shared curve over the range
    /// both hold as the known branch and its ends as the points of the hints, as the Boolean gives them.
    fn walls_on_one_outline(
        outline: &Curve,
        lean: f64,
        u: [(f64, f64); 2],
        v: (f64, f64),
    ) -> (Surface, Surface, SearchRegion, Hints) {
        let wall = |d: Vec3| {
            let d = d.normalized().expect("a direction");
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(outline.clone(), d)))
        };
        let (a, b) = (wall(-Vec3::Z), wall(Vec3::new(0.0, lean, 1.0)));
        let range = |(u0, u1): (f64, f64), (v0, v1): (f64, f64)| Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
        let (uv_a, uv_b) = (range(u[0], (0.0, 25.0)), range(u[1], v));
        let region = SearchRegion {
            uv_a,
            uv_b,
            space: a
                .bounding_box(uv_a)
                .expanded(TOL)
                .intersection(&b.bounding_box(uv_b).expanded(TOL)),
        };
        let (t0, t1) = (u[0].0.max(u[1].0), u[0].1.min(u[1].1));
        let rim = || PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let hints = Hints {
            through: vec![outline.eval(t0), outline.eval(t1)],
            known: vec![crate::IntersectionBranch {
                curve: outline.clone(),
                pcurve_a: rim(),
                pcurve_b: rim(),
                t0,
                t1,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Transversal,
                deviation: 0.0,
            }],
            ..Hints::default()
        };
        (a, b, region, hints)
    }

    /// Asserts that the known branch of `walls` is all the surfaces share, in either order, and returns the pairs the
    /// search took, the larger number of both orders.
    fn only_the_known_branch(name: &str, (a, b, region, hints): &(Surface, Surface, SearchRegion, Hints)) -> u64 {
        let swapped = Hints {
            known: hints
                .known
                .iter()
                .map(|k| crate::IntersectionBranch {
                    pcurve_a: k.pcurve_b.clone(),
                    pcurve_b: k.pcurve_a.clone(),
                    ..k.clone()
                })
                .collect(),
            ..hints.clone()
        };
        let mut most = 0;
        for (order, a, b, region, hints) in [
            ("a with b", a, b, *region, hints),
            ("b with a", b, a, region.swapped(), &swapped),
        ] {
            let (x, record) = pm_trace::Trace::record(
                pm_trace::TraceLevel::Spans,
                "Test".to_string(),
                pm_trace::monotonic_clock,
                || a.intersect(b, &region, hints, TOL),
            );
            let x = x.unwrap_or_else(|e| panic!("{name}, {order}: {e:?}"));
            assert!(x.uncertain.is_empty(), "{name}, {order}: {:?}", x.uncertain);
            assert!(x.regions.is_empty(), "{name}, {order}");
            assert_eq!(x.branches.len(), 1, "{name}, {order}: {:?}", x.branches);
            assert!(
                x.points.iter().all(|p| p.hint.is_some()),
                "{name}, {order}: {:?}",
                x.points
            );
            let pairs = record
                .expect("recorded")
                .counters
                .get(pm_trace::Counter::SubdivisionPairs);
            most = most.max(pairs);
        }
        most
    }

    #[test]
    fn walls_that_share_an_edge_and_touch_at_an_end_of_it_share_nothing_else() {
        let mirrored = RUNNING_OUT.map(|(x, y)| (-x, y));
        // Straight at both ends: both walls touch along y at either end of the edge.
        let both = [
            (0.0, 0.0),
            (0.0, 8.0),
            (0.0, 15.0),
            (10.0, 22.0),
            (10.0, 29.0),
            (10.0, 37.0),
        ];
        // Curved at the start: a touch of second order there.
        let arc = [(0.0, 0.0), (0.0, 10.0), (10.0, 20.0)];
        let whole = [(0.0, 1.0); 2];
        // x = y³ / 125: the walls touch in the middle of the outline, where b begins or ends.
        let bend = [(-1.0, -5.0), (1.0, -5.0 / 3.0), (-1.0, 5.0 / 3.0), (1.0, 5.0)];
        for (name, points, u) in [
            ("a touch of third order", &RUNNING_OUT[..], whole),
            ("mirrored", &mirrored[..], whole),
            ("both ends", &both[..], whole),
            ("a touch of second order", &arc[..], whole),
            ("the touch inside a rim of a", &bend[..], [(0.0, 1.0), (0.5, 1.0)]),
            (
                "the touch inside a rim of a, from below",
                &bend[..],
                [(0.0, 1.0), (0.0, 0.5)],
            ),
        ] {
            for lean in [1.05, -1.05, 0.2] {
                let walls = walls_on_one_outline(&outline(points), lean, u, (0.0, 53.0));
                let pairs = only_the_known_branch(&format!("{name}, lean {lean}"), &walls);
                assert!(pairs < 1000, "{name}, lean {lean}: {pairs} pairs");
            }
        }
    }

    #[test]
    fn walls_on_one_side_of_a_shared_edge_that_touch_at_an_end_of_it_share_nothing_else() {
        // Both walls go down from the edge, one of them at a slant: about the touch they lie within the tolerance of
        // each other over a zone as wide as the third root of the tolerance over the rate of their curvature.
        let whole = [(0.0, 1.0); 2];
        for lean in [1.05, -1.05, 0.05, -0.05] {
            let walls = walls_on_one_outline(&outline(&RUNNING_OUT), lean, whole, (-30.0, 0.0));
            only_the_known_branch(&format!("lean {lean}"), &walls);
        }
    }

    #[test]
    fn the_zone_about_a_touch_of_third_order_ends_where_the_walls_part() {
        // x = c · y³ near the start, c = 10 · 6.7 / 38.75³: at the depth z the slanted wall, moved by k z, parts from
        // the straight one by c · (k z)³ or more, the least where the ranges end: at the wall x = 0, or where the
        // slanted one leaves it, k z beside the point below the start. That reaches the tolerance at z = ∛(tol / c) /
        // k, at most √(1 + k²) times as far from the start; the circles double, so that the zone ends before twice
        // that. It ends earlier where the walls cross cleanly before they part.
        let c = 10.0 * 6.7 / (38.75 * 38.75 * 38.75);
        for lean in [1.05, -1.05, 0.2] {
            let (a, b, region, hints) =
                walls_on_one_outline(&outline(&RUNNING_OUT), lean, [(0.0, 1.0); 2], (-30.0, 0.0));
            let search = Search::new(&a, &b, &region, &hints, TOL).expect("a search");
            let zones = search.point_zones(&hints);
            let [(point, KnownTouch::End(zone))] = zones.as_slice() else {
                panic!("the zone of the start alone: {zones:?}");
            };
            assert!(point.position.length() < TOL);
            let least = cbrt(TOL / c) / lean.abs() * Vec2::new(1.0, lean).length();
            assert!(
                zone.0.radius < 2.0 * least,
                "lean {lean}: {} against {least}",
                zone.0.radius
            );
            assert!(zones[0].1.explains(Vec3::ZERO) && !zones[0].1.explains(Vec3::Y * 9.0 * least));
        }
    }

    #[test]
    fn walls_that_stay_within_the_tolerance_of_each_other_have_no_zone_about_an_end() {
        // Slanted by a billionth the walls lie on each other over the whole region: no circle about the start is
        // decided, and the result does not say that they share the edge alone.
        let (a, b, region, hints) = walls_on_one_outline(&outline(&RUNNING_OUT), 1e-9, [(0.0, 1.0); 2], (-30.0, 0.0));
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("a search");
        assert!(search.point_zones(&hints).is_empty());
        let x = a.intersect(&b, &region, &hints, TOL).expect("a result");
        assert!(!x.regions.is_empty() || !x.uncertain.is_empty(), "{x:?}");
    }

    /// The graph z = `height`(x, y), a polynomial of degree three at most in each, over [−1, 1]², as a, and the ground
    /// z = 0 as b, both over x in [−1, 1] and y in [`from`, 1]. With the line x = 0, y ≥ 0, which they must share, as
    /// the known branch and its ends as the points of the hints.
    fn graph_and_ground(height: impl Fn(f64, f64) -> f64, from: f64) -> (Surface, Surface, SearchRegion, Hints) {
        let breaks = vec![-1.0, 0.0, 1.0];
        let (graph, _) = NurbsSurface::fit(breaks.clone(), breaks, [false; 2], |x, y| {
            Ok(Vec3::new(x, y, height(x, y)))
        })
        .expect("a smooth graph");
        let (a, b) = (
            Surface::Nurbs(Arc::new(graph)),
            Surface::Plane(Plane::new(Frame::WORLD)),
        );
        let range = Box2::new(Vec2::new(-1.0, from), Vec2::new(1.0, 1.0));
        let region = SearchRegion {
            uv_a: range,
            uv_b: range,
            space: Box3::new(Vec3::new(-1.0, from, -1.0), Vec3::new(1.0, 1.0, 1.0)),
        };
        let half = || PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
        let hints = Hints {
            through: vec![Vec3::ZERO, Vec3::Y],
            known: vec![crate::IntersectionBranch {
                curve: Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::Y)),
                pcurve_a: half(),
                pcurve_b: half(),
                t0: 0.0,
                t1: 1.0,
                ends: BranchEnds::Open(0, 1),
                contact: Contact::Transversal,
                deviation: 0.0,
            }],
            ..Hints::default()
        };
        (a, b, region, hints)
    }

    #[test]
    fn a_crossing_at_the_end_of_a_known_branch_about_which_no_ball_holds_joins_its_branches() {
        // The graph z = x (x − y/4 − 40 y²) meets the ground in the lines x = 0 and x = y/4 + 40 y², which cross at the
        // origin by the second order. Along the eigenvector of the smaller eigenvalue, about −1/32, the third order
        // outweighs the second within the zone of the crossing, so that no ball holds. The ranges begin at y = 0 and
        // leave out one side of that direction.
        let bent = |y: f64| y / 4.0 + 40.0 * y * y;
        let (a, b, region, hints) = graph_and_ground(|x, y| x * (x - bent(y)), 0.0);
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("a search");
        assert!(search.ends_a_crossing(&hints, 0));
        assert!(
            search.point_zones(&hints).is_empty(),
            "{:?}",
            search.point_zones(&hints)
        );
        let x = a.intersect(&b, &region, &hints, TOL).expect("a result");
        assert!(x.uncertain.is_empty() && x.regions.is_empty(), "{x:?}");
        assert_eq!(x.branches.len(), 2, "{:?}", x.branches);
        for branch in &x.branches {
            let BranchEnds::Open(first, last) = branch.ends else {
                panic!("a branch from the origin: {branch:?}");
            };
            assert!(first == 0 || last == 0, "{branch:?}");
            for t in [branch.t0, (branch.t0 + branch.t1) / 2.0, branch.t1] {
                let p = branch.curve.eval(t);
                assert!(p.x.abs() < TOL || (p.x - bent(p.y)).abs() < 2.0 * TOL, "{p:?}");
            }
        }
    }

    #[test]
    fn branches_that_leave_the_end_of_a_known_one_are_found_and_joined_at_it() {
        // The graph z = x (x² − y²) meets the ground in the lines x = 0 and x = ±y, which cross at the origin, where it
        // touches the ground to the third order. Of the six halves x = 0, y ≥ 0 is known; the zone about its end hides
        // none of the others.
        let (a, b, region, hints) = graph_and_ground(|x, y| x * (x * x - y * y), -1.0);
        let search = Search::new(&a, &b, &region, &hints, TOL).expect("a search");
        assert!(matches!(
            search.point_zones(&hints).as_slice(),
            [(_, KnownTouch::End(_))]
        ));
        let x = a.intersect(&b, &region, &hints, TOL).expect("a result");
        assert!(x.uncertain.is_empty() && x.regions.is_empty(), "{x:?}");
        assert_eq!(x.branches.len(), 6, "{:?}", x.branches);
        let mut far = Vec::new();
        for branch in &x.branches {
            let BranchEnds::Open(first, last) = branch.ends else {
                panic!("a half ends at the origin: {branch:?}");
            };
            let ends = [(first, branch.t0), (last, branch.t1)].map(|(point, t)| (point, branch.curve.eval(t)));
            let (at_origin, beyond) = if first == 0 {
                (ends[0], ends[1])
            } else {
                (ends[1], ends[0])
            };
            assert_eq!(at_origin.0, 0, "{branch:?}");
            assert!(at_origin.1.coincides(Vec3::ZERO, TOL), "{branch:?}");
            far.push(beyond.1);
        }
        for (x, y) in [
            (0.0, 1.0),
            (0.0, -1.0),
            (1.0, 1.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (-1.0, -1.0),
        ] {
            let end = Vec3::new(x, y, 0.0);
            assert_eq!(far.iter().filter(|p| p.coincides(end, TOL)).count(), 1, "{end:?}");
        }
    }
}
