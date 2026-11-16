//! The search for start points of a pair in which one side P is a blend surface and the other side X enters by a
//! signed distance d ([`Distance`]), the way along the cross sections (see the deviations of the module above). A blend
//! surface is a channel surface: its line u = const is a circle, S(u, v) = M(u) + cos v · X(u) + sin v · Y(u). Where
//! the circles cross X at an angle, the zeros of f = d ∘ S form curves v = h(u) that never turn back in u, and every
//! such curve reaches the circles at the ends of the range of u, a rim of the range of v or a bound of the range of X,
//! which are searched in one parameter each. Only where a circle runs along X (f and ∂f/∂v vanish together) or P may
//! fold does the parameter plane need more: there the cells take the test of a leaf of the implicit way, whose rims are
//! searched, and below that the minimum size, whose rims are searched too.
//!
//! The implicit way asks of every leaf that ∇f vanishes nowhere over it, the normal cone of P separated from the cone
//! of the gradients of d, and searches the rims of every leaf; the normal cones of a blend surface come from the
//! patches of its fit, per piece, and the rims are many. Here a cell first needs only that ∂f/∂v keeps its sign over
//! it, which the cone of the gradients of d and a bound of the change of S_v decide in O(1), and its rims are searched
//! only where they lie on the rim of the range; the normal cone of P is asked of such a cell near X only to rule out a
//! fold there.
//!
//! X may be a blend surface itself, of constant radius, by the distance from the curve of the centres of its circles
//! where its tube is proven not to overlap itself ([`Distance::BlendTube`]); of two blend surfaces the one with fewer
//! spans is P, and two of one radius that share a ball take the general way unless the caller reports their touches
//! (see `sections_side` and `tubes_touch` in the module above). A cell is then away first by |d| at its centre, a foot
//! on the curve of centres, before the projection onto the arcs of X ([`Search::apart`]).

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{
    BlendSurface, DISTANCE_LIPSCHITZ, Implicit, LEVEL_POINTS, NormalCone, ParameterAxis, Surface, SurfaceEval, Torus,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, Lipschitz, Polynomial, Range, Vec2, Vec3, atan2, classify,
    compare_exact, compare_with_tolerance, larger_exact, same_parameter, smaller_exact, sqrt,
};

use super::implicit::Level;
use super::{
    Ball, Candidate, FoundTouches, KnownTouch, PieceOutcome, Rim, RimLine, SUBDIVISION_MAX_PAIRS, Search,
    TANGENCY_ASK_SHRINK, TANGENCY_CANDIDATE_ANGLE, below_minimum_size, rims_on, swapped,
};
use crate::march::{GuidePoint, Side};
use crate::patch_tree::Tree;
use crate::surface_surface::Raw;
use crate::{Hints, IntersectionError};
use crate::{PROJECTION_TARGET, surface_distance};

/// What the way along the cross sections finds: the start points, the candidates for singular points and the touches
/// along rims.
pub(super) type Sections = (Vec<GuidePoint>, Vec<Candidate>, Vec<Raw>);

/// What the way along the cross sections gives the pair when no candidate fails it ([`Search::section_start_points`]):
/// what it finds; nothing where it declines; or the failure of one of its searches of the rims. In both latter cases
/// the pair takes another way.
pub(super) type SectionsWay = Result<Option<Sections>, IntersectionError>;

/// The signed distance d by which the other side X enters the way along the cross sections ([`Level`]): its signed
/// distance where it is implicit ([`Surface::implicit`]); for a spindle torus, which is not, the distance from the
/// middle circle of its tube less its minor radius ([`Torus::tube_distance`]), which vanishes on the torus and is
/// 1-Lipschitz too; for a blend surface of constant radius, the distance from the curve of the centres of its circles
/// over its range of u less the radius ([`BlendSurface::tube_distance`]), 1-Lipschitz as every distance from a set,
/// which vanishes on the surface over its range within the space of the search where the surface lies on the boundary
/// of the union of its balls ([`BlendSurface::on_its_tube`], proven before the variant is made). The way needs no more:
/// its zeros away from the range of X (the rest of a cylinder, the caps and the far side of a tube) fall away by the
/// distance from that range and by the test of every start point against it.
///
/// d need not be smooth away from X: the distance from the curve of centres has a kink where two centres are nearest
/// to a point. The tests that ask for its gradient ask for a cone that holds the gradients from every foot
/// ([`Level::gradient_cone`]), so the cone holds every limit of gradients and their convex hull, the generalized
/// gradient of a Lipschitz function: where that cone keeps the sign of ∂f/∂v over a cell, f is monotone along v there,
/// and where it is separated from the normal cone of P, f has no local extremum and no singular point over the cell, as
/// for a smooth d. On X itself, where the proof holds, every point has one nearest centre at the distance r, and d is
/// smooth about it.
///
/// Addition: the implicit way keeps to [`Surface::implicit`], whose signed distance is a distance near the whole
/// surface; a spindle torus enters it by its parametrization in the general way, whose subdivision and intersections
/// of rims against a blend surface cost a hundred times this way on the rounds of a revolved part. Two blend surfaces
/// took the general way, both subdivided into pairs, which cost up to a second per pair on the rounds of crossed
/// revolved arc segments and of a boss with a rounded foot.
///
/// Decision: a blend surface whose tube the proof does not show (a fold of its band, two parts of its curve of centres
/// within twice the radius of each other within the space, chunks beyond its edge that wind around the curve again, a
/// radius that varies) has no signed distance, by a rule decided before the search, not by a search that is tried and
/// given up: inside the union of its balls d is negative on the surface, and a branch there would not be found.
/// Rejected: the distance from the curve of centres without the proof, which found every branch on the parts measured
/// but proves nothing where the tube overlaps itself.
#[derive(Clone, Copy, Debug)]
pub(super) enum Distance<'s> {
    Implicit(Implicit<'s>),
    Tube(&'s Torus),
    /// The blend surface with its range of u, over which it lies on its tube within the space of the search.
    BlendTube(&'s BlendSurface, Range),
}

impl<'s> Distance<'s> {
    /// The signed distance of `surface` over its range `range` for the way along the cross sections, which searches
    /// within the space `space`; empty where it has none. A blend surface has one where its radius is constant and it
    /// lies on its tube over the range within the space, proven with at most `halvings` quarterings of the cells of
    /// the proof ([`BlendSurface::on_its_tube`]).
    ///
    /// # Cost
    /// For a blend surface of constant radius the proof of its tube; O(1) otherwise.
    pub(super) fn of(surface: &'s Surface, range: Box2, space: &Box3, halvings: u32) -> Option<Distance<'s>> {
        match (surface.implicit(), surface) {
            (Some(implicit), _) => Some(Distance::Implicit(implicit)),
            (None, Surface::Torus(torus)) => Some(Distance::Tube(torus)),
            (None, Surface::Blend(blend)) => (blend.tube_radius().is_some()
                && blend.on_its_tube(range, space, halvings))
            .then(|| Distance::BlendTube(blend, Range::new(range.min.x, range.max.x))),
            (None, _) => None,
        }
    }
}

impl Distance<'_> {
    /// True if the cone of the gradients over a box is found in closed form, false where it is a search: for a blend
    /// surface, over the parts of its curve of centres ([`BlendSurface::tube_gradient_cone`]).
    ///
    /// Decision: a cell asks the closed cone over its ball first and over the box of its patches only where that does
    /// not decide, the searched cone over that box alone. The search costs a few microseconds against the box of the
    /// patches below one, and over the tighter box its cone decides at least as often: on the rounds of a partly
    /// revolved region, whose blends meet each other, the two cones were half the time of the cells. Rejected: the
    /// ball for every distance, for that; the box for every distance, which costs the cells against a plane or a
    /// cylinder their box where the ball decides.
    fn has_closed_cone(&self) -> bool {
        match self {
            Distance::Implicit(_) | Distance::Tube(_) => true,
            Distance::BlendTube(..) => false,
        }
    }
}

impl Level for Distance<'_> {
    fn signed_distance(&self, p: Vec3) -> (f64, Vec3) {
        match self {
            Distance::Implicit(implicit) => implicit.signed_distance(p),
            Distance::Tube(torus) => torus.tube_distance(p),
            Distance::BlendTube(blend, us) => blend.tube_distance(p, *us),
        }
    }

    fn gradient_cone(&self, bounds: &Box3) -> NormalCone {
        match self {
            Distance::Implicit(implicit) => implicit.gradient_cone(bounds),
            Distance::Tube(torus) => torus.tube_gradient_cone(bounds),
            Distance::BlendTube(blend, us) => blend.tube_gradient_cone(bounds, *us),
        }
    }
}

/// Bounds of the derivatives of a blend surface over a range of u and the whole turn of v: `speed` bounds |S_u|,
/// `radius` bounds |S_v| and |S_vv|, the radius of the circles, and `turn` bounds |S_uv|
/// ([`BlendSurface::turn_rate_bound`]), see [`Search::section_start_points`]; `second`, where the cross sections are
/// circles, bounds |S_uu| and |S_uuv| ([`BlendSurface::acceleration_bounds`]), for the test of a sweep by its second
/// order ([`keeps_sign_to_second_order`]).
///
/// Invariant: all finite and ≥ 0. Established by [`turn_bounds`].
#[derive(Clone, Copy, Debug)]
struct TurnBounds {
    speed: f64,
    radius: f64,
    turn: f64,
    second: Option<(f64, f64)>,
}

/// A cell of the parameter plane of the blend surface, with the bounds of its range of u and its depth below the
/// cells of the spans of the fit.
#[derive(Clone, Copy, Debug)]
struct Cell {
    piece: Box2,
    bounds: TurnBounds,
    depth: u32,
    /// The size of the last of its ancestors (or itself) that asked for a crest, none where none did: it asks again
    /// only once it is smaller by [`TANGENCY_ASK_SHRINK`].
    asked: Option<f64>,
}

impl Cell {
    /// True if the blend surface turns by at most [`TANGENCY_CANDIDATE_ANGLE`] over the cell, by the bound of the
    /// change of S_v over it against the length of S_v at its middle, and the gradients of `distance` over the box of
    /// the cell by no more: both sides nearly flat there, so that the surfaces may touch where no test decides it.
    ///
    /// # Cost
    /// One evaluation of the first derivatives, the box of the cell and the cone of the gradients over it.
    fn is_flat(&self, surface: &Surface, distance: Distance<'_>) -> bool {
        let gradients = distance.gradient_cone(&surface.bounding_box(self.piece));
        if gradients.is_all()
            || compare_exact(
                gradients.half_angle(),
                TANGENCY_CANDIDATE_ANGLE,
                "a half angle of a cone against the bound of a candidate of a touch, a choice of the search: the \
                 bound is the decision",
            ) == Ordering::Greater
        {
            return false;
        }
        let m = self.piece.center();
        let (hu, hv) = (
            (self.piece.max.x - self.piece.min.x) / 2.0,
            (self.piece.max.y - self.piece.min.y) / 2.0,
        );
        let bend = self.bounds.turn * hu + self.bounds.radius * hv;
        let length = surface.derivatives(m.x, m.y, 1).at(0, 1).length();
        compare_exact(
            bend,
            TANGENCY_CANDIDATE_ANGLE * length,
            "the turn of a cell against the bound of a candidate of a touch, a choice of the search: the bound is the \
             decision",
        ) != Ordering::Greater
    }
}

/// What a cell is, see [`Search::section_start_points`].
enum CellOutcome {
    /// No point of P within the tolerance of X lies over it, or it lies in a zone.
    Away,
    /// ∂f/∂v keeps its sign over it and P is regular there, a sweep: with a box that holds S over the cell.
    Sweep(Box3),
    /// A leaf of the implicit way, the normal cone of P separated from the gradients of d: with the box of S over the
    /// cell.
    Leaf(Box3),
    /// Below the minimum size without being a sweep or a leaf: with the box of S over the cell and the point of P at
    /// its centre with its foot on X.
    Bottom(Box3, GuidePoint),
    /// To be halved along the axis ([`halving_axis`]): with the signed distance of the point of P at its middle from
    /// X, which the tests measured.
    Split(ParameterAxis, f64),
}

impl Search<'_> {
    /// The start points of the way along the cross sections with the blend surface on `side` (the other side X enters
    /// by its signed distance d, see [`Distance`]), the candidates for singular points and the touches along rims;
    /// empty where the way declines or a search of its rims fails, and the caller takes the way the pair takes without
    /// it ([`SectionsWay`]). A candidate at the bottom that lies on a touch along a curve fails the pair, or adds the
    /// touches found for it and their strips to `curves` ([`Search::bottom_touch`]).
    ///
    /// The parameter plane of P starts as one cell per span of the fit in u and quarter of the turn in v; the cells
    /// are taken from a stack, the first half of a halved cell first, so that the first cell at the bottom of a place
    /// is reached before its neighbours are halved. Per cell K = [u₀, u₁] × [v₀, v₁] with the centre m, half widths
    /// h_u and h_v, p = S(m) and t = S_v(m):
    ///
    /// - L bounds |S_u| over [u₀, u₁] and the whole turn ([`SurfaceEval::derivative_bounds`] over that range), R bounds
    ///   |S_v| there, the radius of the circles, and T bounds |S_uv| = |−sin v · X′ + cos v · Y′| there
    ///   ([`BlendSurface::turn_rate_bound`]). Then |S_vv| ≤ R, since S_vv = −(cos v · X + sin v · Y). By the mean value
    ///   theorem along the segments of the rectangle, every point of S(K) lies within r = L · h_u + R · h_v of p, and
    ///   every S_v over K within b = T · h_u + R · h_v of t.
    /// - It is away where that ball, grown by the tolerance, misses the space of the region, where p lies farther than
    ///   r and the tolerance from X over its range ([`Lipschitz::excludes`] with [`DISTANCE_LIPSCHITZ`]: no point of
    ///   S(K) comes within the tolerance of X), or where the ball lies in a zone `zones` (see [`KnownTouch`]) or in the
    ///   zone of a touch found at the bottom (below).
    /// - It is a sweep where ∂f/∂v = ∇d · S_v keeps its sign over K ([`keeps_sign`]): ∇d over a box that holds S(K)
    ///   lies in the cone of the gradients of d over it ([`Level::gradient_cone`], axis g, half angle γ), S_v within
    ///   the angle β = asin(b / |t|) of t, so the angle between them lies within γ + β of the angle θ between g and t,
    ///   and θ + γ + β < π/2 or θ − γ − β > π/2 fixes the sign. And P must be regular over K, its normal cone
    ///   ([`SurfaceEval::normal_cone`]) inside a half space ([`regular`]): no fold, where tracing stops. The box is
    ///   first the ball where the cone of the gradients is found in closed form ([`Distance::has_closed_cone`]), then,
    ///   where that does not decide, the box of the patches over K ([`SurfaceEval::bounding_box`]). Where neither
    ///   decides and X is a plane, a cylinder or a sphere, the sign of ∂f/∂v by its second order at m
    ///   ([`SecondOrder`]), which keeps the turning of ∇d and S_v together.
    /// - Otherwise the tests of a piece of the implicit way follow on the box of the patches: away by the distance from
    ///   X over its range at its centre, by a zone, or by the first order of d along its gradients
    ///   ([`Search::beyond_tolerance`]); a leaf where the normal cone of P is separated from the gradients of d (∇f
    ///   vanishes nowhere over K, so every branch over it crosses its rim).
    /// - It is at the bottom where the box is below the minimum size: its candidate as in the implicit way
    ///   ([`Search::suspicious`]); where that is a point at which the surfaces may touch ([`Search::may_be_singular`]),
    ///   the ball of radius w₂ about it ([`Search::reaches`], at most half the diagonal of the space of the region) is
    ///   a zone in which no cell is halved further, since the surfaces lie within the tolerance of each other there by
    ///   their second order and the classification of the candidate resolves what lies in it. Where it lies on a touch
    ///   along a curve, the strips about the touches found for it are zones too ([`Search::bottom_touch`]).
    /// - Otherwise it is halved ([`halved`]): where it comes nearer to a sweep than to being away, along the axis whose
    ///   halves come nearer to a sweep ([`halving_axis`]), else along the larger of L · h_u and R · h_v
    ///   ([`reach_axis`]); at most [`SUBDIVISION_MAX_PAIRS`] cells, beyond which the way declines.
    ///
    /// Then the rims of the leaves and of the cells at the bottom, and the rims of the sweeps that lie on the rim of
    /// the range (the circles at both ends of a bounded range of u, the one at its start for a range over a period, the
    /// lines at both ends of a bounded range of v), are searched per line as the implicit way searches the rims of its
    /// leaves ([`Search::isolated_starts`]: the closed form of the circle against X where there is one, otherwise the
    /// isolation by a Lipschitz constant with the proof that f is monotone over a part), and the bounds of the range of
    /// X near those cells
    /// ([`Search::range_starts`]).
    ///
    /// The guarantee: let Γ be a piece of the intersection within the ranges that tracing follows from end to end (it
    /// stops at singular points and at folds of P), and q a point of Γ where u is largest. If q lies on a circle at an
    /// end of the range of u, on a rim of the range of v or on a bound of the range of X, that search finds Γ.
    /// Otherwise q lies inside the range, and either ∂f/∂v vanishes there (an interior maximum of u on the regular
    /// curve f = 0 has its tangent along v, perpendicular to ∇f, and a singular point has ∇f = 0) or q is an end of Γ
    /// on a fold. Either way the cell that holds q is no sweep, and it is not away, so it is a leaf or lies at the
    /// bottom: Γ leaves it across a rim, which is searched, or lies in it, which a leaf does not allow (Γ would be
    /// closed and enclose a critical point of f) and a cell at the bottom allows only within the minimum size of its
    /// candidate. Only the zones are not proven: a known touch by its samples (as in the other ways) and a touch found
    /// at the bottom by its second order.
    ///
    /// Decision: the parameter plane of the blend alone, with the signed distance of the other side, as the implicit
    /// way, not along u in slabs between sampled circles. A slab is free of a touch where no circle within it comes
    /// near X; bounding how near the extrema of the distance along the circles come needs the second derivative of
    /// their values by u, which the fit does not bound, and a pair of extrema born within a slab is seen at neither of
    /// its circles. Rejected: the slabs with a measured bound of that second derivative and a margin (the first
    /// prototype), which found the same branches on every part but proves nothing.
    ///
    /// Decision: a sweep needs only the sign of ∂f/∂v, not the separation of the normal cones of the implicit way. A
    /// branch over sweeps cannot turn back in u, so it reaches a rim of the range, and the rims of the sweeps inside
    /// the range need no search: where a branch crosses the band of a blend at an angle, the cells stay millimetres
    /// wide, where the implicit way halves the pieces until the cone of each patch is narrower than the angle between
    /// the surfaces, and searches their rims. Where the circles run along X (both surfaces nearly coincide, or a branch
    /// follows a circle) the sign of ∂f/∂v is not decided, and the leaves of the implicit way take over: about as many
    /// cells there as the implicit way has pieces. Rejected: the sign of ∂f/∂v alone, which along such a branch halves
    /// down to the minimum size; the separation of the cones alone, the implicit way itself.
    ///
    /// # Errors
    /// Those of a candidate at the bottom ([`Search::bottom_touch`]). Those of the searches of the rims
    /// ([`Search::isolated_starts`], [`Search::range_starts`]) are the inner error, the failure of the way.
    ///
    /// # Cost
    /// Per cell an evaluation of the fit with its first derivatives, a projection onto X and its gradient cone, both in
    /// closed form; per range of u the bounds of the derivatives (the patches of its spans over the turn); per sweep
    /// near X the normal cone of its patch, and per cell those do not decide the box, the extent and the normal cone of
    /// its patch, as a piece of the implicit way. About log₂(size / minimum size) levels only where a circle runs along
    /// X or P folds near X; then per searched line of rims the closed form or the isolation of its intervals.
    pub(super) fn section_start_points(
        &self,
        side: Side,
        distance: Distance<'_>,
        zones: &[KnownTouch],
        hints: &Hints,
        curves: &mut FoundTouches,
    ) -> Result<SectionsWay, IntersectionError> {
        let surface = self.pair.surface(side);
        let x_side = side.other();
        let range = self.uv(side);
        let (us, vs) = surface.spans(range);
        let mut stack: Vec<Cell> = Vec::new();
        for w in us.windows(2).rev() {
            let Some(bounds) = turn_bounds(surface, w[0], w[1]) else {
                self.step_declined(|| "the derivatives of the blend surface have no finite bound".to_string());
                return Ok(Ok(None));
            };
            for z in vs.windows(2).rev() {
                stack.push(Cell {
                    piece: Box2::new(Vec2::new(w[0], z[0]), Vec2::new(w[1], z[1])),
                    bounds,
                    depth: 0,
                    asked: None,
                });
            }
        }
        let min_size = self.min_size();
        let half = self.region.space.diagonal() / 2.0;
        let recording = pm_trace::Trace::records_steps();
        let mut log: Vec<(u32, PieceOutcome, Box2)> = Vec::new();
        let mut rims: Vec<Rim> = Vec::new();
        // The leaves and the cells at the bottom with their boxes: where P comes near X.
        let mut near: Vec<(Box2, Box3)> = Vec::new();
        let mut candidates = Vec::new();
        // The zones of the touches found at the bottom, in which no cell is halved further.
        let mut found: Vec<Ball> = Vec::new();
        // The touches along rims, and those a candidate at the bottom asks for ([`Search::bottom_touch`]).
        let mut touches = Vec::new();
        let mut cells = 0usize;
        while let Some(mut cell) = stack.pop() {
            cells += 1;
            pm_trace::Trace::count(pm_trace::Counter::SubdivisionPairs, 1);
            let mut note = |outcome: PieceOutcome| {
                if recording {
                    log.push((cell.depth, outcome, cell.piece));
                }
            };
            // In the part of a ribbon a crest explains, the band of the crest is all the surfaces hold.
            if self.in_crest(side, cell.piece) {
                note(PieceOutcome::Away);
                continue;
            }
            let mut outcome = self.cell(side, distance, &cell, (zones, &found, &*curves), min_size);
            // A cell to be halved that is nearly flat may lie on a touch: a crest of the gap through it, where there
            // is one, decides the ribbon about itself, and with it this cell where it lies in the ribbon.
            let due = cell.asked.is_none_or(|last| {
                compare_exact(
                    cell.piece.diagonal(),
                    TANGENCY_ASK_SHRINK * last,
                    "the size of a cell against that of the one that last asked, a choice of the search: the bound is \
                     the decision",
                ) != Ordering::Greater
            });
            if due && matches!(outcome, CellOutcome::Split(..)) && cell.is_flat(surface, distance) {
                cell.asked = Some(cell.piece.diagonal());
                if self.seek_crest(side, cell.piece, None) && self.in_crest(side, cell.piece) {
                    outcome = CellOutcome::Away;
                }
            }
            // A cell no crest explains may lie on the other surface, at the rim of where it does, or apart from it
            // as a whole, as a piece of the implicit way ([`Search::seek_flat`]). Asked only where X has a signed
            // distance of its own, which the answer is read from: the distance from a tube says nothing of X over its
            // range, and costs a projection per cell.
            if let (CellOutcome::Split(_, at_middle), Distance::Implicit(_)) = (&outcome, distance) {
                let near_middle = compare_exact(
                    at_middle.abs(),
                    super::REGION_ASK * self.tol,
                    "the distance of the middle of a cell against the tolerance, a choice of when to ask",
                ) != Ordering::Greater;
                if (near_middle || cell.is_flat(surface, distance))
                    && self.seek_flat(side, cell.piece) != super::Flat::Open
                {
                    outcome = CellOutcome::Away;
                }
            }
            match outcome {
                CellOutcome::Away => note(PieceOutcome::Away),
                CellOutcome::Sweep(space) => {
                    note(PieceOutcome::Leaf);
                    rims.extend(self.range_rims_of(side, cell.piece));
                    near.push((cell.piece, space));
                }
                CellOutcome::Leaf(space) => {
                    note(PieceOutcome::Leaf);
                    rims.extend(rims_on(side, cell.piece, self.uv(x_side)));
                    near.push((cell.piece, space));
                }
                CellOutcome::Bottom(space, start) => {
                    note(PieceOutcome::Suspicious);
                    rims.extend(rims_on(side, cell.piece, self.uv(x_side)));
                    near.push((cell.piece, space));
                    if let Some(c) = self.suspicious(start) {
                        self.bottom_touch(&c.point, hints, zones, &mut touches, curves)?;
                        if self.may_be_singular(&c.point) {
                            let (_, w2) = self.reaches(&c.point);
                            found.push(Ball {
                                centre: c.point.position,
                                radius: smaller_exact(w2, half, "a reach capped at half the region; a tie the same"),
                            });
                        }
                        candidates.push(c);
                    }
                }
                CellOutcome::Split(axis, _) => {
                    note(PieceOutcome::Split);
                    if cells + stack.len() + 2 > SUBDIVISION_MAX_PAIRS {
                        self.step_declined(|| "more cells than the limit of the subdivision".to_string());
                        return Ok(Ok(None));
                    }
                    let Some((first, second)) = halved(surface, &cell, axis) else {
                        self.step_declined(|| "the derivatives of the blend surface have no finite bound".to_string());
                        return Ok(Ok(None));
                    };
                    stack.push(second);
                    stack.push(first);
                }
            }
        }
        if recording {
            log.sort_by_key(|e| e.0);
            self.trace_subdivision(side, &log, &[]);
        }
        rims.sort_by(|x, y| {
            x.line.key().cmp(&y.line.key()).then(compare_exact(
                x.t0,
                y.t0,
                "the starts of rims on one line, ends of cells of one subdivision, sorted exactly",
            ))
        });
        // The cells near X whose boxes a bound of the range of X comes near, each the root of a tree of its patches,
        // in which the bounds are searched as on the leaves of the implicit way.
        let bounds = self.range_bounds(x_side);
        let mut trees: Vec<(Tree<'_>, Vec<usize>)> = near
            .iter()
            .filter(|(_, space)| bounds.iter().any(|(.., reach)| space.intersects(reach)))
            .map(|&(piece, _)| (Tree::patched(surface, piece), vec![Tree::ROOT]))
            .collect();
        let mut starts = Vec::new();
        let searched = rims
            .chunk_by(|x, y| x.line.key() == y.line.key())
            .try_for_each(|group| self.isolated_starts(distance, group, &mut starts, &mut touches))
            .and_then(|()| self.range_starts(x_side, &mut trees, &mut starts, &mut touches));
        if let Err(e) = searched {
            return Ok(Err(e));
        }
        self.trace_rims(side, &rims, &starts);
        Ok(Ok(Some((starts, candidates, touches))))
    }

    /// What the cell `cell` of the blend surface on `side` is against the signed distance `distance` of the other
    /// side, see [`Search::section_start_points`]: away also in the zones of the touches known (`zones`), of those
    /// found at the bottom (`found`) and in the strips about the touches along curves a candidate asked for
    /// (`curves`).
    ///
    /// # Cost
    /// An evaluation of the fit with its first derivatives, a projection onto the other side and its gradient cone;
    /// for a cell the ball does not decide the box, the extent and the normal cone of the patches over it.
    fn cell(
        &self,
        side: Side,
        distance: Distance<'_>,
        cell: &Cell,
        (zones, found, curves): (&[KnownTouch], &[Ball], &FoundTouches),
        min_size: f64,
    ) -> CellOutcome {
        let (surface, x_side) = (self.pair.surface(side), side.other());
        let piece = cell.piece;
        let m = piece.center();
        let (hu, hv) = ((piece.max.x - piece.min.x) / 2.0, (piece.max.y - piece.min.y) / 2.0);
        let d = surface.derivatives(m.x, m.y, 1);
        let (p, tangent) = (d.at(0, 0), d.at(0, 1));
        let reach = cell.bounds.speed * hu + cell.bounds.radius * hv;
        // The bound of the change of S_v over the cell, see [`Search::section_start_points`].
        let bend = cell.bounds.turn * hu + cell.bounds.radius * hv;
        let space = Box3::from_point(p).expanded(reach);
        if !space.expanded(self.tol).intersects(&self.region.space) {
            return CellOutcome::Away;
        }
        let (away, at_middle) = self.apart(distance, x_side, p, reach);
        if away
            || zones.iter().any(|z| z.holds(&space))
            || found.iter().any(|z| z.holds(&space))
            || curves.holds(&[space])
        {
            return CellOutcome::Away;
        }
        let mut cone = None;
        // The cone of the gradients over the ball only where it is found in closed form, and only where the change
        // of S_v leaves its sign to be decided ([`keeps_sign`]).
        if distance.has_closed_cone()
            && turns_less(tangent, bend)
            && keeps_sign(&distance.gradient_cone(&space), tangent, bend)
        {
            let normals = *cone.get_or_insert_with(|| surface.normal_cone(piece));
            if regular(&normals) {
                return CellOutcome::Sweep(space);
            }
        }
        // The tests of the implicit way on the box of the patches, which holds S(K) more tightly than the ball.
        let boxed = surface.bounding_box(piece);
        let centre = boxed.center();
        let (away, at_centre) = self.apart(distance, x_side, centre, boxed.diagonal() / 2.0);
        if away
            || zones.iter().any(|z| z.holds(&boxed))
            || found.iter().any(|z| z.holds(&boxed))
            || curves.holds(&[boxed])
        {
            return CellOutcome::Away;
        }
        let gradients = distance.gradient_cone(&boxed);
        // The test by the second order only where the first one does not decide: a special case of it.
        let first = keeps_sign(&gradients, tangent, bend);
        let second = match distance {
            Distance::Implicit(implicit) if !first => SecondOrder::of(surface, implicit, cell, &boxed),
            Distance::Implicit(_) | Distance::Tube(_) | Distance::BlendTube(..) => None,
        };
        let keeps = first || second.is_some_and(|s| s.keeps(tangent));
        if keeps && regular(cone.get_or_insert_with(|| surface.normal_cone(piece))) {
            return CellOutcome::Sweep(boxed);
        }
        if self.beyond_tolerance(surface, piece, &boxed, at_centre, &gradients) {
            return CellOutcome::Away;
        }
        if cone
            .get_or_insert_with(|| surface.normal_cone(piece))
            .is_separated(&gradients)
        {
            return CellOutcome::Leaf(boxed);
        }
        if below_minimum_size(boxed.diagonal(), min_size) {
            let foot = surface_distance::project(self.pair.surface(x_side), centre, self.uv(x_side)).0;
            let start = GuidePoint {
                position: centre,
                uv_a: m,
                uv_b: foot,
            };
            return CellOutcome::Bottom(boxed, if side == Side::A { start } else { swapped(start) });
        }
        // Which test the cell comes nearer to passing, by the fraction of its bound that it reaches: the distance at
        // the centre of the half diagonal of the box (away), or the room to the right angle of the spread (a sweep).
        let length = tangent.length();
        let spread = gradients.half_angle() + atan2(bend, sqrt(length * length - bend * bend));
        let room = (gradients.axis().angle(tangent) - FRAC_PI_2).abs();
        let sweep_nearer = !gradients.is_all()
            && turns_less(tangent, bend)
            && compare_exact(
                room * boxed.diagonal() / 2.0,
                at_centre.abs() * spread,
                "the fractions of their bounds that two tests reach, the nearer of which picks the axis; a tie the reach",
            ) == Ordering::Greater;
        let axis = if sweep_nearer {
            halving_axis(surface, distance, cell, (spread, room), min_size)
        } else {
            reach_axis(cell)
        };
        CellOutcome::Split(axis, at_middle)
    }

    /// True if every point within `reach` of `at` lies farther than the tolerance from the side `x_side`, X, over its
    /// range ([`Lipschitz::excludes`] with [`DISTANCE_LIPSCHITZ`]), with the signed distance d (`distance`) at `at`,
    /// which it returns as well: first by |d|, since d vanishes on X over its range and changes no faster than the point moves, so |d|
    /// bounds the distance from X from below; then, where that does not decide, by the distance from X over its range
    /// (its projection), which also leaves out the zeros of d away from that range. For a blend surface as X that
    /// distance is |d| itself where the nearest point of its tube lies on X over its range
    /// ([`BlendSurface::tube_place`]), and the projection would decide as |d| did.
    ///
    /// Decision: the place on the tube before the projection onto a blend surface. A cell near the tube is mostly near
    /// X, where the projection, a search over the spans and arcs of X of a few microseconds, decides nothing; the place
    /// costs a foot on the centres and an arc tangent. Rejected: no projection onto a blend at all, which keeps the
    /// cells along the parts of its tube beyond its range (the inner side of a round, the balls at its ends).
    ///
    /// Decision: the signed distance before the projection. Both decide the same where |d| decides, the projection the
    /// stronger test; for a blend surface of constant radius as X, d is the foot on the curve of its centres while the
    /// projection seeks the foot on its arcs, and most cells lie far from X. Rejected: the signed distance alone,
    /// which keeps the cells near the zeros of d beyond the range of X (the rest of a cylinder, the caps of a tube).
    ///
    /// Decision: for a blend surface as X its distance and its place from one foot on the centres
    /// ([`BlendSurface::tube_distance_and_place`]), the place an arc tangent more where |d| decides. Rejected: the place
    /// by a foot of its own, which took a twentieth of the cells of the rounds of a square ring.
    ///
    /// Decision: the distance from X over its range as a decision against the reach ([`surface_distance::within`]),
    /// not a projection: a blend surface as X stops at its first point within the reach. Measured on the round r = 4
    /// of a block with crossed cylinders, whose other round has 685 spans: four fifths of its projections found X
    /// within the reach, and went on to the nearest point.
    ///
    /// # Cost
    /// The signed distance; for a cell that |d| does not decide the decision of the distance from X, for a blend
    /// surface as X its place on the tube first.
    fn apart(&self, distance: Distance<'_>, x_side: Side, at: Vec3, reach: f64) -> (bool, f64) {
        let (value, place) = match distance {
            Distance::BlendTube(blend, us) => {
                let ((value, _), place) = blend.tube_distance_and_place(at, us);
                (value, place)
            }
            Distance::Implicit(_) | Distance::Tube(_) => (distance.signed_distance(at).0, None),
        };
        if Lipschitz::excludes(value.abs(), DISTANCE_LIPSCHITZ, reach, self.tol) {
            return (true, value);
        }
        let range = self.uv(x_side);
        if place.is_some_and(|place| range.contains(place)) {
            return (false, value);
        }
        // The rule of [`Lipschitz::excludes`] as a decision against its bound: away where no point of X over its range
        // lies within the reach grown by the tolerance.
        let away = !surface_distance::within(
            self.pair.surface(x_side),
            at,
            range,
            DISTANCE_LIPSCHITZ * reach + self.tol,
        );
        (away, value)
    }

    /// The rims of the cell `piece` of the blend surface on `side` that lie on the rim of its range and bound a branch
    /// there: the circles at the ends of a bounded range of u, or at its start for a range over a period, through which
    /// a branch that winds around the closed blend passes; the lines at the ends of a bounded range of v.
    fn range_rims_of(&self, side: Side, piece: Box2) -> Vec<Rim> {
        let i = if side == Side::A { 0 } else { 1 };
        let (range, other) = (self.uv(side), self.uv(side.other()));
        // The bounds of a cell halved from the range keep the bits of its bounds.
        let on = |a: f64, b: f64| {
            compare_exact(a, b, "a bound of a cell halved from the range, its bits kept") == Ordering::Equal
        };
        let mut out = Vec::new();
        let circle = |at: f64| Rim {
            line: RimLine {
                side,
                axis: ParameterAxis::V,
                at,
            },
            t0: piece.min.y,
            t1: piece.max.y,
            other,
        };
        if on(piece.min.x, range.min.x) {
            out.push(circle(range.min.x));
        }
        if self.bounded[i][0] && on(piece.max.x, range.max.x) {
            out.push(circle(range.max.x));
        }
        if self.bounded[i][1] {
            let line = |at: f64| Rim {
                line: RimLine {
                    side,
                    axis: ParameterAxis::U,
                    at,
                },
                t0: piece.min.x,
                t1: piece.max.x,
                other,
            };
            if on(piece.min.y, range.min.y) {
                out.push(line(range.min.y));
            }
            if on(piece.max.y, range.max.y) {
                out.push(line(range.max.y));
            }
        }
        out
    }

    /// The places in [lo, hi] (`range`) where the rim line `line` crosses the other side, X, as the roots of a
    /// polynomial, where the line is a parameter line of a blend surface and X a surface with a level along it (a plane,
    /// a sphere, a cylinder, a torus, a cone where the piece lies on its half, see [`Implicit::level_along`]): a line
    /// of constant v per span of the fit over the range ([`BlendSurface::line_pieces`]), a cross section per quarter of
    /// the turn ([`BlendSurface::cross_pieces`], the place v of a root from its parameter on the arc), both exact on
    /// the fit, and the level of X along each piece ([`Implicit::level_along`]), whose changes of sign
    /// ([`Polynomial::sign_changes`]) are those of f = d ∘ C, the signed distance along the line (`f`, value and
    /// slope); and an end of the range where f vanishes within [`PROJECTION_TARGET`], a root on the end. These are the
    /// roots the isolation finds ([`Search::isolated_starts`]): its crossings, and where f may touch zero its crossings
    /// of a touch, the changes of sign beside an extremum beyond zero and an end within the target. The roots ascend,
    /// those on the boundary of two pieces, which both report, once; their join where f stays within the tolerance
    /// between them is left to the caller, as for the closed forms. Empty where the line is no such line, and where an
    /// extremum of the level inside a piece (a change of sign of its derivative) has f within the tolerance: there the
    /// line may run along X, a section the isolation hands to the general way of the line.
    ///
    /// Decision: the roots of the polynomial before the isolation by a Lipschitz constant. The isolation evaluates f,
    /// a point of the surface and the distance of X, down to leaves of the minimum size about every zero and wherever
    /// f comes near zero: the lines of constant v of the rounds of a revolved part against the cylinder of its cut took
    /// up to 5 ms each, and the cross sections of a round over a hole near its axis, whose circles have no closed form
    /// against the cylinder in their position, 34 ms for one pair. The level along a piece is a polynomial of degree
    /// five or ten (two or four along an arc), whose Bernstein form isolates its roots exactly. Rejected: the torus,
    /// whose level of degree twenty with its derivative cost more than the isolation along the rounds of a partly
    /// revolved region (50 ms against 1 ms for the lines of one pair); the touch decided by the polynomial, which needs
    /// the side of zero on which an extremum lies within the tolerance, the decision of the isolation.
    ///
    /// # Cost
    /// Per span of the range its pieces, the level (O(1), three products of degree five), the changes of sign of the
    /// level and of its derivative by subdivision, and an evaluation of f per extremum; allocations per piece.
    pub(super) fn level_roots(
        &self,
        line: RimLine,
        (lo, hi): (f64, f64),
        f: &impl Fn(f64) -> (f64, f64),
    ) -> Option<Vec<f64>> {
        let (Surface::Blend(blend), Some(level)) = (
            self.pair.surface(line.side),
            self.pair.surface(line.side.other()).implicit(),
        ) else {
            return None;
        };
        if matches!(level, Implicit::Torus(_)) {
            return None;
        }
        // f at an extremum against the tolerance: within it the line may run along X.
        let along = |t: f64| classify(f(t).0, self.tol) == Comparison::Within;
        let mut roots: Vec<f64> = Vec::new();
        // The roots of the level over a piece, in the parameter of the line by `place`; none where it may run along X.
        let mut scan = |polynomial: Polynomial, place: &dyn Fn(f64) -> f64| -> Option<()> {
            if polynomial.is_zero() {
                return None;
            }
            let slope = polynomial.derivative();
            if !slope.is_zero() && slope.sign_changes().into_iter().any(|t| along(place(t))) {
                return None;
            }
            for t in polynomial.sign_changes().into_iter().map(place) {
                // A root on the boundary of two pieces, which both report, once.
                if roots.last().is_none_or(|&last| !same_parameter(last, t)) {
                    roots.push(t);
                }
            }
            Some(())
        };
        match line.axis {
            ParameterAxis::U => {
                for (a, b, points) in blend.line_pieces(line.at, lo, hi) {
                    let mut coefficients = [0.0; LEVEL_POINTS];
                    let count = level.level_along(&points, &points.map(|_| 1.0), 0.0, &mut coefficients)?;
                    scan(Polynomial::from_bernstein(&coefficients[..count], a, b), &|u| u)?;
                }
            }
            ParameterAxis::V => {
                for piece in blend.cross_pieces(line.at, lo, hi) {
                    let mut coefficients = [0.0; LEVEL_POINTS];
                    let count = level.level_along(&piece.points, &piece.weights, 0.0, &mut coefficients)?;
                    scan(Polynomial::from_bernstein(&coefficients[..count], 0.0, 1.0), &|t| {
                        piece.place(t)
                    })?;
                }
            }
        }
        // An end where f vanishes within the target of a root: the root on the end, as the isolation counts it.
        let on_end = |t: f64| classify(f(t).0, PROJECTION_TARGET) == Comparison::Within;
        if on_end(lo) && roots.first().is_none_or(|&first| !same_parameter(first, lo)) {
            roots.insert(0, lo);
        }
        if on_end(hi) && roots.last().is_none_or(|&last| !same_parameter(last, hi)) {
            roots.push(hi);
        }
        Some(roots)
    }

    /// The step of a walkthrough where the way along the cross sections declines, with the reason `why`, built only
    /// where the step is recorded.
    pub(super) fn step_declined(&self, why: impl FnOnce() -> String) {
        pm_trace::Trace::step(pm_trace::Module::GeometricAlgorithms, "ssi.sections-declined", || {
            (
                format!("the way along the cross sections declines: {}", why()),
                Vec::new(),
            )
        });
    }
}

/// The bounds of the derivatives of the blend surface `surface` over [u0, u1] and the whole turn of v, see
/// [`TurnBounds`]; empty where they are not finite.
///
/// # Cost
/// [`SurfaceEval::derivative_bounds`] over that range: the patches of its spans over the four quarters of the turn.
fn turn_bounds(surface: &Surface, u0: f64, u1: f64) -> Option<TurnBounds> {
    let Surface::Blend(blend) = surface else {
        return None;
    };
    let b = surface.derivative_bounds(Box2::new(Vec2::new(u0, 0.0), Vec2::new(u1, TAU)))?;
    let turn = blend.turn_rate_bound(u0, u1);
    let second = (!blend.is_chord())
        .then(|| blend.acceleration_bounds(u0, u1))
        .filter(|(along, turning)| along.is_finite() && turning.is_finite());
    (b.x.is_finite() && b.y.is_finite() && turn.is_finite()).then_some(TurnBounds {
        speed: b.x,
        radius: b.y,
        turn,
        second,
    })
}

/// The axis along which the open cell `cell` of the blend surface `surface` is halved, which comes nearer to a sweep
/// than to being away, against the signed distance `distance` of the other side, with `spread` the spread γ + β of its test of a sweep ([`keeps_sign`]): γ the half angle of the cone of the gradients of
/// d over its box, β that of the change of S_v over it (see [`Search::section_start_points`]); `room` the angle of
/// the axis of that cone from the right angle with S_v. The axis of the larger share of the reach ([`reach_axis`]),
/// unless its halves leave the spread where it is within the angular resolution while the halves along the other axis
/// reduce it and keep at least half the room each (with the cone over the box of the half and S_v at its centre), and
/// the share of the reach of the other side, L · h_u or R · h_v, is at least `min_size`; then the other axis.
///
/// Decision: the other axis only where the reach gains the sweep nothing. Along a blend whose circles barely turn
/// beside a surface whose gradients do not change along them, as a round along a straight edge beside a cylinder whose
/// axis is parallel to it, a branch runs along u, and halving u leaves both the cone of the gradients and the change of
/// S_v as they were: library part 00925125, a round of r = 5.08 along 166 mm, halved its cells by their reach into
/// squares of half a millimetre along both branches, 6,400 cells per intersection, where cells long in u and narrow in
/// v are sweeps. The room tells a crossing from a touch: across a crossing the angle of the gradients to the right
/// angle with S_v stays about that of the crossing in both halves, while along a touch it closes in proportion to the
/// distance from it, and the half towards it loses at least half of it. Halved across, the cells along a touch left
/// strips that reached the minimum size nowhere before the limit of the subdivision, where the halving by the reach
/// finds the touch at its first candidate. Rejected: the reach alone (that); the axis whose halves leave the smaller spread, which also halved
/// cells against their reach where both axes gain, and the intersections of blends with planes and of the ends of
/// sweeps took up to five times the cells; the shares of the change of S_v alone, which leave out the cone of the
/// gradients, there as wide as the normals of the blend and driven by v alone.
///
/// Termination: the other axis is taken only while its side's share of the reach is at least the minimum size, so at
/// most log₂ of its first share over the minimum size times; every other halving is that of the reach, as before,
/// which ends at the minimum size or at [`SUBDIVISION_MAX_PAIRS`].
///
/// # Cost
/// The box of the patches, the cone of the gradients and S_v of both halves along the reach, and where they gain
/// nothing of both halves along the other axis.
fn halving_axis(
    surface: &Surface,
    distance: Distance<'_>,
    cell: &Cell,
    (spread, room): (f64, f64),
    min_size: f64,
) -> ParameterAxis {
    let piece = cell.piece;
    let (hu, hv) = ((piece.max.x - piece.min.x) / 2.0, (piece.max.y - piece.min.y) / 2.0);
    let reach = reach_axis(cell);
    let other = match reach {
        ParameterAxis::U => ParameterAxis::V,
        ParameterAxis::V => ParameterAxis::U,
    };
    let share = match other {
        ParameterAxis::U => cell.bounds.speed * hu,
        ParameterAxis::V => cell.bounds.radius * hv,
    };
    if compare_exact(
        share,
        min_size,
        "a share of the reach of a cell against the minimum size, a bound",
    ) == Ordering::Less
    {
        return reach;
    }
    // The larger spread of both halves along `axis` and the smaller of their rooms, each with the cone of the
    // gradients over the box of the half and S_v at its centre; an infinite spread where a cone makes no statement or
    // the change of S_v reaches the length of S_v ([`turns_less`]).
    let halves = |axis: ParameterAxis| {
        let mid = piece.center();
        let (halves, (hu, hv)) = match axis {
            ParameterAxis::U => (
                [
                    Box2::new(piece.min, Vec2::new(mid.x, piece.max.y)),
                    Box2::new(Vec2::new(mid.x, piece.min.y), piece.max),
                ],
                (hu / 2.0, hv),
            ),
            ParameterAxis::V => (
                [
                    Box2::new(piece.min, Vec2::new(piece.max.x, mid.y)),
                    Box2::new(Vec2::new(piece.min.x, mid.y), piece.max),
                ],
                (hu, hv / 2.0),
            ),
        };
        let bend = cell.bounds.turn * hu + cell.bounds.radius * hv;
        halves.into_iter().fold((0.0, f64::INFINITY), |(worst, least), half| {
            let gradients = distance.gradient_cone(&surface.bounding_box(half));
            let centre = half.center();
            let tangent = surface.derivatives(centre.x, centre.y, 1).at(0, 1);
            let length = tangent.length();
            let (spread, room) = if gradients.is_all() || !turns_less(tangent, bend) {
                (f64::INFINITY, 0.0)
            } else {
                (
                    gradients.half_angle() + atan2(bend, sqrt(length * length - bend * bend)),
                    (gradients.axis().angle(tangent) - FRAC_PI_2).abs(),
                )
            };
            (
                larger_exact(worst, spread, "spreads of two halves, the larger of which bounds both"),
                smaller_exact(least, room, "rooms of two halves, the smaller of which bounds both"),
            )
        })
    };
    // Below a bound beyond the angular resolution; within it the halves are as far from a sweep as the cell.
    let below = |halves: f64, bound: f64| compare_with_tolerance(halves, bound, ANGULAR_RESOLUTION) == Comparison::Less;
    if below(halves(reach).0, spread) {
        return reach;
    }
    let (worse, least) = halves(other);
    if below(worse, spread) && !below(least, room / 2.0) {
        other
    } else {
        reach
    }
}

/// The axis of the larger share of the reach of `cell`, L · h_u or R · h_v, u on a tie: the halving of a cell that
/// comes nearer to being away than to being a sweep, and wherever [`halving_axis`] does not decide.
fn reach_axis(cell: &Cell) -> ParameterAxis {
    let size = cell.piece.max - cell.piece.min;
    match compare_exact(
        cell.bounds.speed * size.x,
        cell.bounds.radius * size.y,
        "bounds of the extents of a cell, the larger of which is halved; a tie halves u",
    ) {
        Ordering::Less => ParameterAxis::V,
        Ordering::Equal | Ordering::Greater => ParameterAxis::U,
    }
}

/// The halves of `cell` along `axis`, the first one first: in u each with the bounds of its own range of u, in v with
/// the bounds of the cell; empty where the bounds of a half are not finite.
fn halved(surface: &Surface, cell: &Cell, axis: ParameterAxis) -> Option<(Cell, Cell)> {
    let piece = cell.piece;
    let mid = piece.center();
    let depth = cell.depth + 1;
    if axis == ParameterAxis::U {
        let (lo, hi) = (
            Box2::new(piece.min, Vec2::new(mid.x, piece.max.y)),
            Box2::new(Vec2::new(mid.x, piece.min.y), piece.max),
        );
        return Some((
            Cell {
                piece: lo,
                bounds: turn_bounds(surface, lo.min.x, lo.max.x)?,
                depth,
                asked: cell.asked,
            },
            Cell {
                piece: hi,
                bounds: turn_bounds(surface, hi.min.x, hi.max.x)?,
                depth,
                asked: cell.asked,
            },
        ));
    }
    let (lo, hi) = (
        Box2::new(piece.min, Vec2::new(piece.max.x, mid.y)),
        Box2::new(Vec2::new(piece.min.x, mid.y), piece.max),
    );
    Some((
        Cell {
            piece: lo,
            depth,
            ..*cell
        },
        Cell {
            piece: hi,
            depth,
            ..*cell
        },
    ))
}

/// The second order of ∂f/∂v = ∇d · S_v over a cell of a blend surface, f = d ∘ S with d the signed distance of an
/// implicit surface (a plane, a cylinder or a sphere): |g(m)| at the centre and the terms of the bound E of its change
/// over the cell (below). It keeps its sign where |g(m)| > E ([`SecondOrder::keeps`]): the test of a sweep where the
/// cone of the gradients and the change of S_v, bounded apart ([`keeps_sign`]), do not decide.
///
/// The proof: let g = f_v, m the centre of K = [u₀, u₁] × [v₀, v₁] with half widths h_u and h_v. K lies within one
/// span of the fit (its cells start as the spans and are only halved), so S is a polynomial in u and trigonometric in
/// v over K, and d is smooth over the box (it holds no point of the axis or the centre), so g ∈ C² over K. By Taylor
/// along the segment from m to a point m + δ of K (K is convex), for some η on it:
///
/// g(m + δ) = g(m) + g_u(m) · δ_u + g_v(m) · δ_v + ½ · (g_uu(η) · δ_u² + 2 · g_uv(η) · δ_u · δ_v + g_vv(η) · δ_v²),
///
/// so |g − g(m)| ≤ E = |g_u(m)| · h_u + |g_v(m)| · h_v + ½ · (M_uu · h_u² + 2 · M_uv · h_u · h_v + M_vv · h_v²) over
/// K, with M bounds of the third derivatives of f. Where |g(m)| > E, g keeps its sign. The terms in order are the
/// fields `along_u`, `along_v`, `curve_u`, `mixed`, `curve_v`. At m in closed form, with the
/// second derivative H of d ([`Implicit::second_derivative`]):
///
/// g = ∇d · S_v, g_u = H[S_u, S_v] + ∇d · S_uv, g_v = H[S_v, S_v] + ∇d · S_vv.
///
/// The third derivatives, with |∇d| = 1, |H| ≤ K₂, |D³d| ≤ K₃ over the box ([`Implicit::higher_derivative_bounds`])
/// and the bounds of the cell: L ≥ |S_u|, R ≥ |S_v|, |S_vv|, |S_vvv| (S_vvv = −S_v on a circle), T ≥ |S_uv|, |S_uvv|
/// (S_uvv = −cos v · X′ − sin v · Y′, the same lengths over the turn as S_uv), A ≥ |S_uu| and B ≥ |S_uuv|
/// ([`BlendSurface::acceleration_bounds`]):
///
/// - f_vvv = D³d[S_v, S_v, S_v] + 3 · H[S_v, S_vv] + ∇d · S_vvv, M_vv = K₃ · R³ + 3 · K₂ · R² + R;
/// - f_uvv = D³d[S_u, S_v, S_v] + 2 · H[S_uv, S_v] + H[S_u, S_vv] + ∇d · S_uvv, so
///   M_uv = K₃ · L · R² + K₂ · (2 · T · R + L · R) + T;
/// - f_uuv = D³d[S_u, S_u, S_v] + H[S_uu, S_v] + 2 · H[S_u, S_uv] + ∇d · S_uuv, so
///   M_uu = K₃ · L² · R + K₂ · (A · R + 2 · L · T) + B.
///
/// |g(m)| is compared with E with the angular resolution times |S_v(m)|, as the angles of [`keeps_sign`]: within it ∇d
/// may stand perpendicular to S_v.
///
/// Decision: the second order at the centre, the third bounded term by term. Where the circles of the blend run
/// nearly about the axis of a cylinder of their radius, ∇d and S_v turn together along v and along the turning of
/// the circles in u: H[S_v, S_v] ≈ R and ∇d · S_vv ≈ −R cancel up to the offset of the axes, as do H[S_u, S_v] and
/// ∇d · S_uv, while the cone of the gradients and the change of S_v, bounded apart, each grow with h_v. The round of
/// r = 18 beside the cylinder of r = 18 of a round at a vertex (bugs/round-of-a-revolved-part-with-a-cut-r18), whose
/// circles lie within 0.1 mm of the cylinder over 6 mm, took sweeps of 0.003 in v there, 11,000 cells per intersection.
/// Rejected: bounding g_u and g_v over the cell term by term (the first order of the same Taylor model), which loses
/// that cancellation as the cone does; a known zone along the band, which holds real crossings at angles of 10⁻⁴ to
/// 5 · 10⁻³.
///
/// Invariant: all fields finite and ≥ 0. Established by [`SecondOrder::of`].
#[derive(Clone, Copy, Debug)]
struct SecondOrder {
    /// |g(m)|.
    value: f64,
    /// |g_u(m)| · h_u.
    along_u: f64,
    /// |g_v(m)| · h_v.
    along_v: f64,
    /// ½ · M_uu · h_u².
    curve_u: f64,
    /// M_uv · h_u · h_v.
    mixed: f64,
    /// ½ · M_vv · h_v².
    curve_v: f64,
}

impl SecondOrder {
    /// The second order of ∂f/∂v over the cell `cell` of the blend surface `surface` against the implicit surface
    /// `implicit`, with `boxed` a box that holds S(K). Empty where it does not apply: a blend of
    /// chords, a box that may reach the axis or the centre of the distance, or bounds that are not finite.
    ///
    /// # Cost
    /// The derivatives of S at m up to the second order, the distance, its second derivative and the bounds of its
    /// derivatives over the box, O(1).
    fn of(surface: &Surface, implicit: Implicit<'_>, cell: &Cell, boxed: &Box3) -> Option<SecondOrder> {
        let (along, turning) = cell.bounds.second?;
        let (k2, k3) = implicit.higher_derivative_bounds(boxed)?;
        let (k2, k3) = (k2.value(), k3.value());
        let piece = cell.piece;
        let m = piece.center();
        let (hu, hv) = ((piece.max.x - piece.min.x) / 2.0, (piece.max.y - piece.min.y) / 2.0);
        let d = surface.derivatives(m.x, m.y, 2);
        let (p, su, sv, suv, svv) = (d.at(0, 0), d.at(1, 0), d.at(0, 1), d.at(1, 1), d.at(0, 2));
        let hessian = implicit.second_derivative(p)?;
        let gradient = implicit.signed_distance(p).1;
        let form = |a: Vec3, b: Vec3| a.dot(hessian * b);
        let TurnBounds {
            speed: l,
            radius: r,
            turn: t,
            ..
        } = cell.bounds;
        let m_vv = k3 * r * r * r + 3.0 * k2 * r * r + r;
        let m_uv = k3 * l * r * r + k2 * (2.0 * t * r + l * r) + t;
        let m_uu = k3 * l * l * r + k2 * (along * r + 2.0 * l * t) + turning;
        let second = SecondOrder {
            value: gradient.dot(sv).abs(),
            along_u: (form(su, sv) + gradient.dot(suv)).abs() * hu,
            along_v: (form(sv, sv) + gradient.dot(svv)).abs() * hv,
            curve_u: m_uu * hu * hu / 2.0,
            mixed: m_uv * hu * hv,
            curve_v: m_vv * hv * hv / 2.0,
        };
        let terms = [
            second.value,
            second.along_u,
            second.along_v,
            second.curve_u,
            second.mixed,
            second.curve_v,
        ];
        terms.iter().all(|x| x.is_finite()).then_some(second)
    }

    /// E, the bound of the change of g over the cell.
    fn change(&self) -> f64 {
        self.along_u + self.along_v + self.curve_u + self.mixed + self.curve_v
    }

    /// True if g keeps its sign over the cell: |g(m)| > E, with the angular resolution times |S_v(m)| (`tangent`), as
    /// the angles of [`keeps_sign`]: within it ∇d may stand perpendicular to S_v.
    fn keeps(&self, tangent: Vec3) -> bool {
        compare_with_tolerance(self.value, self.change(), ANGULAR_RESOLUTION * tangent.length()) == Comparison::Greater
    }
}

/// True if the change `reach` of S_v over a cell stays below the length of S_v at its centre, `tangent`: the
/// directions of S_v over the cell lie within a cone about `tangent` narrower than a half space. Where it does not,
/// S_v may vanish over the cell and [`keeps_sign`] decides nothing, whatever the gradients.
fn turns_less(tangent: Vec3, reach: f64) -> bool {
    // A bound of the change of a derivative against its length: at or beyond it S_v may vanish, and the bound is the
    // decision.
    compare_exact(
        reach,
        tangent.length(),
        "a bound of the change of a derivative against its length: the bound decides",
    ) == Ordering::Less
}

/// True if ∇d · S_v keeps its sign over a cell: ∇d over it lies in `gradients`, and S_v within `reach` of `tangent`,
/// see [`Search::section_start_points`]. False where the cone makes no statement or the change of S_v reaches its
/// length at the centre ([`turns_less`]).
fn keeps_sign(gradients: &NormalCone, tangent: Vec3, reach: f64) -> bool {
    if gradients.is_all() || !turns_less(tangent, reach) {
        return false;
    }
    let length = tangent.length();
    let spread = gradients.half_angle() + atan2(reach, sqrt(length * length - reach * reach));
    let angle = gradients.axis().angle(tangent);
    // Angles against the right angle with the angular resolution: within it ∇d may stand perpendicular to S_v, and
    // the cell is no leaf.
    let below = match compare_with_tolerance(angle + spread, FRAC_PI_2, ANGULAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    let beyond = match compare_with_tolerance(angle - spread, FRAC_PI_2, ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    };
    below || beyond
}

/// True if the normal cone `cone` of a piece lies inside a half space, with the angular resolution to spare: the
/// normal numerator S_u × S_v, a positive combination of directions in the cone, vanishes nowhere over the piece, and
/// the surface does not fold there.
fn regular(cone: &NormalCone) -> bool {
    if cone.is_all() {
        return false;
    }
    match compare_with_tolerance(cone.half_angle(), FRAC_PI_2, ANGULAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::sin_cos;

    use super::*;
    use crate::surface_test_support::{box_blend, channel_blend, growing_blend, rim_blend};
    use pm_geometry::{Cylinder, Frame};

    /// Samples per direction of the checks of the bounds.
    const SAMPLES: u32 = 12;

    #[test]
    fn the_bounds_of_a_range_of_u_hold_the_derivatives_over_the_whole_turn() {
        for blend in [growing_blend(), rim_blend(), channel_blend()] {
            let Surface::Blend(b) = &blend else {
                panic!("a blend surface");
            };
            let (t0, t1) = b.range();
            for (a, z) in [(t0, t1), (t0, (t0 + t1) / 2.0), (t1 - 0.1, t1)] {
                let bounds = turn_bounds(&blend, a, z).expect("finite over the fit");
                for i in 0..=SAMPLES {
                    for j in 0..SAMPLES {
                        let u = a + (z - a) * f64::from(i) / f64::from(SAMPLES);
                        let v = TAU * f64::from(j) / f64::from(SAMPLES);
                        let d = blend.derivatives(u, v, 2);
                        let slack = 1.0 + 1e-9;
                        assert!(d.at(1, 0).length() <= bounds.speed * slack, "S_u at ({u}, {v})");
                        assert!(d.at(1, 1).length() <= bounds.turn * slack, "S_uv at ({u}, {v})");
                        assert!(d.at(0, 1).length() <= bounds.radius * slack, "S_v at ({u}, {v})");
                        assert!(d.at(0, 2).length() <= bounds.radius * slack, "S_vv at ({u}, {v})");
                    }
                }
            }
        }
    }

    #[test]
    fn a_cone_of_gradients_away_from_the_perpendicular_keeps_the_sign_of_the_slope_and_one_across_it_does_not() {
        let tangent = Vec3::X * 2.0;
        // The gradients about a direction at the angle θ from the tangent, within the half angle γ; S_v within the
        // reach 0.2 of the tangent of length 2, so within asin(0.1) ≈ 0.1 of its direction.
        let cone = |theta: f64, gamma: f64| {
            let (s, c) = sin_cos(theta);
            NormalCone::new(Vec3::new(c, s, 0.0), gamma)
        };
        assert!(keeps_sign(&cone(1.0, 0.3), tangent, 0.2));
        assert!(keeps_sign(&cone(2.1, 0.3), tangent, 0.2));
        assert!(
            !keeps_sign(&cone(1.3, 0.3), tangent, 0.2),
            "θ + γ + β beyond the right angle"
        );
        assert!(
            !keeps_sign(&cone(FRAC_PI_2, 0.01), tangent, 0.0),
            "the gradient may stand perpendicular"
        );
        assert!(
            !keeps_sign(&cone(0.0, 0.1), tangent, 2.0),
            "S_v may vanish over the cell"
        );
        assert!(
            !keeps_sign(&NormalCone::all(), tangent, 0.0),
            "no statement of the gradients"
        );
        // The special case against the general one: the slope at samples of the cone and the change of S_v has the
        // sign the test says.
        let (theta, gamma, reach) = (0.9, 0.3, 0.2);
        assert!(keeps_sign(&cone(theta, gamma), tangent, reach));
        for i in 0..=SAMPLES {
            for j in 0..=SAMPLES {
                let g = cone(theta - gamma + 2.0 * gamma * f64::from(i) / f64::from(SAMPLES), 0.0).axis();
                let (s, c) = sin_cos(TAU * f64::from(j) / f64::from(SAMPLES));
                let sv = tangent + Vec3::new(c, 0.0, s) * reach;
                assert!(g.dot(sv) > 0.0, "{g:?} against {sv:?}");
            }
        }
    }

    #[test]
    fn a_normal_cone_inside_a_half_space_is_regular() {
        assert!(regular(&NormalCone::new(Vec3::Z, 1.0)));
        assert!(
            !regular(&NormalCone::new(Vec3::Z, FRAC_PI_2)),
            "a half space holds a normal and its opposite"
        );
        assert!(!regular(&NormalCone::new(Vec3::Z, 2.0)));
        assert!(!regular(&NormalCone::all()));
    }

    #[test]
    fn a_cell_is_halved_along_its_axis_and_keeps_its_area() {
        let blend = growing_blend();
        let bounds = turn_bounds(&blend, 2.0, 4.0).expect("finite");
        let cell = |v1: f64| Cell {
            piece: Box2::new(Vec2::new(2.0, 0.0), Vec2::new(4.0, v1)),
            bounds,
            depth: 3,
            asked: None,
        };
        // In u: each half with the bounds of its own range, no larger than those of the cell.
        let (first, second) = halved(&blend, &cell(0.01), ParameterAxis::U).expect("finite");
        assert_eq!((first.piece.max.x, second.piece.min.x), (3.0, 3.0));
        assert_eq!((first.depth, second.depth), (4, 4));
        for half in [first, second] {
            assert!(half.bounds.speed <= bounds.speed * (1.0 + 1e-12));
            assert!(half.bounds.turn <= bounds.turn * (1.0 + 1e-12));
            assert_eq!(half.piece.min.y, 0.0);
            assert_eq!(half.piece.max.y, 0.01);
        }
        // In v: with the bounds of the cell.
        let (first, second) = halved(&blend, &cell(3.0), ParameterAxis::V).expect("finite");
        assert_eq!((first.piece.max.y, second.piece.min.y), (1.5, 1.5));
        assert_eq!(first.bounds.speed, bounds.speed);
        assert_eq!((first.piece.min.x, first.piece.max.x), (2.0, 4.0));
    }

    #[test]
    fn the_second_order_keeps_the_sign_where_it_says_so_and_decides_where_the_first_order_does_not() {
        // The round of r = 2 along x, its balls about the line y = 2, z = 8, beside a cylinder of the same radius about
        // a line 0.1 off it and turned by 0.01: the circles of the round run nearly about the axis of the cylinder,
        // where ∇d and S_v turn together. Over a grid of cells: where either test keeps the sign, ∂f/∂v keeps it at
        // samples over the cell (the first order is the general case, the second a special case of it), and the
        // second order decides cells that the first does not.
        let blend = box_blend();
        let axis = Vec3::new(1.0, 0.0, 0.01).normalized().expect("a direction");
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, 2.1, 8.0), axis, Vec3::Y).expect("a frame"),
            2.0,
        ));
        let implicit = cylinder.implicit().expect("a cylinder is implicit");
        let distance = Distance::Implicit(implicit);
        let g = |u: f64, v: f64| {
            let d = blend.derivatives(u, v, 1);
            implicit.signed_distance(d.at(0, 0)).1.dot(d.at(0, 1))
        };
        const SAMPLES: u32 = 6;
        let (mut first_only, mut second_only, mut both) = (0, 0, 0);
        for i in 0..16 {
            for j in 0..126 {
                let (u0, v0) = (1.0 + 0.5 * f64::from(i), 0.05 * f64::from(j));
                let piece = Box2::new(Vec2::new(u0, v0), Vec2::new(u0 + 0.5, v0 + 0.05));
                let cell = Cell {
                    piece,
                    bounds: turn_bounds(&blend, u0, u0 + 0.5).expect("finite"),
                    depth: 0,
                    asked: None,
                };
                let m = piece.center();
                let tangent = blend.derivatives(m.x, m.y, 1).at(0, 1);
                let (hu, hv) = (0.25, 0.025);
                let bend = cell.bounds.turn * hu + cell.bounds.radius * hv;
                let boxed = blend.bounding_box(piece);
                let first = keeps_sign(&distance.gradient_cone(&boxed), tangent, bend);
                let second = SecondOrder::of(&blend, implicit, &cell, &boxed)
                    .expect("the second order applies off the axis")
                    .keeps(tangent);
                match (first, second) {
                    (true, true) => both += 1,
                    (true, false) => first_only += 1,
                    (false, true) => second_only += 1,
                    (false, false) => continue,
                }
                let sign = g(m.x, m.y);
                for a in 0..=SAMPLES {
                    for b in 0..=SAMPLES {
                        let (s, t) = (f64::from(a) / f64::from(SAMPLES), f64::from(b) / f64::from(SAMPLES));
                        let at = g(u0 + 0.5 * s, v0 + 0.05 * t);
                        assert!(
                            at * sign > 0.0,
                            "the sign of ∂f/∂v changes over {piece:?}: {sign} and {at}"
                        );
                    }
                }
            }
        }
        assert!(
            second_only > 100,
            "the second order decides where the first does not: {second_only}"
        );
        assert!(both + first_only > 0, "both decide somewhere: {both}, {first_only}");
        // Not applicable where the box reaches the axis of the cylinder.
        let coaxial = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, 2.0, 8.0), Vec3::X, Vec3::Y).expect("a frame"),
            2.0,
        ));
        let whole = Cell {
            piece: Box2::new(Vec2::new(1.0, 0.0), Vec2::new(9.0, TAU)),
            bounds: turn_bounds(&blend, 1.0, 9.0).expect("finite"),
            depth: 0,
            asked: None,
        };
        let boxed = blend.bounding_box(whole.piece);
        assert!(SecondOrder::of(&blend, coaxial.implicit().expect("a cylinder"), &whole, &boxed).is_none());
    }

    #[test]
    fn a_straight_round_beside_a_cylinder_along_its_edge_is_halved_across_and_the_halving_ends() {
        // The round of r = 2 along x, its balls about the line y = 2, z = 8. A cylinder about a line parallel to x
        // crosses its band: its gradients do not change along x, and halving u leaves the spread of each half as it
        // was. A cylinder about the line of the balls touches nothing and stands at a right angle to S_v everywhere:
        // no room, the reach decides.
        let blend = box_blend();
        let bounds = turn_bounds(&blend, 0.0, 10.0).expect("finite");
        assert!(
            bounds.turn < 1e-6,
            "the circles of a straight round do not turn: {}",
            bounds.turn
        );
        let min_size = 1e-4;
        let axis_of = |axis: Vec3, radius: f64, c: &Cell| {
            let cylinder = Surface::Cylinder(Cylinder::new(
                Frame::new(axis, Vec3::X, Vec3::Y).expect("a frame"),
                radius,
            ));
            let distance = Distance::Implicit(cylinder.implicit().expect("a cylinder is implicit"));
            let m = c.piece.center();
            let tangent = blend.derivatives(m.x, m.y, 1).at(0, 1);
            let (hu, hv) = (
                (c.piece.max.x - c.piece.min.x) / 2.0,
                (c.piece.max.y - c.piece.min.y) / 2.0,
            );
            let bend = c.bounds.turn * hu + c.bounds.radius * hv;
            let length = tangent.length();
            let gradients = distance.gradient_cone(&blend.bounding_box(c.piece));
            let spread = gradients.half_angle() + atan2(bend, sqrt(length * length - bend * bend));
            let room = (gradients.axis().angle(tangent) - FRAC_PI_2).abs();
            halving_axis(&blend, distance, c, (spread, room), min_size)
        };
        let cell = |v0: f64, v1: f64| Cell {
            piece: Box2::new(Vec2::new(0.0, v0), Vec2::new(10.0, v1)),
            bounds,
            depth: 0,
            asked: None,
        };
        let crossing = Vec3::new(0.0, 1.0, 9.0);
        let across = (-8..8)
            .map(|k| cell(f64::from(k) * 0.1, f64::from(k) * 0.1 + 0.2))
            .find(|c| axis_of(crossing, 1.2, c) == ParameterAxis::V)
            .expect("a cell beside the crossing is halved across");
        assert_eq!(
            axis_of(Vec3::new(0.0, 2.0, 8.0), 1.5, &across),
            ParameterAxis::U,
            "no room"
        );
        // A side whose share of the reach is below the minimum size is not halved by the spread.
        let narrow = Cell {
            piece: Box2::new(across.piece.min, Vec2::new(10.0, across.piece.min.y + 1e-5)),
            ..across
        };
        assert_eq!(axis_of(crossing, 1.2, &narrow), ParameterAxis::U);
        // Termination: halving the first half by the rule reaches a cell with both shares below the minimum size
        // within the logarithmic count of halvings of both sides.
        let mut c = across;
        let mut halvings = 0usize;
        loop {
            let (hu, hv) = (
                (c.piece.max.x - c.piece.min.x) / 2.0,
                (c.piece.max.y - c.piece.min.y) / 2.0,
            );
            if c.bounds.speed * hu < min_size && c.bounds.radius * hv < min_size {
                break;
            }
            halvings += 1;
            assert!(halvings < 64, "the halving ends");
            c = halved(&blend, &c, axis_of(crossing, 1.2, &c)).expect("finite").0;
        }
    }
}
