//! Tracing a branch of the intersection of two surfaces: the search ([`crate::surface_traced`]) traces each branch it
//! finds from its seed over its region in one go, and hands on its data, NURBS curves ([`TracedBranch::curves`]). The
//! guide, the points of the branch, grows in chunks as far as the search reads it, each chunk only from its
//! predecessor; the pieces between the nodes of the guide, refined where needed, grow span by span of the guide as far
//! as the search reads them, each span only after its predecessor. So the branch is traced as far as the search reads
//! it, and the data of a range are the same values however far it was read before.
//!
//! **Tracing a branch.** A step from a node: the tangent T = n_a × n_b / |n_a × n_b| (with n_a, n_b the normals of a
//! and b), the curvature vector κ = α · n_a + β · n_b with α + c · β = κ_a and c · α + β = κ_b (c = n_a · n_b, κ_a and
//! κ_b the normal curvatures of a and b along T); the step width h = [`MARCH_TARGET_ANGLE`] / |κ|, at most so large
//! that (u, v) of each surface changes in each direction by at most 1 / [`MARCH_STEPS_PER_SPAN`] of the width of its
//! span; the predictor p = x + h · T + h²/2 · κ with (u, v) from the displacement by the derivatives of both surfaces;
//! the corrector pulls p onto both surfaces in the plane through p perpendicular to T. A step is halved where the
//! corrector does not converge, moves p further than h · [`MARCH_TARGET_ANGLE`] (it would have found another branch),
//! moves (u, v) by more than [`MARCH_JUMP_SPANS`] spans (it would have found another sheet) or the tangent turns by
//! more than [`MARCH_MAX_ANGLE`]. The spans are those of the surface, but no narrower than [`MARCH_STEPS_PER_SPAN`]
//! steps of [`MARCH_MIN_STEP`] move the parameter: a span below the minimum size holds no shape the march resolves.
//! Ahead runs along n_a × n_b, behind against it; (u, v) run on across the seam of a periodic surface (unrolled).
//!
//! **The end of a branch**: where its predictor crosses the bound of the range of a surface, at the point of the bound,
//! with the reason of the surface there; where the step falls below [`MARCH_MIN_STEP`] ([`DomainLimit::Singular`]), at
//! the critical point of the distance of both surfaces near the last node if Newton finds it within the step; beyond
//! the model space ([`DomainLimit::ModelExtent`]); and where it comes back to its seed (a node from which the next step
//! reaches the seed: the seed no further along its tangent than the next step width and within the reach of that step;
//! after the branch had been further than two step widths away, with a tangent within [`MARCH_MAX_ANGLE`] of that at
//! the seed, the seed ahead of it in the direction of travel, and the step to it on the sheet of both surfaces as every
//! step is, by [`MARCH_JUMP_SPANS`]): a closed branch then ends exactly on the seed at t = period, an open one with
//! [`DomainLimit::Loop`]. Where the creator fixed the end of a zone of touch, the branch ends there with
//! [`DomainLimit::Singular`] also where tracing passes it within the zone ([`TouchZone::end`]); the last nodes give way
//! to that end as far as the guide needs it to run into it along its tangent and without a swing. The branch ends where
//! its exact points end: where the exact point within a piece between two nodes cannot be found, at the node before it
//! ([`DomainLimit::Singular`]), however far the guide runs on.
//!
//! **The pieces.** Between two nodes the curve and both curves in the parameter planes are one quintic polynomial
//! after Hermite from the values and the first and second derivatives at both nodes: position, tangent and curvature
//! vector; (u, v), their rates and their second derivatives. Neighbouring pieces share a node and so join C2, also
//! across chunks and where a closed branch closes, and a piece depends only on its two nodes, so that every place has
//! the same values however far the branch was read. A span of the guide is refined before it is read: where the
//! piece between two nodes deviates at its middle from the exact point there by more than [`FIT_ACCURACY`], the exact
//! point becomes a node in between ([`SurfacePair::node`]), down to pieces of twice [`MARCH_MIN_STEP`]. The error of
//! a piece is that of quintic interpolation, O(h⁶), so one check at the middle bounds it and refinement is rare. That
//! holds for a branch that is smooth between two nodes: a piece that crosses lines across which a derivative of a surface
//! up to the third may jump is checked on them as well, and where it deviates there by more, the exact point on the line
//! becomes a node ([`TracedBranch::node_on_kink`]).
//!
//! **The data.** Over the range the search keeps, the pieces are a NURBS curve of degree 5 with knots of multiplicity
//! 3 at the nodes (C2, as the pieces join), one in space and one in each parameter plane on the same knots; the
//! control points follow from the Bézier points of the pieces without a system to solve. An open branch is bounded at
//! both ends of the range, with the reason of a surface where its range ends there and [`DomainLimit::EndOfData`]
//! where the branch goes on beyond the region: evaluating it beyond is a violated precondition, never a point of a ray
//! beside both surfaces. Whoever needs the branch beyond its data continues them: a branch traced from their end with
//! their 2-jet as its first node ([`TracedBranch::continuing`], [`IntersectionContinuation`]).
//!
//! **Reduction.** A plane, a cylinder, a sphere, the half of a cone or a torus with R > r can enter by its signed
//! distance instead of its parametrization (`implicit`): the corrector then solves two unknowns, (u, v) on the other
//! surface, and (u, v) on the implicit surface follows from the point in closed form, unrolled to the previous one.
//! A condition on the parameters of the implicit surface (a side of its search region) is solved with all four.
//!
//! Rules of the tracing:
//! - The end at the bound of the range of a surface is found where the predictor crosses it, not where Newton
//!   shortens a step to it: Newton shortens a step only within its iterations and then often does not converge, which
//!   the halving would take for a singular point.
//! - An open branch ends when it comes back to its seed ([`DomainLimit::Loop`]) and every branch at the edge of the
//!   model space ([`DomainLimit::ModelExtent`]), instead of running on around its loop or to infinity. Beyond one loop
//!   an open branch would only repeat its points.
//! - A branch is traced as far as its search reads it, over the region of the search, and no further: the walk of the
//!   search ends where the branch leaves the parameter ranges of the region, and the search asks for more only
//!   towards an end it fixed (a crossing, [`TouchZone::end`]). The ends above do not bound a branch on their own: a
//!   branch can wind within the model space without ever coming back to its seed in both parameter planes, where a
//!   surface repeats itself on its extension without having a period (a plane across the extension of a guided loft of
//!   half circles, whose u runs on around the whole circle, cuts it in a loop around which u grows by 2 per turn).
//! - The data are the interpolation of the refined guide, not a fit to exact points: the guide holds the point and its
//!   first two derivatives at every node, so a quintic piece between two nodes costs no exact point. One piece holds
//!   all seven coordinates (the point and both points in the parameter planes), so one evaluation gives all three
//!   curves.
//! - The branch ends at the last node before which every exact point was found, not at the start of its chunk.
//! - Zones where the surfaces touch near an end of a branch are not part of the definition.
//! - Tracing belongs to the algorithms, the data to the geometry: the curve of a branch is a NURBS curve of the
//!   geometry, which knows nothing of how it was found, and a change of the steps or bounds of tracing changes new
//!   intersections, not existing curves.

use std::cmp::Ordering;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_cache::{Cache, ChainCache, KeyedCache};
use pm_geometry::{
    C2_JOINT_ORDER, Carrier, Coefficients, Continuation, Curve, CurveContinuation, CurveDomain, CurveEval, DomainLimit,
    MAX_DERIVATIVE_ORDER, Nurbs, NurbsCurve, NurbsCurve2, NurbsError, PCurve, PCurveEval, PIECE_POINTS, ParameterAxis,
    Pieces, SEARCH_WINDOW_SPANS, Segment, Singularity, Surface, SurfaceEval, SurfaceSide, hermite_points,
    periods_between, periods_up_to, polynomial, power_form, representative_from,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, BernsteinBound, Box2, CORRECTOR_TARGET, Comparison, FIT_ACCURACY, GN_MAX_SHRINKS,
    LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, MODEL_EXTENT, NEWTON_MAX_STEPS, NORMAL_ROUNDING, Newton,
    PARAMETER_RESOLUTION, Placement, Range, Roots, SolveError, Vec2, Vec3, VectorSpace, asin, bernstein_within,
    clamp_exact, classify, compare_exact, compare_parameters, compare_with_tolerance, is_sliver, larger_exact,
    largest_exact, parameter_resolution_at, residual_rounding_at, same_parameter, sin, smaller_exact, sqrt,
    total_order_key, turning,
};

use crate::create::continued_pcurve;
use crate::{GeometricAlgorithmsSurface, IntersectionPoint, PointKind};

/// The turn of the tangent a step of tracing aims at, in rad: θ in the step width h = θ / |κ|. The predictor of second
/// order then meets the branch within about h · θ²/6 ≈ h/600, Newton needs few steps, and the corrector may move p by
/// h · θ = h/10, sixty times more than expected, before the step counts as a jump to another branch. A full circle
/// gets about 63 nodes.
pub const MARCH_TARGET_ANGLE: f64 = 0.1;

/// How much further the tangent may turn over a step than [`MARCH_TARGET_ANGLE`] before the step is halved, as a
/// factor.
///
/// A width of h = θ / |κ| does not turn the tangent by θ where the curvature stays constant: the corrector ends the
/// step in the plane h along the tangent, so it turns by asin θ ≈ θ + θ³/6, 0.17 % more. With the target as the bound
/// such a step fails outright, and so does every step where the curvature rises by the least along it, while the
/// slightly shorter ones pass by their rounding. A failed step costs a whole attempt and leaves one of half the
/// width; a margin carries both. What a margin wider than 1.1 saves in attempts, longer pieces cost in exact points.
///
/// Every question about the turn of a step reads the one bound [`MARCH_MAX_ANGLE`].
pub const MARCH_ANGLE_MARGIN: f64 = 1.1;

/// The largest turn of the tangent over a step of tracing, in rad: [`MARCH_TARGET_ANGLE`] with [`MARCH_ANGLE_MARGIN`].
/// A step that turns further is halved, and the return of a branch to its seed and the end of a zone of touch are steps
/// as well and keep to it.
///
/// Between two nodes that far apart a quintic piece deviates from a circle of radius R by about R · φ⁶ / 46080 with φ
/// the turn, below [`FIT_ACCURACY`] up to a radius of 26 m. Beyond that, or on a curve whose curvature changes fast,
/// the measurement at the middle of each piece adds a node.
pub const MARCH_MAX_ANGLE: f64 = MARCH_TARGET_ANGLE * MARCH_ANGLE_MARGIN;

/// How many times the change of the parameter across the line of a pole over a step (by the rate and the acceleration
/// of the node) the way to the line may be for the march to look whether the step reaches the pole
/// ([`SurfacePair::pole_ahead`]): two. The rates of a node give the change to second order, and towards a pole the
/// parameter across its line moves at a rate that stays finite (|S_v| of a sphere at its pole is its radius), so twice
/// the change holds every pole the step can reach; the test of the distance in space decides. Depends on nothing else.
const POLE_STEP_REACH: f64 = 2.0;

/// The smallest step of tracing, in mm: [`MIN_FEATURE_FACTOR`] times the linear resolution, the minimum size at the
/// smallest tolerance. A branch that needs shorter steps runs into a singular point or through a narrow pass below the
/// minimum size, and no topology may exist below it.
pub const MARCH_MIN_STEP: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// How far below the parameter resolution the rounding of a point inside a piece of an intersection curve stays: 10.
/// A point at t is evaluated on its piece from the local parameter (t − t₀) / l, whose rounding moves it by about
/// ε · l along the curve (its parameter is the arc length) with ε the spacing of `f64` numbers at 1 and l the length
/// of the piece; a tenth of the resolution keeps that rounding out of every comparison of parameters, and out of the
/// error estimates of the integrals over the curve, which measure differences of nearby points.
pub const PIECE_ROUNDING_MARGIN: f64 = 10.0;

/// The longest step of tracing, in mm: the [`PARAMETER_RESOLUTION`] over [`PIECE_ROUNDING_MARGIN`] · ε, about 450,
/// so that a point inside a piece is rounded by at most a tenth of the parameter resolution (see
/// [`PIECE_ROUNDING_MARGIN`]). Depends on the parameter resolution only; longer than every curved step of the parts,
/// which the turn of the tangent bounds ([`MARCH_TARGET_ANGLE`]) at radii below 4.5 m.
///
/// # Cost
/// A straight branch needs one node per 450 mm; up to the edge of the model space some 1,100 per direction, traced only
/// as far as the search reads it or a continuation is asked.
pub const MARCH_MAX_STEP: f64 = PARAMETER_RESOLUTION / (PIECE_ROUNDING_MARGIN * f64::EPSILON);

/// Most steps of Newton in the corrector of a step of the march: eight. The corrector starts at the predicted point
/// of the step, within the turn the march allows, where Newton converges quadratically: on the rounds where two
/// swept tori meet and of a rim round passing under a cylinder, 99.9 % of the corrections that converged took at most
/// four evaluations and none more than eight steps. A correction not done after them belongs to a step too long, or
/// to a plane that misses the branch where it turns back towards a singular point; there the march halves the step,
/// and the full budget ([`NEWTON_MAX_STEPS`], each step shrunk up to [`pm_numerics::GN_MAX_SHRINKS`] times) cost 100
/// to 300 evaluations of the surfaces per refusal, nine tenths of the corrector on those pairs. Depends on the
/// quadratic convergence of Newton from the predictor.
pub const MARCH_CORRECTOR_STEPS: usize = 8;

/// Most shrinkings of a step of Newton in the corrector of a step of the march: four, a sixteenth of the step. From
/// the predicted point Newton takes full steps: of the corrections that converged on the pairs measured for
/// [`MARCH_CORRECTOR_STEPS`], one in two thousand shrank a step at all. A step that a sixteenth of does not improve
/// lies outside the basin of convergence, where the march halves its step. Depends on [`pm_numerics::GN_SHRINK`].
pub const MARCH_CORRECTOR_SHRINKS: usize = 4;

/// The fewest steps with which tracing crosses a span of each surface: two, the inverse of the window within which the
/// ends of a surface bound a search about a place ([`SEARCH_WINDOW_SPANS`], half a span), so that a step and its
/// corrector stay within the window that sees the ends near its start. So every span holds at least one inner node,
/// and a shape within a span cannot vanish between two nodes whose tangents happen to match; a span narrower than
/// that many steps of [`MARCH_MIN_STEP`] counts as that wide, since what it holds lies below the minimum size. Depends
/// on that window alone, its one source.
pub const MARCH_STEPS_PER_SPAN: f64 = 1.0 / SEARCH_WINDOW_SPANS;

/// How many spans of a surface a step of tracing may move (u, v) in each direction, measured from its node, before it
/// counts as a jump to another sheet of the surface: twice what the step width allows along the tangent
/// (1 / [`MARCH_STEPS_PER_SPAN`] of a span), so that a step at its width whose rates grow on the way is no jump, and
/// less than the two spans of a half turn of a circle, the nearest other sheet of a sweep along it that lies in the
/// same plane. Depends on [`MARCH_STEPS_PER_SPAN`].
pub const MARCH_JUMP_SPANS: f64 = 2.0 / MARCH_STEPS_PER_SPAN;

/// The most steps in a chunk of the guide. At the full turn per step a chunk is about a full circle (2π /
/// [`MARCH_TARGET_ANGLE`] ≈ 63): an intersection of the size of a face needs a few chunks.
pub const GUIDE_CHUNK_STEPS: usize = 64;

/// The steps in the first chunk of the guide each way; every further chunk has twice the steps of the one before, up
/// to [`GUIDE_CHUNK_STEPS`]. So tracing runs at most as many steps further than needed as it needed, and never more
/// than one chunk of the most steps. A node depends only on the node before it, so the nodes are the same however the
/// chunks divide them; only the nodes that give way to the fixed end of a zone of touch ([`TouchZone::end`]) do so
/// within the last chunk.
const GUIDE_FIRST_CHUNK_STEPS: usize = 4;

/// How many step widths a branch must have been away from its seed before a node near the seed counts as its return.
/// Two: right after the seed the next node lies one step width away and would count as a return; at two the branch
/// has left the neighbourhood the closing step covers.
const RETURN_DISTANCE_STEPS: f64 = 2.0;

/// The spans of the data of a branch per piece ([`pm_geometry::KnotVector::with_parts_per_interval`]): one. A piece
/// turns its tangent by at most [`MARCH_MAX_ANGLE`], so each coordinate has hardly an extremum on it, far fewer than
/// the rule of the degree assumes for a quintic of any shape (two spans); one span per piece is what sampling,
/// quadrature and the searches on the curve took before the branch was data.
const SPANS_PER_PIECE: usize = 1;

/// One of the two surfaces of an intersection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    /// The first surface.
    A,
    /// The second surface.
    B,
}

impl Side {
    /// The other side.
    pub fn other(self) -> Side {
        match self {
            Side::A => Side::B,
            Side::B => Side::A,
        }
    }

    /// The index of the surface in the order (a, b): 0 for a, 1 for b.
    #[inline]
    pub(crate) fn index(self) -> usize {
        match self {
            Side::A => 0,
            Side::B => 1,
        }
    }

    /// What belongs to this side, `own`, and what belongs to the other one, `other`, in the order (a, b).
    #[inline]
    pub(crate) fn in_order<T>(self, own: T, other: T) -> [T; 2] {
        match self {
            Side::A => [own, other],
            Side::B => [other, own],
        }
    }
}

/// The direction of tracing from the seed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Towards growing t, along n_a × n_b.
    Ahead,
    /// Towards falling t.
    Behind,
}

impl Direction {
    /// +1 ahead, −1 behind.
    fn sign(self) -> f64 {
        match self {
            Direction::Ahead => 1.0,
            Direction::Behind => -1.0,
        }
    }

    /// The other direction.
    fn opposite(self) -> Direction {
        match self {
            Direction::Ahead => Direction::Behind,
            Direction::Behind => Direction::Ahead,
        }
    }

    /// The index of the end of a branch in this direction: 0 behind (the start of its range), 1 ahead.
    fn index(self) -> usize {
        match self {
            Direction::Behind => 0,
            Direction::Ahead => 1,
        }
    }

    /// True if a chunk traced in this direction whose last node lies at `end` reaches the parameter `t`: t lies
    /// before `end` in this direction, or within the parameter resolution of it ([`compare_parameters`]), where the
    /// end is the end, as [`TracedBranch::locate`] holds a t that rounding put beside it.
    fn reaches(self, end: f64, t: f64) -> bool {
        match (self, compare_parameters(end, t)) {
            (_, Comparison::Within)
            | (Direction::Ahead, Comparison::Greater)
            | (Direction::Behind, Comparison::Less) => true,
            (Direction::Ahead, Comparison::Less) | (Direction::Behind, Comparison::Greater) => false,
        }
    }
}

/// A point of an intersection with its parameters on both surfaces.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidePoint {
    /// The point in space.
    pub position: Vec3,
    /// (u, v) on a.
    pub uv_a: Vec2,
    /// (u, v) on b.
    pub uv_b: Vec2,
}

impl GuidePoint {
    /// The point at `position` with (u, v) `own` on the surface of `side` and `other` on the other one.
    #[inline]
    pub(crate) fn on(side: Side, position: Vec3, own: Vec2, other: Vec2) -> GuidePoint {
        let [uv_a, uv_b] = side.in_order(own, other);
        GuidePoint { position, uv_a, uv_b }
    }

    /// The point as a point of the result of the kind `kind`, none of the points of the hints.
    pub(crate) fn as_result(&self, kind: PointKind) -> IntersectionPoint {
        IntersectionPoint {
            position: self.position,
            uv_a: self.uv_a,
            uv_b: self.uv_b,
            kind,
            hint: None,
        }
    }

    /// (u, v) on the surface of `side`.
    pub fn uv(&self, side: Side) -> Vec2 {
        match side {
            Side::A => self.uv_a,
            Side::B => self.uv_b,
        }
    }

    /// The point with (u, v) on `side` replaced.
    fn with_uv(self, side: Side, uv: Vec2) -> GuidePoint {
        match side {
            Side::A => GuidePoint { uv_a: uv, ..self },
            Side::B => GuidePoint { uv_b: uv, ..self },
        }
    }
}

/// A point of the guide: where tracing found the branch, with its derivatives.
///
/// # Cost
/// 176 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideNode {
    /// The length of the guide from the seed, negative behind it: each step counted as the arc of a circle with the
    /// turn of the tangent over the step (see [`step_length`]).
    pub t: f64,
    /// The point.
    pub position: Vec3,
    /// The derivative of the point by t, towards growing t: of unit length on every node tracing finds, where t is the
    /// length of the guide; on the first node of a continuation the derivative of the data it continues
    /// ([`TracedBranch::continuing`]), of length 1 + O(θ⁴) between two nodes of the data, so that the continuation
    /// joins them C2. Whoever needs the direction takes [`GuideNode::direction`].
    pub tangent: Vec3,
    /// The curvature vector of the intersection.
    pub curvature: Vec3,
    /// (u, v) on a, unrolled.
    pub uv_a: Vec2,
    /// (u, v) on b, unrolled.
    pub uv_b: Vec2,
    /// d(u, v)/dt on a.
    pub rate_a: Vec2,
    /// d(u, v)/dt on b.
    pub rate_b: Vec2,
    /// d²(u, v)/dt² on a: with the rates, the second derivatives the pieces of the curve between the nodes take in
    /// the parameter planes, as the curvature vector in space.
    pub accel_a: Vec2,
    /// d²(u, v)/dt² on b.
    pub accel_b: Vec2,
}

impl GuideNode {
    /// The unit direction of the node towards growing t, the one place every question about the direction of a node
    /// takes it from (the plane of a step, the side a point lies on, the turn between two nodes): the tangent itself
    /// where it has unit length within the rounding ([`Vec3::is_unit`], every node tracing finds), otherwise the
    /// tangent normalized (the first node of a continuation, which carries the derivative of the data).
    ///
    /// # Cost
    /// O(1).
    pub fn direction(&self) -> Vec3 {
        if self.tangent.is_unit() {
            return self.tangent;
        }
        self.tangent
            .normalized()
            .expect("the derivative of a node, that of a regular curve, does not vanish")
    }

    /// The point with its parameters.
    pub fn point(&self) -> GuidePoint {
        GuidePoint {
            position: self.position,
            uv_a: self.uv_a,
            uv_b: self.uv_b,
        }
    }

    /// The piece of the guide from this node to `next` in the parameter plane of `side`: the quintic after Hermite
    /// over s ∈ [0, 1] (t from `self.t` to `next.t`) that the curve takes between two nodes its refinement leaves
    /// adjacent, as its Bézier points, in whose convex hull it lies. E.g. for whether a branch leaves a parameter
    /// range between two nodes that both lie in it: a step is bounded by the turn of the tangent in space, not by the
    /// bend of (u, v), which on a surface curved across the branch can run out and back within one step.
    ///
    /// # Cost
    /// O(degree) operations on seven coordinates, no allocation.
    pub fn uv_piece(&self, next: &GuideNode, side: Side) -> [Vec2; GUIDE_PIECE_POINTS] {
        piece_points(self, next).map(|j| match side {
            Side::A => j.a,
            Side::B => j.b,
        })
    }

    /// The node at a pole of the surface of `side`, where its parameter `axis` is at its bound, reached by a step from
    /// `previous`: the other parameter does not determine the point there, and its rate is the quotient of two
    /// vanishing quantities. Both and the second order of the branch are the limits along it, here continued from
    /// `previous` (its parameter moved by its rate over the step); the corrector had chosen any value.
    ///
    /// The second order is that of both surfaces: the curvature of the branch and the accelerations of its
    /// parameters on either. The curvature of an intersection curve comes from the second fundamental forms of both
    /// surfaces, and that of the surface of the pole has no value there; the accelerations on the other surface are
    /// solved from that curvature, and are as undetermined as it is. A cylinder through the apex of a cone had its
    /// parameters accelerate by 10¹¹ at the apex, the piece that ends there was no regular curve in its parameter
    /// plane, and the branch ended a shortest step before the apex in a point nothing explained.
    fn at_pole(self, previous: &GuideNode, side: Side, axis: ParameterAxis) -> GuideNode {
        let free = axis.other().index();
        let rate = previous.rate(side).component(free);
        let value = previous.point().uv(side).component(free) + rate * (self.t - previous.t);
        let uv = self.point().uv(side).with_component(free, value);
        let rate = self.rate(side).with_component(free, rate);
        let (uv_a, uv_b, rate_a, rate_b) = match side {
            Side::A => (uv, self.uv_b, rate, self.rate_b),
            Side::B => (self.uv_a, uv, self.rate_a, rate),
        };
        GuideNode {
            uv_a,
            uv_b,
            rate_a,
            rate_b,
            accel_a: previous.accel_a,
            accel_b: previous.accel_b,
            curvature: previous.curvature,
            ..self
        }
    }

    /// d(u, v)/dt on the surface of `side`.
    pub(crate) fn rate(&self, side: Side) -> Vec2 {
        match side {
            Side::A => self.rate_a,
            Side::B => self.rate_b,
        }
    }

    /// d²(u, v)/dt² on the surface of `side`.
    fn accel(&self, side: Side) -> Vec2 {
        match side {
            Side::A => self.accel_a,
            Side::B => self.accel_b,
        }
    }
}

/// The condition that, with lying on both surfaces, fixes a point of the corrector.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Condition {
    /// The point lies in the plane through `point` perpendicular to `normal`: the plane of a step, or a side of a box
    /// in space.
    Plane {
        /// A point of the plane.
        point: Vec3,
        /// Its normal, a unit vector.
        normal: Vec3,
    },
    /// The parameter `axis` on the surface of `side` has `value`: a side of a range of parameters.
    Parameter {
        /// The surface.
        side: Side,
        /// The parameter.
        axis: ParameterAxis,
        /// The value.
        value: f64,
    },
}

/// Two surfaces in their order, with the side that enters by its signed distance: what the corrector of an
/// intersection works on. Every computation of a point of an intersection goes through it, so that the same point is
/// the same values for everyone who computes it.
///
/// Invariant: the surface of `implicit` has a signed distance ([`Surface::implicit`]). Established by
/// [`SurfacePair::new`].
///
/// # Cost
/// Two surfaces (cheap to clone) and a side.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfacePair {
    a: Surface,
    b: Surface,
    implicit: Option<Side>,
}

/// The side that enters by its signed distance: the surface with one, of both the one with the earlier variant, on
/// equal variants a.
pub(crate) fn implicit_side(a: &Surface, b: &Surface) -> Option<Side> {
    match (a.implicit().is_some(), b.implicit().is_some()) {
        (true, true) if b.variant_index() < a.variant_index() => Some(Side::B),
        (true, _) => Some(Side::A),
        (false, true) => Some(Side::B),
        (false, false) => None,
    }
}

/// See [`crate::GeometricAlgorithmsCurve::continued_on`].
pub(crate) fn continued_on(
    curve: &Curve,
    carriers: [&Carrier<'_>; 2],
    (from, target): (f64, f64),
) -> Result<CurveContinuation, DomainLimit> {
    // The three curves are evaluated at `from`, up to the parameter resolution: the continuation starts with their
    // 2-jets there. The curve at the point itself ([`CurveEval::evaluated_at`]): the held range of a curve on a surface
    // is proven over boxes and may stop short of an end at which the curve is evaluated. The curves of the carriers by
    // their held ranges, which are exact. An end at infinity, of an edge on a curve without an end there, lies in
    // every range that reaches it.
    let held = |range: Range| range.holds(from) == Placement::Within;
    assert!(
        curve.evaluated_at(from) && carriers.iter().all(|c| held(c.pcurve.held_range())),
        "a curve is continued from a parameter at which it and the curves of its carriers are evaluated, got {from}"
    );
    if let Some(itself) = reaching(curve, carriers, (from, target))? {
        return Ok(itself);
    }
    let end = usize::from(compare_parameters(target, from) == Comparison::Greater);
    let continued = ContinuedEnd::new(curve, carriers, end)?;
    continued.data(end, (continued.t_end, target))
}

/// `curve` with the curves of `carriers` itself where all three reach over [from, target] (or [target, from]), each
/// curve of a carrier held over that range ([`held_over`]); empty where they are NURBS and the data of the branch end
/// before the target at the end of their data ([`DomainLimit::EndOfData`]), a curve of a carrier ending there too or
/// reaching on, and a continuation is traced ([`ContinuedEnd`]).
///
/// # Errors
/// The reason where one of them ends before the target otherwise: nothing continues it; that of [`held_over`].
///
/// # Cost
/// The domains of the three curves; where a curve of a carrier would leave its knots, that of [`held_over`].
fn reaching(
    curve: &Curve,
    carriers: [&Carrier<'_>; 2],
    (from, target): (f64, f64),
) -> Result<Option<CurveContinuation>, DomainLimit> {
    let upper = compare_parameters(target, from) == Comparison::Greater;
    let (lo, hi) = if upper { (from, target) } else { (target, from) };
    // The end of each curve towards the target: where it ends before it, with its reason.
    let ending = |d: CurveDomain| -> Option<DomainLimit> {
        let why = if upper { d.end } else { d.start };
        let Some(range) = d.range else {
            // Nothing of the request lies on the curve: `from` lies beyond its end within the parameter resolution
            // (the precondition), and the curve ends before the request, with the reason its domain names.
            return Some(why.expect("a domain that holds nothing of the request names the reason of its end"));
        };
        let reached = if upper { range.hi() } else { range.lo() };
        let short = if upper {
            compare_parameters(reached, hi) == Comparison::Less
        } else {
            compare_parameters(reached, lo) == Comparison::Greater
        };
        short.then(|| why.expect("a domain that ends before the request names its reason"))
    };
    let ends = [
        ending(curve.domain(lo, hi)),
        ending(carriers[0].pcurve.domain(lo, hi)),
        ending(carriers[1].pcurve.domain(lo, hi)),
    ];
    if ends == [None; 3] {
        return Ok(Some(CurveContinuation {
            curve: curve.clone(),
            pcurves: [
                held_over(curve, carriers[0], (lo, hi), from)?,
                held_over(curve, carriers[1], (lo, hi), from)?,
            ],
        }));
    }
    // The data of the branch end (its curve), and nothing ends for another reason: a curve of a carrier that reaches
    // on is no obstacle, since the continuation is traced with curves of its own on both surfaces.
    let continued = ends[0] == Some(DomainLimit::EndOfData)
        && ends[1..]
            .iter()
            .all(|why| matches!(why, None | Some(DomainLimit::EndOfData)));
    match (curve, &carriers[0].pcurve, &carriers[1].pcurve) {
        (Curve::Nurbs(_), PCurve::Nurbs2(_), PCurve::Nurbs2(_)) if continued => Ok(None),
        _ => Err(ends
            .into_iter()
            .flatten()
            .find(|&why| why != DomainLimit::EndOfData)
            .unwrap_or(DomainLimit::EndOfData)),
    }
}

/// The curve of `carrier` over [lo, hi] for `curve`, which reaches over that range, at the same parameter: the curve of
/// the carrier itself where its own definition holds there (a closed form, a periodic NURBS, a NURBS within its knots);
/// a NURBS that the range would take onto its extension beyond its knots (a fit, which holds only over the range it was
/// fitted over) is held over the range from `from`, where it holds ([`continued_pcurve`] within [`FIT_ACCURACY`]):
/// itself where it lies on the surface there within that accuracy, otherwise fitted again.
///
/// The one who continues makes the curves over the continuation, so that no answer carries a curve that holds only
/// over a part of its range ([`CurveContinuation`]). The deviation of a curve held so is not passed on: it is at most
/// [`FIT_ACCURACY`], a tenth of the linear resolution, and does not raise the tolerance of an edge.
///
/// # Preconditions
/// `from` lies in [lo, hi]; `curve` lies on the surface of the carrier with its curve at `from`.
///
/// # Errors
/// [`DomainLimit::Singular`] where the fit does not converge: the curve runs into a place of the surface (a pole, an
/// end of its data) at which no curve in the parameter plane holds it.
///
/// # Cost
/// O(1) where the curve of the carrier holds as it is; otherwise the measure and, where it exceeds the accuracy, the
/// fit of [`continued_pcurve`].
fn held_over(curve: &Curve, carrier: &Carrier<'_>, (lo, hi): (f64, f64), from: f64) -> Result<PCurve, DomainLimit> {
    let PCurve::Nurbs2(nurbs) = &carrier.pcurve else {
        return Ok(carrier.pcurve.clone());
    };
    let knots = nurbs.knots();
    let (k0, k1) = knots.range();
    // Within the parameter resolution of a knot at an end, the range ends there and leaves no knots.
    let within_knots = match (compare_parameters(lo, k0), compare_parameters(hi, k1)) {
        (Comparison::Greater | Comparison::Within, Comparison::Less | Comparison::Within) => true,
        (Comparison::Less, _) | (_, Comparison::Greater) => false,
    };
    if knots.is_periodic() || within_knots {
        return Ok(carrier.pcurve.clone());
    }
    continued_pcurve(curve, carrier.surface, &carrier.pcurve, (lo, hi), from, FIT_ACCURACY)
        .map(|(held, _)| held)
        .map_err(|_| DomainLimit::Singular)
}

/// The branch that continues NURBS data with their curves on two surfaces beyond one end of the data
/// ([`TracedBranch::continuing`]), traced as far as it is asked; every continuation of that end is data cut from it
/// ([`ContinuedEnd::data`]).
///
/// Invariant: `branch` starts at t = 0 with the 2-jet of the data at `t_end`, its pair in the order whose cross product
/// runs along the data there, which is that of the carriers unless `swap`. Established by [`ContinuedEnd::new`].
///
/// # Cost
/// A branch with its caches, which grow with the reach asked for: about 0.3 KB per node.
#[derive(Debug)]
struct ContinuedEnd {
    branch: TracedBranch,
    t_end: f64,
    swap: bool,
}

/// See [`crate::GeometricAlgorithmsCurve::intersection_from`].
pub(crate) fn intersection_from(
    curve: &Curve,
    carriers: [&Carrier<'_>; 2],
    from: f64,
    target: f64,
) -> Result<CurveContinuation, DomainLimit> {
    let end = match compare_parameters(target, from) {
        Comparison::Less => 0,
        Comparison::Greater => 1,
        Comparison::Within => panic!("a traced interval has distinct ends, got {from} and {target}"),
    };
    let position = curve.eval(from);
    let tangent = curve.derivative(from).normalized().ok_or(DomainLimit::Singular)?;
    let uv = carriers.map(|side| side.pcurve.eval(from));
    let (pair, swap) = ContinuedEnd::oriented(carriers, uv, tangent)?;
    let [a, b] = if swap { [uv[1], uv[0]] } else { uv };
    let point = pair
        .correct(position, tangent, a, b)
        .map_err(|_| DomainLimit::Singular)?;
    if !point.position.coincides(position, LINEAR_RESOLUTION) {
        return Err(DomainLimit::Singular);
    }
    let seed = pair.node(point, 0.0).ok_or(DomainLimit::Singular)?;
    match seed.tangent.side_within(tangent, 1.0, ANGULAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Less | Comparison::Within => return Err(DomainLimit::Singular),
    }
    let branch = TracedBranch::defined(pair, seed, false, [None, None]);
    ContinuedEnd {
        branch,
        t_end: from,
        swap,
    }
    .data(end, (from, target))
}

impl ContinuedEnd {
    /// Order the Surfaces so the cross product of their normals follows the given unit tangent.
    /// Returns whether that order exchanges the two carriers.
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] at a tangency, which gives no orientation; [`DomainLimit::EndOfData`] where the data
    /// of a Surface end before its place in `uv`.
    fn oriented(carriers: [&Carrier<'_>; 2], uv: [Vec2; 2], along: Vec3) -> Result<(SurfacePair, bool), DomainLimit> {
        if !(0..2).all(|k| carriers[k].surface.evaluated_at(uv[k])) {
            return Err(DomainLimit::EndOfData);
        }
        let normal = |k: usize| {
            carriers[k]
                .surface
                .derivatives(uv[k].x, uv[k].y, 1)
                .normal()
                .ok_or(DomainLimit::Singular)
        };
        let cross = normal(0)?.cross(normal(1)?);
        let swap = match along.side_within(
            cross.normalized().ok_or(DomainLimit::Singular)?,
            1.0,
            ANGULAR_RESOLUTION,
        ) {
            Comparison::Greater => false,
            Comparison::Less => true,
            Comparison::Within => return Err(DomainLimit::Singular),
        };
        let [a, b] = if swap { [carriers[1], carriers[0]] } else { carriers };
        let implicit = implicit_side(a.surface, b.surface);
        Ok((SurfacePair::new(a.surface.clone(), b.surface.clone(), implicit), swap))
    }

    /// The continuation of `curve` (NURBS data, with the NURBS curves of `carriers` on their surfaces) beyond its end
    /// `end`, nothing traced yet.
    ///
    /// # Preconditions
    /// `curve` and the curves of the carriers are NURBS data over one parameter ([`reaching`] gives empty).
    ///
    /// # Errors
    /// [`DomainLimit::Singular`] where the curve stands still or the surfaces touch at the end, which gives no
    /// direction to go on in; the reason of the end of the data where it is not [`DomainLimit::EndOfData`], and that
    /// one where the data of a surface end before those of the curve.
    ///
    /// # Cost
    /// The derivatives of the data and the normals of both surfaces at the end.
    fn new(curve: &Curve, carriers: [&Carrier<'_>; 2], end: usize) -> Result<ContinuedEnd, DomainLimit> {
        let (Curve::Nurbs(c), PCurve::Nurbs2(a), PCurve::Nurbs2(b)) = (curve, &carriers[0].pcurve, &carriers[1].pcurve)
        else {
            panic!("only NURBS data are continued, got {curve}");
        };
        // The guide runs along n_a × n_b: the pair in the order whose cross product points along the parameter of
        // the data at their end, the order of the carriers or the other. The data of an edge need not run that way:
        // an edge keeps the direction of its curve, which a mirror image or the order of the faces of its lanes
        // reverses.
        let t_end = {
            let r = c
                .domain(f64::NEG_INFINITY, f64::INFINITY)
                .range
                .expect("data of a branch have a range");
            if end == 0 { r.lo() } else { r.hi() }
        };
        let along = c.derivative(t_end).normalized().ok_or(DomainLimit::Singular)?;
        let (pair, swap) = Self::oriented(carriers, [a.eval(t_end), b.eval(t_end)], along)?;
        let ordered = if swap { [b, a] } else { [a, b] };
        let (branch, t_end) = TracedBranch::continuing(pair, c, [ordered[0].as_ref(), ordered[1].as_ref()], end)?;
        Ok(ContinuedEnd { branch, t_end, swap })
    }

    /// The continuation over [at, target] (or [target, at]) at the end `end`, `at` the end of the data or of an
    /// earlier continuation, with the curves on the surfaces in the order of the carriers.
    ///
    /// # Preconditions
    /// `end` is the end of this continuation; `at` lies at the end of the data or beyond it, as far as the branch
    /// reaches, and `target` beyond `at` by more than the parameter resolution.
    ///
    /// # Errors
    /// As for [`TracedBranch::continued_data`].
    ///
    /// # Cost
    /// As for [`TracedBranch::continued_data`].
    fn data(&self, end: usize, (at, target): (f64, f64)) -> Result<CurveContinuation, DomainLimit> {
        let piece = self.branch.continued_data(self.t_end, end, (at, target))?;
        let [p0, p1] = piece.pcurves;
        let [pa, pb] = if self.swap { [p1, p0] } else { [p0, p1] };
        Ok(CurveContinuation {
            curve: Curve::Nurbs(Arc::new(piece.curve)),
            pcurves: [PCurve::Nurbs2(Arc::new(pa)), PCurve::Nurbs2(Arc::new(pb))],
        })
    }
}

/// The continuation of a curve that lies on two surfaces, the curve of an edge between its faces, beyond the ends of
/// its data ([`Continuation`]), for the objects built along it: per end the branch traced from the end of the data
/// with their 2-jet as its first node ([`ContinuedEnd`]), kept and traced on as far as it is asked, and every answer,
/// the first or one after an answer before, cut from it. The branch of an end is shared by all who hold the
/// continuation.
///
/// The surfaces go on as they are defined, not as far as they hold data: a surface whose data are a window of its
/// definition (a blend surface) ends with [`DomainLimit::EndOfData`] where nobody asked for more. The branches are
/// traced on levels of the surfaces ([`ContinuationLevel`]), level 0 the surfaces as given and every further level
/// each of them with more of its data from its definition
/// ([`crate::GeometricAlgorithmsSurface::with_more_data`]); an answer is cut from the branch of the lowest level that
/// reaches its target. So the same question gives the same answer whoever asked what before. Answers cut from one
/// branch join it C2, up to the rounding of cutting their pieces at the join; an answer from a higher level than the
/// one before it starts where that one ends within the accuracy of tracing both. The curves on the surfaces of an
/// answer from a higher level lie on the surfaces with that level's data, beyond the data of the surfaces as given:
/// whoever lays them on a face gives the face the data they lie on
/// ([`crate::GeometricAlgorithmsSurface::with_data_over`]).
///
/// Invariant: `known` lies on the surfaces of `first` with its curves in their parameter planes. Established by its
/// creator.
///
/// # Cost
/// The curve and its curves (shared); per level reached, the surfaces with one more chunk of data at each end where
/// a window ends, and per end asked the branch traced so far on them.
#[derive(Debug)]
pub struct IntersectionContinuation {
    known: CurveContinuation,
    first: ContinuationLevel,
}

/// The surfaces of an [`IntersectionContinuation`] with the data of one level, and the branches traced on them.
///
/// Invariant: `surfaces` are those of the level before, each with more of its data from its definition where it has
/// more ([`crate::GeometricAlgorithmsSurface::with_more_data`]), and at least one of them with more; on level 0 the
/// surfaces as given. Each entry of `ends` is the continuation of the curve at that end on these surfaces, `more` the
/// next level, empty where no surface has more data. Established by [`ContinuationLevel::new`] and on first use.
///
/// # Cost
/// Two surfaces (cheap to clone, their chunks shared with the level before); per end, once asked, the branch traced so
/// far.
#[derive(Debug)]
struct ContinuationLevel {
    surfaces: [Surface; 2],
    ends: [Cache<Result<ContinuedEnd, DomainLimit>>; 2],
    more: Cache<Option<Box<ContinuationLevel>>>,
}

impl ContinuationLevel {
    /// The level of `surfaces`, nothing traced yet.
    fn new(surfaces: [Surface; 2]) -> ContinuationLevel {
        ContinuationLevel {
            surfaces,
            ends: [Cache::new(), Cache::new()],
            more: Cache::new(),
        }
    }

    /// The next level: each surface with more of its data where it has more; empty where neither has.
    ///
    /// # Cost
    /// Once per level, a chunk of data at each end of each surface where its window ends.
    fn more(&self) -> Option<&ContinuationLevel> {
        self.more
            .get_or_build(|| {
                let grown = self.surfaces.each_ref().map(|surface| surface.with_more_data());
                if grown.iter().all(Option::is_none) {
                    return None;
                }
                let [a, b] = grown;
                let [first, second] = &self.surfaces;
                Some(Box::new(ContinuationLevel::new([
                    a.unwrap_or_else(|| first.clone()),
                    b.unwrap_or_else(|| second.clone()),
                ])))
            })
            .as_deref()
    }

    /// The continuation of `known` beyond its end `end` over [at, target] (or [target, at]) on the surfaces of this
    /// level ([`ContinuedEnd::data`]).
    ///
    /// # Preconditions
    /// As for [`ContinuedEnd::data`]; `known` lies on the surfaces with its curves.
    ///
    /// # Errors
    /// As for [`ContinuedEnd::new`] and [`ContinuedEnd::data`]: [`DomainLimit::EndOfData`] where the data of a surface
    /// of this level end before the target.
    fn data(
        &self,
        known: &CurveContinuation,
        end: usize,
        (at, target): (f64, f64),
    ) -> Result<CurveContinuation, DomainLimit> {
        let carrier = |k: usize| Carrier {
            surface: &self.surfaces[k],
            pcurve: known.pcurves[k].clone(),
        };
        let (a, b) = (carrier(0), carrier(1));
        let continued = self.ends[end]
            .get_or_build(|| ContinuedEnd::new(&known.curve, [&a, &b], end))
            .as_ref()
            .map_err(|&why| why)?;
        continued.data(end, (at, target))
    }
}

impl IntersectionContinuation {
    /// The continuation of `curve`, which lies on the surfaces of `carriers` with their curves.
    ///
    /// # Preconditions
    /// `curve` lies on both surfaces with the curves of the carriers at its parameter.
    pub fn new(curve: Curve, carriers: [(Surface, PCurve); 2]) -> IntersectionContinuation {
        let [(a, pa), (b, pb)] = carriers;
        IntersectionContinuation {
            known: CurveContinuation {
                curve,
                pcurves: [pa, pb],
            },
            first: ContinuationLevel::new([a, b]),
        }
    }
}

impl Continuation for IntersectionContinuation {
    fn beyond(
        &self,
        from: Option<&CurveContinuation>,
        end: usize,
        target: f64,
    ) -> Result<CurveContinuation, DomainLimit> {
        let domain = from
            .unwrap_or(&self.known)
            .curve
            .domain(f64::NEG_INFINITY, f64::INFINITY);
        let range = domain.range.expect("a curve that is continued has a domain");
        let at = if end == 0 { range.lo() } else { range.hi() };
        assert!(
            at.is_finite(),
            "a curve is continued beyond an end of its data, got the end {end} of a curve without one"
        );
        let carrier = |k: usize| Carrier {
            surface: &self.first.surfaces[k],
            pcurve: self.known.pcurves[k].clone(),
        };
        let (a, b) = (carrier(0), carrier(1));
        if from.is_none()
            && let Some(itself) = reaching(&self.known.curve, [&a, &b], (at, target))?
        {
            return Ok(itself);
        }
        // The lowest level whose branch reaches the target: a level falls short only where the data of a surface end.
        let mut level = &self.first;
        loop {
            match level.data(&self.known, end, (at, target)) {
                Err(DomainLimit::EndOfData) => match level.more() {
                    Some(next) => level = next,
                    None => return Err(DomainLimit::EndOfData),
                },
                answer => return answer,
            }
        }
    }

    /// The data of `own` joined with the piece traced beyond them ([`CurveContinuation::joined`]), after the piece is
    /// laid where the curves of `own` lie on the surfaces ([`CurveContinuation::laid_after`]): the alignment of a loop
    /// may have moved one by periods since the continuation was made.
    fn extended(&self, own: &CurveContinuation, end: usize, target: f64) -> Result<CurveContinuation, DomainLimit> {
        let beyond =
            self.beyond(None, end, target)?
                .laid_after(own, end, [&self.first.surfaces[0], &self.first.surfaces[1]]);
        own.followed_by(&beyond, end)
    }
}

/// The step of tracing from a node: the next node, or the end of the branch.
enum Step {
    /// The next node.
    Node(GuideNode),
    /// The last node, on the bound of the range of a surface, with its reason.
    Bound(GuideNode, DomainLimit),
    /// The step fell below the smallest: the critical point of the distance near the node, if found.
    Singular(Option<GuideNode>),
    /// The step fell below the smallest before a fold of a surface ([`SurfacePair::folds_at`]): the node is the last.
    Fold,
}

impl SurfacePair {
    /// The pair (a, b) with the side that enters by its signed distance.
    ///
    /// # Preconditions
    /// The surface of `implicit` has a signed distance ([`Surface::implicit`]).
    pub fn new(a: Surface, b: Surface, implicit: Option<Side>) -> SurfacePair {
        let pair = SurfacePair { a, b, implicit };
        if let Some(side) = implicit {
            assert!(
                pair.surface(side).implicit().is_some(),
                "the implicit side of an intersection has a signed distance, got {}",
                pair.surface(side)
            );
        }
        pair
    }

    /// The surface of `side`.
    pub fn surface(&self, side: Side) -> &Surface {
        match side {
            Side::A => &self.a,
            Side::B => &self.b,
        }
    }

    /// The bounds the surface of `side` puts on a Newton that starts at `uv` and converges near it
    /// ([`Surface::search_bounds`]).
    ///
    /// The bounds of the whole domain differ from these only at an end beyond the window, which binds no Newton that
    /// stays within it: a corrector or a foot that went that far from its start would find no correction of it, which
    /// its caller rejects by the distance it moved.
    fn bounds_near(&self, side: Side, uv: Vec2) -> Box2 {
        self.surface(side).search_bounds(uv)
    }

    /// `uv` on the surface of `side`, with the parameter that does not determine the point taken from `guide` where
    /// `uv` lies at a pole (within the parameter resolution of a bound with the reason [`DomainLimit::Pole`]): there
    /// the corrector returns any value, the curve in the parameter plane needs the limit along the branch.
    ///
    /// The poles are looked for in the domain over the window of a search about `uv` ([`Surface::search_window`]),
    /// which holds every bound within the parameter resolution of `uv` with its reason, as the whole domain does.
    fn off_pole(&self, side: Side, uv: Vec2, guide: Vec2) -> Vec2 {
        let s = self.surface(side);
        let domain = s.domain_around(s.search_window(uv));
        let r = domain.range;
        for s in SurfaceSide::ALL {
            if domain.limit(s) != Some(DomainLimit::Pole) {
                continue;
            }
            let axis = s.axis().index();
            let bound = match s {
                SurfaceSide::UMin | SurfaceSide::VMin => r.min.component(axis),
                SurfaceSide::UMax | SurfaceSide::VMax => r.max.component(axis),
            };
            if same_parameter(uv.component(axis), bound) {
                let free = s.axis().other().index();
                return uv.with_component(free, guide.component(free));
            }
        }
        uv
    }

    /// (u, v) of the foot of `q` on the surface of `side` near `near`: in closed form on an analytic surface (unrolled
    /// next to `near`), otherwise by Newton from `near` ([`Surface::foot`]) within the ends of the surface near it,
    /// to [`CORRECTOR_TARGET`] along the surface.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge.
    pub fn foot(&self, side: Side, q: Vec3, near: Vec2) -> Result<Vec2, SolveError> {
        let s = self.surface(side);
        if let Some(uv) = s.uv_of(q, near) {
            return Ok(uv);
        }
        s.foot(q, near, self.bounds_near(side, near), CORRECTOR_TARGET)
    }

    /// The corrector: pulls `near` onto both surfaces in the plane through `near` perpendicular to `tangent`, from
    /// the start values `uv_a` and `uv_b`.
    ///
    /// # Preconditions
    /// `tangent` is a unit vector.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`].
    ///
    /// # Cost
    /// Newton with two unknowns (reduced) or four, a few evaluations of both surfaces per step, no allocation.
    pub fn correct(&self, near: Vec3, tangent: Vec3, uv_a: Vec2, uv_b: Vec2) -> Result<GuidePoint, SolveError> {
        assert!(
            tangent.is_unit(),
            "the plane of the corrector has a unit normal, got {tangent:?}"
        );
        let start = GuidePoint {
            position: near,
            uv_a,
            uv_b,
        };
        self.correct_with(
            start,
            Condition::Plane {
                point: near,
                normal: tangent,
            },
        )
    }

    /// The corrector with another condition than the plane: a point on both surfaces that meets `condition`, from the
    /// start values of `start`. With reduction where the condition concerns no parameter of the implicit surface.
    ///
    /// # Preconditions
    /// The normal of a plane is a unit vector.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`].
    pub fn correct_with(&self, start: GuidePoint, condition: Condition) -> Result<GuidePoint, SolveError> {
        self.correct_in(
            start,
            condition,
            [Box2::unbounded(); 2],
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
        )
    }

    /// [`SurfacePair::correct_with`] with Newton held per side (a, b) in `within` as well: for a caller that rejects
    /// every point outside it, e.g. a start point on the rim of a piece of the parameters that must lie in the region
    /// of its search. The window bounds the steps of Newton, not only the result.
    ///
    /// # Preconditions
    /// `within` holds (u, v) of `start` on each side.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`] within `within`.
    ///
    /// # Cost
    /// As for [`SurfacePair::correct_with`].
    pub fn correct_with_within(
        &self,
        start: GuidePoint,
        condition: Condition,
        within: [Box2; 2],
    ) -> Result<GuidePoint, SolveError> {
        assert!(
            within[0].contains(start.uv_a) && within[1].contains(start.uv_b),
            "the start of a corrector lies in its windows, got {start:?} and {within:?}"
        );
        self.correct_in(start, condition, within, (NEWTON_MAX_STEPS, GN_MAX_SHRINKS))
    }

    /// The corrector of [`SurfacePair::correct_with`] with Newton held per side in `within` (unbounded for the plain
    /// corrector) and within the budget `budget` of Newton, (steps, shrinkings per step) ([`Newton::solve_within`]):
    /// the full one for the plain corrector, a small one for the march.
    ///
    /// # Preconditions
    /// As for [`SurfacePair::correct_with`] and [`Newton::solve_within`].
    ///
    /// # Errors
    /// As for [`SurfacePair::correct_with`], also where Newton has not converged within the budget.
    fn correct_in(
        &self,
        start: GuidePoint,
        condition: Condition,
        within: [Box2; 2],
        budget: (usize, usize),
    ) -> Result<GuidePoint, SolveError> {
        self.correct_held(start, condition, (within, None), budget)
    }

    /// [`SurfacePair::correct_in`] with Newton also held on a sheet of each surface where `sheet` gives one: the
    /// orientation S_u × S_v (a, b) of the sheet, which every iterate keeps ([`on_sheet`]); a step onto the other sheet
    /// of a fold is shrunk like one that does not improve ([`Newton::solve_held`]).
    ///
    /// The point lies in the turn of a periodic surface in which it lies nearest to the start
    /// ([`SurfacePair::unrolled`]): where the surfaces nearly touch, a step of Newton may run past a period, and the
    /// point it converges on is the same place a whole number of periods away. The nodes of a branch and the pieces
    /// between them take (u, v) as they are, so a point in another turn would bend the curve in the parameter plane
    /// by a period. The parameter the condition fixes keeps its value, and where `within` holds only the turn Newton
    /// found, the point stays in that one.
    ///
    /// # Preconditions
    /// The normal of a plane is a unit vector, the direction of a node ([`GuideNode::direction`]).
    fn correct_held(
        &self,
        start: GuidePoint,
        condition: Condition,
        (within, sheet): ([Box2; 2], Option<Sheets>),
        budget: (usize, usize),
    ) -> Result<GuidePoint, SolveError> {
        if let Condition::Plane { normal, .. } = condition {
            assert!(
                normal.is_unit(),
                "the plane of a corrector has a unit normal (the direction of a node), got {normal:?}"
            );
        }
        let found = match (self.implicit, condition) {
            (Some(implicit), Condition::Plane { .. }) => {
                self.reduced(implicit, start, condition, (within, sheet, budget))
            }
            (Some(implicit), Condition::Parameter { side, .. }) if side != implicit => {
                self.reduced(implicit, start, condition, (within, sheet, budget))
            }
            _ => self.full(start, condition, (within, sheet, budget)),
        }?;
        let near = match condition {
            Condition::Plane { .. } => start,
            Condition::Parameter { side, axis, value } => {
                start.with_uv(side, start.uv(side).with_component(axis.index(), value))
            }
        };
        let nearest = self.unrolled(found, &near);
        Ok([Side::A, Side::B].into_iter().fold(found, |point, side| {
            let uv = nearest.uv(side);
            if within[side.index()].contains(uv) {
                point.with_uv(side, uv)
            } else {
                point
            }
        }))
    }

    /// The corrector of [`SurfacePair::correct`] held on the sheets `sheet` (the orientations S_u × S_v of a and b
    /// where the point belongs, see [`SurfacePair::orientations`]; a surface without one is not held): a point of the
    /// intersection on those sheets, never one on the other sheet of a fold.
    ///
    /// # Preconditions
    /// As for [`SurfacePair::correct`].
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`] on the sheets; [`SolveError::Unheld`] where
    /// the start does not lie on them.
    ///
    /// # Cost
    /// As for [`SurfacePair::correct`], and a cross product per side and iterate from derivatives the corrector has.
    pub(crate) fn correct_on_sheets(
        &self,
        near: Vec3,
        tangent: Vec3,
        (uv_a, uv_b): (Vec2, Vec2),
        sheet: Sheets,
    ) -> Result<GuidePoint, SolveError> {
        let start = GuidePoint {
            position: near,
            uv_a,
            uv_b,
        };
        self.correct_held(
            start,
            Condition::Plane {
                point: near,
                normal: tangent,
            },
            ([Box2::unbounded(); 2], Some(sheet)),
            (NEWTON_MAX_STEPS, GN_MAX_SHRINKS),
        )
    }

    /// The orientations S_u × S_v of a and b at the point `p`, by which a sheet of each surface is told from the other
    /// sheet of a fold ([`on_sheet`]); empty for a surface without a normal there (at a pole), and for one whose type
    /// cannot fold ([`Surface::can_fold`]), which has one sheet: nothing to hold it to.
    ///
    /// # Cost
    /// The first derivatives of each surface that can fold; nothing for the others.
    pub(crate) fn orientations(&self, p: &GuidePoint) -> Sheets {
        let orientation = |s: &Surface, uv: Vec2| {
            if !s.can_fold() {
                return None;
            }
            let d = s.derivatives(uv.x, uv.y, 1);
            d.at(1, 0).cross(d.at(0, 1)).normalized()
        };
        [orientation(&self.a, p.uv_a), orientation(&self.b, p.uv_b)]
    }

    /// The target of the corrector from `start`, the place Newton starts from, held in its bounds: [`CORRECTOR_TARGET`]
    /// times the sine of the angle between the normals of both surfaces there, at least the rounding at the size of the
    /// coordinates ([`residual_rounding_at`]). A point within r of both surfaces lies up to r / sin θ off their
    /// intersection where they meet at the angle θ, so the scaled target makes the points as accurate along the branch
    /// as across it. The target is taken where Newton starts, after the one clamp of the start into its bounds. A start
    /// on a fold of a surface, where it has no normal, tells no angle: there the target is that rounding, which holds
    /// at every angle.
    ///
    /// # Preconditions
    /// `start` lies where both surfaces are evaluated.
    fn target(&self, start: GuidePoint) -> f64 {
        let normals = (
            self.a.normal_off_folds(start.uv_a.x, start.uv_a.y),
            self.b.normal_off_folds(start.uv_b.x, start.uv_b.y),
        );
        let sine = match normals {
            (Some(na), Some(nb)) => smaller_exact(
                na.cross(nb).length(),
                1.0,
                "a sine, at most 1 but for rounding, which the bound removes; a tie changes nothing",
            ),
            (None, _) | (_, None) => 0.0,
        };
        let rounding = residual_rounding_at(start.position.max_norm());
        larger_exact(
            CORRECTOR_TARGET * sine,
            rounding,
            "a target and the rounding below which no residual falls, the larger of which is reachable; a tie changes \
             nothing",
        )
    }

    /// The corrector with four unknowns (u_a, v_a, u_b, v_b): a(u_a, v_a) − b(u_b, v_b) = 0 and the condition, held
    /// per side in `within` and within the budget `budget` of Newton. The point is that on a.
    fn full(
        &self,
        start: GuidePoint,
        condition: Condition,
        (within, sheet, budget): ([Box2; 2], Option<Sheets>, (usize, usize)),
    ) -> Result<GuidePoint, SolveError> {
        let (x0, bounds) = newton_start(
            &start,
            [
                self.bounds_near(Side::A, start.uv_a).intersection(&within[0]),
                self.bounds_near(Side::B, start.uv_b).intersection(&within[1]),
            ],
        );
        let target = self.target(GuidePoint {
            position: start.position,
            uv_a: Vec2::new(x0[0], x0[1]),
            uv_b: Vec2::new(x0[2], x0[3]),
        });
        let x = Newton::solve_held(
            |x: &[f64; 4]| {
                let da = self.a.derivatives(x[0], x[1], 1);
                let db = self.b.derivatives(x[2], x[3], 1);
                let d = da.at(0, 0) - db.at(0, 0);
                let (au, av, bu, bv) = (da.at(1, 0), da.at(0, 1), db.at(1, 0), db.at(0, 1));
                let mut value = [d.x, d.y, d.z, 0.0];
                let mut jacobian = [[0.0; 4]; 4];
                for (k, row) in jacobian.iter_mut().take(3).enumerate() {
                    *row = [au.component(k), av.component(k), -bu.component(k), -bv.component(k)];
                }
                match condition {
                    Condition::Plane { point, normal } => {
                        value[3] = (da.at(0, 0) - point).dot(normal);
                        jacobian[3] = [au.dot(normal), av.dot(normal), 0.0, 0.0];
                    }
                    Condition::Parameter { side, axis, value: v } => {
                        let i = parameter_index(side, axis);
                        value[3] = x[i] - v;
                        jacobian[3][i] = 1.0;
                    }
                }
                let held = sheet.is_none_or(|[na, nb]| {
                    na.is_none_or(|n| on_sheet(au.cross(av), n)) && nb.is_none_or(|n| on_sheet(bu.cross(bv), n))
                });
                (value, jacobian, held)
            },
            x0,
            bounds,
            target,
            budget,
        )?;
        Ok(GuidePoint {
            position: self.a.eval(x[0], x[1]),
            uv_a: Vec2::new(x[0], x[1]),
            uv_b: Vec2::new(x[2], x[3]),
        })
    }

    /// The corrector with two unknowns, (u, v) on the parametric surface s: f(s(u, v)) = 0 with f the signed
    /// distance of the implicit surface, and the condition, held in the window of s in `within` and within the budget
    /// `budget` of Newton. The point is that on
    /// s; (u, v) on the implicit surface its inverse, unrolled to the start.
    fn reduced(
        &self,
        implicit: Side,
        start: GuidePoint,
        condition: Condition,
        (within, sheet, budget): ([Box2; 2], Option<Sheets>, (usize, usize)),
    ) -> Result<GuidePoint, SolveError> {
        let distance = self
            .surface(implicit)
            .implicit()
            .expect("the implicit side has a signed distance");
        let side = implicit.other();
        let s = self.surface(side);
        let uv = start.uv(side);
        let r = self.bounds_near(side, uv).intersection(&within[side.index()]);
        let (lower, upper) = ([r.min.x, r.min.y], [r.max.x, r.max.y]);
        let x0 = [
            clamp_exact(
                uv.x,
                lower[0],
                upper[0],
                "a start value clamped into the bounds of Newton, whose ends are the bounds",
            ),
            clamp_exact(
                uv.y,
                lower[1],
                upper[1],
                "a start value clamped into the bounds of Newton, whose ends are the bounds",
            ),
        ];
        // The implicit surface is analytic and evaluated everywhere: only the parametric one is held.
        let target = self.target(start.with_uv(side, Vec2::new(x0[0], x0[1])));
        let x = Newton::solve_held(
            |x: &[f64; 2]| {
                let d = s.derivatives(x[0], x[1], 1);
                let p = d.at(0, 0);
                let (su, sv) = (d.at(1, 0), d.at(0, 1));
                let (f, gradient) = distance.signed_distance(p);
                let (g, row) = match condition {
                    Condition::Plane { point, normal } => ((p - point).dot(normal), [su.dot(normal), sv.dot(normal)]),
                    Condition::Parameter { axis, value, .. } => {
                        let mut row = [0.0; 2];
                        row[axis.index()] = 1.0;
                        (x[axis.index()] - value, row)
                    }
                };
                // The surface with a signed distance has no fold: its sheet is the parametric one's alone.
                let held = sheet.is_none_or(|n| n[side.index()].is_none_or(|n| on_sheet(su.cross(sv), n)));
                ([f, g], [[gradient.dot(su), gradient.dot(sv)], row], held)
            },
            x0,
            (lower, upper),
            target,
            budget,
        )?;
        let position = s.eval(x[0], x[1]);
        let point = GuidePoint {
            position,
            uv_a: start.uv_a,
            uv_b: start.uv_b,
        };
        Ok(point
            .with_uv(side, Vec2::new(x[0], x[1]))
            .with_uv(implicit, distance.uv_of(position, start.uv(implicit))))
    }

    /// The critical point of the distance of both surfaces near `start`: Newton on the gradient of ½ · |a(u_a, v_a) −
    /// b(u_b, v_b)|², four unknowns. The point is the middle of the nearest points of both surfaces. Where the
    /// surfaces touch or cross it is a point of both; elsewhere where they come closest (or farthest).
    ///
    /// Where the surfaces touch, their distance grows with the square of the way from the point and its gradient with
    /// the cube, so Newton reaches [`CORRECTOR_TARGET`] about its cube root (10⁻³ mm) away along the surfaces, where
    /// they lie about its two-thirds power (10⁻⁶ mm) apart: below the linear resolution, which is what the decisions
    /// about singular points ask, but the place along them is that coarse.
    ///
    /// Newton is bounded where the surfaces end within `within`, per side (a, b) the window of the parameters where the
    /// point is looked for ([`Domain::bounds`], [`Surface::domain_around`]): the region of a search for singular
    /// points, the window of a search about the last node at the end of a branch.
    ///
    /// # Preconditions
    /// `within` holds (u, v) of `start` on each side.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`].
    ///
    /// # Cost
    /// Newton with four unknowns, both surfaces with their second derivatives per step, no allocation; the domains of
    /// both surfaces over `within`.
    pub fn critical_point(&self, start: GuidePoint, within: [Box2; 2]) -> Result<GuidePoint, SolveError> {
        assert!(
            within[0].contains(start.uv_a) && within[1].contains(start.uv_b),
            "the start of a critical point lies in its windows, got {start:?} and {within:?}"
        );
        let (x0, (lower, upper)) = newton_start(
            &start,
            [self.a.bounds_within(within[0]), self.b.bounds_within(within[1])],
        );
        let x = Newton::solve(
            |x: &[f64; 4]| {
                let da = self.a.derivatives(x[0], x[1], 2);
                let db = self.b.derivatives(x[2], x[3], 2);
                let d = da.at(0, 0) - db.at(0, 0);
                let (au, av, bu, bv) = (da.at(1, 0), da.at(0, 1), db.at(1, 0), db.at(0, 1));
                let (auu, auv, avv) = (da.at(2, 0), da.at(1, 1), da.at(0, 2));
                let (buu, buv, bvv) = (db.at(2, 0), db.at(1, 1), db.at(0, 2));
                let value = [d.dot(au), d.dot(av), -d.dot(bu), -d.dot(bv)];
                let jacobian = [
                    [
                        au.dot(au) + d.dot(auu),
                        au.dot(av) + d.dot(auv),
                        -bu.dot(au),
                        -bv.dot(au),
                    ],
                    [
                        av.dot(au) + d.dot(auv),
                        av.dot(av) + d.dot(avv),
                        -bu.dot(av),
                        -bv.dot(av),
                    ],
                    [
                        -au.dot(bu),
                        -av.dot(bu),
                        bu.dot(bu) - d.dot(buu),
                        bu.dot(bv) - d.dot(buv),
                    ],
                    [
                        -au.dot(bv),
                        -av.dot(bv),
                        bv.dot(bu) - d.dot(buv),
                        bv.dot(bv) - d.dot(bvv),
                    ],
                ];
                (value, jacobian)
            },
            x0,
            lower,
            upper,
            CORRECTOR_TARGET,
        )?;
        let (pa, pb) = (self.a.eval(x[0], x[1]), self.b.eval(x[2], x[3]));
        Ok(GuidePoint {
            position: (pa + pb) * 0.5,
            uv_a: Vec2::new(x[0], x[1]),
            uv_b: Vec2::new(x[2], x[3]),
        })
    }

    /// True if the surfaces cut across at `p` but one of them does not resolve the rate of their common tangent: `p`
    /// lies on a fold of that surface, as on the continuation of a blend surface, where no node exists
    /// ([`SurfaceDerivatives::resolved_parameters_of`]) although the surfaces do not touch. Only a surface whose type
    /// can fold ([`Surface::can_fold`]) has a fold: a pair of two others has none, and is answered without evaluating.
    ///
    /// # Cost
    /// Nothing for a pair of surfaces that cannot fold; otherwise both surfaces with their first derivatives.
    pub fn folds_at(&self, p: GuidePoint) -> bool {
        let (fold_a, fold_b) = (self.a.can_fold(), self.b.can_fold());
        if !fold_a && !fold_b {
            return false;
        }
        let da = self.a.derivatives(p.uv_a.x, p.uv_a.y, 1);
        let db = self.b.derivatives(p.uv_b.x, p.uv_b.y, 1);
        let (Some(na), Some(nb)) = (da.normal(), db.normal()) else {
            return false;
        };
        let cross = na.cross(nb);
        match classify(cross.length(), ANGULAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => false,
            Comparison::Greater => cross.normalized().is_some_and(|tangent| {
                (fold_a && da.resolved_parameters_of(tangent).is_none())
                    || (fold_b && db.resolved_parameters_of(tangent).is_none())
            }),
        }
    }

    /// The node at the point `p` of both surfaces with the parameter t: tangent, curvature vector and the rates of
    /// (u, v), see the module. Empty where the surfaces do not cut across: their normals are parallel within the
    /// angular resolution, or a surface has no normal there or does not resolve the rate of the tangent
    /// ([`SurfaceDerivatives::resolved_parameters_of`]). Empty also where the 2-jet is not determined, at a point
    /// where the surfaces touch (a crossing of two branches) although their normals are not parallel within the
    /// angular resolution: the rounding of the normals ([`NORMAL_ROUNDING`]) turns the tangent by that over sin θ, the
    /// normal curvatures change with it ([`SurfaceDerivatives::normal_curvature_change`]), and the curvature of the
    /// branch, which divides them by sin²θ, by up to √((1 + |c|) / sin²θ) times as much (c = n_a · n_b). Where that
    /// error turns a step from the node ([`SurfacePair::step_width`]) by more than [`MARCH_MAX_ANGLE`] allows beyond
    /// [`MARCH_TARGET_ANGLE`], the jet is the choice of the rounding and the point is a singular one of the branch,
    /// where tracing ends as at every singular point.
    ///
    /// # Cost
    /// Both surfaces with their second derivatives, the principal curvatures of both and the bounds of their spans.
    pub fn node(&self, p: GuidePoint, t: f64) -> Option<GuideNode> {
        let da = self.a.derivatives(p.uv_a.x, p.uv_a.y, 2);
        let db = self.b.derivatives(p.uv_b.x, p.uv_b.y, 2);
        let (na, nb) = (da.normal()?, db.normal()?);
        let (fa, fb) = (da.fundamental_forms()?, db.fundamental_forms()?);
        let cross = na.cross(nb);
        // The sine of the angle between the unit normals against the angular resolution: within it they are parallel
        // and the surfaces do not cut across; a length is not negative.
        match classify(cross.length(), ANGULAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        let tangent = cross.normalized()?;
        let (rate_a, rate_b) = (da.resolved_parameters_of(tangent)?, db.resolved_parameters_of(tangent)?);
        let (ka, kb) = (fa.normal_curvature(rate_a), fb.normal_curvature(rate_b));
        let c = na.dot(nb);
        // sin² θ = 1 − c², taken from the cross product: 1 − c² cancels to nothing where the normals are within about
        // 10⁻⁸ of parallel (c rounds to 1), and the curvature would be infinite or not a number.
        let det = cross.dot(cross);
        let (alpha, beta) = ((ka - c * kb) / det, (kb - c * ka) / det);
        let curvature = na * alpha + nb * beta;
        let node = GuideNode {
            t,
            position: p.position,
            tangent,
            curvature,
            uv_a: p.uv_a,
            uv_b: p.uv_b,
            rate_a,
            rate_b,
            accel_a: da.acceleration_of(rate_a, curvature)?,
            accel_b: db.acceleration_of(rate_b, curvature)?,
        };
        // The turn of the tangent by the rounding of the normals, and what it does to the curvature of the branch:
        // 1 − |c| = sin²θ / (1 + |c|), taken so for the same reason as sin²θ above.
        let tilt = NORMAL_ROUNDING / sqrt(det);
        let (change_a, change_b) = (
            da.normal_curvature_change(tangent, tilt)?,
            db.normal_curvature_change(tangent, tilt)?,
        );
        let error = sqrt(change_a * change_a + change_b * change_b) * sqrt((1.0 + c.abs()) / det);
        // An estimate of the rounding against the margin of the march: a bound, as every turn of a step is.
        let determined = compare_exact(
            error * self.step_width(&node),
            MARCH_MAX_ANGLE - MARCH_TARGET_ANGLE,
            "the turn of a step by the rounding of its jet against the margin of the march, a bound",
        ) != Ordering::Greater;
        determined.then_some(node)
    }

    /// The widths of the spans of the surface of `side` at `node` as the march sees them, in each direction of its
    /// parameter plane: the span of the surface ([`SurfaceEval::span_widths`]), but at least the change of that
    /// parameter over [`MARCH_STEPS_PER_SPAN`] steps of the smallest width ([`MARCH_MIN_STEP`]) at the rate of the
    /// node. A span narrower than that lies below the minimum size along the branch and holds no shape the march has
    /// to resolve: a fit refined towards a place, e.g. that of a blend towards the end of its edge, asks for no step
    /// narrower than the smallest one ([`SurfacePair::step_width`]) and narrows no window of a jump
    /// ([`SurfacePair::on_sheet`]). Unbounded where the spans are.
    ///
    /// # Cost
    /// The span widths of the surface at the node.
    fn spans_seen(&self, node: &GuideNode, side: Side) -> Vec2 {
        let uv = node.point().uv(side);
        let widths = self.surface(side).span_widths(uv.x, uv.y);
        let rate = node.rate(side);
        let least = |axis: usize| MARCH_STEPS_PER_SPAN * MARCH_MIN_STEP * rate.component(axis).abs();
        Vec2::new(
            larger_exact(
                widths.x,
                least(0),
                "a span against the change of the smallest steps across it, the wider of which the march sees",
            ),
            larger_exact(
                widths.y,
                least(1),
                "a span against the change of the smallest steps across it, the wider of which the march sees",
            ),
        )
    }

    /// The width of the next step from `node`: [`MARCH_TARGET_ANGLE`] / |κ|, at most so large that (u, v) of each
    /// surface changes in each direction by at most 1 / [`MARCH_STEPS_PER_SPAN`] of its span as the march sees it
    /// ([`SurfacePair::spans_seen`]), so never by the spans below [`MARCH_MIN_STEP`], and at most [`MARCH_MAX_STEP`].
    fn step_width(&self, node: &GuideNode) -> f64 {
        let kappa = node.curvature.length();
        // A step width is no measurement but a bound of the march: only a curvature or a rate of exactly zero has no
        // width to divide into, and the smallest of the widths bounds the step, a tie changing nothing.
        let mut h = match compare_exact(kappa, 0.0, "a length, not negative, whose zero alone bounds no width") {
            Ordering::Greater => MARCH_TARGET_ANGLE / kappa,
            Ordering::Less | Ordering::Equal => MARCH_MAX_STEP,
        };
        h = smaller_exact(h, MARCH_MAX_STEP, "widths of a step, the smallest of which bounds it");
        for side in [Side::A, Side::B] {
            let widths = self.spans_seen(node, side);
            let rate = node.rate(side);
            for axis in 0..2 {
                let r = rate.component(axis).abs();
                if compare_exact(r, 0.0, "a magnitude, not negative, whose zero alone bounds no width")
                    == Ordering::Greater
                {
                    h = smaller_exact(
                        h,
                        widths.component(axis) / (MARCH_STEPS_PER_SPAN * r),
                        "widths of a step, the smallest of which bounds it",
                    );
                }
            }
        }
        h
    }

    /// The start of the corrector at `p` for a step from `node`: (u, v) on each surface moved by the parameters of
    /// the displacement (least squares, see [`crate::SurfaceDerivatives::parameters_of`]).
    fn predict(&self, node: &GuideNode, p: Vec3) -> GuidePoint {
        let shift = p - node.position;
        let mut start = GuidePoint {
            position: p,
            uv_a: node.uv_a,
            uv_b: node.uv_b,
        };
        for side in [Side::A, Side::B] {
            let uv = start.uv(side);
            let d = self.surface(side).derivatives(uv.x, uv.y, 1);
            let moved = uv
                + d.parameters_of(shift)
                    .unwrap_or(node.rate(side) * shift.dot(node.direction()));
            start = start.with_uv(side, moved);
        }
        start
    }

    /// A pole of either surface ([`SurfaceEval::poles`]) that the step of the width `h` from `node` along `direction`
    /// reaches and that lies on the other surface: as a point of both surfaces, with the side and the parameter that is
    /// at its bound there (the one across the line of the pole, as [`GuideNode::at_pole`] takes it). The pole is
    /// reached where its point lies ahead of the node within the reach of the step ([`step_reach`]) and within
    /// [`MARCH_TARGET_ANGLE`] times its distance of the prediction there, the bound the corrector of every step keeps;
    /// it is looked at only where the parameter across its line moves within [`POLE_STEP_REACH`] times the change of
    /// the parameter over the step (by the rate and the acceleration of the node), and none is evaluated elsewhere.
    /// The pole itself ends the step, not the corrector, whose Jacobian is singular on the pole.
    ///
    /// # Cost
    /// Per pole of the surfaces O(1); where the step may reach one, an evaluation of its point, a foot on the other
    /// surface and its evaluation.
    fn pole_ahead(&self, node: &GuideNode, direction: Vec3, h: f64) -> Option<(GuidePoint, Side, ParameterAxis)> {
        for side in [Side::A, Side::B] {
            let surface = self.surface(side);
            let (uv, rate, accel) = (node.point().uv(side), node.rate(side), node.accel(side));
            for pole in surface.poles() {
                let k = pole.across();
                let change = rate.component(k).abs() * h + accel.component(k).abs() * (h * h / 2.0);
                if compare_exact(
                    (pole.at - uv.component(k)).abs(),
                    POLE_STEP_REACH * change,
                    "the way of a parameter to a pole against its change over a step, a filter of the march",
                ) == Ordering::Greater
                {
                    continue;
                }
                let on_line = uv.with_component(k, pole.at);
                let point = surface.eval(on_line.x, on_line.y);
                let offset = point - node.position;
                let d = offset.length();
                let ahead = classify(offset.dot(direction), LINEAR_RESOLUTION) == Comparison::Greater
                    && compare_exact(
                        d,
                        step_reach(h),
                        "a distance against the reach of a step, a bound of the march",
                    ) != Ordering::Greater;
                if !ahead {
                    continue;
                }
                let predicted = node.position + direction * d + node.curvature * (d * d / 2.0);
                if compare_exact(
                    point.dist(predicted),
                    d * MARCH_TARGET_ANGLE,
                    "a distance against the bound of the march for a jump, with its margin",
                ) == Ordering::Greater
                {
                    continue;
                }
                let at = node.point().with_uv(side, on_line);
                if let Some(q) = self.pole_on_other(at, side) {
                    return Some((q, side, pole.axis.other()));
                }
            }
        }
        None
    }

    /// The pole of the surface of `side` at the parameters of `at` on it as a point of both surfaces, where it lies on
    /// the other surface within [`CORRECTOR_TARGET`] (its foot there from the parameters of `at` on it,
    /// [`Self::foot`]); empty otherwise: the pole is one point in space, named by every value of the parameter along
    /// it, and the branch runs through it if the other surface does.
    ///
    /// # Cost
    /// An evaluation of the surface, a foot on the other one and its evaluation.
    fn pole_on_other(&self, at: GuidePoint, side: Side) -> Option<GuidePoint> {
        let uv = at.uv(side);
        let pole = self.surface(side).eval(uv.x, uv.y);
        let other = side.other();
        let foot = self.foot(other, pole, at.uv(other)).ok()?;
        let on = self.surface(other).eval(foot.x, foot.y);
        // A residual against the target of the corrector, as for every point of both surfaces.
        match classify(on.dist(pole), CORRECTOR_TARGET) {
            Comparison::Less | Comparison::Within => Some(GuidePoint {
                position: pole,
                ..at.with_uv(other, foot)
            }),
            Comparison::Greater => None,
        }
    }

    /// The first bound of the range of a parametric surface that the prediction `start` of a step from `node` lies
    /// beyond: (side, axis, bound, its reason). The implicit surface has no parameters of its own while tracing.
    ///
    /// Asked of the domain over the box of (u, v) of the node and of the prediction, where the step would cross a
    /// bound, not of the whole domain. The node lies in the range, so a bound the prediction lies beyond lies in the
    /// box, with the value and the reason it has in the whole domain (see [`Surface::domain_around`]); a bound beyond
    /// the box is one the prediction does not reach. So the decision is that of the whole domain, without the fits of
    /// a blend surface up to the extent of the model.
    fn crossed_bound(&self, node: &GuideNode, start: &GuidePoint) -> Option<(Side, ParameterAxis, f64, DomainLimit)> {
        for side in [Side::A, Side::B] {
            if self.implicit == Some(side) {
                continue;
            }
            let uv = start.uv(side);
            let domain = self
                .surface(side)
                .domain_around(Box2::from_points([node.point().uv(side), uv]));
            let r = domain.bounds();
            // A prediction within the parameter resolution of a bound has reached it: the end of the range is the
            // end, and the step ends on it with its reason.
            let below = |t: f64, bound: f64| match compare_parameters(t, bound) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            let above = |t: f64, bound: f64| match compare_parameters(t, bound) {
                Comparison::Greater | Comparison::Within => true,
                Comparison::Less => false,
            };
            let sides = [
                (below(uv.x, r.min.x), r.min.x, SurfaceSide::UMin),
                (above(uv.x, r.max.x), r.max.x, SurfaceSide::UMax),
                (below(uv.y, r.min.y), r.min.y, SurfaceSide::VMin),
                (above(uv.y, r.max.y), r.max.y, SurfaceSide::VMax),
            ];
            if let Some(&(_, bound, s)) = sides.iter().find(|x| x.0) {
                let limit = domain
                    .limit(s)
                    .expect("a finite bound of the range of a surface has a reason");
                return Some((side, s.axis(), bound, limit));
            }
        }
        None
    }

    /// One step of tracing from `node` in the direction `sign`, starting with the width `h0`, see the module.
    fn step(&self, node: &GuideNode, sign: f64, h0: f64) -> Step {
        pm_trace::Trace::count(pm_trace::Counter::MarchingSteps, 1);
        let direction = node.direction() * sign;
        let mut h = h0;
        let mut folded = false;
        // The bounds of a step (its smallest width, how far the corrector may move its end, how far its tangent may
        // turn) are bounds of the march with a margin, not measurements at their edge: the bound is the decision,
        // and a value at it is accepted.
        while compare_exact(
            h,
            MARCH_MIN_STEP,
            "a width halved from the start against the bound of the march",
        ) != Ordering::Less
        {
            if let Some((q, side, axis)) = self.pole_ahead(node, direction, h) {
                // The step reaches a pole that lies on the other surface: the last node of the branch is the pole.
                // Where the parameters there have no rates (no normal from the first derivatives), or the tangent
                // there turns from the node before by more than a step may, with the curvature of the node before it,
                // and the tangent and the arc length to the pole along the circle of that curvature. At a pole where
                // the surfaces touch, n_a × n_b says nothing of the branch that arrives: a node with it turned by 134°
                // from one 1.3 · 10⁻⁴ before it (a round that runs out in a pole on the cylinder beside it), and the
                // piece between them was a hook.
                let continues = |n: &GuideNode| {
                    compare_exact(
                        n.direction().angle(node.direction()),
                        MARCH_MAX_ANGLE,
                        "a turn against the bound of the march, with its margin",
                    ) != Ordering::Greater
                };
                let n = match self.node(q, node.t).filter(continues) {
                    Some(n) => GuideNode {
                        t: node.t + sign * step_length(node, n.position, n.direction()),
                        ..n
                    },
                    None => {
                        let arc = arc_of_chord(q.position.dist(node.position), node.curvature.length());
                        GuideNode {
                            t: node.t + sign * arc,
                            position: q.position,
                            tangent: (node.direction() + node.curvature * (sign * arc))
                                .normalized()
                                .unwrap_or(node.direction()),
                            uv_a: q.uv_a,
                            uv_b: q.uv_b,
                            ..*node
                        }
                    }
                };
                return Step::Bound(n.at_pole(node, side, axis), DomainLimit::Pole);
            }
            let p = node.position + direction * h + node.curvature * (h * h / 2.0);
            let start = self.predict(node, p);
            let next = match self.crossed_bound(node, &start) {
                // A step onto a pole is the one found above; the corrector on the line of the pole is singular there
                // (every value along it names the same point), and the step is halved like one it refuses.
                Some((.., DomainLimit::Pole)) => None,
                Some((side, axis, value, limit)) => {
                    let clamped = start.with_uv(side, start.uv(side).with_component(axis.index(), value));
                    let condition = Condition::Parameter { side, axis, value };
                    self.correct_in(
                        clamped,
                        condition,
                        [Box2::unbounded(); 2],
                        (MARCH_CORRECTOR_STEPS, MARCH_CORRECTOR_SHRINKS),
                    )
                    .ok()
                    .and_then(|q| {
                        // Not behind the node by more than the linear resolution. Within it the node lies at the
                        // bound, and the step onto the bound, shorter than the resolution, ends the branch there.
                        let ahead = match classify((q.position - node.position).dot(direction), LINEAR_RESOLUTION) {
                            Comparison::Greater | Comparison::Within => true,
                            Comparison::Less => false,
                        };
                        let near = compare_exact(
                            q.position.dist(node.position),
                            step_reach(h),
                            "a distance against the bound of the march for a jump, with its margin",
                        ) != Ordering::Greater;
                        (ahead && near).then_some((q, Some((limit, side, axis))))
                    })
                }
                None => self
                    .correct_in(
                        start,
                        Condition::Plane {
                            point: p,
                            normal: direction,
                        },
                        [Box2::unbounded(); 2],
                        (MARCH_CORRECTOR_STEPS, MARCH_CORRECTOR_SHRINKS),
                    )
                    .ok()
                    .filter(|q| {
                        compare_exact(
                            q.position.dist(p),
                            h * MARCH_TARGET_ANGLE,
                            "a distance against the bound of the march for a jump, with its margin",
                        ) != Ordering::Greater
                    })
                    .and_then(|q| self.on_sheet(node, q))
                    .map(|q| (q, None)),
            };
            let at = next.map(|(q, limit)| (q, limit, self.node(q, node.t)));
            folded = matches!(at, Some((q, _, None)) if self.folds_at(q));
            if let Some((_, limit, Some(n))) = at
                && compare_exact(
                    n.direction().angle(node.direction()),
                    MARCH_MAX_ANGLE,
                    "a turn against the bound of the march, with its margin",
                ) != Ordering::Greater
            {
                let n = GuideNode {
                    t: node.t + sign * step_length(node, n.position, n.direction()),
                    ..n
                };
                return match limit {
                    Some((limit, ..)) => Step::Bound(n, limit),
                    None => Step::Node(n),
                };
            }
            h /= 2.0;
        }
        if folded {
            return Step::Fold;
        }
        Step::Singular(self.singular_end(node, sign, h0))
    }

    /// The end `to` of a step from `node` as the guide goes on with it: unrolled to `node` on the periodic surfaces
    /// ([`Self::unrolled`]), where the step keeps to the sheet of each surface, (u, v) moved by at most
    /// [`MARCH_JUMP_SPANS`] spans as the march sees them ([`SurfacePair::spans_seen`]); empty where it does not. The
    /// curves of the guide in the parameter planes so run on from node to node, as the step was judged, whatever period
    /// the corrector returned: near a pole, where u turns fast, the prediction and with it the corrector may lie a
    /// period away from the node.
    ///
    /// A step onto the bound of a surface is not asked: it is bounded by its reach ([`step_reach`]), and at a pole,
    /// where the parameter along the pole is free, a move in the parameters says nothing about the sheet. The step
    /// that returns a guide to its seed is asked as well as its nearness in space: a surface whose range reaches past
    /// a period of what it follows without being periodic covers the same points at parameters a period apart.
    ///
    /// # Cost
    /// The span widths of each surface at `node`.
    fn on_sheet(&self, node: &GuideNode, to: GuidePoint) -> Option<GuidePoint> {
        let to = self.unrolled(to, &node.point());
        [Side::A, Side::B]
            .into_iter()
            .all(|side| {
                let uv = node.point().uv(side);
                Box2::around(uv, self.spans_seen(node, side) * MARCH_JUMP_SPANS).contains(to.uv(side))
            })
            .then_some(to)
    }

    /// The last node where tracing ran into a singular point: the critical point of the distance near `node`, ahead
    /// of it within the width `h0` of the failed step and at least [`MARCH_MIN_STEP`] away, with the tangent and the
    /// curvature of `node`. Empty otherwise: `node` is the last.
    fn singular_end(&self, node: &GuideNode, sign: f64, h0: f64) -> Option<GuideNode> {
        let within = [Side::A, Side::B].map(|side| self.surface(side).search_window(node.point().uv(side)));
        let c = self.critical_point(node.point(), within).ok()?;
        let d = c.position.dist(node.position);
        // Ahead of the node by more than the linear resolution; within it the point lies beside the node, no end ahead.
        let ahead = match classify(
            (c.position - node.position).dot(node.direction()) * sign,
            LINEAR_RESOLUTION,
        ) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        // The smallest step and the width of the failed step bound the search, bounds of the march: a point at them
        // counts.
        let within_step = compare_exact(d, MARCH_MIN_STEP, "a distance against the bound of the march")
            != Ordering::Less
            && compare_exact(
                d,
                h0,
                "a distance against the width of the failed step, a bound of the march",
            ) != Ordering::Greater;
        (ahead && within_step).then_some(GuideNode {
            t: node.t + sign * d,
            position: c.position,
            uv_a: c.uv_a,
            uv_b: c.uv_b,
            ..*node
        })
    }

    /// `point` with (u, v) on each periodic surface unrolled to lie nearest to `near` ([`SurfaceEval::unrolled`]).
    fn unrolled(&self, point: GuidePoint, near: &GuidePoint) -> GuidePoint {
        let mut out = point;
        for side in [Side::A, Side::B] {
            let uv = self.surface(side).unrolled(point.uv(side), near.uv(side));
            out = out.with_uv(side, uv);
        }
        out
    }
}

/// How far from its start a step of tracing of width `h` may end, in mm: h · (1 + [`MARCH_TARGET_ANGLE`]). The step
/// ends in the plane at h along the tangent, and the corrector moves its end by at most h · [`MARCH_TARGET_ANGLE`]
/// from the predictor; an end further away is a jump to another branch. Asked of a step onto a bound, which ends off
/// that plane, and of the return to the seed.
fn step_reach(h: f64) -> f64 {
    h * (1.0 + MARCH_TARGET_ANGLE)
}

/// The length of the arc of a circle of the curvature `kappa` over the chord `chord`: 2/κ · asin(κ · c / 2), the
/// chord itself for κ = 0. For a step onto a pole, where the end has no tangent of its own to measure the turn by.
///
/// # Preconditions
/// `chord` ≥ 0; κ · c ≤ 2 (the chord is no longer than the diameter), as a step of the march keeps it.
fn arc_of_chord(chord: f64, kappa: f64) -> f64 {
    match compare_exact(
        kappa,
        0.0,
        "a length, not negative, whose zero alone leaves the chord as the arc",
    ) {
        Ordering::Greater => {
            let half = smaller_exact(
                kappa * chord / 2.0,
                1.0,
                "a sine of a half angle, at most 1 by the precondition",
            );
            2.0 / kappa * asin(half)
        }
        Ordering::Less | Ordering::Equal => chord,
    }
}

/// The length of a step of the guide from `from` to the point `to` with the direction `tangent` there: the arc of a
/// circle that turns from the direction of `from` to the other, chord · (θ/2) / sin(θ/2) for the turn θ. With it the
/// guide runs at the speed 1 up to terms of the order θ⁴.
fn step_length(from: &GuideNode, to: Vec3, tangent: Vec3) -> f64 {
    let chord = to.dist(from.position);
    let half = from.direction().angle(tangent) / 2.0;
    match compare_exact(
        half,
        0.0,
        "an angle, not negative, whose zero alone makes the ratio 0/0",
    ) {
        Ordering::Equal | Ordering::Less => chord,
        Ordering::Greater => chord * half / sin(half),
    }
}

/// The index of a parameter among the four unknowns (u_a, v_a, u_b, v_b).
fn parameter_index(side: Side, axis: ParameterAxis) -> usize {
    2 * side.index() + axis.index()
}

/// The start of Newton with the four unknowns (u_a, v_a, u_b, v_b) at the parameters of `start`, held in the rectangles
/// `bounds` (on a, on b), and those bounds as Newton takes them, the lower ones and the upper ones.
///
/// # Preconditions
/// Neither rectangle is empty.
#[inline]
fn newton_start(start: &GuidePoint, [ra, rb]: [Box2; 2]) -> ([f64; 4], ([f64; 4], [f64; 4])) {
    let lower = [ra.min.x, ra.min.y, rb.min.x, rb.min.y];
    let upper = [ra.max.x, ra.max.y, rb.max.x, rb.max.y];
    let given = [start.uv_a.x, start.uv_a.y, start.uv_b.x, start.uv_b.y];
    let x0 = std::array::from_fn(|i| {
        clamp_exact(
            given[i],
            lower[i],
            upper[i],
            "a start value clamped into the bounds of Newton, whose ends are the bounds",
        )
    });
    (x0, (lower, upper))
}

/// A chunk of the guide: the nodes of up to `steps` steps, at most [`GUIDE_CHUNK_STEPS`].
///
/// Invariant: at least one node; the first is the last of the predecessor (or the seed); t grows ahead and falls behind
/// strictly from node to node; `steps` + 1 nodes unless it is the last chunk or its last node lies in the zone of a
/// fixed end ([`TracedBranch::in_fixed_zone`]), where it has more; with `limit` or `closes` it is the last chunk;
/// `closes` with a limit only on an open branch, and then with [`DomainLimit::Loop`]. Established by the tracing of
/// [`TracedBranch`].
///
/// Whether the guide came back to its seed is `closes` on every branch, not the reason of the end on an open one:
/// [`DomainLimit::Loop`] is also the reason where the range of a surface ends after a period (a blend surface on a
/// closed edge), at a bound the guide stops at like any other.
#[derive(Clone, Debug, PartialEq)]
pub struct GuideChunk {
    nodes: Vec<GuideNode>,
    /// The most steps of this chunk: [`GUIDE_FIRST_CHUNK_STEPS`] in the first, twice those of the chunk before in
    /// every further one, up to [`GUIDE_CHUNK_STEPS`]. Fewer where the branch ends in it, more where they end in the
    /// zone of a fixed end.
    steps: usize,
    limit: Option<DomainLimit>,
    closes: bool,
    /// The branch has been further than two step widths from its seed by the end of this chunk.
    away: bool,
}

impl GuideChunk {
    /// The nodes in the direction of tracing.
    pub fn nodes(&self) -> &[GuideNode] {
        &self.nodes
    }

    /// Why the branch ends in this chunk; empty if it goes on (or closes).
    pub fn limit(&self) -> Option<DomainLimit> {
        self.limit
    }

    /// True if the guide came back to its seed in this chunk: its last node is the seed, at t = period on a closed
    /// branch; an open branch ends there with [`DomainLimit::Loop`].
    pub fn closes(&self) -> bool {
        self.closes
    }
}

/// The zone of touch at a singular end of a branch: how far from its end the branch belongs to it and how far only the
/// foot of the guide counts as the exact point, and where the branch ends.
///
/// Where branches cross, the creator fixes the point of the crossing as the end of every branch there, so that they
/// end at one point and their curves leave no gap at the common vertex. A fixed end also ends a guide that passes it,
/// as where the surfaces only come within the tolerance of each other at the crossing and tracing follows an arm of
/// their hyperbola around it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchZone {
    /// How far from the end in t the branch belongs to the end: the steps of a guide that comes within it run into the
    /// end, or pass it, where the end is fixed.
    pub length: f64,
    /// How far from the end in t only the foot of the guide counts as the exact point: where the surfaces lie within the
    /// tolerance of each other further across the branch than the end is away. At most `length`; beyond it the
    /// corrector gives the exact points, also within `length`.
    pub foot: f64,
    /// The point at which the guide ends, if the creator fixed it: the last node, with the tangent and the curvature
    /// of the node before it; the nodes from which it does not lie ahead within [`MARCH_MAX_ANGLE`] give way to it, so
    /// that the guide runs into it along its tangent, and so do those whose curvature would swing it beside its way
    /// ([`TracedBranch::end_at`]). The guide ends there also where tracing passes it instead of
    /// running into it: a step comes within the length of the zone of it, the point ahead of its first node and no
    /// longer ahead of its second. With this end behind the first node of the chunk the guide did not run
    /// into the point fixed for it ([`TracedBranch::end_at`]): one that stops at a singular place ends where it
    /// stopped, one that turned beside the end and passes it goes on. Empty: the guide ends where tracing ran into the
    /// singular point.
    pub end: Option<GuidePoint>,
}

impl TouchZone {
    /// True if a point at the distance `distance` from the end of the zone (in space, or in t along the guide) lies in
    /// the zone: nearer to the end than the length of the zone by more than the linear resolution. A distance within
    /// the resolution of the length lies at the border of the zone, and the border lies outside. The one place of this
    /// rule for every question whether something lies in the zone.
    ///
    /// # Cost
    /// O(1).
    fn holds(&self, distance: f64) -> bool {
        nearer(distance, self.length)
    }

    /// [`TouchZone::holds`] of the part of the zone in which only the foot of the guide counts as the exact point: it
    /// ends at the first node of the guide at least that length from the end ([`TracedBranch::zone_ranges`]), from where
    /// the corrector gives the exact points, so a point at its border belongs to the part the corrector serves, and a
    /// node there is the one at which it ends.
    ///
    /// # Cost
    /// O(1).
    fn holds_foot(&self, distance: f64) -> bool {
        nearer(distance, self.foot)
    }

    /// True if a step of a guide that passes the end fixed for the zone at the distance `distance` comes within the
    /// zone or to its border, which a step passing the end reaches as well: no further from the end than the length
    /// of the zone, a distance within the linear resolution of it included (the border, unlike in
    /// [`TouchZone::holds`]).
    ///
    /// # Cost
    /// O(1).
    fn comes_near(&self, distance: f64) -> bool {
        match compare_with_tolerance(distance, self.length, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    }
}

/// True if `distance` is below `length` by more than the linear resolution.
fn nearer(distance: f64, length: f64) -> bool {
    match compare_with_tolerance(distance, length, LINEAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// The sheets of a and b a corrector is held on: the orientation S_u × S_v of each (a unit vector), empty for a surface
/// that is not held (no normal where its points are taken from, e.g. at a pole).
type Sheets = [Option<Vec3>; 2];

/// True if a point with the orientation `cross` = S_u × S_v of a surface lies on the sheet of the orientation `sheet`
/// (a unit vector): they point to the same side by more than the angular resolution. Within it, or where the
/// orientation vanishes, the point lies on the fold between two sheets, which belongs to neither: no point of a piece
/// on one sheet.
fn on_sheet(cross: Vec3, sheet: Vec3) -> bool {
    match cross.normalized() {
        Some(c) => match c.side_within(sheet, 1.0, ANGULAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        },
        None => false,
    }
}

/// True if the tangent of `node` runs with that of `other`: they turn by less than a right angle, beyond the angular
/// resolution. On the other sheet of a fold of a surface the tangent n_a × n_b is reversed.
fn runs_with(node: &GuideNode, other: &GuideNode) -> bool {
    // Two unit tangents: their product against the angular resolution. Within it they stand at a right angle, and the
    // piece between them turns by a quarter: no step of the march does that, and the node does not run with the other.
    match classify(node.direction().dot(other.direction()), ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// True if `to` lies ahead of `from` in the direction of travel `sign` along the tangent of `from`: not behind it by
/// more than the linear resolution.
fn advances(from: &GuideNode, to: &GuideNode, sign: f64) -> bool {
    // A length along the tangent against the linear resolution: within it the nodes lie at one place along it, which a
    // node at a fixed end of a zone may (it gives way to the end), and that is no step back.
    match classify(
        (to.position - from.position).dot(from.direction() * sign),
        LINEAR_RESOLUTION,
    ) {
        Comparison::Greater | Comparison::Within => true,
        Comparison::Less => false,
    }
}

/// True if the refined node `node` fits between `from` and `to`, consecutive in the direction of travel `sign`: its
/// tangent runs with both ([`runs_with`]), it advances from `from`, and `to` advances from it ([`advances`]). A
/// node beyond a point where n_a × n_b reverses turns against them; one pulled onto an arm of the intersection that
/// turns away near a point where the surfaces nearly touch (the guide runs on into the critical point, the arm bends
/// back before it) lies behind `from` or beyond `to`.
fn fits_between(from: &GuideNode, node: &GuideNode, to: &GuideNode, sign: f64) -> bool {
    runs_with(node, from) && runs_with(node, to) && advances(from, node, sign) && advances(node, to, sign)
}

/// The invariant of the nodes of a guide, checked as a node is added after `from` in the direction of travel `sign`:
/// it advances along the tangent of `from` (Δp · T not behind by more than the linear resolution) and its tangent
/// turns from that of `from` by less than a right angle. A node that runs against its predecessor makes the piece
/// between them a hook, whose data are no regular curve: a violation is a bug of the tracing.
fn assert_advances(from: &GuideNode, to: &GuideNode, sign: f64) {
    let along = (to.position - from.position).dot(from.direction() * sign);
    assert!(
        advances(from, to, sign) && runs_with(to, from),
        "a node of a guide advances along the tangent of the one before: from t = {} to t = {}, {along:e} along it, \
         the directions {:?} and {:?}",
        from.t,
        to.t,
        from.direction(),
        to.direction()
    );
}

/// How many of its nodes `nodes` a guide keeps to run into a fixed end with the least swing altogether, over the pieces
/// between those it keeps and the one from the last of them into the end ([`piece_swing`]); on a tie the longer
/// guide. Only the nodes in the zone of the end (`in_zone`), from the last one back to the first outside it, give way.
/// `ended` is the end as the node after a given one, empty where it does not lie ahead of that node: there the guide
/// cannot end. All nodes stay where it lies ahead of none.
///
/// The end has the tangent and the curvature of the node before it, so the last piece swings to and fro, the less the
/// shorter it is and the better its node points at the end. Where the branch runs into the end, each further node
/// shortens that piece, and the guide keeps them all, however far the branch turns on its way: that turn is no swing. A
/// node whose tangent and curvature are not those of the branch swings the pieces beside it to one side and back, and
/// the guide ends before it.
///
/// # Preconditions
/// At least one node.
///
/// # Cost
/// Two pieces per node in the zone and the angles between their legs; no allocation.
fn straightest_end(
    nodes: &[GuideNode],
    in_zone: impl Fn(&GuideNode) -> bool,
    ended: impl Fn(&GuideNode) -> Option<GuideNode>,
) -> usize {
    let first = nodes.iter().rposition(|n| !in_zone(n)).unwrap_or(0);
    let mut before = 0.0;
    let mut least: Option<(f64, usize)> = None;
    for (k, node) in nodes.iter().enumerate().skip(first) {
        if k > first {
            before += piece_swing(&nodes[k - 1], node);
        }
        let Some(end) = ended(node) else {
            continue;
        };
        let swing = before + piece_swing(node, &end);
        let no_more = least.is_none_or(|(least, _)| {
            compare_exact(
                swing,
                least,
                "the swings of a guide by where it ends, the least of which it takes; on a tie the longer guide",
            ) != Ordering::Greater
        });
        if no_more {
            least = Some((swing, k + 1));
        }
    }
    least.map_or(nodes.len(), |(_, kept)| kept)
}

/// True if the point `to` lies ahead of `from` along the direction `direction` by more than the linear resolution:
/// (to − from) · direction against it. Within it the point lies beside `from`, not ahead.
fn lies_ahead(from: Vec3, to: Vec3, direction: Vec3) -> bool {
    match classify((to - from).dot(direction), LINEAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The period of a closed branch and how far (u, v) wind on each surface over it.
#[derive(Clone, Copy, Debug)]
struct Closure {
    period: f64,
    winding_a: Vec2,
    winding_b: Vec2,
}

/// The branch in the order (a, b) in which it was built, in the space in which it was traced: its definition and the
/// caches of its guide and its pieces.
///
/// Invariant: `seed` is a node of both surfaces at t = 0 where they cut across, with a tangent of unit length; for a
/// continuation the 2-jet of the data at their end, which lie on both surfaces within their accuracy, with the
/// derivative of the data as its tangent. Established by [`TracedBranch::new`] and [`TracedBranch::continuing`]. The
/// caches only grow, from the definition.
#[derive(Debug)]
pub(crate) struct TracedBranch {
    pair: SurfacePair,
    seed: GuideNode,
    closed: bool,
    /// The node an open branch closes at when it comes back to it ([`DomainLimit::Loop`]) where it is not the seed:
    /// for a continuation the far end of the data it continues, where the continued curve would lie on them again
    /// ([`TracedBranch::continuing`]).
    returns_to: Option<GuideNode>,
    /// Per end of the branch (behind, ahead): the length in t of the zone at a singular end in which the surfaces
    /// only touch within the tolerance; empty where they cut across up to the end.
    zones: [Option<TouchZone>; 2],
    /// The chunks of the guide per direction, shared with a branch made from this one by other zones where they leave
    /// the guide in that direction the same ([`TracedBranch::with_touch_zones`]).
    ahead: Arc<ChainCache<GuideChunk>>,
    behind: Arc<ChainCache<GuideChunk>>,
    pieces_ahead: ChainCache<PieceChunk>,
    pieces_behind: ChainCache<PieceChunk>,
    closure: Cache<Closure>,
    zone_ranges: Cache<[Option<(f64, f64)>; 2]>,
    /// The data over the ranges asked for, bounded by the end of the data at both ends ([`TracedBranch::curves`]),
    /// by the keys of their ends ([`total_order_key`]).
    data: KeyedCache<(i64, i64), Result<Arc<BranchCurves>, NurbsError>>,
}

/// The pieces of the curve over chunk `index` of the guide, built span by span: span i runs between nodes i and i + 1
/// of the chunk, in the direction of tracing ([`TracedBranch::span_in`]).
///
/// Invariant: `count` is the number of spans of chunk `index` of the guide, at least one, and span 0 has pieces;
/// a chunk of pieces follows only where the last span of this one has pieces up to its end. Established by
/// [`TracedBranch::piece_chunk`].
///
/// Each piece depends only on its two nodes ([`TracedBranch::refine`]), so a span refined alone has the bits it has in
/// the whole chunk. The spans are a chain, built in the direction of travel: whether a span exists depends only on the
/// spans before it, and the curve ends at the first span that cannot be built, wherever someone asks.
///
/// # Cost
/// Two words and a [`ChainCache`] inline; the spans as they are built.
#[derive(Debug)]
struct PieceChunk {
    index: usize,
    count: usize,
    spans: ChainCache<SpanPieces>,
}

/// The pieces of the curve over one span of the guide, between nodes `node` and `node` + 1 of chunk `chunk`, and the
/// deviation measured for each.
///
/// Invariant: `errors` holds one deviation per piece of `spline`, which starts at node `node`; where `cut` is set, the
/// pieces end short of node `node` + 1, at the last node before which every exact point was found, and no span
/// follows. Established by [`TracedBranch::refine`].
///
/// # Cost
/// Four words and the spline: 448 bytes and 16 bytes for its break and its deviation per piece, three allocations.
#[derive(Debug)]
struct SpanPieces {
    chunk: usize,
    node: usize,
    spline: GuideSpline,
    errors: Vec<f64>,
    cut: bool,
}

impl SpanPieces {
    /// The end of the pieces in `direction`, the far end of the span where they are not cut.
    fn end(&self, direction: Direction) -> f64 {
        let (a, b) = self.spline.pieces.range();
        match direction {
            Direction::Ahead => b,
            Direction::Behind => a,
        }
    }

    /// True if t lies in the range of the pieces, its ends included.
    fn holds(&self, t: f64) -> bool {
        let (a, b) = self.spline.pieces.range();
        compare_exact(a, t, "a parameter against the range of pieces, whose ends are nodes") != Ordering::Greater
            && compare_exact(t, b, "a parameter against the range of pieces, whose ends are nodes") != Ordering::Greater
    }
}

impl PartialEq for TracedBranch {
    /// Equal definitions: the caches follow from them.
    fn eq(&self, other: &TracedBranch) -> bool {
        self.pair == other.pair
            && self.seed == other.seed
            && self.closed == other.closed
            && self.returns_to == other.returns_to
            && self.zones == other.zones
    }
}

/// A piece of the curve within a range of it: the pieces of a span of the guide over [lo, hi] in its own parameter,
/// which is the parameter of the curve minus `offset`; on a closed branch `turns` periods on.
struct Piece<'b> {
    spline: &'b GuideSpline,
    errors: &'b [f64],
    lo: f64,
    hi: f64,
    offset: f64,
    turns: f64,
}

impl TracedBranch {
    /// Ends the nodes of the last chunk in `direction` (`sign`) at the end of `zone`, the point fixed for it: the nodes
    /// it does not lie ahead of give way, and within the zone (nearer to the end than its length) also those from which
    /// it does not lie ahead within [`MARCH_MAX_ANGLE`] of their tangent, so that the last piece runs into the end
    /// along the tangent of its node; except the first of the chunk, which it shares with the chunk before. The end
    /// gets the tangent and the curvature of the node before it, its (u, v) unrolled next to that node.
    ///
    /// The last piece is a step of the guide as well, which the curvature of its node turns by at most
    /// [`MARCH_MAX_ANGLE`]. A node near the end can turn it further: the normals of the surfaces are all but parallel
    /// there, and the rounding of a point or the error of a fitted surface can decide its tangent and its curvature,
    /// with which the piece would swing beside the branch. The guide then keeps its nodes only up to the one from which
    /// it runs into the end with the least swing altogether ([`straightest_end`]).
    ///
    /// False, with the nodes as they were, where the end lies neither ahead of the first node of the chunk nor on it:
    /// the guide did not run into this end, and its creator finds a branch that does not end at the point it fixed.
    ///
    /// # Cost
    /// A copy of the nodes and O(1) per node that gives way; where the curvature of the last node turns the piece too
    /// far, that of [`straightest_end`].
    fn end_at(&self, nodes: &mut Vec<GuideNode>, zone: TouchZone, sign: f64) -> bool {
        let end = zone
            .end
            .expect("a guide ends at the end of a zone only where it is fixed");
        let stopped = nodes.clone();
        let in_zone = |n: &GuideNode| zone.holds(end.position.dist(n.position));
        let ahead = |n: &GuideNode| lies_ahead(n.position, end.position, n.direction() * sign);
        while nodes.len() > 1 {
            let last = nodes[nodes.len() - 1];
            // Within the angle of a step: a bound of the march, as for every step, not a measurement at its edge.
            let off_tangent = || {
                compare_exact(
                    (last.direction() * sign).angle(end.position - last.position),
                    MARCH_MAX_ANGLE,
                    "a turn against the bound of the march, with its margin",
                ) != Ordering::Less
            };
            if ahead(&last) && !(in_zone(&last) && off_tangent()) {
                break;
            }
            nodes.pop();
        }
        let ended_after = |last: &GuideNode| {
            let at = self.pair.unrolled(end, &last.point());
            GuideNode {
                t: last.t + sign * at.position.dist(last.position),
                position: at.position,
                uv_a: at.uv_a,
                uv_b: at.uv_b,
                ..*last
            }
        };
        let last = *nodes.last().expect("a chunk has a node");
        let bent = compare_exact(
            last.curvature.length() * end.position.dist(last.position),
            MARCH_MAX_ANGLE,
            "a turn against the bound of the march, with its margin",
        ) == Ordering::Greater;
        if bent && in_zone(&last) {
            let kept = straightest_end(nodes, in_zone, |n| ahead(n).then(|| ended_after(n)));
            nodes.truncate(kept);
        }
        let last = *nodes.last().expect("the guide keeps a node");
        let at = ended_after(&last);
        // The first node of the chunk, which it shares with the chunk before, does not give way. Where the end lies
        // neither ahead of it nor on it, the chunk starts beyond the end, and a piece from its first node into the end
        // would be a hook: the guide did not run into this end, and its nodes stay as tracing left them.
        if !(same_parameter(at.t, last.t) || ahead(&last)) {
            *nodes = stopped;
            return false;
        }
        // Where the end lies on the last node within the parameter resolution, that node is the end, and a piece
        // between them would be a sliver.
        if !same_parameter(at.t, last.t) {
            nodes.push(at);
        }
        true
    }

    /// True if the guide whose last chunk stopped with the nodes `nodes` at a singular place came to the end fixed
    /// for `zone` there: a step of the chunk comes within the length of the zone of that end
    /// ([`TouchZone::comes_near`]), or its only node lies that near. Then the nodes give way to the end
    /// ([`TracedBranch::end_at`]). Otherwise the guide ends where it stopped, as without the end.
    ///
    /// # Preconditions
    /// The end of `zone` is fixed; `nodes` are those of a chunk, at least one.
    fn came_to_end(nodes: &[GuideNode], zone: TouchZone) -> bool {
        let end = zone
            .end
            .expect("a guide ends at the end of a zone only where it is fixed")
            .position;
        match nodes {
            [only] => zone.comes_near(end.dist(only.position)),
            _ => nodes
                .windows(2)
                .any(|step| zone.comes_near(end.dist_to_segment(step[0].position, step[1].position))),
        }
    }

    /// True if the step of tracing in `direction` (`sign`) from `node` to `next` passed the end fixed for its zone of
    /// touch: the end lies ahead of `node` but no longer ahead of `next`, and the step comes within the length of the
    /// zone of it (see [`TouchZone::end`]). The step, not only its nodes: along an arm that is nearly straight (a
    /// shallow crossing, the arm 3·10⁻³ mm from it) a step can be longer than the zone and leave no node in it.
    fn passes_end(&self, direction: Direction, node: &GuideNode, next: &GuideNode, sign: f64) -> bool {
        self.zones[direction.index()].is_some_and(|zone| {
            zone.end.is_some_and(|end| {
                let ahead = |n: &GuideNode| lies_ahead(n.position, end.position, n.direction() * sign);
                let comes_near = zone.comes_near(end.position.dist_to_segment(node.position, next.position));
                ahead(node) && !ahead(next) && comes_near
            })
        })
    }

    /// True if `node` lies in the zone of the end fixed for `direction` ([`TouchZone::holds`]), where the nodes may yet
    /// give way to that end ([`TracedBranch::end_at`]). A chunk does not end on such a node, but runs on beyond its
    /// steps until it leaves the zone or the branch ends.
    fn in_fixed_zone(&self, direction: Direction, node: &GuideNode) -> bool {
        self.zones[direction.index()]
            .is_some_and(|zone| zone.end.is_some_and(|end| zone.holds(node.position.dist(end.position))))
    }

    /// Chunk `k` of the guide in `direction`, traced if it is not yet. Empty beyond the end of the branch.
    fn chunk(&self, direction: Direction, k: usize) -> Option<&GuideChunk> {
        let chain = match direction {
            Direction::Ahead => &self.ahead,
            Direction::Behind => &self.behind,
        };
        chain.get(k, |previous| self.trace(direction, previous))
    }

    /// The chunk after `previous` (the first after the seed if empty), see the module.
    fn trace(&self, direction: Direction, previous: Option<&GuideChunk>) -> Option<GuideChunk> {
        if self.closed && direction == Direction::Behind {
            return None;
        }
        // The node the branch closes at when it comes back; a guide starts away from it unless it starts there.
        let back = self.returns_to.unwrap_or(self.seed);
        let (start, mut away, steps) = match previous {
            None => (self.seed, self.returns_to.is_some(), GUIDE_FIRST_CHUNK_STEPS),
            Some(c) if c.limit.is_some() || c.closes => return None,
            Some(c) => (
                *c.nodes.last().expect("a chunk has a node"),
                c.away,
                (2 * c.steps).min(GUIDE_CHUNK_STEPS),
            ),
        };
        let sign = direction.sign();
        let pair = &self.pair;
        let mut nodes = vec![start];
        let (mut limit, mut closes) = (None, false);
        for taken in 0.. {
            let node = *nodes.last().expect("a chunk has a node");
            if taken >= steps && !self.in_fixed_zone(direction, &node) {
                break;
            }
            let (next, bound) = match self.step(&node, direction, sign) {
                Step::Node(next) => (next, None),
                Step::Bound(next, reason) => (next, Some(reason)),
                Step::Fold => {
                    limit = Some(DomainLimit::Folds);
                    break;
                }
                Step::Singular(next) => {
                    nodes.extend(next);
                    // Where the guide did not run into the end fixed for its zone, it ends where it stopped.
                    if let Some(zone) = self.zones[direction.index()].filter(|z| z.end.is_some())
                        && Self::came_to_end(&nodes, zone)
                    {
                        self.end_at(&mut nodes, zone, sign);
                    }
                    limit = Some(DomainLimit::Singular);
                    break;
                }
            };
            // A bound in the zone of the fixed end lies at that end as far as the surfaces tell, and the branch keeps
            // the node on the bound: its parameters are those along the branch, which the fixed end does not determine
            // at a pole. A bound beyond the zone lies behind the end, where the branch has run through the crossing.
            let ends_on_bound = bound.is_some() && self.in_fixed_zone(direction, &next);
            if !ends_on_bound && self.passes_end(direction, &node, &next, sign) {
                let zone = self.zones[direction.index()].expect("a guide passes only the end of its zone");
                nodes.push(next);
                if self.end_at(&mut nodes, zone, sign) {
                    limit = Some(DomainLimit::Singular);
                    break;
                }
                // The end lies behind the first node of the chunk: the guide turned beside the end and did not run
                // into it. It goes on as if no end were fixed there.
                nodes.pop();
            }
            if let Some(reason) = bound {
                // A step onto the bound shorter than the linear resolution (the node lies at the bound already) ends
                // the branch at the node: a second node there would bound a piece of no length.
                if !next.position.coincides(node.position, LINEAR_RESOLUTION) {
                    nodes.push(next);
                }
                limit = Some(reason);
                break;
            }
            let h = pair.step_width(&next);
            let gap = next.position.dist(back.position);
            // Back at the seed (or at the node it returns to, `back`): the last step ends exactly on it, in space and
            // in the parameter planes. A node closer to it than the smallest step gives way to it, so that no two nodes
            // come closer than that. The smallest step, the next step width and the angle of a step are bounds of the
            // march, not measurements at their edge: the bound is the decision.
            let gives_way =
                compare_exact(gap, MARCH_MIN_STEP, "a distance against the bound of the march") == Ordering::Less;
            let before = if gives_way { node } else { next };
            // A return reaches the seed ahead, in the direction of travel: the seed lies more than the linear
            // resolution ahead of the node the closing step starts from, along its tangent.
            let ahead = match classify(
                (back.position - before.position).dot(before.direction()) * sign,
                LINEAR_RESOLUTION,
            ) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            };
            // The seed is near where the next step from `next` reaches it: no further along the tangent than the step
            // width, and no further from `next` than the step reaches ([`step_reach`]).
            let along = (back.position - next.position).dot(next.direction()) * sign;
            let reaches = compare_exact(
                along,
                h,
                "a way along the tangent against the next step width, a bound of the march",
            ) != Ordering::Greater
                && compare_exact(
                    gap,
                    step_reach(h),
                    "a distance against the reach of the next step, a bound of the march",
                ) != Ordering::Greater;
            let near = away
                && ahead
                && reaches
                && compare_exact(
                    next.direction().angle(back.direction()),
                    MARCH_MAX_ANGLE,
                    "a turn against the bound of the march",
                ) == Ordering::Less;
            // The closing step is a step: in the parameter planes it keeps to the sheet of each surface as every step
            // of the march does ([`SurfacePair::on_sheet`]), the seed unrolled to the node it starts from.
            if let Some(seed) = near.then(|| pair.on_sheet(&before, back.point())).flatten() {
                if !gives_way {
                    nodes.push(next);
                }
                nodes.push(GuideNode {
                    t: before.t + sign * step_length(&before, seed.position, back.direction()),
                    uv_a: seed.uv_a,
                    uv_b: seed.uv_b,
                    ..back
                });
                closes = true;
                if !self.closed {
                    limit = Some(DomainLimit::Loop);
                }
                break;
            }
            away = away
                || compare_exact(
                    gap,
                    RETURN_DISTANCE_STEPS * h,
                    "a distance against a bound of the march",
                ) == Ordering::Greater;
            nodes.push(next);
            if compare_exact(
                next.position.max_norm(),
                MODEL_EXTENT,
                "a coordinate against the edge of the model space, a bound and no measurement",
            ) == Ordering::Greater
            {
                limit = Some(DomainLimit::ModelExtent);
                break;
            }
        }
        Some(GuideChunk {
            nodes,
            steps,
            limit,
            closes,
            away,
        })
    }

    /// The step of tracing in `direction` (`sign`) from `node` ([`SurfacePair::step`] with the width of the pair),
    /// but one that runs from outside the zone of the end fixed for that direction into it gives way to the longest
    /// step, within [`MARCH_MIN_STEP`], that ends at least [`MARCH_MIN_STEP`] outside the border of the zone (its
    /// length from the end): the step as wide as the distance to the border if it ends outside, else one found by
    /// halving that width. The step that runs in stays where none is found.
    ///
    /// # Cost
    /// Where a step runs into the zone, one more step, or up to log₂(width / [`MARCH_MIN_STEP`]) more where the
    /// branch bends: once per fixed end.
    fn step(&self, node: &GuideNode, direction: Direction, sign: f64) -> Step {
        let width = self.pair.step_width(node);
        let step = self.pair.step(node, sign, width);
        let Step::Node(next) = &step else {
            return step;
        };
        let Some(zone) = self.zones[direction.index()] else {
            return step;
        };
        let Some(end) = zone.end else {
            return step;
        };
        let border = zone.length + MARCH_MIN_STEP;
        // A node within the linear resolution of the border has reached it, as the shortened step below puts its end
        // there: a step that ends there is outside, and from a node there the plain step goes on, since no step ends
        // outside the border from it. The border already lies the smallest step beyond the zone.
        let at_border =
            |n: &GuideNode| compare_with_tolerance(n.position.dist(end.position), border, LINEAR_RESOLUTION);
        let outside_border = |n: &GuideNode| match at_border(n) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        };
        let short_of_border = match at_border(node) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if !zone.holds(next.position.dist(end.position)) || short_of_border {
            return step;
        }
        // First the width that ends at the border where the branch runs straight at the end, then halving below it.
        // The widths are bounds of the march, not measurements: the bound is the decision.
        let chord = smaller_exact(
            node.position.dist(end.position) - border,
            width,
            "widths of a step, the smallest of which bounds it",
        );
        if compare_exact(chord, MARCH_MIN_STEP, "a width against the bound of the march") != Ordering::Less
            && let Step::Node(n) = self.pair.step(node, sign, chord)
            && outside_border(&n)
        {
            return Step::Node(n);
        }
        let (mut short, mut long) = (0.0, chord);
        let mut outside = None;
        while compare_exact(
            long - short,
            MARCH_MIN_STEP,
            "the width of a bisection against its bound",
        ) == Ordering::Greater
        {
            let middle = (short + long) / 2.0;
            if compare_exact(middle, MARCH_MIN_STEP, "a width against the bound of the march") == Ordering::Less {
                break;
            }
            match self.pair.step(node, sign, middle) {
                Step::Node(n) if outside_border(&n) => {
                    outside = Some(n);
                    short = middle;
                }
                _ => long = middle,
            }
        }
        outside.map_or(step, Step::Node)
    }

    /// The point of the guide at t between two of `nodes` (in the order of tracing, either way): the quintic piece of
    /// the two nodes around t ([`piece_points`]); with the unit tangent of the piece, and the chord of the two nodes at
    /// t in the parameter planes of a and b. The start value of the corrector.
    ///
    /// # Preconditions
    /// t lies between the first and the last node.
    fn guide_at(nodes: &[GuideNode], t: f64) -> (GuidePoint, Vec3, [Vec2; 2]) {
        let ascending = compare_exact(
            nodes[nodes.len() - 1].t,
            nodes[0].t,
            "t of the nodes of one chunk, strictly monotone by its invariant",
        ) != Ordering::Less;
        let i = nodes
            .partition_point(|n| {
                let order = compare_exact(
                    n.t,
                    t,
                    "t against the nodes, the knots of the guide: on a node either piece, which join C2 there",
                );
                if ascending {
                    order != Ordering::Greater
                } else {
                    order != Ordering::Less
                }
            })
            .clamp(1, nodes.len() - 1);
        let (n0, n1) = (&nodes[i - 1], &nodes[i]);
        let l = n1.t - n0.t;
        let s = (t - n0.t) / l;
        let [value, derivative, ..] = polynomial(&piece_polynomial(n0, n1), s, 1);
        // The nodes run the way of the chunk, so l has the sign of that way.
        let forward = if ascending { 1.0 } else { -1.0 };
        let tangent = (derivative.xyz * forward).normalized().unwrap_or(n0.direction());
        let point = GuidePoint {
            position: value.xyz,
            uv_a: value.a,
            uv_b: value.b,
        };
        let chord = [n0.uv_a + (n1.uv_a - n0.uv_a) * s, n0.uv_b + (n1.uv_b - n0.uv_b) * s];
        (point, tangent, chord)
    }

    /// The direction from the seed in which t lies on an open branch: ahead for t > 0, behind for t < 0; the seed
    /// itself ahead, unless the branch ends there ahead ([`TracedBranch::has_pieces`] of the first chunk ahead).
    fn direction_of(&self, t: f64) -> Direction {
        match compare_exact(
            t,
            0.0,
            "a parameter against the seed, which lies at exactly 0, where both directions meet",
        ) {
            Ordering::Greater => Direction::Ahead,
            Ordering::Equal if self.has_pieces(Direction::Ahead, 0) => Direction::Ahead,
            Ordering::Equal | Ordering::Less => Direction::Behind,
        }
    }

    /// Whether chunk `k` in `direction` has pieces: its guide has two nodes at least and its first span can be refined
    /// ([`TracedBranch::piece_chunk`]). Where it has none the branch ends at the start of the chunk: the one question
    /// for the reach of the branch ([`TracedBranch::reach`], whose spans start with it) and for the side of the seed
    /// ([`TracedBranch::direction_of`]).
    ///
    /// # Cost
    /// The pieces of the chunks before it and of the first span of this one, built on first use.
    fn has_pieces(&self, direction: Direction, k: usize) -> bool {
        self.piece_chunk(direction, k).is_some()
    }

    /// True if t lies in a zone of touch, see [`TracedBranch::zone_ranges`]: there the exact point of the branch
    /// ([`TracedBranch::exact`]) is the foot of its guide on a, which lies within the tolerance of b and is no point
    /// of both surfaces.
    ///
    /// # Cost
    /// O(1) once the ranges of the zones are built; building them traces the guide to its ends with a zone.
    pub(crate) fn in_zone(&self, t: f64) -> bool {
        // The ends of the ranges are nodes of the guide, where the foot of the guide and the corrector agree: a tie
        // changes nothing.
        self.zone_ranges().iter().flatten().any(|&(lo, hi)| {
            compare_exact(
                lo,
                t,
                "t against nodes of the guide, where both ways to the exact point agree",
            ) != Ordering::Greater
                && compare_exact(
                    t,
                    hi,
                    "t against nodes of the guide, where both ways to the exact point agree",
                ) != Ordering::Greater
        })
    }

    /// The ranges in t of the zones of touch (behind, ahead) in which only the foot of the guide counts as the exact
    /// point: from the end of the guide to its first node at least that length of the zone away, towards the other end (the other end itself if there is none). Ending at a node,
    /// the exact points are continuous where the zone begins: the foot of the guide there is its node, which the
    /// corrector gave; with a zone of the plain length the foot and the corrector would differ by as much as the
    /// intersection is undefined across the branch (up to the tolerance over the angle of the surfaces), and the
    /// refinement could not converge across that jump.
    pub(crate) fn zone_ranges(&self) -> [Option<(f64, f64)>; 2] {
        *self.zone_ranges.get_or_build(|| {
            [Direction::Behind, Direction::Ahead].map(|direction| {
                let zone = self.zones[direction.index()]?;
                let (end, border) = self.zone_border(direction, zone);
                Some((
                    smaller_exact(end, border, "t of two nodes of the guide, ordered; a tie is one node"),
                    larger_exact(end, border, "t of two nodes of the guide, ordered; a tie is one node"),
                ))
            })
        })
    }

    /// The end of the guide of an open branch in `direction` and the border of the part of `zone` there in which only the
    /// foot of the guide counts: the first node from that end towards the other end at least that length away, the other
    /// end itself if there is none.
    ///
    /// # Cost
    /// The guide in `direction` to its end, which the end needs; towards the other end only up to the border.
    fn zone_border(&self, direction: Direction, zone: TouchZone) -> (f64, f64) {
        let own = self.chain_nodes(direction);
        let end = *own.last().expect("a guide has its seed");
        let outside = |t: f64| !zone.holds_foot((t - end).abs());
        if let Some(&border) = own.iter().rev().find(|&&t| outside(t)) {
            return (end, border);
        }
        // The seed is the first node of both chains, and it lies within that part: the other chain from its next node.
        let mut last = own[0];
        for k in 0.. {
            let Some(chunk) = self.chunk(direction.opposite(), k) else {
                break;
            };
            for t in chunk.nodes.iter().map(|n| n.t).skip(usize::from(k == 0)) {
                if outside(t) {
                    return (end, t);
                }
                last = t;
            }
            if chunk.limit.is_some() {
                break;
            }
        }
        (end, last)
    }

    /// t of the nodes of the guide in `direction`, from the seed to its end.
    ///
    /// # Cost
    /// The guide in `direction`, which it traces as far as it is not yet.
    fn chain_nodes(&self, direction: Direction) -> Vec<f64> {
        let mut chain = Vec::new();
        for k in 0.. {
            let Some(chunk) = self.chunk(direction, k) else {
                break;
            };
            chain.extend(chunk.nodes.iter().map(|n| n.t));
            if chunk.limit.is_some() {
                break;
            }
        }
        chain
    }

    /// The start of the corrector at t between `nodes` ([`TracedBranch::guide_at`]), its (u, v) on each surface those
    /// of the chord where the guide lies beyond the window of a search about it ([`Surface::search_window`]). Beside a
    /// place where S_u or S_v vanishes the second derivatives of (u, v) at a node grow without bound, and the
    /// polynomial between two nodes runs far off the surface: it predicts nothing there.
    ///
    /// # Cost
    /// The point of the guide and the span widths of both surfaces at the chord.
    fn predicted(&self, nodes: &[GuideNode], t: f64) -> (GuidePoint, Vec3, [Vec2; 2]) {
        let (near, tangent, chord) = TracedBranch::guide_at(nodes, t);
        let near = [Side::A, Side::B].into_iter().fold(near, |point, side| {
            let on_chord = chord[side.index()];
            if self.pair.surface(side).search_window(on_chord).contains(point.uv(side)) {
                point
            } else {
                point.with_uv(side, on_chord)
            }
        });
        (near, tangent, chord)
    }

    /// The exact point at t between `nodes`: the point of the guide pulled onto both surfaces in the plane
    /// perpendicular to the tangent of the guide; in a zone of touch the foot of the guide on a and the foot of that
    /// on b. At a pole the parameter that does not determine the point is that of the guide, the limit along the
    /// branch (see [`SurfacePair::off_pole`]). On an analytic surface the start value in (u, v) is the inverse of the
    /// position of the guide, unrolled next to the chord of the two nodes around t in (u, v).
    fn exact_on(&self, nodes: &[GuideNode], t: f64) -> Result<GuidePoint, SolveError> {
        let (near, tangent, chord) = self.predicted(nodes, t);
        if self.in_zone(t) {
            // In the zone of touch: the foot of the guide on a, and its foot on b.
            let uv_a = self.pair.foot(Side::A, near.position, near.uv_a)?;
            let position = self.pair.a.eval(uv_a.x, uv_a.y);
            let uv_b = self.pair.foot(Side::B, position, near.uv_b)?;
            return Ok(GuidePoint { position, uv_a, uv_b });
        }
        self.corrected(&near, chord, |uv_a, uv_b| {
            self.pair.correct(near.position, tangent, uv_a, uv_b)
        })
    }

    /// The point `near` of the guide pulled onto both surfaces by `correct`, a corrector from start values on a and on
    /// b: from the inverse of its position on an analytic surface, unrolled next to `chord`, the point of the chord of
    /// the nodes about it on that surface, and from its own parameters on every other. At a pole the parameter that
    /// does not determine the point is that of the guide ([`SurfacePair::off_pole`]).
    ///
    /// # Errors
    /// That of `correct`.
    #[inline]
    fn corrected(
        &self,
        near: &GuidePoint,
        chord: [Vec2; 2],
        correct: impl FnOnce(Vec2, Vec2) -> Result<GuidePoint, SolveError>,
    ) -> Result<GuidePoint, SolveError> {
        let start = [Side::A, Side::B].map(|side| {
            let s = self.pair.surface(side);
            s.uv_of(near.position, chord[side.index()]).unwrap_or(near.uv(side))
        });
        let exact = correct(start[0], start[1])?;
        Ok(GuidePoint {
            uv_a: self.pair.off_pole(Side::A, exact.uv_a, near.uv_a),
            uv_b: self.pair.off_pole(Side::B, exact.uv_b, near.uv_b),
            ..exact
        })
    }

    /// The deviation of an interpolated point from the exact one, by which a chunk is refined: the largest distance
    /// of the curve and of a ∘ pcurve_a from the exact point, and of b ∘ pcurve_b from the exact point on b. Outside a
    /// zone of touch the exact points on a and b are the same within the corrector; within it they lie up to the
    /// tolerance apart, which the pieces cannot and need not reach, see [`TracedBranch::refine`].
    fn deviation(&self, interpolated: Joint, exact: Joint) -> f64 {
        let on_a = self.pair.a.eval(interpolated.a.x, interpolated.a.y);
        let on_b = self.pair.b.eval(interpolated.b.x, interpolated.b.y);
        let exact_b = self.pair.b.eval(exact.b.x, exact.b.y);
        larger_exact(
            larger_exact(
                interpolated.xyz.dist(exact.xyz),
                on_a.dist(exact.xyz),
                "deviations, the largest of which bounds all; a tie changes nothing",
            ),
            on_b.dist(exact_b),
            "deviations, the largest of which bounds all; a tie changes nothing",
        )
    }

    /// The pieces over chunk `k` of the guide in `direction`, with its first span built; empty beyond the end of the
    /// branch, where the pieces of the chunk before end within it, or where not even the first span of this one has a
    /// piece. The other spans are built as they are asked for ([`TracedBranch::span_in`]).
    ///
    /// # Cost
    /// O(1) once built. Building chunk k builds every span of the chunks before it and the first span of chunk k.
    fn piece_chunk(&self, direction: Direction, k: usize) -> Option<&PieceChunk> {
        let chain = match direction {
            Direction::Ahead => &self.pieces_ahead,
            Direction::Behind => &self.pieces_behind,
        };
        chain.get(k, |previous| {
            let index = match previous {
                None => 0,
                Some(p) => {
                    // The pieces go on into the next chunk only where they reach the end of this one.
                    let last = self.span_in(direction, p, p.count - 1)?;
                    if last.cut {
                        return None;
                    }
                    p.index + 1
                }
            };
            let count = self
                .chunk(direction, index)?
                .nodes
                .len()
                .checked_sub(1)
                .filter(|&c| c > 0)?;
            let pieces = PieceChunk {
                index,
                count,
                spans: ChainCache::new(),
            };
            let first = self.span_in(direction, &pieces, 0).is_some();
            first.then_some(pieces)
        })
    }

    /// Span i of the pieces of `chunk` in `direction`, built if it is not yet, with every span before it; empty where
    /// the pieces end before it: where an exact point in it or in a span before it cannot be found.
    ///
    /// # Preconditions
    /// i is below the number of spans of the chunk.
    ///
    /// # Cost
    /// O(1) once built; otherwise the refinement of the spans up to i not yet built.
    fn span_in<'s>(&'s self, direction: Direction, chunk: &'s PieceChunk, i: usize) -> Option<&'s SpanPieces> {
        assert!(
            i < chunk.count,
            "span {i} of a chunk of {} spans of an intersection curve",
            chunk.count
        );
        chunk.spans.get(i, |previous| {
            if previous.is_some_and(|p| p.cut) {
                // The pieces ended within the span before: the curve ends there.
                return None;
            }
            let node = previous.map_or(0, |p| p.node + 1);
            let (spline, errors, cut) = self.refine(direction, chunk.index, node)?;
            Some(SpanPieces {
                chunk: chunk.index,
                node,
                spline,
                errors,
                cut,
            })
        })
    }

    /// The spans of pieces in `direction` from span i of chunk k on, away from the seed, as far as the pieces reach;
    /// each built as the iterator reaches it.
    ///
    /// # Preconditions
    /// Chunk k of the guide has more than i spans.
    ///
    /// # Cost
    /// O(1) per span once built; no allocation.
    fn spans_from(&self, direction: Direction, k: usize, i: usize) -> impl Iterator<Item = &SpanPieces> + '_ {
        let (mut k, mut i) = (k, i);
        std::iter::from_fn(move || {
            let mut chunk = self.piece_chunk(direction, k)?;
            if i == chunk.count {
                k += 1;
                i = 0;
                chunk = self.piece_chunk(direction, k)?;
            }
            let span = self.span_in(direction, chunk, i)?;
            i += 1;
            Some(span)
        })
    }

    /// The chunk of the guide in `direction` and the span in it that hold t, by the nodes of the guide alone: on a
    /// node the span nearer to the seed; before the seed the first span. Empty where t lies beyond the guide. Builds
    /// no piece, so that whoever asks for the pieces up to t refines nothing beyond the span that holds it.
    ///
    /// # Cost
    /// The guide up to t, traced if it is not yet; a binary search in the nodes of its chunk.
    fn span_index(&self, direction: Direction, t: f64) -> Option<(usize, usize)> {
        // The nodes run away from the seed: before t in the direction of travel, or not.
        let before = |n: &GuideNode| {
            let order = compare_exact(n.t, t, "t against the nodes of the guide, the ends of its spans");
            match direction {
                Direction::Ahead => order == Ordering::Less,
                Direction::Behind => order == Ordering::Greater,
            }
        };
        for k in 0.. {
            let nodes = &self.chunk(direction, k)?.nodes;
            if nodes.len() < 2 {
                return None;
            }
            if !before(&nodes[nodes.len() - 1]) {
                let i = nodes.partition_point(before).saturating_sub(1).min(nodes.len() - 2);
                return Some((k, i));
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// The pieces of chunk `k` of the guide in `direction` over span i, between its nodes i and i + 1 (see the
    /// module): the two nodes, and wherever the piece between two deviates at its middle from the exact point there by
    /// more than [`FIT_ACCURACY`], a node at the exact point in between, down to pieces of twice [`MARCH_MIN_STEP`]; a
    /// piece across lines where a derivative of the branch jumps ([`TracedBranch::kinks`]) has to meet the accuracy on
    /// them as well and is divided on the one where it misses it most;
    /// with the deviation measured per piece, the distance of the exact points on a and b added (up to the tolerance
    /// within a zone of touch). Where an exact point between two nodes cannot be found, the pieces end at the node
    /// before it in the direction of travel, and the flag says so; empty where not even one piece is left.
    ///
    /// A piece is refined the same way, before its deviation is measured, where its curve in a parameter plane is not
    /// proven to lie in the domain of the surface ([`lies_in_domains`]): the deviation evaluates both surfaces at the
    /// middle of the piece, and an evaluation beyond an end of the domain is a violated precondition. The nodes lie in
    /// it, held by the corrector; between them the quintic can reach beyond an end its true curve touches from within,
    /// by its error. The data stay as they are wherever the pieces lie within: they are proven, not changed.
    ///
    /// # Preconditions
    /// Chunk k exists and has more than i spans.
    ///
    /// # Cost
    /// One exact point per piece and one per node added; five allocations.
    fn refine(&self, direction: Direction, k: usize, i: usize) -> Option<(GuideSpline, Vec<f64>, bool)> {
        let nodes = &self
            .chunk(direction, k)
            .expect("the pieces of a chunk are refined from its guide")
            .nodes;
        let ahead = direction == Direction::Ahead;
        // The nodes in the direction of travel: those done, and on a stack those still to reach, the next on top. A
        // node between two goes on the stack, so a refinement costs no shift of the nodes behind it. A piece depends
        // only on its two nodes, so the order changes nothing of a span that is refined to its end; it only decides
        // where the pieces end when an exact point cannot be found.
        let mut done = vec![nodes[i]];
        let mut pending = vec![nodes[i + 1]];
        let mut errors = Vec::new();
        let lines = self.kinks(&nodes[i], &nodes[i + 1]);
        let domains = [&self.pair.a, &self.pair.b].map(|s| s.held_at_ends(Box2::unbounded()));
        let mut cut = false;
        // The pieces end before the end of the span, at a point where the tangent reverses.
        let mut ends_early = false;
        while let Some(&to) = pending.last() {
            let from = done[done.len() - 1];
            // The piece with its nodes ascending in t.
            let piece = if ahead { [from, to] } else { [to, from] };
            let [n0, n1] = piece;
            let middle = (n0.t + n1.t) / 2.0;
            let [interpolated, ..] = polynomial(&piece_polynomial(&n0, &n1), 0.5, 0);
            let Ok(exact) = self.exact_on_sheets(&piece, middle) else {
                // The pieces end at the node before this piece in the direction of travel.
                cut = true;
                break;
            };
            let joint = Joint {
                xyz: exact.position,
                a: exact.uv_a,
                b: exact.uv_b,
            };
            // Measured only on a piece proven to lie in the domains of the surfaces.
            let deviation =
                lies_in_domains(&piece_points(&n0, &n1), &domains).then(|| self.deviation(interpolated, joint));
            let verdict = piece_verdict(deviation, n1.t - n0.t);
            if matches!(verdict, PieceVerdict::Refined)
                && let Some(node) = self.pair.node(exact, middle)
            {
                // A node whose tangent turns against those of the piece lies beyond a point where n_a × n_b reverses:
                // the step between the nodes ran across a point where the surfaces touch (where two branches cross, the
                // guide steps over the crossing onto the other branch), or the corrector converged on the other sheet
                // of a fold of a blend surface (u 0.035 beyond the node before it, the tangent turned by π). A node
                // beyond `to` was pulled onto another arm: the piece runs into a crossing, and beside it the
                // corrector finds the arm that leaves it. The pieces end at the last node before that place that
                // fits into the piece, found within the shortest step by halving, and nothing beyond it is refined.
                if !fits_between(&from, &node, &to, direction.sign()) {
                    let last = self.last_fitting(&piece, &from, &to, middle, direction.sign());
                    pending.clear();
                    if let Some(last) = last {
                        pending.push(last);
                    }
                    ends_early = true;
                    continue;
                }
                pending.push(node);
                continue;
            }
            // A piece to be refined without a node there is taken as at the shortest step: accepted with its
            // deviation where it has one, otherwise the end of the pieces.
            let accepted = match verdict {
                PieceVerdict::Accepted(d) => Some(d),
                PieceVerdict::Refined => deviation,
                PieceVerdict::Ended => None,
            };
            let Some(deviation) = accepted else {
                cut = true;
                break;
            };
            // A piece across a line where a derivative jumps is no interpolation of a smooth curve, and the check at the
            // middle does not bound its error: it is checked on the line as well, and divided there where it has not
            // met the accuracy.
            let on_kink = self.deviation_on_kinks(&piece, &lines);
            if let Some((off, meeting)) = on_kink
                && matches!(piece_verdict(Some(off), n1.t - n0.t), PieceVerdict::Refined)
                && let Some(node) = self.node_on_kink(&piece, meeting)
                && fits_between(&from, &node, &to, direction.sign())
            {
                pending.push(node);
                continue;
            }
            let deviation = on_kink.map_or(deviation, |(off, _)| {
                larger_exact(
                    deviation,
                    off,
                    "deviations, the largest of which bounds all; a tie changes nothing",
                )
            });
            let gap = self.pair.b.eval(exact.uv_b.x, exact.uv_b.y).dist(exact.position);
            errors.push(deviation + gap);
            assert_advances(&from, &to, direction.sign());
            done.push(to);
            pending.pop();
        }
        cut |= ends_early;
        if done.len() < 2 {
            return None;
        }
        if !ahead {
            done.reverse();
            errors.reverse();
        }
        Some((GuideSpline::new(&done), errors, cut))
    }

    /// The lines of both surfaces across which a derivative of the branch between the nodes `n0` and `n1` up to the third
    /// may jump, as one of the surface does ([`Singularity::limits_patches`]): below the third the 2-jet, which the
    /// pieces share at their nodes, at the third what a quintic between two nodes takes for smooth. Those in the box
    /// of both nodes in the parameter planes.
    ///
    /// Known limit: the C2 joins of the pieces of the fit of a blend surface are not among them. A piece across one is
    /// checked at its middle only, and may deviate there by more than the accuracy.
    ///
    /// # Cost
    /// The singular lines of both surfaces over the boxes; two allocations, one more where there is such a line.
    fn kinks(&self, n0: &GuideNode, n1: &GuideNode) -> Vec<(Side, Singularity)> {
        [Side::A, Side::B]
            .into_iter()
            .flat_map(|side| {
                let between = Box2::from_points([n0.point().uv(side), n1.point().uv(side)]);
                let surface = self.pair.surface(side);
                let fitted = matches!(surface, Surface::Blend(_));
                let of_fit = move |line: &Singularity| fitted && line.joint_order() == Some(C2_JOINT_ORDER);
                let lines = surface.singularities(between).into_iter();
                lines
                    .filter(move |line| line.limits_patches() && !of_fit(line))
                    .map(move |line| (side, line))
            })
            .collect()
    }

    /// Where `piece` (its two nodes ascending in t) crosses `lines` ([`TracedBranch::kinks`]): the lines its nodes lie
    /// on opposite sides of, farther than the parameter resolution, each with the parameter s ∈ [0, 1] at which the
    /// curve of the piece in the parameter plane meets it.
    ///
    /// Known limit: a piece that crosses a line and back between its nodes is not seen to cross it.
    ///
    /// # Cost
    /// Two comparisons per line; per crossing a root of the quintic. No allocation.
    fn crossings_of_kinks<'l>(
        piece: &'l [GuideNode; 2],
        lines: &'l [(Side, Singularity)],
    ) -> impl Iterator<Item = KinkCrossing> + 'l {
        let [n0, n1] = piece;
        let crossed = lines.iter().filter(move |(side, line)| {
            let at = |n: &GuideNode| compare_parameters(n.point().uv(*side).component(line.across()), line.at);
            at(n0).is_opposite(at(n1))
        });
        crossed.filter_map(move |&(side, line)| {
            let quintic = piece_polynomial(n0, n1);
            let off_line = |s: f64| {
                let [value, slope, ..] = polynomial(&quintic, s, 1);
                let coordinate = |p: Joint| if side == Side::A { p.a } else { p.b }.component(line.across());
                (coordinate(value) - line.at, coordinate(slope))
            };
            let s = Roots::find_in(off_line, 0.0, 1.0, parameter_resolution_at(line.at)).ok()?;
            Some(KinkCrossing { side, line, s })
        })
    }

    /// The largest deviation of `piece` from the exact point ([`TracedBranch::deviation`]) where it crosses one of
    /// `lines` ([`TracedBranch::crossings_of_kinks`]), with that place. Empty where it crosses none; a place in a zone
    /// of touch, and one where the exact point is not found, says nothing.
    ///
    /// # Cost
    /// Two comparisons per line; per crossing a root of the quintic and an exact point.
    fn deviation_on_kinks(&self, piece: &[GuideNode; 2], lines: &[(Side, Singularity)]) -> Option<(f64, KinkCrossing)> {
        let [n0, n1] = piece;
        let mut worst: Option<(f64, KinkCrossing)> = None;
        for crossing in TracedBranch::crossings_of_kinks(piece, lines) {
            let t = n0.t + crossing.s * (n1.t - n0.t);
            if self.in_zone(t) {
                continue;
            }
            let Ok(exact) = self.exact_on_sheets(piece, t) else {
                continue;
            };
            let [interpolated, ..] = polynomial(&piece_polynomial(n0, n1), crossing.s, 0);
            let joint = Joint {
                xyz: exact.position,
                a: exact.uv_a,
                b: exact.uv_b,
            };
            let off = self.deviation(interpolated, joint);
            let farther = worst.as_ref().is_none_or(|(most, _)| {
                compare_exact(
                    off,
                    *most,
                    "deviations of one piece, the largest of which is taken; on a tie the first",
                ) == Ordering::Greater
            });
            if farther {
                worst = Some((off, crossing));
            }
        }
        worst
    }

    /// A node of `piece` (its two nodes ascending in t) on the line it crosses at `crossing`: the place where the curve
    /// of the piece meets the line, pulled onto both surfaces on the line ([`Condition::Parameter`]), with the parameter
    /// of the piece moved by what the point moved along it. Empty where that lies within [`MARCH_MIN_STEP`] of a node,
    /// the shortest piece, and where no node is found there.
    ///
    /// # Cost
    /// A corrector and a node.
    fn node_on_kink(&self, piece: &[GuideNode; 2], KinkCrossing { side, line, s }: KinkCrossing) -> Option<GuideNode> {
        let [n0, n1] = piece;
        let [near, along, ..] = polynomial(&piece_polynomial(n0, n1), s, 1);
        let start = GuidePoint {
            position: near.xyz,
            uv_a: near.a,
            uv_b: near.b,
        };
        let on_line = |p: GuidePoint| p.with_uv(side, p.uv(side).with_component(line.across(), line.at));
        let condition = Condition::Parameter {
            side,
            axis: line.axis.other(),
            value: line.at,
        };
        let exact = on_line(self.pair.correct_with(on_line(start), condition).ok()?);
        let t = n0.t + s * (n1.t - n0.t) + (exact.position - near.xyz).dot(along.xyz.normalized()?);
        let apart = |from: f64, to: f64| {
            compare_exact(
                to - from,
                MARCH_MIN_STEP,
                "the length of a piece against the shortest of the march, a bound of the refinement",
            ) == Ordering::Greater
        };
        if !apart(n0.t, t) || !apart(t, n1.t) {
            return None;
        }
        self.pair.node(exact, t)
    }

    /// The exact point at t of `piece` ([`TracedBranch::exact_on`]) on the sheets of its nodes: the corrector held on
    /// the sheet of each surface at the chord of the two nodes in its parameter plane
    /// ([`SurfacePair::correct_on_sheets`]). In a zone of touch the foot of the guide, as there. Held on the sheet,
    /// Newton shrinks a step that would cross a fold, and converges on the sheet of the nodes or not at all. The sheet
    /// is the orientation at the chord at t, which lies on one sheet with the nodes, since the march ends at a fold.
    ///
    /// # Errors
    /// As for [`TracedBranch::exact_on`].
    ///
    /// # Cost
    /// As for [`TracedBranch::exact_on`], the orientations at the chord of the surfaces that can fold, a cross product
    /// per side and iterate of Newton, and a second corrector where the start lies off the sheet.
    fn exact_on_sheets(&self, piece: &[GuideNode; 2], t: f64) -> Result<GuidePoint, SolveError> {
        if self.in_zone(t) {
            return self.exact_on(piece, t);
        }
        let (near, tangent, chord) = self.predicted(piece, t);
        let on_chord = GuidePoint {
            position: near.position,
            uv_a: chord[0],
            uv_b: chord[1],
        };
        let sheet = self.pair.orientations(&on_chord);
        // The choice of an admissible start, not a second attempt without a condition: the predicted point (that of
        // `exact_on`) where it lies on the sheet, otherwise the chord, which lies on it by its definition; Newton held
        // on the sheet from either. Whether the predicted point lies on it the held corrector tells without a step
        // (`SolveError::Unheld`).
        let from = |start: (Vec2, Vec2)| self.pair.correct_on_sheets(near.position, tangent, start, sheet);
        self.corrected(&near, chord, |uv_a, uv_b| match from((uv_a, uv_b)) {
            Err(SolveError::Unheld) => from((chord[0], chord[1])),
            other => other,
        })
    }

    /// The last node between `from` and the parameter `beyond` of `piece` that fits into the piece as a refined node
    /// does ([`fits_between`]), at an exact point of the piece (see [`TracedBranch::exact_on`]): its tangent runs with
    /// those of both nodes of the piece, it advances from the node before it, and `to`, the node of the piece ahead in
    /// the direction of travel, advances from it. `beyond` holds a node that does not fit: one that turns against the
    /// piece, beyond a place where n_a × n_b reverses, or one the corrector pulled onto another arm of the
    /// intersection, beyond `to`. The halving narrows the place up to which the exact points fit down to twice
    /// [`MARCH_MIN_STEP`], the bound of the refinement. Empty where no node beyond `from` fits within that bound.
    ///
    /// # Cost
    /// One exact point and one node per halving: about log₂ of the piece over the shortest step.
    fn last_fitting(
        &self,
        piece: &[GuideNode; 2],
        from: &GuideNode,
        to: &GuideNode,
        beyond: f64,
        sign: f64,
    ) -> Option<GuideNode> {
        let (mut last, mut far) = (None::<GuideNode>, beyond);
        let near = |last: &Option<GuideNode>| last.map_or(from.t, |n| n.t);
        while compare_exact(
            (far - near(&last)).abs(),
            2.0 * MARCH_MIN_STEP,
            "the length of a piece against the bound of the refinement",
        ) == Ordering::Greater
        {
            let t = (near(&last) + far) / 2.0;
            let node = self.exact_on_sheets(piece, t).ok().and_then(|q| self.pair.node(q, t));
            match node {
                Some(n)
                    if piece.iter().all(|p| runs_with(&n, p))
                        && advances(last.as_ref().unwrap_or(from), &n, sign)
                        && advances(&n, to, sign) =>
                {
                    last = Some(n)
                }
                _ => far = t,
            }
        }
        last
    }

    /// The period of a closed branch and the winding of (u, v) over it.
    ///
    /// # Preconditions
    /// The branch is closed.
    fn closure(&self) -> Closure {
        assert!(self.closed, "only a closed branch has a period");
        *self.closure.get_or_build(|| {
            let mut k = 0;
            loop {
                let chunk = self
                    .chunk(Direction::Ahead, k)
                    .expect("a closed branch returns to its seed, the precondition of its creation");
                if chunk.closes {
                    let last = chunk.nodes[chunk.nodes.len() - 1];
                    return Closure {
                        period: last.t,
                        winding_a: last.uv_a - self.seed.uv_a,
                        winding_b: last.uv_b - self.seed.uv_b,
                    };
                }
                k += 1;
            }
        })
    }

    /// On a closed branch: t on the first turn, in [0, period), and the whole number of turns from there to t.
    ///
    /// # Preconditions
    /// The branch is closed.
    fn first_turn(&self, t: f64) -> (f64, f64) {
        let p = self.closure().period;
        let local = representative_from(t, 0.0, p);
        (local, periods_between(local, t, p))
    }

    /// How far the branch reaches in `direction` towards `until`: `until` itself if it reaches it, otherwise the end
    /// of its guide (or of its pieces) with the reason. Traces and refines as far as needed: up to the span that holds
    /// `until`, none beyond it.
    ///
    /// # Cost
    /// O(1) per span up to `until` once built; otherwise the refinement of the spans up to there.
    fn reach(&self, direction: Direction, until: f64) -> (f64, Option<DomainLimit>) {
        let mut last: Option<&SpanPieces> = None;
        for span in self.spans_from(direction, 0, 0) {
            if direction.reaches(span.end(direction), until) {
                return (until, None);
            }
            last = Some(span);
        }
        let Some(last) = last else {
            // Not even the first span has a piece: the branch ends at its seed.
            return (self.seed.t, Some(DomainLimit::Singular));
        };
        // The guide ends with the last span of its chunk, and there the reason of the guide holds; every other end is
        // one of the exact points, within a span or at the start of the next one.
        let chunk = self
            .chunk(direction, last.chunk)
            .expect("the pieces of a chunk are refined from its guide");
        let limit = if !last.cut && last.node + 2 == chunk.nodes.len() {
            chunk.limit
        } else {
            None
        };
        (last.end(direction), Some(limit.unwrap_or(DomainLimit::Singular)))
    }

    /// The pieces of the curve over [t0, t1], per span of the guide, in the order of the parameter. A range within
    /// one span (a span of the curve, as the searches ask for its box) takes that span directly. A span takes part
    /// where it meets the range in more than a point.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the branch and is finite.
    ///
    /// # Cost
    /// The spans over the range, from the guide and its chunk that hold the end of each part nearer to the seed; one
    /// allocation.
    fn pieces(&self, t0: f64, t1: f64) -> Vec<Piece<'_>> {
        let (span, local, turns) = self.locate(t0);
        let offset = t0 - local;
        let (_, end) = span.spline.pieces.range();
        // The special case of a range within one span, which the general one below answers alike: a tie changes
        // nothing.
        if compare_exact(
            t1 - offset,
            end,
            "the end of a range against that of a span, the special case",
        ) != Ordering::Greater
        {
            return vec![Piece {
                spline: &span.spline,
                errors: &span.errors,
                lo: local,
                hi: t1 - offset,
                offset,
                turns,
            }];
        }
        let mut out = Vec::new();
        let mut add = |direction: Direction, offset: f64, turns: f64, lo: f64, hi: f64| {
            let near = match direction {
                Direction::Ahead => lo,
                Direction::Behind => hi,
            };
            let Some((k, i)) = self.span_index(direction, near) else {
                return;
            };
            for span in self.spans_from(direction, k, i) {
                let spline = &span.spline;
                let (a, b) = spline.pieces.range();
                // Ranges of the same parameter, intersected exactly: a touch is no part of the range.
                if let Some(part) = Range::new(a, b).meet_exact(Range::new(lo, hi))
                    && compare_exact(part.lo(), part.hi(), "the ends of an exact intersection of ranges")
                        == Ordering::Less
                {
                    out.push(Piece {
                        spline,
                        errors: &span.errors,
                        lo: part.lo(),
                        hi: part.hi(),
                        offset,
                        turns,
                    });
                }
                let beyond = match direction {
                    Direction::Ahead => {
                        compare_exact(
                            b,
                            hi,
                            "the end of a span against that of the range, of the same parameter",
                        ) != Ordering::Less
                    }
                    Direction::Behind => {
                        compare_exact(
                            a,
                            lo,
                            "the end of a span against that of the range, of the same parameter",
                        ) != Ordering::Greater
                    }
                };
                if beyond {
                    break;
                }
            }
        };
        if self.closed {
            let p = self.closure().period;
            let mut m = periods_up_to(0.0, t0, p);
            // A period that starts at the end of the range holds nothing of it but that end, which the period before
            // holds.
            while compare_exact(
                m * p,
                t1,
                "the start of a period against the end of the range: one that starts there holds only its end",
            ) == Ordering::Less
            {
                let offset = m * p;
                add(Direction::Ahead, offset, m, t0 - offset, t1 - offset);
                m += 1.0;
            }
        } else {
            // The seed lies at exactly 0, where both directions meet: a range that starts there has no part behind.
            if compare_exact(
                t0,
                0.0,
                "a parameter against the seed, which lies at exactly 0, where both directions meet",
            ) == Ordering::Less
            {
                add(
                    Direction::Behind,
                    0.0,
                    0.0,
                    t0,
                    smaller_exact(
                        t1,
                        0.0,
                        "a parameter against the seed, which lies at exactly 0, where both directions meet",
                    ),
                );
            }
            // A range that ends there has no part ahead: the pieces behind hold the seed at their end, and asking ahead
            // for the point would trace and refine the first span ahead for nothing.
            if compare_exact(
                t1,
                0.0,
                "a parameter against the seed, which lies at exactly 0, where both directions meet",
            ) == Ordering::Greater
            {
                add(
                    Direction::Ahead,
                    0.0,
                    0.0,
                    larger_exact(
                        t0,
                        0.0,
                        "a parameter against the seed, which lies at exactly 0, where both directions meet",
                    ),
                    t1,
                );
            }
        }
        out.sort_by(|x, y| {
            compare_exact(
                x.lo + x.offset,
                y.lo + y.offset,
                "starts of pieces, sorted exactly: a tolerance would not be transitive",
            )
        });
        out
    }

    /// The span of pieces that holds t, the parameter in it and the number of periods (on a closed branch): on a node
    /// of the guide the span of lower t, as [`Pieces::piece`] takes the piece before a node within a span. A t beyond
    /// the end of the reach of an open branch by at most the parameter resolution ([`same_parameter`]) is that end.
    ///
    /// # Preconditions
    /// t lies in the domain of the branch, or beyond its end by at most the parameter resolution.
    ///
    /// # Cost
    /// O(chunks up to t) and a binary search once the spans up to t are built; otherwise their refinement, and none
    /// beyond the span that holds t.
    fn locate(&self, t: f64) -> (&SpanPieces, f64, f64) {
        let (_, span, local, turns) = self.locate_along(t);
        (span, local, turns)
    }

    /// [`TracedBranch::locate`] with the direction of the span, for what its pieces are built from: the chunk of the
    /// guide in that direction with the index the span holds.
    ///
    /// # Preconditions
    /// As for [`TracedBranch::locate`].
    fn locate_along(&self, t: f64) -> (Direction, &SpanPieces, f64, f64) {
        let (direction, local, turns) = if self.closed {
            let (local, turns) = self.first_turn(t);
            (Direction::Ahead, local, turns)
        } else {
            (self.direction_of(t), t, 0.0)
        };
        if let Some(span) = self.span_holding(direction, local) {
            return (direction, span, local, turns);
        }
        // Beyond the reach in this direction: its end is the far end of the last span, or the seed where the
        // direction has no span, which the other direction holds.
        match self.spans_from(direction, 0, 0).last() {
            Some(end) => {
                let at = end.end(direction);
                if same_parameter(local, at) {
                    return (direction, end, at, turns);
                }
            }
            None if compare_exact(local, 0.0, "the seed at exactly 0, which is located itself") != Ordering::Equal
                && same_parameter(local, 0.0) =>
            {
                return self.locate_along(0.0);
            }
            None => {}
        }
        panic!("t = {t} lies beyond the reach of the branch");
    }

    /// The span of pieces in `direction` that holds t, see [`TracedBranch::locate`]; empty where the pieces end before
    /// t. On every node the span of lower t, also where it lies in the next chunk, so that the curve is the same
    /// at a node however the chunks divide the guide; where that span has no pieces, the other span holds the node at
    /// its end.
    fn span_holding(&self, direction: Direction, t: f64) -> Option<&SpanPieces> {
        let (k, i) = self.span_index(direction, t)?;
        let chunk = self.piece_chunk(direction, k)?;
        let span = self.span_in(direction, chunk, i)?;
        if direction == Direction::Behind {
            let node = self
                .chunk(direction, k)
                .expect("the pieces of a chunk are refined from its guide")
                .nodes[i + 1]
                .t;
            if compare_exact(t, node, "t against a node of the guide, the end of a span") == Ordering::Equal {
                let lower = if i + 1 < chunk.count {
                    self.span_in(direction, chunk, i + 1)
                } else {
                    self.piece_chunk(direction, k + 1)
                        .and_then(|next| self.span_in(direction, next, 0))
                };
                if let Some(lower) = lower {
                    return Some(lower);
                }
            }
        }
        span.holds(t).then_some(span)
    }

    /// The interpolated point and its derivatives up to `order` at t, in the space and order of the branch, (u, v)
    /// moved by the winding of the periods on a closed branch.
    fn joint(&self, t: f64, order: usize) -> [Joint; MAX_DERIVATIVE_ORDER + 1] {
        let (span, local, turns) = self.locate(t);
        let mut d = span.spline.pieces.derivatives_at(local, order);
        if compare_exact(turns, 0.0, "a whole number of periods") != Ordering::Equal {
            let c = self.closure();
            d[0].a = d[0].a + c.winding_a * turns;
            d[0].b = d[0].b + c.winding_b * turns;
        }
        d
    }
}

/// A point of the curve with its points in the parameter planes of both surfaces: the seven coordinates of a piece,
/// so that the curve and both curves in the parameter planes share their parameter.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Joint {
    xyz: Vec3,
    a: Vec2,
    b: Vec2,
}

/// The seven coordinates form a vector space, so that a piece converts between its Bézier points and the power basis.
impl VectorSpace for Joint {
    /// The origin in all seven coordinates.
    const ZERO: Joint = Joint {
        xyz: Vec3::ZERO,
        a: Vec2::ZERO,
        b: Vec2::ZERO,
    };
}

impl Add for Joint {
    type Output = Joint;

    fn add(self, o: Joint) -> Joint {
        Joint {
            xyz: self.xyz + o.xyz,
            a: self.a + o.a,
            b: self.b + o.b,
        }
    }
}

impl Sub for Joint {
    type Output = Joint;

    fn sub(self, o: Joint) -> Joint {
        Joint {
            xyz: self.xyz - o.xyz,
            a: self.a - o.a,
            b: self.b - o.b,
        }
    }
}

impl Mul<f64> for Joint {
    type Output = Joint;

    fn mul(self, s: f64) -> Joint {
        Joint {
            xyz: self.xyz * s,
            a: self.a * s,
            b: self.b * s,
        }
    }
}

/// The number of Bézier points of a piece of the guide between two nodes ([`GuideNode::uv_piece`]): those of a
/// quintic piece.
pub const GUIDE_PIECE_POINTS: usize = PIECE_POINTS;

/// Where a piece between two nodes crosses a line of a surface across which a derivative of the branch may jump
/// ([`TracedBranch::crossings_of_kinks`]).
#[derive(Clone, Copy, Debug)]
struct KinkCrossing {
    /// The surface of the line.
    side: Side,
    /// The line.
    line: Singularity,
    /// The parameter of the crossing on the piece, from 0 to 1.
    s: f64,
}

/// What [`TracedBranch::refine`] does with a piece between two nodes.
#[derive(Clone, Copy, Debug)]
enum PieceVerdict {
    /// The piece is part of the curve, with its deviation.
    Accepted(f64),
    /// A node at the exact point in its middle splits it.
    Refined,
    /// The pieces end at the node before it.
    Ended,
}

/// The verdict on a piece of the length `length` (in t) with the deviation `deviation` at its middle, empty where its
/// curves are not proven to lie in the domains of the surfaces ([`lies_in_domains`]), whose deviation is therefore not
/// measured. A deviation at [`FIT_ACCURACY`] has met it, and the refinement of the piece ends there; the shortest
/// piece, twice [`MARCH_MIN_STEP`], is a bound of the march. Both bounds are the decision, no measurement at their
/// edge. A piece at the shortest step between nodes held in the domains whose curve still leaves one beyond the
/// resolution is no error of the interpolation but a place where the data of its nodes do not fit together: the pieces
/// end at the node before it, as where an exact point cannot be found ([`DomainLimit::Singular`] at the end of the
/// reach).
fn piece_verdict(deviation: Option<f64>, length: f64) -> PieceVerdict {
    let met = deviation.is_some_and(|d| {
        compare_exact(
            d,
            FIT_ACCURACY,
            "a deviation against the accuracy it is to meet: a deviation at it has met it",
        ) != Ordering::Greater
    });
    let longer = compare_exact(
        length,
        2.0 * MARCH_MIN_STEP,
        "the length of a piece against the bound of the refinement",
    ) == Ordering::Greater;
    match (deviation, met || !longer) {
        (_, false) => PieceVerdict::Refined,
        (Some(d), true) => PieceVerdict::Accepted(d),
        (None, true) => PieceVerdict::Ended,
    }
}

/// True if the curves in the parameter planes of a and b of the piece with the Bézier points `points` lie in the
/// domains `domains` of a and b ([`Surface::held_at_ends`]), each end within the parameter resolution there: every
/// coordinate of the points within it proves it at once (the curve lies in the hull of its points); otherwise the
/// coordinate that reaches beyond is bounded as a polynomial ([`bernstein_within`]). False where a curve reaches beyond
/// by more, or where the bound decides nothing within the rounding of the resolution. An end at infinity, of a
/// surface without one there, costs nothing.
///
/// # Cost
/// Up to eight comparisons per Bézier point; a bound of one quintic where a hull reaches beyond, about a dozen halvings
/// near a touch of the end.
fn lies_in_domains(points: &Coefficients<Joint>, domains: &[Box2; 2]) -> bool {
    domains.iter().enumerate().all(|(side, domain)| {
        (0..2).all(|axis| {
            let coordinate: [f64; PIECE_POINTS] = points.map(|p| if side == 0 { p.a } else { p.b }.component(axis));
            let below = |end: f64, values: [f64; PIECE_POINTS]| {
                !end.is_finite()
                    || matches!(
                        bernstein_within(&values, end + parameter_resolution_at(end)),
                        BernsteinBound::Within
                    )
            };
            below(domain.max.component(axis), coordinate) && below(-domain.min.component(axis), coordinate.map(|x| -x))
        })
    })
}

/// The Bézier points of the quintic piece between two nodes over s ∈ [0, 1] (t from `n0.t` to `n1.t`): the point and
/// both points in the parameter planes after Hermite from their values and their first and second derivatives at both
/// nodes ([`hermite_points`]), so that neighbouring pieces join C2.
fn piece_points(n0: &GuideNode, n1: &GuideNode) -> Coefficients<Joint> {
    let at = |n: &GuideNode| {
        [
            Joint {
                xyz: n.position,
                a: n.uv_a,
                b: n.uv_b,
            },
            Joint {
                xyz: n.tangent,
                a: n.rate_a,
                b: n.rate_b,
            },
            Joint {
                xyz: n.curvature,
                a: n.accel_a,
                b: n.accel_b,
            },
        ]
    };
    hermite_points(n1.t - n0.t, at(n0), at(n1))
}

/// How far the piece between two nodes swings to and fro: by how much its control polygon turns ([`turning`]) beyond
/// the angle between its tangents at both nodes, times its length. Nothing where it bends one way in a plane, by
/// whatever angle, as a step of a branch does. A piece of the length l whose tangents both stand θ off the way between
/// its nodes swings by 10 · θ · l, one that has the curvature κ at both ends without turning by κ · l²: each time a
/// fixed multiple of how far the piece lies beside that way.
///
/// # Cost
/// The control polygon and the five angles between its legs and between the tangents; no allocation.
fn piece_swing(n0: &GuideNode, n1: &GuideNode) -> f64 {
    let points = piece_points(n0, n1);
    let turns = turning(points.windows(2).map(|leg| leg[1].xyz - leg[0].xyz));
    (turns - n0.direction().angle(n1.direction())) * n0.position.dist(n1.position)
}

/// The piece between two nodes in the power basis.
fn piece_polynomial(n0: &GuideNode, n1: &GuideNode) -> Coefficients<Joint> {
    power_form(&piece_points(n0, n1))
}

/// A span of a branch: the nodes of its refined guide and the quintic piece between each two ([`piece_points`]), see
/// the module: in the power basis, which the branch evaluates, and as the Bézier points after Hermite, which the data
/// take ([`TracedBranch::curves`]).
///
/// The Bézier points are kept beside the power basis, not converted back from it: the first and the last point of a
/// piece are its nodes themselves, so the data end at a node.
///
/// Invariant: `points` has one entry per piece of `pieces`, the Bézier points from which that piece was built.
/// Established by [`GuideSpline::new`].
///
/// # Cost
/// 8 bytes per node and 672 bytes per piece: 336 for its coefficients and 336 for its Bézier points.
#[derive(Debug)]
struct GuideSpline {
    pieces: Pieces<Joint>,
    points: Vec<Coefficients<Joint>>,
}

impl GuideSpline {
    /// The pieces between `nodes`.
    ///
    /// # Preconditions
    /// At least two nodes, t ascending strictly.
    fn new(nodes: &[GuideNode]) -> GuideSpline {
        let points: Vec<Coefficients<Joint>> = nodes.windows(2).map(|w| piece_points(&w[0], &w[1])).collect();
        GuideSpline {
            pieces: Pieces::from_bezier(nodes.iter().map(|n| n.t).collect(), &points),
            points,
        }
    }
}

/// The data of a branch over a range of it, as the search hands them on: the curve in space and its curves in the
/// parameter planes of both surfaces, NURBS curves of degree 5 over the same knots (see [`TracedBranch::curves`]).
///
/// Invariant: the three curves share one knot vector, have knots of multiplicity 3 inside (C2) and are bounded at both
/// ends of an open branch, periodic over its period on a closed one. Established by [`TracedBranch::curves`].
///
/// # Cost
/// 9 control points and 3 knots per node of the guide over the range (3 control points per curve), the knots shared:
/// about 0.3 KB per node.
#[derive(Clone, Debug)]
pub(crate) struct BranchCurves {
    /// The curve in space.
    pub(crate) curve: NurbsCurve,
    /// The curves in the parameter planes of a and b, with the parameter of `curve`.
    pub(crate) pcurves: [NurbsCurve2; 2],
}

impl TracedBranch {
    /// The branch of the intersection of the surfaces of `pair` through `seed`. `closed`: its creator saw the branch
    /// come back to the seed while tracing it.
    ///
    /// # Preconditions
    /// `seed` lies on both surfaces (as the corrector gives it) and they cut across there; if `closed`, tracing comes
    /// back to the seed.
    pub(crate) fn new(pair: SurfacePair, seed: GuidePoint, closed: bool) -> TracedBranch {
        for side in [Side::A, Side::B] {
            let uv = seed.uv(side);
            let on = pair.surface(side).eval(uv.x, uv.y);
            assert!(
                on.coincides(seed.position, LINEAR_RESOLUTION),
                "the seed of a branch lies on both surfaces, {} off on {side:?}",
                on.dist(seed.position)
            );
        }
        let seed = pair
            .node(seed, 0.0)
            .unwrap_or_else(|| panic!("the surfaces of a branch cut across at its seed {seed:?}"));
        TracedBranch::defined(pair, seed, closed, [None, None])
    }

    /// The branch of the definition, with nothing traced yet.
    fn defined(pair: SurfacePair, seed: GuideNode, closed: bool, zones: [Option<TouchZone>; 2]) -> TracedBranch {
        TracedBranch {
            pair,
            seed,
            closed,
            returns_to: None,
            zones,
            ahead: Arc::new(ChainCache::new()),
            behind: Arc::new(ChainCache::new()),
            pieces_ahead: ChainCache::new(),
            pieces_behind: ChainCache::new(),
            closure: Cache::new(),
            zone_ranges: Cache::new(),
            data: KeyedCache::new(),
        }
    }

    /// The same branch with zones of touch at its singular ends (behind, ahead), see [`TouchZone`]: the length in t
    /// from the end of the guide in which the surfaces only touch within the tolerance (where two branches cross, the
    /// root of the tolerance over the rate at which their normals turn apart), and the point where the branch ends.
    /// There the exact point is the foot of the guide on a, because the intersection is not defined more precisely
    /// than the tolerance; the corrector would be badly conditioned. Its creator knows the zones only after it has
    /// classified the singular points, and traces the branch again with them; the guide is the same up to its end.
    /// A creator that knows a crossing before it traces a branch towards it gives the zone with its end fixed from the
    /// start: the guide then ends there also where tracing passes the crossing (see [`TouchZone::end`]).
    ///
    /// In a direction where neither branch fixes the end of its zone, or both fix the same zone, the new branch shares
    /// the chunks of the guide of this one instead of tracing them again. The pieces are built anew, since the zones
    /// change them.
    ///
    /// # Preconditions
    /// The branch is open; a zone only at an end where it runs into a singular point or passes the fixed end of the
    /// zone within its length, that end on both surfaces within the tolerance.
    ///
    /// # Cost
    /// Two pointers where the guide is shared; nothing traced.
    pub(crate) fn with_touch_zones(&self, zones: [Option<TouchZone>; 2]) -> TracedBranch {
        assert!(!self.closed, "zones of touch belong to an open branch");
        let mut zoned = TracedBranch {
            returns_to: self.returns_to,
            ..TracedBranch::defined(self.pair.clone(), self.seed, false, zones)
        };
        // The guide depends on a zone only through its fixed end (and then its length).
        let fixed = |zone: Option<TouchZone>| zone.filter(|z| z.end.is_some());
        if fixed(self.zones[Direction::Behind.index()]) == fixed(zones[Direction::Behind.index()]) {
            zoned.behind = Arc::clone(&self.behind);
        }
        if fixed(self.zones[Direction::Ahead.index()]) == fixed(zones[Direction::Ahead.index()]) {
            zoned.ahead = Arc::clone(&self.ahead);
        }
        zoned
    }

    /// The zones of touch at the ends (behind, ahead), see [`TracedBranch::with_touch_zones`].
    pub(crate) fn touch_zones(&self) -> [Option<TouchZone>; 2] {
        self.zones
    }

    /// True if t lies in the zone of touch of the guide in `direction` ([`TracedBranch::zone_ranges`]): between the end
    /// of the guide there and the node at the border of the zone, each within the parameter resolution, which a
    /// measured t at a node of the guide may miss it by. False where the branch has no zone in that direction.
    ///
    /// # Cost
    /// O(1) once the ranges are found; finding them traces the guide to its ends ([`TracedBranch::zone_border`]).
    pub(crate) fn in_touch_zone(&self, direction: Direction, t: f64) -> bool {
        self.zone_ranges()[direction.index()].is_some_and(|(lo, hi)| Range::new(lo, hi).holds(t) == Placement::Within)
    }

    /// The point of the pieces at t.
    ///
    /// # Preconditions
    /// t lies in the domain of the branch, or beyond its end by at most the parameter resolution.
    pub(crate) fn eval(&self, t: f64) -> Vec3 {
        self.joint(t, 0)[0].xyz
    }

    /// The length of the branch if it is closed.
    pub(crate) fn period(&self) -> Option<f64> {
        self.closed.then(|| self.closure().period)
    }

    /// The part of [t0, t1] the branch reaches, with the reason where it ends at or before an end of the request: on
    /// an open branch where its pieces end in each direction ([`TracedBranch::reach`]); a closed branch everywhere.
    /// Traces and refines up to the ends of the request, none beyond.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN.
    pub(crate) fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if self.closed {
            return CurveDomain::unlimited(t0, t1);
        }
        // The seed lies at exactly 0, where both directions meet; the reach of a direction is `until` or a node short
        // of it, so each end of the domain lies within the request on its side. A request beyond the reach of the
        // branch leaves the two past each other: nothing of it lies on the branch.
        let (hi, end) = match compare_exact(
            t1,
            0.0,
            "a parameter against the seed, which lies at exactly 0, where both directions meet",
        ) {
            Ordering::Greater => self.reach(Direction::Ahead, t1),
            Ordering::Equal | Ordering::Less => (t1, None),
        };
        let (lo, start) = match compare_exact(
            t0,
            0.0,
            "a parameter against the seed, which lies at exactly 0, where both directions meet",
        ) {
            Ordering::Less => self.reach(Direction::Behind, t0),
            Ordering::Equal | Ordering::Greater => (t0, None),
        };
        CurveDomain {
            range: Range::checked(lo, hi),
            start,
            end,
        }
    }

    /// How far the pieces reach ahead towards `until` (see [`TracedBranch::reach`]): on a closed branch, whether its
    /// pieces go once around.
    pub(crate) fn reach_ahead(&self, until: f64) -> f64 {
        self.reach(Direction::Ahead, until).0
    }

    /// The range of the piece that holds t, between two nodes of the refined guide.
    ///
    /// # Preconditions
    /// t lies in the domain of the branch.
    pub(crate) fn piece_around(&self, t: f64) -> (f64, f64) {
        let (span, local, _) = self.locate(t);
        let i = span.spline.pieces.piece(local);
        let b = span.spline.pieces.breaks();
        let offset = t - local;
        (b[i] + offset, b[i + 1] + offset)
    }

    /// The exact point of the intersection at t: the point of the guide at t pulled onto both surfaces in the plane
    /// perpendicular to the tangent of the guide; in a zone of touch ([`TracedBranch::in_zone`]) the foot of the guide
    /// on a with the foot of that on b, a point of a within the tolerance of b. For checks, and outside a zone of
    /// touch for a seed on a branch where its guide has no node: in one the point is no seed, which lies on both
    /// surfaces.
    ///
    /// # Preconditions
    /// t lies in the domain of the branch, or beyond its end by at most the parameter resolution.
    ///
    /// # Errors
    /// [`SolveError`] if the corrector, or in a zone of touch a foot, does not converge.
    pub(crate) fn exact(&self, t: f64) -> Result<GuidePoint, SolveError> {
        let (direction, span, local, turns) = self.locate_along(t);
        let chunk = self
            .chunk(direction, span.chunk)
            .expect("the pieces of a span are built from the chunk of the guide with its index");
        let point = self.exact_on(&chunk.nodes, local)?;
        Ok(self.winded(point, turns))
    }

    /// A point of the branch moved by the winding of `turns` periods on a closed branch.
    fn winded(&self, point: GuidePoint, turns: f64) -> GuidePoint {
        if compare_exact(turns, 0.0, "a whole number of periods") == Ordering::Equal {
            return point;
        }
        let c = self.closure();
        GuidePoint {
            uv_a: point.uv_a + c.winding_a * turns,
            uv_b: point.uv_b + c.winding_b * turns,
            ..point
        }
    }

    /// Chunk `k` of the guide in `direction`, traced if it is not yet. Empty beyond the end of the branch, and behind
    /// on a closed branch.
    pub(crate) fn guide_chunk(&self, direction: Direction, k: usize) -> Option<&GuideChunk> {
        self.chunk(direction, k)
    }

    /// The largest deviation of the pieces from the exact intersection over [t0, t1]: of the pieces it touches.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the branch and is finite.
    pub(crate) fn deviation_over(&self, t0: f64, t1: f64) -> f64 {
        largest_exact(
            self.pieces(t0, t1)
                .iter()
                .flat_map(|p| p.errors[p.spline.pieces.pieces_over(p.lo, p.hi)].iter().copied()),
            0.0,
            "stored deviations, the largest of which bounds all; a tie changes nothing",
        )
    }

    /// The data of the branch over [t0, t1] (see [`BranchCurves`]): the pieces of its refined guide over the range,
    /// those at its ends cut to it (de Casteljau, [`Segment::subdivided`]), as NURBS curves of degree 5 with knots of
    /// multiplicity 3 at the nodes between them ([`Nurbs::from_c2_quintics`]), the curves in the parameter planes on
    /// the knots of the curve in space. An open branch ends at both ends of the range with `limits` (start, end); a
    /// closed one is periodic over its period, which `t0` and `t1` then are, its curves in the parameter planes moving
    /// by their windings per period. Its deviation is that of the pieces ([`TracedBranch::deviation_over`]).
    ///
    /// The pieces are the curve within the rounding of the conversion: a NURBS curve evaluates them by its basis
    /// functions where the branch evaluates them by Horner's scheme, both from the same Bézier points.
    ///
    /// A part of a piece within the parameter resolution of an end of the range is no piece of the data; a parameter of
    /// the range there is the end of the data. A range within the parameter resolution as a whole is the piece that
    /// holds its middle.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite, in the domain of the branch: an open branch reaches both; a closed one gives [0, period].
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the regularity of a curve cannot be proven (a curve in a parameter plane that
    /// nearly stands still, beside a pole); the other errors of [`Nurbs::from_c2_quintics`] do not occur, the nodes of
    /// a guide lying far more than the parameter resolution apart.
    ///
    /// # Cost
    /// The pieces over the range, built as far as they are not yet; once per range a conversion to Bézier form per
    /// piece and the proof of regularity of three curves ([`Nurbs::new`]), kept with the branch (about 0.3 KB per node
    /// and its extracted intervals); then a clone of the points per question.
    pub(crate) fn curves(&self, t0: f64, t1: f64, limits: [DomainLimit; 2]) -> Result<BranchCurves, NurbsError> {
        if limits != [DomainLimit::EndOfData; 2] {
            return self.placed_curves(t0, t1, limits, None, self.closed);
        }
        let key = (total_order_key(t0), total_order_key(t1));
        let data = self.data.get_or_build(key, || {
            self.placed_curves(t0, t1, limits, None, self.closed).map(Arc::new)
        })?;
        Ok(BranchCurves::clone(&data))
    }

    /// The data of the branch over [t0, t1] as an open curve, bounded at both ends with `limits` (start, end), whose
    /// ends are t0 and t1 themselves: on an open branch its data ([`TracedBranch::curves`]); on a closed one the part
    /// of the loop over the range, which may run across the seam, its curves in the parameter planes moving on by their
    /// windings there. E.g. a part of a loop from a crossing once around to it.
    ///
    /// # Preconditions
    /// As for [`TracedBranch::curves`] on an open branch; on a closed one t0 < t1, finite, at most a period apart.
    ///
    /// # Errors
    /// As for [`TracedBranch::curves`].
    ///
    /// # Cost
    /// As for [`TracedBranch::curves`]; on a closed branch not kept with it.
    pub(crate) fn open_curves(&self, t0: f64, t1: f64, limits: [DomainLimit; 2]) -> Result<BranchCurves, NurbsError> {
        if !self.closed {
            return self.curves(t0, t1, limits);
        }
        self.placed_curves(t0, t1, limits, Some((0.0, [t0, t1])), false)
    }

    /// [`TracedBranch::curves`], with the parameter of the data moved by `placement` (origin, [lo, hi]): t of the guide
    /// becomes t + origin, and the ends of the data are lo and hi themselves, which t0 + origin and t1 + origin give up
    /// to the rounding of the sum. Without a placement the data take t of the guide. Periodic over the range where
    /// `periodic` (a closed branch over its period), otherwise bounded at both ends with `limits`.
    ///
    /// # Preconditions
    /// As for [`TracedBranch::curves`]; lo and hi within the parameter resolution of t0 + origin and t1 + origin.
    ///
    /// # Errors
    /// As for [`TracedBranch::curves`].
    fn placed_curves(
        &self,
        t0: f64,
        t1: f64,
        limits: [DomainLimit; 2],
        placement: Option<(f64, [f64; 2])>,
        periodic: bool,
    ) -> Result<BranchCurves, NurbsError> {
        let origin = placement.map_or(0.0, |(origin, _)| origin);
        let (mut breaks, beziers, windings) = self.data_pieces(t0, t1, origin);
        if let Some((_, [lo, hi])) = placement {
            let last = breaks.len() - 1;
            breaks[0] = lo;
            breaks[last] = hi;
        }
        let [winding_a, winding_b] = windings;
        let closing = |winding: Vec2| periodic.then_some(winding);
        let curve = Nurbs::from_c2_quintics(
            &breaks,
            &beziers.iter().map(|q| q.map(|j| j.xyz)).collect::<Vec<_>>(),
            periodic.then_some(Vec3::ZERO),
        )?;
        let a = Nurbs::from_c2_quintics(
            &breaks,
            &beziers.iter().map(|q| q.map(|j| j.a)).collect::<Vec<_>>(),
            closing(winding_a),
        )?;
        let b = Nurbs::from_c2_quintics(
            &breaks,
            &beziers.iter().map(|q| q.map(|j| j.b)).collect::<Vec<_>>(),
            closing(winding_b),
        )?;
        let knots = Arc::new(curve.knots().with_parts_per_interval(SPANS_PER_PIECE));
        let (curve, a, b) = (curve.on_knots(&knots), a.on_knots(&knots), b.on_knots(&knots));
        let (curve, a, b) = if periodic {
            (curve, a, b)
        } else {
            (curve.bounded(limits), a.bounded(limits), b.bounded(limits))
        };
        Ok(BranchCurves { curve, pcurves: [a, b] })
    }

    /// The Bézier pieces of the data over [t0, t1] ([`TracedBranch::curves`]) with their breaks moved by `origin`, and
    /// the windings of the curves in the parameter planes per period of a closed branch: the pieces of the refined
    /// guide over the range, those at its ends cut to it, without a part of a piece within the parameter resolution of
    /// an end; a range within the parameter resolution as a whole the piece that holds its middle.
    ///
    /// # Preconditions
    /// As for [`TracedBranch::curves`], or for [`TracedBranch::open_curves`].
    ///
    /// # Cost
    /// The pieces over the range, built as far as they are not yet; a cut per piece at an end; two allocations.
    fn data_pieces(&self, t0: f64, t1: f64, origin: f64) -> (Vec<f64>, Vec<Coefficients<Joint>>, [Vec2; 2]) {
        let mut breaks: Vec<f64> = Vec::new();
        let mut beziers: Vec<Coefficients<Joint>> = Vec::new();
        let whole = |lo: f64, hi: f64| {
            compare_exact(lo, hi, "the ends of a part of a piece as cut from the range") == Ordering::Less
        };
        let short = is_sliver(t0, t1);
        let (from, to) = if short {
            // The piece that holds the middle of the range, whole.
            let (span, local, _) = self.locate((t0 + t1) / 2.0);
            let i = span.spline.pieces.piece(local);
            let b = span.spline.pieces.breaks();
            let offset = (t0 + t1) / 2.0 - local;
            (b[i] + offset, b[i + 1] + offset)
        } else {
            (t0, t1)
        };
        let windings = if self.closed {
            let c = self.closure();
            [c.winding_a, c.winding_b]
        } else {
            [Vec2::ZERO; 2]
        };
        for piece in self.pieces(from, to) {
            let pieces = &piece.spline.pieces;
            let b = pieces.breaks();
            let moved = Joint {
                xyz: Vec3::ZERO,
                a: windings[0] * piece.turns,
                b: windings[1] * piece.turns,
            };
            for i in pieces.pieces_over(piece.lo, piece.hi) {
                let lo = larger_exact(
                    b[i],
                    piece.lo,
                    "a break and the start of a range; a tie changes nothing",
                );
                let hi = smaller_exact(
                    b[i + 1],
                    piece.hi,
                    "a break and the end of a range; a tie changes nothing",
                );
                if !whole(lo, hi) || (!short && is_sliver(lo, hi)) {
                    continue;
                }
                let points = piece.spline.points[i];
                let cut = Segment::polynomial(b[i], b[i + 1], &points).subdivided(lo, hi);
                let mut bezier = [Joint::ZERO; PIECE_POINTS];
                for (slot, p) in bezier.iter_mut().zip(cut.hull()) {
                    *slot = p + moved;
                }
                if breaks.is_empty() {
                    breaks.push(lo + piece.offset + origin);
                }
                breaks.push(hi + piece.offset + origin);
                beziers.push(bezier);
            }
        }
        // The pieces reach the range, a precondition: a range beyond the reach of the branch has no data there.
        let reached = |end: Option<&f64>, at: f64| end.is_some_and(|&e| same_parameter(e, at));
        assert!(
            reached(breaks.first(), from + origin) && reached(breaks.last(), to + origin),
            "the data of a branch over [{from}, {to}] lie in its reach, got the pieces over {:?}",
            (breaks.first(), breaks.last())
        );
        (breaks, beziers, windings)
    }

    /// A parameter in the first piece of the data over [t0, t1] ([`TracedBranch::data_pieces`]) whose curve in space or
    /// in a parameter plane is not proven regular ([`Segment::unproven_regularity`]); empty where all are. The question
    /// the data over the range answer with [`NurbsError::Singular`] ([`TracedBranch::curves`]), asked of the pieces
    /// without building the data.
    ///
    /// # Preconditions
    /// As for [`TracedBranch::curves`].
    ///
    /// # Cost
    /// The pieces over the range, and the proof of regularity of three Bézier pieces per piece.
    pub(crate) fn first_unproven(&self, t0: f64, t1: f64) -> Option<f64> {
        let (breaks, beziers, _) = self.data_pieces(t0, t1, 0.0);
        beziers.iter().enumerate().find_map(|(i, q)| {
            let (lo, hi) = (breaks[i], breaks[i + 1]);
            Segment::polynomial(lo, hi, &q.map(|j| j.xyz))
                .unproven_regularity()
                .or_else(|| Segment::polynomial(lo, hi, &q.map(|j| j.a)).unproven_regularity())
                .or_else(|| Segment::polynomial(lo, hi, &q.map(|j| j.b)).unproven_regularity())
        })
    }

    /// The branch that continues the data of a branch of the intersection of the surfaces of `pair` (`curve` in
    /// space, `pcurves` on a and b) beyond their end `end` (0 the start, 1 the end), nothing traced yet, with the
    /// parameter t_end of that end: traced from the end with its 2-jet as the first node over the same parameter, t of
    /// the branch being the parameter of the data less t_end. Its data ([`TracedBranch::continued_data`]) start with
    /// that 2-jet: their first node is the position, the derivative and the second derivative of `curve` and of
    /// both `pcurves` at the end. A pure function of its arguments: the same question gives the same
    /// branch. The continuation closes at the far end of the data ([`DomainLimit::Loop`]), not at its own first node.
    ///
    /// # Preconditions
    /// The three curves are bounded at `end` (not continued), over one parameter, with the pcurves on a and b of
    /// `pair`.
    ///
    /// # Errors
    /// The reason of the end of the data where it is not [`DomainLimit::EndOfData`] (a pole, a singular point of the
    /// branch): beyond it there is nothing to continue.
    ///
    /// # Cost
    /// The 2-jets of the three curves at both ends of the data; tracing as far as it is asked, about 0.3 KB per node.
    pub(crate) fn continuing(
        pair: SurfacePair,
        curve: &NurbsCurve,
        pcurves: [&NurbsCurve2; 2],
        end: usize,
    ) -> Result<(TracedBranch, f64), DomainLimit> {
        let domain = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
        let range = domain.range.expect("data of a branch have a range");
        let (t_end, t_far, limit) = if end == 0 {
            (range.lo(), range.hi(), domain.start)
        } else {
            (range.hi(), range.lo(), domain.end)
        };
        match limit {
            Some(DomainLimit::EndOfData) => {}
            Some(other) => return Err(other),
            None => panic!("the data of a branch are bounded at the end that is continued, got a continued end {end}"),
        }
        // The node of the data at t, its 2-jet on the curve and on both pcurves, at t − t_end of the continuation.
        let node_at = |t: f64| {
            let jet = curve.derivatives_at(t, 2);
            let [a, b] = pcurves.map(|c| c.derivatives_at(t, 2));
            GuideNode {
                t: t - t_end,
                position: jet[0],
                tangent: jet[1],
                curvature: jet[2],
                uv_a: a[0],
                uv_b: b[0],
                rate_a: a[1],
                rate_b: b[1],
                accel_a: a[2],
                accel_b: b[2],
            }
        };
        let branch = TracedBranch {
            returns_to: Some(node_at(t_far)),
            ..TracedBranch::defined(pair, node_at(t_end), false, [None, None])
        };
        Ok((branch, t_end))
    }

    /// The data of a continuation ([`TracedBranch::continuing`], at the end `end` of data ending at t_end) over [at,
    /// target] (or [target, at]) in the parameter of the data, bounded at both ends ([`DomainLimit::EndOfData`]),
    /// whose ends are `at` and `target` themselves: from the end of the data (`at` = t_end), or from the end of a
    /// continuation before, which the data join C2, cut from the same branch.
    ///
    /// # Preconditions
    /// `at` lies at t_end or beyond it, as far as the branch reaches; `target` lies beyond `at` by more than the
    /// parameter resolution.
    ///
    /// # Errors
    /// The reason why the branch does not reach the target: the range of a surface ends (its reason, e.g.
    /// [`DomainLimit::EndOfData`] where a surface holds no data beyond), the surfaces stop meeting or touch
    /// ([`DomainLimit::Singular`]), it comes back to the data ([`DomainLimit::Loop`]); never a shorter continuation.
    /// [`DomainLimit::Singular`] also where the data are not proven regular.
    ///
    /// # Cost
    /// Tracing and refining the guide as far as it is not yet, and the data over the range.
    fn continued_data(&self, t_end: f64, end: usize, (at, target): (f64, f64)) -> Result<BranchCurves, DomainLimit> {
        let outwards = if end == 0 {
            Comparison::Less
        } else {
            Comparison::Greater
        };
        assert!(
            compare_parameters(target, at) == outwards && compare_parameters(at, t_end) != outwards.reverse(),
            "a continuation reaches beyond the end of the data, got {at} to {target} from {t_end} at end {end}"
        );
        let (from, reach) = (at - t_end, target - t_end);
        let (lo, hi) = if end == 0 { (reach, from) } else { (from, reach) };
        let found = self.domain(lo, hi);
        let (far, why) = if end == 0 { (lo, found.start) } else { (hi, found.end) };
        let reaches = found.range.is_some_and(|r| {
            let outer = if end == 0 { r.lo() } else { r.hi() };
            same_parameter(outer, far)
        });
        if !reaches {
            return Err(why.unwrap_or(DomainLimit::Singular));
        }
        let ends = if end == 0 { [target, at] } else { [at, target] };
        self.placed_curves(lo, hi, [DomainLimit::EndOfData; 2], Some((t_end, ends)), false)
            .map_err(|_| DomainLimit::Singular)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::test_support::{
        check_same_derivatives, same_curve, same_nurbs_curve, same_nurbs_curve2, same_pcurve, same_value, same_vector,
        same_vector2,
    };
    use pm_geometry::{Cone, Cylinder, Frame, Plane};
    use pm_numerics::PARAMETER_RESOLUTION;

    use crate::{GeometricAlgorithmsBlendSurface, GeometricAlgorithmsBlended};

    /// Whether two ways of computing the joints of a branch at one place give the same joints: the point in space and
    /// both points in the parameter planes and their derivatives the same vectors ([`same_vector`],
    /// [`same_vector2`]).
    fn same_joints(a: &[Joint], b: &[Joint]) -> bool {
        a.len() == b.len()
            && a.iter()
                .zip(b)
                .all(|(p, q)| same_vector(p.xyz, q.xyz) && same_vector2(p.a, q.a) && same_vector2(p.b, q.b))
    }

    /// Whether two ways of computing the curves of the data of a branch give the same curves ([`same_nurbs_curve`],
    /// [`same_nurbs_curve2`]).
    fn same_branch_curves(a: &BranchCurves, b: &BranchCurves) -> bool {
        same_nurbs_curve(&a.curve, &b.curve) && a.pcurves.iter().zip(&b.pcurves).all(|(p, q)| same_nurbs_curve2(p, q))
    }

    /// [`same_pcurve`] per curve of the pair.
    fn same_pcurves(a: &[PCurve; 2], b: &[PCurve; 2]) -> bool {
        a.iter().zip(b).all(|(p, q)| same_pcurve(p, q))
    }

    /// The line x = 2, y = 0 where the plane y = 0 cuts the cylinder of radius 2 about z, from its seed (2, 0, 0).
    fn line_of_a_plane_and_a_cylinder() -> TracedBranch {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel"),
        ));
        let cylinder = Surface::Cylinder(Cylinder::new(axis, 2.0));
        let position = Vec3::new(2.0, 0.0, 0.0);
        let uv = |s: &Surface| s.implicit().expect("analytic").uv_of(position, Vec2::ZERO);
        let seed = GuidePoint {
            position,
            uv_a: uv(&plane),
            uv_b: uv(&cylinder),
        };
        TracedBranch::new(SurfacePair::new(plane, cylinder, Some(Side::A)), seed, false)
    }

    /// A search may guess the place where a surface folds, e.g. beyond two rings where their loft has shrunk to a
    /// point: it has no normal there and no way along itself, so the corrector fails, as it does from any other bad
    /// guess.
    #[test]
    fn a_corrector_that_starts_where_a_surface_folds_fails() {
        // The radius 2 at z = 0 and 1 at z = 1, a cone with its point at z = 2, cut by the plane x = 0.5.
        let ring = |z: f64, radius: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
            pm_geometry::LoftSection::new(
                Curve::Circle(pm_geometry::Circle::new(frame, radius)),
                pm_geometry::SectionMap::Affine {
                    t_start: 0.0,
                    t_end: std::f64::consts::TAU,
                },
            )
        };
        let blend = pm_geometry::LoftBlend::new(&[0.0, 1.0]);
        let loft = pm_geometry::LoftSurface::new(vec![ring(0.0, 2.0), ring(1.0, 1.0)], blend);
        let frame = Frame::new(Vec3::new(0.5, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let (loft, plane) = (Surface::Loft(Arc::new(loft)), Surface::Plane(Plane::new(frame)));
        let near = Vec3::new(0.5, 1.2, 0.7);
        let on_plane = plane.uv_of(near, Vec2::ZERO).expect("analytic");
        let implicit = Some(Side::B);
        let pair = SurfacePair::new(loft, plane, implicit);
        // From the point itself, and from a good guess beside the point of the curve, where the corrector succeeds.
        assert!(pair.correct(near, Vec3::Y, Vec2::new(0.2, 2.0), on_plane).is_err());
        let found = pair
            .correct(near, Vec3::Y, Vec2::new(0.2, 0.7), on_plane)
            .expect("a good guess");
        assert!(found.position.dist(near) < 1e-9, "{:?}", found.position);
    }

    /// An end fixed for a zone ends the nodes of a chunk where it lies ahead of the first of them, or on it; where it
    /// lies behind, the guide did not run into it, and the nodes stay as they were.
    #[test]
    fn an_end_of_a_zone_ends_a_chunk_only_where_it_lies_ahead_of_its_first_node() {
        // The line of the plane and the cylinder from its seed.
        let branch = line_of_a_plane_and_a_cylinder();
        let seed = branch.seed;
        let sign = Direction::Ahead.sign();
        let at = |s: f64| GuidePoint {
            position: seed.position + seed.direction() * s,
            ..seed.point()
        };
        let zone = |end: GuidePoint| TouchZone {
            length: MARCH_MIN_STEP,
            foot: MARCH_MIN_STEP,
            end: Some(end),
        };
        // One unit behind the seed, against the direction of tracing: no node of a chunk that starts at the seed can
        // give way to it.
        let mut nodes = vec![seed];
        assert!(!branch.end_at(&mut nodes, zone(at(-1.0)), sign));
        assert_eq!(nodes.len(), 1, "as tracing left them");
        assert_eq!(nodes[0].position, seed.position);
        // Half a unit ahead: the chunk ends there.
        let mut nodes = vec![seed];
        assert!(branch.end_at(&mut nodes, zone(at(0.5)), sign));
        assert_eq!(nodes.len(), 2);
        assert!(
            nodes[1].position.dist(at(0.5).position) < 1e-12,
            "{:?}",
            nodes[1].position
        );
        // On the seed: the seed is the end, and no piece of no length follows it.
        let mut nodes = vec![seed];
        assert!(branch.end_at(&mut nodes, zone(seed.point()), sign));
        assert_eq!(nodes.len(), 1);
    }

    /// The nodes of a guide that runs towards the origin along y = x^(3/2) in the plane z = 0, at the distances `at`
    /// along x, with the tangent and the curvature that curve has there: the way of a cut into the corner where a
    /// circular round and a curvature-continuous one leave their common support. Everything else of a node is that of
    /// `like`.
    fn nodes_into_a_cusp(like: GuideNode, at: &[f64]) -> Vec<GuideNode> {
        nodes_on_an_arm(like, (1.0, 0.0), at)
    }

    /// [`nodes_into_a_cusp`] along y = `wide` · (x − `point`)^(3/2), an arm of the cusp whose point lies `point` before
    /// the origin on the x axis, at the distances `at` from that point.
    fn nodes_on_an_arm(like: GuideNode, (wide, point): (f64, f64), at: &[f64]) -> Vec<GuideNode> {
        let mut nodes: Vec<GuideNode> = Vec::new();
        for &x in at {
            let (slope, bend) = (1.5 * wide * sqrt(x), 0.75 * wide / sqrt(x));
            let speed = sqrt(1.0 + slope * slope);
            let position = Vec3::new(point + x, wide * x * sqrt(x), 0.0);
            nodes.push(GuideNode {
                t: nodes.last().map_or(0.0, |n| n.t + n.position.dist(position)),
                position,
                tangent: Vec3::new(-1.0, -slope, 0.0) * (1.0 / speed),
                curvature: Vec3::new(-slope, 1.0, 0.0) * (bend / (speed * speed * speed * speed)),
                ..like
            });
        }
        nodes
    }

    /// `node` with the tangent turned by `turn` in the plane z = 0 and the curvature `bend` across it: what the noise
    /// of two surfaces that all but touch makes of it.
    fn disturbed(node: GuideNode, turn: f64, bend: f64) -> GuideNode {
        let tangent = pm_numerics::Transform::from_rotation(Vec3::Z, turn).apply_direction(node.tangent);
        GuideNode {
            tangent,
            curvature: Vec3::Z.cross(tangent) * bend,
            ..node
        }
    }

    /// How far a guide through `nodes` leaves the curve y = x^(3/2), x ≥ 0, across its way along x at most.
    fn off_the_cusp(nodes: &[GuideNode]) -> f64 {
        let guide = GuideSpline::new(nodes);
        let (t0, t1) = guide.pieces.range();
        (0..=1000)
            .map(|k| guide.pieces.derivatives_at(t0 + (t1 - t0) * f64::from(k) / 1000.0, 0)[0].xyz)
            .map(|p| (p.y - p.x.max(0.0) * sqrt(p.x.max(0.0))).abs())
            .fold(0.0, f64::max)
    }

    /// The branch whose method is asked, any one, and the zone of an end at the origin that reaches `length` far.
    fn zone_at_the_origin(length: f64) -> (TracedBranch, TouchZone) {
        let branch = line_of_a_plane_and_a_cylinder();
        let end = GuidePoint {
            position: Vec3::ZERO,
            ..branch.seed.point()
        };
        let zone = TouchZone {
            length,
            foot: length,
            end: Some(end),
        };
        (branch, zone)
    }

    /// The distances from the corner at which the nodes of the guides of these tests lie, all in its zone.
    const TOWARDS_THE_CORNER: [f64; 6] = [2e-2, 7e-3, 2e-3, 7e-4, 3e-4, 5e-5];

    /// How far the zone of the corner reaches in these tests.
    const ZONE_OF_THE_CORNER: f64 = 3e-2;

    #[test]
    fn a_guide_runs_into_a_fixed_end_from_its_last_node_whose_jet_is_that_of_the_branch() {
        let (branch, zone) = zone_at_the_origin(ZONE_OF_THE_CORNER);
        let exact = nodes_into_a_cusp(branch.seed, &TOWARDS_THE_CORNER);
        let n = exact.len();
        let ended = |mut nodes: Vec<GuideNode>| {
            assert!(branch.end_at(&mut nodes, zone, Direction::Ahead.sign()));
            assert_eq!(nodes[nodes.len() - 1].position, Vec3::ZERO);
            nodes
        };
        // Nothing disturbed: every node stays, and the guide keeps to the curve.
        let whole = ended(exact.clone());
        assert_eq!(whole.len(), n + 1);
        assert!(off_the_cusp(&whole) < LINEAR_RESOLUTION, "{}", off_the_cusp(&whole));
        // The last node with the jet noise made of it beside the corner of two rounds: its place is right, its tangent
        // lies within the turn of a step off the way into the corner, and its curvature is that of a circle of some
        // nanometres. A guide through it swings away by many times the tolerance.
        let mut noisy = exact.clone();
        noisy[n - 1] = disturbed(exact[n - 1], 0.09, 2.4e5);
        let mut through = noisy.clone();
        through.push(GuideNode {
            t: noisy[n - 1].t + noisy[n - 1].position.length(),
            position: Vec3::ZERO,
            ..noisy[n - 1]
        });
        assert!(
            off_the_cusp(&through) > 10.0 * LINEAR_RESOLUTION,
            "{}",
            off_the_cusp(&through)
        );
        let kept = ended(noisy);
        assert_eq!(kept.len(), n, "the last node gives way");
        assert!(off_the_cusp(&kept) < LINEAR_RESOLUTION, "{}", off_the_cusp(&kept));
        // The two last nodes disturbed, the one before the last by less than what a step may turn: both give way.
        let mut noisy = exact.clone();
        noisy[n - 2] = disturbed(exact[n - 2], 0.05, 3e2);
        noisy[n - 1] = disturbed(exact[n - 1], -0.08, 1e4);
        let kept = ended(noisy);
        assert_eq!(kept.len(), n - 1, "both give way");
        assert!(off_the_cusp(&kept) < LINEAR_RESOLUTION, "{}", off_the_cusp(&kept));
    }

    #[test]
    fn a_node_outside_the_zone_of_a_fixed_end_does_not_give_way_to_it() {
        // The last node is disturbed, but the zone ends before it: there the corrector places the nodes.
        let (branch, zone) = zone_at_the_origin(TOWARDS_THE_CORNER[5] / 2.0);
        let mut nodes = nodes_into_a_cusp(branch.seed, &TOWARDS_THE_CORNER);
        let n = nodes.len();
        nodes[n - 1] = disturbed(nodes[n - 1], 0.09, 2.4e5);
        assert!(branch.end_at(&mut nodes, zone, Direction::Ahead.sign()));
        assert_eq!(nodes.len(), n + 1);
        // The noise begins at the third node and grows tenfold from node to node: the guide swings least from the
        // second one into the end, and that is what it does where the zone holds them all. Where the zone ends between
        // the third node and the fourth, it goes back no further than to the third.
        let mut noisy = nodes_into_a_cusp(branch.seed, &TOWARDS_THE_CORNER);
        let mut bend = 1e3;
        for node in &mut noisy[2..] {
            *node = disturbed(*node, 0.05, bend);
            bend *= 10.0;
        }
        for (reach, kept) in [(ZONE_OF_THE_CORNER, 2), (1.5e-3, 3)] {
            let (_, zone) = zone_at_the_origin(reach);
            let mut nodes = noisy.clone();
            assert!(branch.end_at(&mut nodes, zone, Direction::Ahead.sign()));
            assert_eq!(
                nodes.len(),
                kept + 1,
                "the nodes that stay and the end, for a zone of {reach}"
            );
        }
    }

    #[test]
    fn a_guide_that_turns_far_within_the_zone_of_a_fixed_end_still_runs_through_the_point_before_it() {
        // An arm of the cusp in which a round cuts a post that touches its support, traced where the range ends on the
        // crest. Its point, a corner the caller knows, lies in the zone; the end is where the gap of the surfaces along
        // the crest falls below the accuracy of its root, 2.2 thousandths beyond the corner. The arm turns by an angle
        // of 0.9 rad in the zone, each step of the guide by the 0.06 rad of a regular one, and the curvature of the
        // last node, next to the corner, would turn the last piece by 1 rad. A guide that ran into the end straight
        // from the border of the zone would turn least of all, and pass the corner by nearly two thousandths.
        const WIDE: f64 = 4.7;
        const CORNER: f64 = 2.2e-3;
        const TOWARDS_THE_POINT: [f64; 18] = [
            5.4e-2, 4.2e-2, 3.3e-2, 2.6e-2, 2.0e-2, 1.6e-2, 1.3e-2, 1.0e-2, 8.0e-3, 6.2e-3, 4.8e-3, 3.6e-3, 2.6e-3,
            1.8e-3, 1.2e-3, 6.6e-4, 3e-4, 6e-5,
        ];
        // The guide is a tenth of a millimetre long: its points at these places lie a tenth of the resolution apart.
        const PLACES: u32 = 100_000;
        let (branch, zone) = zone_at_the_origin(6e-2);
        let mut nodes = nodes_on_an_arm(branch.seed, (WIDE, CORNER), &TOWARDS_THE_POINT);
        let n = nodes.len();
        let last = nodes[n - 1];
        assert!(last.curvature.length() * last.position.length() > MARCH_MAX_ANGLE);
        assert!(branch.end_at(&mut nodes, zone, Direction::Ahead.sign()));
        assert_eq!(nodes[nodes.len() - 1].position, Vec3::ZERO);
        assert!(
            nodes.len() >= n,
            "no regular node gives way: {} of {n}",
            nodes.len() - 1
        );
        let guide = GuideSpline::new(&nodes);
        let (t0, t1) = guide.pieces.range();
        let beside = (0..=PLACES)
            .map(|k| t0 + (t1 - t0) * f64::from(k) / f64::from(PLACES))
            .map(|t| guide.pieces.derivatives_at(t, 0)[0].xyz.dist(Vec3::X * CORNER))
            .fold(f64::INFINITY, f64::min);
        assert!(beside < LINEAR_RESOLUTION, "{beside} beside the corner");
    }

    #[test]
    fn a_guide_that_stops_more_than_a_step_before_a_fixed_end_keeps_its_nodes() {
        // On a circle of radius 0.1 mm the last node lies 0.2 rad before the end, twice what a step may turn: the
        // branch bends that far, and every node before it would turn the guide more.
        const RADIUS: f64 = 0.1;
        let (branch, zone) = zone_at_the_origin(ZONE_OF_THE_CORNER);
        let mut nodes: Vec<GuideNode> = [0.5, 0.4, 0.3, 0.2]
            .iter()
            .map(|&angle| {
                let (sine, cosine) = pm_numerics::sin_cos(angle);
                GuideNode {
                    t: -RADIUS * angle,
                    position: Vec3::new(RADIUS * sine, RADIUS * (1.0 - cosine), 0.0),
                    tangent: Vec3::new(-cosine, -sine, 0.0),
                    curvature: Vec3::new(-sine, cosine, 0.0) * (1.0 / RADIUS),
                    ..branch.seed
                }
            })
            .collect();
        // Within the turn of a step off its tangent, as the first rule asks.
        let last = nodes[3];
        assert!(last.direction().angle(-last.position) < MARCH_MAX_ANGLE);
        assert!(last.curvature.length() * last.position.length() > MARCH_MAX_ANGLE);
        assert!(branch.end_at(&mut nodes, zone, Direction::Ahead.sign()));
        assert_eq!(nodes.len(), 5);
    }

    /// The loop where a cylinder of radius 50 about z meets one of radius 36 about x, 24.61 off the first axis in y, as
    /// an open branch from its point at x = 0, y = −50 on top: a chunk of the guide of many spans each way.
    fn crossed_cylinders() -> TracedBranch {
        let cup = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let tool = Frame::new(Vec3::new(0.0, -24.61, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let pair = SurfacePair::new(
            Surface::Cylinder(Cylinder::new(cup, 50.0)),
            Surface::Cylinder(Cylinder::new(tool, 36.0)),
            Some(Side::A),
        );
        let near = Vec3::new(0.0, -50.0, pm_numerics::sqrt(36.0 * 36.0 - 25.39 * 25.39));
        let uv = |side: Side| pair.surface(side).implicit().expect("analytic").uv_of(near, Vec2::ZERO);
        let (uv_a, uv_b) = (uv(Side::A), uv(Side::B));
        let normal = |side: Side, uv: Vec2| pair.surface(side).normal(uv.x, uv.y);
        let tangent = normal(Side::A, uv_a)
            .cross(normal(Side::B, uv_b))
            .normalized()
            .expect("they cut across");
        let seed = pair.correct(near, tangent, uv_a, uv_b).expect("the seed lies on both");
        TracedBranch::new(pair, seed, false)
    }

    /// The chain of the pieces of the branch of `curve` in `direction`.
    fn pieces_of(curve: &TracedBranch, direction: Direction) -> &ChainCache<PieceChunk> {
        match direction {
            Direction::Ahead => &curve.pieces_ahead,
            Direction::Behind => &curve.pieces_behind,
        }
    }

    /// t of the nodes of chunk 0 of the guide of `curve` in `direction`.
    fn first_nodes(curve: &TracedBranch, direction: Direction) -> Vec<f64> {
        let nodes = &curve.chunk(direction, 0).expect("a chunk").nodes;
        assert_eq!(
            nodes.len(),
            GUIDE_FIRST_CHUNK_STEPS + 1,
            "a first chunk of its full steps"
        );
        nodes.iter().map(|n| n.t).collect()
    }

    #[test]
    fn the_chunks_of_the_guide_double_their_steps_up_to_the_most_and_divide_the_same_nodes() {
        // The loop of the crossed cylinders, open: each way the chunks of 4, 8, 16, 32 and 64 steps, the last up to
        // where the guide comes back to its seed. Each chunk starts at the last node of the one before.
        let curve = crossed_cylinders();
        for direction in [Direction::Ahead, Direction::Behind] {
            let mut steps = GUIDE_FIRST_CHUNK_STEPS;
            let mut last: Option<GuideNode> = None;
            for k in 0.. {
                let Some(chunk) = curve.chunk(direction, k) else {
                    break;
                };
                assert_eq!(chunk.steps, steps, "{direction:?} chunk {k}");
                let ends = chunk.limit.is_some() || chunk.closes;
                assert!(ends || chunk.nodes.len() == steps + 1, "{direction:?} chunk {k}");
                if let Some(last) = last {
                    assert_eq!(chunk.nodes[0], last);
                }
                last = chunk.nodes.last().copied();
                steps = (2 * steps).min(GUIDE_CHUNK_STEPS);
            }
            assert_eq!(
                steps, GUIDE_CHUNK_STEPS,
                "{direction:?}: a branch of many steps reaches the most"
            );
        }
    }

    #[test]
    fn a_query_up_to_t_builds_no_pieces_beyond_the_span_that_holds_t() {
        for direction in [Direction::Ahead, Direction::Behind] {
            // Both ways to ask: the domain up to t, and the point at t.
            for asks_point in [false, true] {
                let curve = crossed_cylinders();
                let nodes = first_nodes(&curve, direction);
                let t = (nodes[2] + nodes[3]) / 2.0;
                if asks_point {
                    let _ = curve.eval(t);
                } else {
                    let d = curve.domain(t.min(0.0), t.max(0.0));
                    assert_eq!((d.start, d.end), (None, None), "{direction:?}: {d:?}");
                }
                let chunk = pieces_of(&curve, direction)
                    .built(0)
                    .expect("the first chunk of pieces");
                assert!(
                    chunk.spans.built(2).is_some() && chunk.spans.built(3).is_none(),
                    "{direction:?}, point {asks_point}: span 2 holds t, span 3 is not built"
                );
                assert!(pieces_of(&curve, direction).built(1).is_none());
                assert!(pieces_of(&curve, direction.opposite()).built(0).is_none());
            }
        }
    }

    #[test]
    fn the_pieces_of_a_range_that_ends_at_the_seed_are_those_behind_alone() {
        // A range behind the seed over several spans up to the seed: its pieces are those behind, and nothing ahead is
        // traced for the seed at its end. The general case is the range that reaches beyond the seed ahead, whose part
        // behind are the same pieces.
        let curve = crossed_cylinders();
        let nodes = first_nodes(&curve, Direction::Behind);
        let t0 = (nodes[2] + nodes[3]) / 2.0;
        let behind: Vec<(f64, f64)> = curve.pieces(t0, 0.0).iter().map(|p| (p.lo, p.hi)).collect();
        assert!(behind.len() > 1, "several spans: {behind:?}");
        assert!(curve.ahead.built(0).is_none(), "nothing traced ahead");
        assert!(pieces_of(&curve, Direction::Ahead).built(0).is_none());
        let ahead = first_nodes(&curve, Direction::Ahead)[1];
        let across: Vec<(f64, f64)> = curve.pieces(t0, ahead).iter().map(|p| (p.lo, p.hi)).collect();
        assert_eq!(&across[..behind.len()], &behind[..]);
    }

    #[test]
    fn pieces_built_span_by_span_are_those_built_in_one_go() {
        // In one go: the whole reach first. Span by span: from the seed outwards each way, one point per span, and
        // behind before ahead. Every point, derivative, box and deviation has the same values within the accuracy of a
        // measurement.
        let whole = crossed_cylinders();
        let range = whole
            .domain(f64::NEG_INFINITY, f64::INFINITY)
            .range
            .expect("the branch reaches beyond its seed");
        let stepwise = crossed_cylinders();
        let mut ts = Vec::new();
        for direction in [Direction::Behind, Direction::Ahead] {
            // The nodes of the first four chunks, the first of each but the first the last of the one before.
            let mut nodes = vec![0.0];
            for k in 0..4 {
                let chunk = stepwise.chunk(direction, k).expect("a loop of more than four chunks");
                nodes.extend(chunk.nodes[1..].iter().map(|n| n.t));
            }
            for w in nodes.windows(2) {
                let t = (w[0] + w[1]) / 2.0;
                assert!(same_joints(&stepwise.joint(t, 2), &whole.joint(t, 2)), "at {t}");
                ts.push(t);
                ts.push(w[1]);
            }
        }
        for &t in &ts {
            assert!(same_joints(&stepwise.joint(t, 2), &whole.joint(t, 2)), "at {t}");
        }
        let (lo, hi) = (range.lo(), range.hi());
        assert_eq!(stepwise.domain(lo, hi).range, Some(range));
        for w in ts.windows(2) {
            let (a, b) = if w[0] < w[1] { (w[0], w[1]) } else { (w[1], w[0]) };
            let (x, y) = (stepwise.deviation_over(a, b), whole.deviation_over(a, b));
            assert!(same_value(x, y), "over {w:?}: {x} against {y}");
        }
        // The data of the whole reach: the same curves.
        let ends = [DomainLimit::EndOfData; 2];
        let (x, y) = (
            stepwise.curves(lo, hi, ends).expect("regular"),
            whole.curves(lo, hi, ends).expect("regular"),
        );
        assert!(same_branch_curves(&x, &y));
    }

    #[test]
    fn a_node_of_the_guide_lies_in_the_span_of_lower_t_whatever_chunk_holds_it() {
        // As the pieces of a span take the piece before a node: ahead the span nearer to the seed, behind the one
        // farther from it. Its point is the node either way.
        let curve = crossed_cylinders();
        for (direction, span) in [(Direction::Ahead, 2), (Direction::Behind, 3)] {
            let t = first_nodes(&curve, direction)[3];
            let holding = curve.span_holding(direction, t).expect("the node lies on the branch");
            assert_eq!((holding.chunk, holding.node), (0, span), "{direction:?}");
            let (_, span, local, _) = curve.locate_along(t);
            assert_eq!((span.node, local), (holding.node, t));
        }
        // The last node of a chunk: ahead in its last span, behind in the first span of the next chunk.
        for (direction, chunk, span) in [
            (Direction::Ahead, 0, GUIDE_FIRST_CHUNK_STEPS - 1),
            (Direction::Behind, 1, 0),
        ] {
            let nodes = first_nodes(&curve, direction);
            let holding = curve
                .span_holding(direction, nodes[nodes.len() - 1])
                .expect("the end of the chunk");
            assert_eq!((holding.chunk, holding.node), (chunk, span), "{direction:?}");
        }
    }

    #[test]
    fn a_seed_belongs_ahead_exactly_where_the_reach_goes_on_ahead() {
        // The general case: the pieces ahead exist, the seed lies ahead and the reach goes on.
        let curve = line_of_a_plane_and_a_cylinder();
        assert_eq!(curve.direction_of(0.0), Direction::Ahead);
        assert_eq!(curve.reach(Direction::Ahead, 1.0), (1.0, None));
        // The first chunk ahead has nodes but no pieces, as where its refinement fails: simulated by building its
        // link of the pieces empty before anything asks for it. The reach ends the branch at the seed, and the seed
        // belongs behind, where it is evaluated.
        let ended = line_of_a_plane_and_a_cylinder();
        assert!(ended.pieces_ahead.get(0, |_| None).is_none());
        assert!(ended.chunk(Direction::Ahead, 0).is_some_and(|c| c.nodes.len() >= 2));
        assert_eq!(ended.direction_of(0.0), Direction::Behind);
        assert_eq!(ended.reach(Direction::Ahead, 1.0), (0.0, Some(DomainLimit::Singular)));
        let d = ended.domain(-1.0, 1.0);
        assert_eq!(
            (d.range, d.end),
            (Some(Range::new(-1.0, 0.0)), Some(DomainLimit::Singular))
        );
        assert!(ended.eval(0.0).dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-9);
    }

    /// The line x = z, y = 0 where the plane y = 0 cuts the cone of half angle π/4 about z with its apex at the
    /// origin, from its seed (1, 0, 1); ahead it ends at the apex, where the cone is singular.
    fn line_to_the_apex_of_a_cone() -> TracedBranch {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel"),
        ));
        let cone = Surface::Cone(Cone::new(axis, 0.0, std::f64::consts::FRAC_PI_4));
        let position = Vec3::new(1.0, 0.0, 1.0);
        let uv = |s: &Surface| s.implicit().expect("analytic").uv_of(position, Vec2::ZERO);
        let seed = GuidePoint {
            position,
            uv_a: uv(&plane),
            uv_b: uv(&cone),
        };
        TracedBranch::new(SurfacePair::new(plane, cone, Some(Side::A)), seed, false)
    }

    /// The reach of the line to the apex ahead: its end.
    fn end_of_the_reach(curve: &TracedBranch) -> f64 {
        let d = curve.domain(-1.0, 2.0);
        assert_eq!(
            d.end,
            Some(DomainLimit::Pole),
            "the line ends at the apex, a pole: {d:?}"
        );
        d.range.expect("the seed lies in the request").hi()
    }

    #[test]
    fn the_data_up_to_the_end_of_the_reach_end_there_with_its_reason() {
        let curve = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&curve);
        let data = curve
            .curves(t1 - 1.0, t1, [DomainLimit::EndOfData, DomainLimit::Pole])
            .expect("regular");
        let d = pm_geometry::CurveEval::domain(&data.curve, f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (d.range, d.end),
            (Some(Range::new(t1 - 1.0, t1)), Some(DomainLimit::Pole))
        );
    }

    /// The data of `curve` over [t0, t1], bounded at both ends where the data end, and their continuation beyond the
    /// end `end` up to `target`.
    fn continued(
        curve: &TracedBranch,
        (t0, t1): (f64, f64),
        end: usize,
        target: f64,
    ) -> (BranchCurves, Result<BranchCurves, DomainLimit>) {
        let data = curve.curves(t0, t1, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = &data.pcurves;
        let piece = TracedBranch::continuing(curve.pair.clone(), &data.curve, [a, b], end)
            .and_then(|(branch, t_end)| branch.continued_data(t_end, end, (t_end, target)));
        (data, piece)
    }

    #[test]
    fn the_pieces_answer_the_regularity_of_the_data_without_building_them() {
        // Over ranges of whole pieces, cut ones and one within a piece: the pieces are proven regular exactly where the
        // data over the range are (the general case, which builds and checks them), and the data are the same after.
        let curve = crossed_cylinders();
        for (t0, t1) in [(-2.5, 3.5), (0.0, 1.0), (-0.3, 0.2), (1.25, 1.2500001), (-6.0, 6.0)] {
            let data = curve.curves(t0, t1, [DomainLimit::EndOfData; 2]);
            assert_eq!(curve.first_unproven(t0, t1).is_none(), data.is_ok(), "[{t0}, {t1}]");
        }
    }

    #[test]
    fn a_continuation_around_a_loop_ends_where_it_comes_back_to_the_data_it_continues() {
        // The loop of the crossed cylinders, traced from its seed, comes back to it after a period. Data from 0.5 to
        // 3.5 continued ahead come back to their start at 0.5 + period: short of it the continuation reaches, beyond
        // it the branch would lie on the data again and ends there with a loop. Before, it ran on to its own first
        // node, a period beyond the end of the data.
        let curve = crossed_cylinders();
        let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(d.end, Some(DomainLimit::Loop), "{d:?}");
        let period = d.range.expect("the loop has a range").hi();
        let (_, short) = continued(&curve, (0.5, 3.5), 1, 0.5 + period - 1.0);
        assert!(short.is_ok(), "{:?}", short.err());
        let (_, beyond) = continued(&curve, (0.5, 3.5), 1, 0.5 + period + 1.0);
        assert_eq!(beyond.err(), Some(DomainLimit::Loop));
        // Behind, symmetrically: the data come back to their end at 3.5 − period.
        let (_, behind) = continued(&curve, (0.5, 3.5), 0, 3.5 - period - 1.0);
        assert_eq!(behind.err(), Some(DomainLimit::Loop));
    }

    /// How far the 2-jet of a continuation at its join with the data may come back from that of the data: the rounding
    /// of evaluating both curves from their control points, far below every tolerance.
    const JET_ROUNDING: f64 = 1e-9;

    #[test]
    fn a_continuation_starts_with_the_two_jet_of_the_data_and_ends_at_the_target() {
        // Both ends, each between two nodes of the guide: the end of the data is no node of their own guide.
        for (end, target) in [(1, 9.0), (0, -8.5)] {
            let (data, piece) = continued(&crossed_cylinders(), (-2.5, 3.5), end, target);
            let piece = piece.expect("the loop goes on far beyond");
            let t_end = if end == 0 { -2.5 } else { 3.5 };
            let d = pm_geometry::CurveEval::domain(&piece.curve, f64::NEG_INFINITY, f64::INFINITY);
            let expected = if end == 0 {
                Range::new(target, t_end)
            } else {
                Range::new(t_end, target)
            };
            assert_eq!(
                d.range,
                Some(expected),
                "end {end}: the parameter of the data, up to the target itself"
            );
            assert_eq!(
                (d.start, d.end),
                (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
            );
            // The point of the data is the control point at the join within the accuracy of a measurement; the point
            // and the derivatives come back from the control points up to the rounding of the evaluation.
            let jet = data.curve.derivatives_at(t_end, 2);
            let own = piece.curve.derivatives_at(t_end, 2);
            let at_join = |points: &[Vec3]| if end == 0 { points[points.len() - 1] } else { points[0] };
            assert!(
                same_vector(at_join(piece.curve.points()), jet[0]),
                "end {end}: the point of the data"
            );
            for k in 0..=2 {
                assert!(
                    own[k].coincides(jet[k], JET_ROUNDING),
                    "end {end}, derivative {k}: {:?} {:?}",
                    own[k],
                    jet[k]
                );
            }
            for side in 0..2 {
                let jet = data.pcurves[side].derivatives_at(t_end, 2);
                let own = piece.pcurves[side].derivatives_at(t_end, 2);
                let points = piece.pcurves[side].points();
                let at_join = if end == 0 { points[points.len() - 1] } else { points[0] };
                assert!(same_vector2(at_join, jet[0]), "end {end}, pcurve {side}");
                for k in 0..=2 {
                    assert!(
                        own[k].coincides(jet[k], JET_ROUNDING),
                        "end {end}, pcurve {side}, derivative {k}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_first_node_of_a_continuation_carries_the_derivative_of_the_data_and_steps_along_its_direction() {
        // The data of the loop end between two nodes of their guide, where their speed is not 1: the first node of the
        // continuation carries their derivative, for the C2 join, and its direction is that derivative normalized;
        // every step and every corrector takes the direction (a plane of a corrector with another normal is a bug), and
        // the continuation reaches the target.
        let curve = crossed_cylinders();
        let data = curve.curves(-2.5, 3.5, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = &data.pcurves;
        let (branch, t_end) =
            TracedBranch::continuing(curve.pair.clone(), &data.curve, [a, b], 1).expect("the end of the data");
        let first = branch.seed;
        assert_eq!(first.tangent, data.curve.derivatives_at(t_end, 1)[1]);
        assert!(
            !first.tangent.is_unit(),
            "the speed of the data there: {}",
            first.tangent.length()
        );
        let direction = first.direction();
        assert!(direction.is_unit());
        assert!(direction.cross(first.tangent).length() <= ANGULAR_RESOLUTION * first.tangent.length());
        let next = branch.chunk(Direction::Ahead, 0).expect("a chunk").nodes()[1];
        assert!(
            next.tangent.is_unit(),
            "a node tracing finds has a tangent of unit length"
        );
        assert!(branch.continued_data(t_end, 1, (t_end, 9.0)).is_ok());
    }

    #[test]
    fn the_same_continuation_twice_is_the_same_curve() {
        let (_, first) = continued(&crossed_cylinders(), (-2.5, 3.5), 1, 9.0);
        let (_, second) = continued(&crossed_cylinders(), (-2.5, 3.5), 1, 9.0);
        let (first, second) = (first.expect("reaches"), second.expect("reaches"));
        assert!(same_branch_curves(&first, &second));
    }

    /// How near the point of a continuation lies to the point of the branch traced from its seed at the same parameter:
    /// the parameters of the two guides differ by how their lengths were summed, a micrometre over the range.
    const SAME_PARAMETER_REACH: f64 = 1e-6;

    #[test]
    fn a_continuation_follows_the_branch_traced_from_its_seed() {
        // The general case: the branch over the whole range at once. The continuation of the data over a part of it is
        // the same intersection: its points lie on both surfaces as the corrector gives them, and on the branch.
        let whole = crossed_cylinders();
        for (end, target) in [(1, 9.0), (0, -8.5)] {
            let (_, piece) = continued(&whole, (-2.5, 3.5), end, target);
            let piece = piece.expect("reaches");
            let (lo, hi) = if end == 0 { (target, -2.5) } else { (3.5, target) };
            for k in 0..=16 {
                let t = pm_numerics::part_bound(lo, hi, 16, k);
                let p = piece.curve.eval(t);
                for (side, uv) in [(Side::A, piece.pcurves[0].eval(t)), (Side::B, piece.pcurves[1].eval(t))] {
                    let on = whole.pair.surface(side).eval(uv.x, uv.y);
                    assert!(
                        on.coincides(p, FIT_ACCURACY),
                        "end {end}, t = {t}: {} off {side:?}",
                        on.dist(p)
                    );
                }
                // The same parameter up to how the lengths of the two guides differ: the point of the whole branch at t
                // lies near.
                let q = whole.eval(t);
                assert!(
                    q.coincides(p, SAME_PARAMETER_REACH),
                    "end {end}, t = {t}: {} from the branch",
                    q.dist(p)
                );
            }
        }
    }

    #[test]
    fn a_continuation_beyond_a_pole_fails_with_the_pole() {
        let curve = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&curve);
        // From data that end before the apex: the trace runs into it.
        let (_, piece) = continued(&curve, (t1 - 1.0, t1 - 0.5), 1, t1 + 1.0);
        assert_eq!(piece.err(), Some(DomainLimit::Pole));
        // From data that end at the apex: nothing beyond to continue.
        let data = curve
            .curves(t1 - 1.0, t1, [DomainLimit::EndOfData, DomainLimit::Pole])
            .expect("regular");
        let [a, b] = &data.pcurves;
        let piece = TracedBranch::continuing(curve.pair.clone(), &data.curve, [a, b], 1)
            .and_then(|(branch, t_end)| branch.continued_data(t_end, 1, (t_end, t1 + 1.0)));
        assert_eq!(piece.err(), Some(DomainLimit::Pole));
    }

    #[test]
    fn tracing_from_a_trim_preserves_orientation_and_uses_its_own_speed() {
        use crate::GeometricAlgorithmsCurve;
        use pm_geometry::{Circle, Line, Line2};
        use pm_numerics::part_bounds;

        // The circular trim is tangent at (2, 0, 0) to the intersection line x = 2, y = 0.
        let branch = line_of_a_plane_and_a_cylinder();
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("perpendicular axes"),
            2.0,
        ));
        let [a, b] = [Side::A, Side::B].map(|side| {
            let surface = branch.pair.surface(side);
            let uv = surface.uv_of(circle.eval(0.0), Vec2::ZERO).expect("analytic");
            Carrier {
                surface,
                pcurve: PCurve::Line2(Line2::new(uv, Vec2::X)),
            }
        });
        for carriers in [[&a, &b], [&b, &a]] {
            for target in [-3.0, 3.0] {
                let found = circle.intersection_from(carriers, 0.0, target).expect("transverse");
                for share in part_bounds(0.0, 1.0, 8) {
                    let t = target * share;
                    let expected = Vec3::new(2.0, 0.0, t);
                    assert!(found.curve.eval(t).coincides(expected, FIT_ACCURACY));
                    for (carrier, path) in carriers.iter().zip(&found.pcurves) {
                        assert!(path.eval_on(carrier.surface, t).coincides(expected, FIT_ACCURACY));
                    }
                }
            }
        }
        let singular = |curve: &Curve, carriers| {
            assert_eq!(
                curve.intersection_from(carriers, 0.0, 1.0).err(),
                Some(DomainLimit::Singular)
            );
        };
        singular(&circle, [&a, &a]);
        singular(&Curve::Line(Line::new(circle.eval(0.0), Vec3::X)), [&a, &b]);
        singular(&Curve::Line(Line::new(Vec3::X, Vec3::Z)), [&a, &b]);
    }

    #[test]
    fn a_curve_that_goes_on_is_its_own_continuation() {
        // The line x = 2, y = 0 of the plane y = 0 and the cylinder of radius 2 about z: a closed form, which goes on
        // beyond any end, with its lines in both parameter planes. Nothing is traced.
        let branch = line_of_a_plane_and_a_cylinder();
        let (plane, cylinder) = (branch.pair.surface(Side::A), branch.pair.surface(Side::B));
        let line = Curve::Line(pm_geometry::Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Z));
        let on = |s: &Surface, z: f64| {
            s.implicit()
                .expect("analytic")
                .uv_of(Vec3::new(2.0, 0.0, z), Vec2::ZERO)
        };
        let lane = |s: &Surface| {
            let (p, q) = (on(s, 0.0), on(s, 1.0));
            PCurve::Line2(pm_geometry::Line2::new(p, q - p))
        };
        let carriers = [
            Carrier {
                surface: plane,
                pcurve: lane(plane),
            },
            Carrier {
                surface: cylinder,
                pcurve: lane(cylinder),
            },
        ];
        let continued = continued_on(&line, [&carriers[0], &carriers[1]], (1.0, 5.0)).expect("a line goes on");
        assert_eq!(continued.curve, line);
        assert_eq!(
            continued.pcurves,
            [carriers[0].pcurve.clone(), carriers[1].pcurve.clone()]
        );
    }

    #[test]
    fn a_closed_form_with_a_fitted_curve_on_a_surface_is_continued_with_that_curve_held_over_the_continuation() {
        // A circle of radius 4 on the sphere of radius 5 about the origin, in a plane tilted from the ground by 0.6:
        // no latitude, so its curve on the sphere has no closed form and is fitted over [0, 1]. Beyond its knots that
        // fit runs on along its extension, off the sphere; continued to 2.5 the answer holds the circle on the sphere
        // over the whole continuation. The general case, measured against the surfaces: every point of the answer.
        let tilt = Vec3::new(0.0, sin(0.6), pm_numerics::cos(0.6));
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            5.0,
        ));
        let plane = Surface::Plane(Plane::new(Frame::new(tilt * 3.0, tilt, Vec3::X).expect("not parallel")));
        let circle = Curve::Circle(pm_geometry::Circle::new(
            Frame::new(tilt * 3.0, tilt, Vec3::X).expect("not parallel"),
            4.0,
        ));
        let lane = |s: &Surface| crate::create::pcurve_on(&circle, s, 0.0, 1.0, false).expect("fitted").0;
        let on_sphere = lane(&sphere);
        assert!(matches!(on_sphere, PCurve::Nurbs2(_)), "fitted: {on_sphere:?}");
        let carriers = [
            Carrier {
                surface: &sphere,
                pcurve: on_sphere.clone(),
            },
            Carrier {
                surface: &plane,
                pcurve: lane(&plane),
            },
        ];
        let off = |pcurve: &PCurve, surface: &Surface, t: f64| {
            let uv = pcurve.eval(t);
            surface.eval(uv.x, uv.y).dist(circle.eval(t))
        };
        assert!(
            off(&on_sphere, &sphere, 2.5) > 100.0 * FIT_ACCURACY,
            "the fit leaves the sphere beyond its knots"
        );
        let continued = continued_on(&circle, [&carriers[0], &carriers[1]], (1.0, 2.5)).expect("a circle goes on");
        assert_eq!(continued.curve, circle);
        for k in 0..=CONTINUATION_SAMPLES {
            let t = pm_numerics::part_bound(1.0, 2.5, CONTINUATION_SAMPLES, k);
            for (pcurve, carrier) in continued.pcurves.iter().zip(&carriers) {
                let d = off(pcurve, carrier.surface, t);
                assert!(d <= 2.0 * FIT_ACCURACY, "{d:e} off {} at {t}", carrier.surface);
            }
        }
    }

    /// The places at which a continuation is measured against its surfaces: the ends and the middles of as many parts.
    const CONTINUATION_SAMPLES: usize = 16;

    #[test]
    fn the_data_of_a_branch_go_on_as_their_continuation() {
        // The general case through the curves of an edge: the data in space and in both parameter planes, bounded where
        // the data end. The same values as the continuation of the data themselves.
        let branch = crossed_cylinders();
        let (data, piece) = continued(&branch, (-2.5, 3.5), 1, 9.0);
        let piece = piece.expect("reaches");
        let [a, b] = data.pcurves;
        let carriers = [
            Carrier {
                surface: branch.pair.surface(Side::A),
                pcurve: PCurve::Nurbs2(Arc::new(a)),
            },
            Carrier {
                surface: branch.pair.surface(Side::B),
                pcurve: PCurve::Nurbs2(Arc::new(b)),
            },
        ];
        let curve = Curve::Nurbs(Arc::new(data.curve));
        let continued = continued_on(&curve, [&carriers[0], &carriers[1]], (3.5, 9.0)).expect("reaches");
        assert!(same_curve(&continued.curve, &Curve::Nurbs(Arc::new(piece.curve))));
        let [pa, pb] = piece.pcurves;
        assert!(same_pcurves(
            &continued.pcurves,
            &[PCurve::Nurbs2(Arc::new(pa)), PCurve::Nurbs2(Arc::new(pb))]
        ));
        // Within the data nothing is continued: the curve itself.
        let within = continued_on(&curve, [&carriers[0], &carriers[1]], (0.0, 3.5)).expect("within the data");
        assert_eq!(within.curve, curve);
        // The carriers in the other order (the lanes of an edge in the order of its faces, a mirror image): n_b × n_a
        // points against the parameter of the data, and the pair is taken the other way round, with the same values.
        let swapped = continued_on(&curve, [&carriers[1], &carriers[0]], (3.5, 9.0)).expect("reaches either way");
        assert!(same_curve(&swapped.curve, &continued.curve));
        assert!(same_pcurves(
            &swapped.pcurves,
            &[continued.pcurves[1].clone(), continued.pcurves[0].clone()]
        ));
    }

    /// The data of the crossed cylinders over [−2.5, 3.5] with their curves on both surfaces as the carriers of an
    /// edge.
    fn edge_of_data() -> (TracedBranch, Curve, [PCurve; 2]) {
        let branch = crossed_cylinders();
        let data = branch.curves(-2.5, 3.5, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = data.pcurves;
        let curve = Curve::Nurbs(Arc::new(data.curve));
        (
            branch,
            curve,
            [PCurve::Nurbs2(Arc::new(a)), PCurve::Nurbs2(Arc::new(b))],
        )
    }

    #[test]
    fn a_continuation_from_beyond_the_end_of_the_data_within_the_resolution_is_that_from_the_end() {
        // The end of the data a rounding beyond is the end: nothing of the request from there lies on the data, and
        // they end before it at the end of their data, which the continuation goes on from. The general case is the
        // request from the end itself.
        let (branch, curve, [pa, pb]) = edge_of_data();
        let carriers = [
            Carrier {
                surface: branch.pair.surface(Side::A),
                pcurve: pa,
            },
            Carrier {
                surface: branch.pair.surface(Side::B),
                pcurve: pb,
            },
        ];
        let beside = 3.5_f64.next_up().next_up();
        assert!(same_parameter(beside, 3.5));
        let from_beside = continued_on(&curve, [&carriers[0], &carriers[1]], (beside, 9.0)).expect("reaches");
        let from_the_end = continued_on(&curve, [&carriers[0], &carriers[1]], (3.5, 9.0)).expect("reaches");
        assert!(same_curve(&from_beside.curve, &from_the_end.curve));
        assert!(same_pcurves(&from_beside.pcurves, &from_the_end.pcurves));
        assert_ne!(
            from_beside.curve, curve,
            "a continuation, not the data that end before the target"
        );
    }

    #[test]
    #[should_panic(expected = "a curve is continued from a parameter at which it and the curves of its carriers")]
    fn a_continuation_from_beyond_the_end_of_the_data_is_a_violated_precondition() {
        let (branch, curve, [pa, pb]) = edge_of_data();
        let carriers = [
            Carrier {
                surface: branch.pair.surface(Side::A),
                pcurve: pa,
            },
            Carrier {
                surface: branch.pair.surface(Side::B),
                pcurve: pb,
            },
        ];
        let _ = continued_on(&curve, [&carriers[0], &carriers[1]], (4.5, 9.0));
    }

    /// A curve on the blend of the box with its data over x in [0, 10] alone
    /// ([`crate::surface_test_support::box_blend_without_window`]), in its parameter plane one quintic piece over t in
    /// [0, 10] whose u reaches the end of the data, 10, at its second control point and runs along it: the boxes of its
    /// pieces reach that end long before the curve does, so its held range stops short of t = 10. With the blend and
    /// that curve in its parameter plane, the carrier on either side.
    fn curve_along_the_end_of_a_blend() -> (Curve, Surface, PCurve) {
        const U: [f64; 6] = [0.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let blend = crate::surface_test_support::box_blend_without_window();
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(U[k], 0.3 + 0.1 * k as f64));
        let pcurve = PCurve::Nurbs2(Arc::new(
            pm_geometry::NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
                .expect("regular")
                .bounded([DomainLimit::EndOfData; 2]),
        ));
        let curve = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(blend.clone(), pcurve.clone())));
        (curve, blend, pcurve)
    }

    #[test]
    fn a_curve_on_a_surface_is_continued_from_an_end_its_held_range_stops_short_of() {
        // A valid call: the curve is evaluated at its end t = 10, where its held range, proven over boxes, stopped
        // short; the precondition asks the point, not the range, and nothing aborts. The blend ends there, so nothing
        // continues it.
        let (curve, blend, pcurve) = curve_along_the_end_of_a_blend();
        let carrier = Carrier {
            surface: &blend,
            pcurve,
        };
        let held = curve.held_range().expect("held over most of the round");
        assert_eq!(held.holds(10.0), Placement::Beyond);
        assert!(continued_on(&curve, [&carrier, &carrier], (10.0, 12.0)).is_err());
    }

    #[test]
    #[should_panic(expected = "a curve is continued from a parameter at which it and the curves of its carriers")]
    fn a_continuation_of_a_curve_on_a_surface_from_beyond_where_it_is_evaluated_is_a_violated_precondition() {
        let (curve, blend, pcurve) = curve_along_the_end_of_a_blend();
        let carrier = Carrier {
            surface: &blend,
            pcurve,
        };
        let _ = continued_on(&curve, [&carrier, &carrier], (10.5, 12.0));
    }

    #[test]
    fn data_that_end_at_a_pole_have_no_continuation() {
        let branch = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&branch);
        let data = branch
            .curves(t1 - 1.0, t1, [DomainLimit::EndOfData, DomainLimit::Pole])
            .expect("regular");
        let [a, b] = data.pcurves;
        let carriers = [
            Carrier {
                surface: branch.pair.surface(Side::A),
                pcurve: PCurve::Nurbs2(Arc::new(a)),
            },
            Carrier {
                surface: branch.pair.surface(Side::B),
                pcurve: PCurve::Nurbs2(Arc::new(b)),
            },
        ];
        let curve = Curve::Nurbs(Arc::new(data.curve));
        let continued = continued_on(&curve, [&carriers[0], &carriers[1]], (t1, t1 + 1.0));
        assert_eq!(continued.err(), Some(DomainLimit::Pole));
    }

    /// A round of radius 3 between the crossed cylinders along the data of their branch over [−2.5, 3.5], inside the
    /// cup and outside the tool: an intersection edge bounded where its data end, continued by the intersection beyond
    /// them; without the continuation where `continued` is false.
    fn round_along_the_data_of_a_branch(continued: bool) -> pm_geometry::BlendSurface {
        round_along_a_branch((-2.5, 3.5), continued)
    }

    /// A round of radius 3 between the crossed cylinders along their branch over `range`, its edge the data of the
    /// branch over [−2.5, 3.5]: [`round_along_the_data_of_a_branch`] for that range, and for a range beyond it a
    /// piece that lies on the continuation of its edge alone.
    ///
    /// # Preconditions
    /// A range beyond the data only with the continuation.
    fn round_along_a_branch(range: (f64, f64), continued: bool) -> pm_geometry::BlendSurface {
        use pm_geometry::{BlendSection, BlendStart, BlendSupport, BlendSurface, Law, NormalSide};
        let branch = crossed_cylinders();
        let data = branch.curves(-2.5, 3.5, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = data.pcurves;
        let (pa, pb) = (PCurve::Nurbs2(Arc::new(a)), PCurve::Nurbs2(Arc::new(b)));
        // Where the round starts on both cylinders: on the curves of the branch there.
        let [sa0, sb0] = branch
            .curves(range.0, range.1, [DomainLimit::EndOfData; 2])
            .expect("regular")
            .pcurves;
        let seeds = [sa0.eval(range.0), sb0.eval(range.0)];
        let (sa, sb) = (
            branch.pair.surface(Side::A).clone(),
            branch.pair.surface(Side::B).clone(),
        );
        let edge = Curve::Nurbs(Arc::new(data.curve));
        let continuation = IntersectionContinuation::new(edge.clone(), [(sa.clone(), pa), (sb.clone(), pb)]);
        BlendSurface::new_continued(
            BlendSupport::Surface(sa, NormalSide::Negative),
            BlendSupport::Surface(sb, NormalSide::Positive),
            Arc::new(BlendSection::circular(Law::Constant(3.0))),
            edge,
            range,
            BlendStart::Edge(seeds),
            continued.then(|| Arc::new(continuation) as Arc<dyn pm_geometry::Continuation>),
        )
        .expect("a ball of radius 3 fits between the cylinders along the branch")
    }

    /// The plane y + z = 10, which holds the centres of the balls of [`crate::surface_test_support::box_blend`], and
    /// that round with its data over x in [0, 10] alone: they cut along the line x of the round at 45°, (x, 2 − √2,
    /// 8 + √2). The data of the cut over [−3, 3] from its middle at x = 5, with their curves on both surfaces, in the
    /// order (plane, round).
    fn the_cut_of_a_plane_through_a_round_with_its_data_over_a_window() -> (CurveContinuation, [Surface; 2]) {
        use crate::surface_test_support::{box_blend_without_window, plane};
        let cutting = plane(
            Vec3::new(0.0, 2.0, 8.0),
            Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero"),
        );
        let round = box_blend_without_window();
        let position = Vec3::new(5.0, 2.0 - std::f64::consts::SQRT_2, 8.0 + std::f64::consts::SQRT_2);
        let uv = |s: &Surface| {
            let (uv, distance) = s.project(
                position,
                Box2::new(
                    Vec2::new(0.0, -std::f64::consts::PI),
                    Vec2::new(10.0, std::f64::consts::PI),
                ),
            );
            assert!(distance < 1e-9, "the seed lies on the surface, {distance} off");
            uv
        };
        let seed = GuidePoint {
            position,
            uv_a: cutting.uv_of(position, Vec2::ZERO).expect("a plane holds the point"),
            uv_b: uv(&round),
        };
        let implicit = implicit_side(&cutting, &round);
        let branch = TracedBranch::new(SurfacePair::new(cutting.clone(), round.clone(), implicit), seed, false);
        let data = branch.curves(-3.0, 3.0, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = data.pcurves;
        let known = CurveContinuation {
            curve: Curve::Nurbs(Arc::new(data.curve)),
            pcurves: [PCurve::Nurbs2(Arc::new(a)), PCurve::Nurbs2(Arc::new(b))],
        };
        (known, [cutting, round])
    }

    /// Beyond the data of the round the cut goes on on more data of the round from its definition: a target 5 beyond
    /// the end of the data of the cut lies 2 beyond those of the round. The continuation lies on the plane and on the
    /// round, a cylinder of radius 2 about the line of the centres (x, 2, 8), and reaches past the data of the round.
    #[test]
    fn a_cut_continued_beyond_the_data_of_a_blend_surface_goes_on_on_more_of_its_data() {
        let (known, [cutting, round]) = the_cut_of_a_plane_through_a_round_with_its_data_over_a_window();
        let continuation = IntersectionContinuation::new(
            known.curve.clone(),
            [(cutting, known.pcurves[0].clone()), (round, known.pcurves[1].clone())],
        );
        for end in [0, 1] {
            let target = if end == 0 { -8.0 } else { 8.0 };
            let beyond = continuation
                .beyond(None, end, target)
                .expect("the round goes on as it is defined");
            let (t0, t1) = if end == 0 { (target, -3.0) } else { (3.0, target) };
            let mut x_range = (f64::INFINITY, f64::NEG_INFINITY);
            for k in 0..=50 {
                let p = beyond.curve.eval(t0 + (t1 - t0) * f64::from(k) / 50.0);
                assert!((p.y + p.z - 10.0).abs() < 1e-6, "on the plane: {p:?}");
                let off_axis = Vec2::new(p.y - 2.0, p.z - 8.0).length();
                assert!((off_axis - 2.0).abs() < 1e-6, "on the round: {p:?}");
                x_range = (x_range.0.min(p.x), x_range.1.max(p.x));
            }
            assert!(
                x_range.0 < -1.0 || x_range.1 > 11.0,
                "past the data of the round, x in [0, 10]: {x_range:?}"
            );
        }
    }

    /// An answer is cut from the lowest level of the surfaces that reaches its target: the same question gives the same
    /// answer whether a farther one, which needs more data of the round, was asked before or after it.
    #[test]
    fn a_continuation_on_more_data_answers_the_same_whatever_was_asked_before() {
        let (known, [cutting, round]) = the_cut_of_a_plane_through_a_round_with_its_data_over_a_window();
        let make = || {
            IntersectionContinuation::new(
                known.curve.clone(),
                [
                    (cutting.clone(), known.pcurves[0].clone()),
                    (round.clone(), known.pcurves[1].clone()),
                ],
            )
        };
        let (near_first, far_first) = (make(), make());
        let near = near_first.beyond(None, 1, 4.5).expect("within the data of the round");
        let far = near_first.beyond(None, 1, 8.0).expect("on more of its data");
        let far_again = far_first.beyond(None, 1, 8.0).expect("on more of its data");
        let near_again = far_first.beyond(None, 1, 4.5).expect("within the data of the round");
        assert!(same_curve(&near.curve, &near_again.curve));
        assert!(same_pcurves(&near.pcurves, &near_again.pcurves));
        assert!(same_curve(&far.curve, &far_again.curve));
        assert!(same_pcurves(&far.pcurves, &far_again.pcurves));
        // From an answer before, as the pieces of a support are asked one after the other.
        let after_near = near_first.beyond(Some(&near), 1, 8.0).expect("on more of its data");
        let after_near_again = far_first
            .beyond(Some(&near_again), 1, 8.0)
            .expect("on more of its data");
        assert!(same_curve(&after_near.curve, &after_near_again.curve));
    }

    #[test]
    fn a_blend_along_the_data_of_a_branch_extends_beyond_them_the_same_whatever_was_extended_before() {
        let b = round_along_the_data_of_a_branch(true);
        // Beyond both ends of the data of the edge, at once and in steps: the same pieces of the edge, the same
        // chunks; the narrower window keeps its values in the wider one, within the accuracy of a measurement.
        let at_once = b.extended(-9.0, 10.0);
        let in_steps = b.extended(-4.0, 5.0).extended(-4.0, 10.0).extended(-9.0, 6.0);
        let ((a0, a1), (b0, b1)) = (in_steps.data_range(), at_once.data_range());
        assert!(
            same_value(a0, b0) && same_value(a1, b1),
            "{:?} against {:?}",
            (a0, a1),
            (b0, b1)
        );
        let (lo, hi) = at_once.data_range();
        assert!(
            lo < -9.0 && hi > 10.0,
            "the data reach the window beyond the edge: {:?}",
            (lo, hi)
        );
        for k in 0..=200 {
            let u = lo + (hi - lo) * f64::from(k) / 200.0;
            check_same_derivatives(
                &in_steps.derivatives(u, 0.3, 2),
                &at_once.derivatives(u, 0.3, 2),
                &format!("at {u}"),
            );
        }
        let narrow = b.extended(-4.0, 5.0);
        let (nlo, nhi) = narrow.data_range();
        for k in 0..=64 {
            let u = nlo + (nhi - nlo) * f64::from(k) / 64.0;
            check_same_derivatives(
                &at_once.derivatives(u, 0.3, 2),
                &narrow.derivatives(u, 0.3, 2),
                &format!("at {u}"),
            );
        }
        // One surface, with data over more or less of it.
        assert_eq!(at_once, b);
        assert_eq!(in_steps, narrow);
        // Without the continuation the data of the blend end where those of the edge end, for that reason: the edge has
        // no data beyond, not the blend no cross section.
        let bare = round_along_the_data_of_a_branch(false).extended(-9.0, 10.0);
        let d = bare.domain(pm_numerics::Box2::new(Vec2::new(-9.0, -1.0), Vec2::new(10.0, 1.0)));
        assert_eq!(d.limit(pm_geometry::SurfaceSide::UMin), Some(DomainLimit::EndOfData));
        assert_eq!(d.limit(pm_geometry::SurfaceSide::UMax), Some(DomainLimit::EndOfData));
        assert_eq!((d.range.min.x, d.range.max.x), (-2.5, 3.5));
    }

    #[test]
    fn the_ball_through_a_point_beyond_the_data_of_the_edge_lies_on_its_continuation() {
        // The round along the data of the branch over [−2.5, 3.5] searches the ball centred at a point, its foot on the
        // edge, within its range grown by its length, [−8.5, 9.5]: a point of the branch at t = 5 lies beyond the data,
        // on the continuation, and its foot there is the point itself. Without the continuation the search ends at the data with that reason; a
        // point beyond the grown range has no foot within it.
        use pm_geometry::{Blended, SectionThroughError};
        let branch = crossed_cylinders();
        let p = branch.eval(5.0);
        let continued = Blended::new(round_along_the_data_of_a_branch(true)).expect("a blend");
        let Surface::Blend(b) = &continued.surface else {
            unreachable!("a blend surface")
        };
        let u = continued.ball_through(p, 0.5).expect("the foot on the continuation");
        assert!(u > 3.5 && u < 9.5, "beyond the data, within the grown range: {u}");
        assert!(
            b.edge_derivatives(u, 0).at(0).dist(p) < 1e-6,
            "the foot is the point itself: {u}"
        );
        // The edge as the blend reads it: on the data the curve itself, beyond them the continuation, which reaches
        // the grown range; without a continuation the course ends with the data.
        assert_eq!(continued.edge_point(b.edge(), 0.5), b.edge().eval(0.5));
        assert!(continued.edge_point(b.edge(), u).dist(p) < 1e-6);
        // Its tangent likewise: the derivative of the curve on the data, that of the branch on the continuation.
        assert_eq!(continued.edge_derivative(b.edge(), 0.5), b.edge().derivative(0.5));
        let along = continued.edge_derivative(b.edge(), u).normalized().expect("regular");
        let chord = (branch.eval(5.0 + 1e-4) - branch.eval(5.0 - 1e-4))
            .normalized()
            .expect("regular");
        assert!(along.dist(chord) < 1e-5, "{along:?} against the chord {chord:?}");
        let grown = b.edge_domain(-8.5, 9.5);
        assert_eq!(
            (grown.range.map(|r| (r.lo(), r.hi())), grown.start, grown.end),
            (Some((-8.5, 9.5)), None, None)
        );
        let bare = Blended::new(round_along_the_data_of_a_branch(false)).expect("a blend");
        let Surface::Blend(plain) = &bare.surface else {
            unreachable!("a blend surface")
        };
        let ends = plain.edge_domain(-8.5, 9.5);
        assert_eq!(
            (ends.start, ends.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
        assert_eq!(
            bare.ball_through(p, 0.5),
            Err(SectionThroughError::Ends(DomainLimit::EndOfData))
        );
        assert_eq!(
            continued.ball_through(branch.eval(12.0), 0.5),
            Err(SectionThroughError::Solve(pm_numerics::SolveError::Beyond))
        );
    }

    #[test]
    fn the_ball_through_a_point_is_found_on_a_round_that_lies_on_the_continuation_of_its_edge_alone() {
        // The round of the branch over [5, 5.6], beyond the data of its edge, which end at 3.5: a piece that runs on
        // along the continued edge. Its grown range [4.4, 6.2] does not meet the data, and the foot of a point of the
        // branch there is searched on the continuation alone: the point itself, at the same place as the round along
        // the data finds it, whose grown range holds it (the general case). Before, the search took the data of the
        // edge within the grown range for granted and aborted.
        use pm_geometry::{Blended, SectionThroughError};
        let branch = crossed_cylinders();
        let p = branch.eval(5.3);
        let beyond = Blended::new(round_along_a_branch((5.0, 5.6), true)).expect("a blend");
        let Surface::Blend(b) = &beyond.surface else {
            unreachable!("a blend surface")
        };
        assert!(
            b.edge().domain(4.4, 6.2).range.is_none(),
            "the data of the edge end before"
        );
        let u = beyond.ball_through(p, 5.1).expect("the foot on the continuation");
        assert!(u > 5.0 && u < 5.6, "{u}");
        assert!(
            b.edge_derivatives(u, 0).at(0).dist(p) < 1e-6,
            "the foot is the point itself"
        );
        let along_the_data = Blended::new(round_along_the_data_of_a_branch(true)).expect("a blend");
        let general = along_the_data
            .ball_through(p, 3.0)
            .expect("the foot on the continuation");
        assert!((u - general).abs() < 1e-9, "{u} against {general}");
        // A point of the branch beyond the grown range has no foot within it.
        assert_eq!(
            beyond.ball_through(branch.eval(9.0), 5.3),
            Err(SectionThroughError::Solve(pm_numerics::SolveError::Beyond))
        );
    }

    #[test]
    fn the_ball_through_a_point_whose_foot_lies_within_the_resolution_beyond_the_data_is_their_end() {
        // The round along the data of the branch over [−2.5, 3.5]: a point 1 off the edge in the plane normal to it at
        // a parameter t beyond the end of the data at 3.5, searched from 0.5. Where the foot lies within the linear
        // resolution beyond the end (the distance is stationary there within it), the end is the foot, over the whole
        // width of that tolerance: a foot 2.25·10⁻⁸ beyond the data of an edge failed where main found it, since
        // Newton, bounded at the end, cannot reach it (a round along a cylinder through a revolved teardrop), and one
        // 3.12·10⁻⁷ beyond (the rim of a radial bore through a half torus). A foot clearly beyond lies on the
        // continuation, one clearly before on the data.
        use pm_geometry::Blended;
        use pm_numerics::LINEAR_RESOLUTION;
        let blended = Blended::new(round_along_the_data_of_a_branch(true)).expect("a blend");
        let Surface::Blend(b) = &blended.surface else {
            unreachable!("a blend surface")
        };
        let end = 3.5;
        let speed = b.edge_derivatives(end, 1).at(1).length();
        let point_with_foot_at = |t: f64| {
            let d = b.edge_derivatives(t, 1);
            let normal = d.at(1).cross(Vec3::Z).normalized().expect("the edge is not vertical");
            d.at(0) + normal
        };
        for share in [2.25e-3, 3.12e-2, 0.9] {
            // The foot `share` of the linear resolution beyond the end, as a length along the edge.
            let t = end + share * LINEAR_RESOLUTION / speed;
            let u = blended.ball_through(point_with_foot_at(t), 0.5);
            assert_eq!(
                u,
                Ok(end),
                "a foot {share} of the resolution beyond the end of the data"
            );
        }
        let beyond = blended
            .ball_through(point_with_foot_at(end + 0.5), 0.5)
            .expect("the foot on the continuation");
        assert!((beyond - (end + 0.5)).abs() < 1e-6, "on the continuation: {beyond}");
        let before = blended
            .ball_through(point_with_foot_at(end - 0.5), 0.5)
            .expect("the foot on the data");
        assert!((before - (end - 0.5)).abs() < 1e-6, "on the data: {before}");
    }

    /// The data of `branch` over [t0, t1] with their curves on both surfaces, bounded at both ends.
    fn triple(branch: &TracedBranch, t0: f64, t1: f64) -> CurveContinuation {
        let data = branch.curves(t0, t1, [DomainLimit::EndOfData; 2]).expect("regular");
        let [a, b] = data.pcurves;
        CurveContinuation {
            curve: Curve::Nurbs(Arc::new(data.curve)),
            pcurves: [PCurve::Nurbs2(Arc::new(a)), PCurve::Nurbs2(Arc::new(b))],
        }
    }

    #[test]
    fn two_traces_from_one_seed_over_adjacent_ranges_are_one_curve() {
        // Two intersections of the same pair from the same seed, each over its own range (two faces of one surface, cut
        // apart at the seed): the same curve, joined, as the data of one trace over both ranges (the general case).
        let (behind, ahead) = (
            triple(&crossed_cylinders(), -2.5, 0.0),
            triple(&crossed_cylinders(), 0.0, 3.5),
        );
        assert!(behind.continues(&ahead, 1));
        let joined = behind.joined(&ahead, 1).expect("regular");
        let whole = triple(&crossed_cylinders(), -2.5, 3.5);
        for k in 0..=24 {
            let t = pm_numerics::part_bound(-2.5, 3.5, 24, k);
            let (p, q) = (joined.curve.eval(t), whole.curve.eval(t));
            assert!(p.coincides(q, 1e-12), "at {t}: {} apart", p.dist(q));
        }
        // From another seed the trace runs on another parameter line: not the same curve, as two intersection curves of
        // different seeds were not.
        let elsewhere = {
            let branch = crossed_cylinders();
            let seed = branch.exact(1.0).expect("a point of the branch");
            TracedBranch::new(branch.pair.clone(), seed, false)
        };
        let other = triple(&elsewhere, -1.0, 2.5);
        assert!(!behind.continues(&other, 1));
    }

    #[test]
    fn a_request_beyond_the_reach_holds_nothing_of_the_branch() {
        let curve = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&curve);
        let d = curve.domain(t1 + 1.0, t1 + 2.0);
        assert_eq!((d.range, d.start, d.end), (None, None, Some(DomainLimit::Pole)));
        // A request that starts at the end of the reach keeps that point.
        assert_eq!(curve.domain(t1, t1 + 1.0).range, Some(Range::point(t1)));
    }

    #[test]
    fn a_parameter_beyond_the_end_of_the_reach_within_the_resolution_is_the_end() {
        // Two ulp beyond the end, as a station a + (b − a) · n / n may round: the point, curves and derivatives of
        // the end itself. The general case is the end; the parameter beside it is the special one.
        let curve = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&curve);
        let beside = t1.next_up().next_up();
        assert!(beside > t1 && same_parameter(beside, t1));
        assert_eq!(curve.eval(beside), curve.eval(t1));
        assert_eq!(curve.joint(beside, 2), curve.joint(t1, 2));
        // The seed of a branch whose chunk ahead has no pieces is its end ahead: a parameter just above it is the
        // seed.
        let ended = line_of_a_plane_and_a_cylinder();
        assert!(ended.pieces_ahead.get(0, |_| None).is_none());
        assert_eq!(ended.eval(PARAMETER_RESOLUTION / 2.0), ended.eval(0.0));
    }

    #[test]
    #[should_panic(expected = "lies beyond the reach of the branch")]
    fn a_parameter_beyond_the_end_of_the_reach_by_more_than_the_resolution_is_a_bug() {
        let curve = line_to_the_apex_of_a_cone();
        let t1 = end_of_the_reach(&curve);
        let _ = curve.eval(t1 + 1e-3);
    }
}

#[cfg(test)]
#[path = "march_tests.rs"]
mod scenarios;
