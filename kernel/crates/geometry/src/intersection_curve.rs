//! The intersection curve of two surfaces: the branch of their intersection through a seed point, as far as it
//! reaches. Its points are found by tracing, which belongs to its definition: the guide, the points of the branch,
//! grows in chunks as far as someone evaluates the curve, each chunk only from its predecessor. The curve is evaluated
//! through a joint fit of the curve and both curves in the parameter planes, which grows in the same chunks. So the
//! curve is continued as far as its branch reaches without anyone extending it, and stays the same immutable object.
//!
//! **Tracing a branch.** A step from a node: the tangent T = n_a × n_b / |n_a × n_b| (with n_a, n_b the normals of a
//! and b), the curvature vector κ = α · n_a + β · n_b with α + c · β = κ_a and c · α + β = κ_b (c = n_a · n_b, κ_a and
//! κ_b the normal curvatures of a and b along T); the step width h = [`MARCH_MAX_ANGLE`] / |κ|, at most so large that
//! (u, v) of each surface changes in each direction by at most 1 / [`MARCH_STEPS_PER_SPAN`] of the width of its span;
//! the predictor p = x + h · T + h²/2 · κ with (u, v) from the displacement by the derivatives of both surfaces; the
//! corrector pulls p onto both surfaces in the plane through p perpendicular to T. A step is halved where the corrector
//! does not converge, moves p further than h · [`MARCH_MAX_ANGLE`] (it would have found another branch) or the tangent
//! turns by more than [`MARCH_MAX_ANGLE`]. Ahead runs along n_a × n_b, behind against it; (u, v) run on across the seam
//! of a periodic surface (unrolled).
//!
//! **The end of a branch**: where its predictor crosses the bound of the range of a surface, at the point of the
//! bound, with the reason of the surface there; where the step falls below [`MARCH_MIN_STEP`] ([`DomainLimit::Singular`]),
//! at the critical point of the distance of both surfaces near the last node if Newton finds it within the step;
//! beyond the model space ([`DomainLimit::ModelExtent`]); and where it comes back to its seed (a node nearer to the
//! seed than the next step width, after the branch had been further than two step widths away, with a tangent within
//! [`MARCH_MAX_ANGLE`] of that at the seed): a closed branch then ends exactly on the seed at t = period, an open one
//! with [`DomainLimit::Loop`].
//!
//! **Reduction.** A plane, a cylinder, a sphere, the half of a cone or a torus with R > r can enter by its signed
//! distance instead of its parametrization (`implicit`): the corrector then solves two unknowns, (u, v) on the other
//! surface, and (u, v) on the implicit surface follows from the point in closed form, unrolled to the previous one.
//! A condition on the parameters of the implicit surface (a side of its search region) is solved with all four.
//!
//! Deviations, where the documentation leaves the choice open:
//! - The end at the bound of the range of a surface is found where the predictor crosses it, not where Newton
//!   shortens a step to it: Newton shortens a step only within its iterations and then often does not converge, which
//!   the halving would take for a singular point.
//! - An open branch ends when it comes back to its seed ([`DomainLimit::Loop`]) and every branch at the edge of the
//!   model space ([`DomainLimit::ModelExtent`]), instead of running on around its loop or to infinity: so tracing
//!   ends however far someone asks, e.g. for the whole range of the curve. Beyond one loop an open branch would only
//!   repeat its points.
//! - The fit of a chunk is one B-spline of seven coordinates (the point and both points in the parameter planes)
//!   instead of three B-splines with the same knots: one evaluation of the basis gives all three.
//! - Zones where the surfaces touch near an end of a branch are not part of the definition: they join with the
//!   crossings of branches, which the intersection of surfaces does not resolve yet.

use std::cell::Cell;
use std::fmt;
use std::hash::Hasher;
use std::sync::Arc;

use pm_cache::{Cache, ChainCache};
use pm_numerics::{
    ANGULAR_RESOLUTION, BitHash, Box2, Box3, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, MODEL_EXTENT, Newton,
    PARAMETER_RESOLUTION, SolveError, TARGET_DIVISOR, Transform, Vec2, Vec3, sin,
};

use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, PCurveDerivatives};
use crate::domain::{CurveDomain, DomainLimit, SurfaceSide};
use crate::ellipse::quadrature_length;
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::fit::{End, FIT_ACCURACY, Joint, fit, joint_at};
use crate::normal_cone::NormalCone;
use crate::nurbs::Nurbs;
use crate::pcurve::PCurve;
use crate::periodic::unroll;
use crate::surface::Surface;

/// The largest turn of the tangent per step of tracing, in rad. The predictor of second order then meets the branch
/// within about h · θ²/6 ≈ h/600, Newton needs few steps, and the corrector may move p by h · θ = h/10, sixty times
/// more than expected, before the step counts as a jump to another branch. A full circle gets about 63 nodes, dense
/// enough for the start knots of a cubic fit.
pub const MARCH_MAX_ANGLE: f64 = 0.1;

/// The smallest step of tracing, in mm: [`MIN_FEATURE_FACTOR`] times the linear resolution, the minimum size at the
/// smallest tolerance. A branch that needs shorter steps runs into a singular point or through a narrow pass below the
/// minimum size, and no topology may exist below it.
pub const MARCH_MIN_STEP: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// The fewest steps with which tracing crosses a span of each surface. So every span holds at least one inner node,
/// and a shape within a span cannot vanish between two nodes whose tangents happen to match.
pub const MARCH_STEPS_PER_SPAN: f64 = 2.0;

/// The most steps in a chunk of the guide. At the full turn per step a chunk is about a full circle (2π /
/// [`MARCH_MAX_ANGLE`] ≈ 63): an intersection of the size of a face needs one or two chunks, and tracing runs at
/// most one chunk further than needed.
pub const GUIDE_CHUNK_STEPS: usize = 64;

/// How many step widths a branch must have been away from its seed before a node near the seed counts as its return.
/// Two: right after the seed the next node lies one step width away and would count as a return; at two the branch
/// has left the neighbourhood the closing step covers.
const RETURN_DISTANCE_STEPS: f64 = 2.0;

/// The target of the corrector, in mm: Newton stops when every residual is below it. Two orders of magnitude below
/// [`FIT_ACCURACY`] (three below the linear resolution), so that the exact points a fit is measured against are
/// accurate enough; two above the spacing of `f64` numbers at the edge of the model space (about 10⁻¹⁰ mm), so that
/// Newton reaches it.
pub const CORRECTOR_TARGET: f64 = FIT_ACCURACY / TARGET_DIVISOR;

/// The residual a solved point reaches at least, in units of the spacing of `f64` numbers at the size of its
/// coordinates: the sums of the residual round each by about one unit in the last place, and a few of them add up.
const CORRECTOR_ROUNDING: f64 = 16.0;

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

    /// The side after swapping the roles of a and b if `swapped`.
    fn swapped_if(self, swapped: bool) -> Side {
        if swapped { self.other() } else { self }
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

    /// The point moved by `placement`, with a and b swapped if `swapped`; (u, v) stay, because transformed surfaces
    /// keep their parametrization.
    fn placed(self, placement: &Transform, swapped: bool) -> GuidePoint {
        let (uv_a, uv_b) = if swapped {
            (self.uv_b, self.uv_a)
        } else {
            (self.uv_a, self.uv_b)
        };
        GuidePoint {
            position: placement.apply_point(self.position),
            uv_a,
            uv_b,
        }
    }
}

/// A point of the guide: where tracing found the branch, with its derivatives.
///
/// # Cost
/// 144 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideNode {
    /// The length of the guide from the seed, negative behind it: each step counted as the arc of a circle with the
    /// turn of the tangent over the step (see [`step_length`]).
    pub t: f64,
    /// The point.
    pub position: Vec3,
    /// The unit tangent towards growing t.
    pub tangent: Vec3,
    /// The curvature vector of the intersection.
    pub curvature: Vec3,
    /// (u, v) on a, unrolled.
    pub uv_a: Vec2,
    /// (u, v) on b, unrolled.
    pub uv_b: Vec2,
    /// d(u, v)/dt on a. Deviation: kept with the node rather than computed again at every interpolation of the guide.
    pub rate_a: Vec2,
    /// d(u, v)/dt on b.
    pub rate_b: Vec2,
}

impl GuideNode {
    /// The point with its parameters.
    pub fn point(&self) -> GuidePoint {
        GuidePoint {
            position: self.position,
            uv_a: self.uv_a,
            uv_b: self.uv_b,
        }
    }

    /// The node at a pole of the surface of `side`, where its parameter `axis` is at its bound, reached by a step from
    /// `previous`: the other parameter does not determine the point there, and its rate is the quotient of two
    /// vanishing quantities. Both and the curvature are the limits along the branch, here continued from `previous`
    /// (its parameter moved by its rate over the step); the corrector had chosen any value.
    fn at_pole(self, previous: &GuideNode, side: Side, axis: usize) -> GuideNode {
        let free = 1 - axis;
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
            curvature: previous.curvature,
            ..self
        }
    }

    /// d(u, v)/dt on the surface of `side`.
    fn rate(&self, side: Side) -> Vec2 {
        match side {
            Side::A => self.rate_a,
            Side::B => self.rate_b,
        }
    }

    /// The node moved by `placement`, with a and b swapped if `swapped`.
    fn placed(self, placement: &Transform, swapped: bool) -> GuideNode {
        let point = self.point().placed(placement, swapped);
        let (rate_a, rate_b) = if swapped {
            (self.rate_b, self.rate_a)
        } else {
            (self.rate_a, self.rate_b)
        };
        GuideNode {
            t: self.t,
            position: point.position,
            tangent: placement.apply_vector(self.tangent),
            curvature: placement.apply_vector(self.curvature),
            uv_a: point.uv_a,
            uv_b: point.uv_b,
            rate_a,
            rate_b,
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
    /// The parameter `axis` (0: u, 1: v) on the surface of `side` has `value`: a side of a range of parameters.
    Parameter {
        /// The surface.
        side: Side,
        /// 0 for u, 1 for v.
        axis: usize,
        /// The value.
        value: f64,
    },
}

/// Two surfaces in their order, with the side that enters by its signed distance: what the corrector of an
/// intersection works on. Every computation of a point of an intersection goes through it, so that the same point is
/// the same bits for everyone who computes it.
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

/// The step of tracing from a node: the next node, or the end of the branch.
enum Step {
    /// The next node.
    Node(GuideNode),
    /// The last node, on the bound of the range of a surface, with its reason.
    Bound(GuideNode, DomainLimit),
    /// The step fell below the smallest: the critical point of the distance near the node, if found.
    Singular(Option<GuideNode>),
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

    /// The side that enters by its signed distance.
    pub fn implicit(&self) -> Option<Side> {
        self.implicit
    }

    /// The range in which the surface of `side` is defined, unbounded where it does not end.
    fn range(&self, side: Side) -> Box2 {
        self.surface(side).domain(Box2::unbounded()).range
    }

    /// `uv` on the surface of `side`, with the parameter that does not determine the point taken from `guide` where
    /// `uv` lies at a pole (within the parameter resolution of a bound with the reason [`DomainLimit::Pole`]): there
    /// the corrector returns any value, the curve in the parameter plane needs the limit along the branch.
    fn off_pole(&self, side: Side, uv: Vec2, guide: Vec2) -> Vec2 {
        let domain = self.surface(side).domain(Box2::unbounded());
        let r = domain.range;
        for s in SurfaceSide::ALL {
            if domain.limit(s) != Some(DomainLimit::Pole) {
                continue;
            }
            let (axis, bound) = match s {
                SurfaceSide::UMin => (0, r.min.x),
                SurfaceSide::UMax => (0, r.max.x),
                SurfaceSide::VMin => (1, r.min.y),
                SurfaceSide::VMax => (1, r.max.y),
            };
            if (uv.component(axis) - bound).abs() <= PARAMETER_RESOLUTION {
                let free = 1 - axis;
                return uv.with_component(free, guide.component(free));
            }
        }
        uv
    }

    /// (u, v) of the foot of `q` on the surface of `side` near `near`: in closed form on an analytic surface (unrolled
    /// next to `near`), otherwise Newton on the gradient of ½ · |s(u, v) − q|² from `near`, to [`CORRECTOR_TARGET`]
    /// along the surface.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge.
    pub fn foot(&self, side: Side, q: Vec3, near: Vec2) -> Result<Vec2, SolveError> {
        let s = self.surface(side);
        if let Some(uv) = s.uv_of(q, near) {
            return Ok(uv);
        }
        let r = self.range(side);
        let start = s.derivatives(near.x, near.y, 1);
        let target = CORRECTOR_TARGET * start.at(1, 0).length().max(start.at(0, 1).length());
        let x = Newton::solve(
            |x: &[f64; 2]| {
                let d = s.derivatives(x[0], x[1], 2);
                let off = d.at(0, 0) - q;
                let (su, sv) = (d.at(1, 0), d.at(0, 1));
                let cross = su.dot(sv) + off.dot(d.at(1, 1));
                (
                    [off.dot(su), off.dot(sv)],
                    [
                        [su.dot(su) + off.dot(d.at(2, 0)), cross],
                        [cross, sv.dot(sv) + off.dot(d.at(0, 2))],
                    ],
                )
            },
            [near.x.clamp(r.min.x, r.max.x), near.y.clamp(r.min.y, r.max.y)],
            [r.min.x, r.min.y],
            [r.max.x, r.max.y],
            target,
        )?;
        Ok(Vec2::new(x[0], x[1]))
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
    /// The normal of a plane is a unit vector; the axis of a parameter is 0 or 1.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`].
    pub fn correct_with(&self, start: GuidePoint, condition: Condition) -> Result<GuidePoint, SolveError> {
        match (self.implicit, condition) {
            (Some(implicit), Condition::Plane { .. }) => self.reduced(implicit, start, condition),
            (Some(implicit), Condition::Parameter { side, .. }) if side != implicit => {
                self.reduced(implicit, start, condition)
            }
            _ => self.full(start, condition),
        }
    }

    /// The target of the corrector from `start`: [`CORRECTOR_TARGET`] times the sine of the angle between the normals
    /// of both surfaces there, at least the rounding at the size of the coordinates ([`CORRECTOR_ROUNDING`]).
    ///
    /// Deviation: the documentation sets the target to [`CORRECTOR_TARGET`]. But a point within r of both surfaces
    /// lies up to r / sin θ off their intersection where they meet at the angle θ: where they meet at a small angle
    /// (a parabola of a plane and a cone far from its vertex, two surfaces nearly touching) the exact points would
    /// scatter across the branch by far more than the accuracy of the fit, which then cannot converge. Scaled, the
    /// points are as accurate along the branch as across it.
    fn target(&self, start: GuidePoint) -> f64 {
        let na = self.a.normal(start.uv_a.x, start.uv_a.y);
        let nb = self.b.normal(start.uv_b.x, start.uv_b.y);
        let sine = na.cross(nb).length().min(1.0);
        let rounding = CORRECTOR_ROUNDING * f64::EPSILON * (1.0 + start.position.max_norm());
        (CORRECTOR_TARGET * sine).max(rounding)
    }

    /// The corrector with four unknowns (u_a, v_a, u_b, v_b): a(u_a, v_a) − b(u_b, v_b) = 0 and the condition. The
    /// point is that on a.
    fn full(&self, start: GuidePoint, condition: Condition) -> Result<GuidePoint, SolveError> {
        let target = self.target(start);
        let (ra, rb) = (self.range(Side::A), self.range(Side::B));
        let lower = [ra.min.x, ra.min.y, rb.min.x, rb.min.y];
        let upper = [ra.max.x, ra.max.y, rb.max.x, rb.max.y];
        let x0: [f64; 4] = std::array::from_fn(|i| {
            let uv = if i < 2 { start.uv_a } else { start.uv_b };
            uv.component(i % 2).clamp(lower[i], upper[i])
        });
        let x = Newton::solve(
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
                (value, jacobian)
            },
            x0,
            lower,
            upper,
            target,
        )?;
        Ok(GuidePoint {
            position: self.a.eval(x[0], x[1]),
            uv_a: Vec2::new(x[0], x[1]),
            uv_b: Vec2::new(x[2], x[3]),
        })
    }

    /// The corrector with two unknowns, (u, v) on the parametric surface s: f(s(u, v)) = 0 with f the signed
    /// distance of the implicit surface, and the condition. The point is that on s; (u, v) on the implicit surface
    /// its inverse, unrolled to the start.
    fn reduced(&self, implicit: Side, start: GuidePoint, condition: Condition) -> Result<GuidePoint, SolveError> {
        let target = self.target(start);
        let distance = self
            .surface(implicit)
            .implicit()
            .expect("the implicit side has a signed distance");
        let side = implicit.other();
        let s = self.surface(side);
        let r = self.range(side);
        let (lower, upper) = ([r.min.x, r.min.y], [r.max.x, r.max.y]);
        let uv = start.uv(side);
        let x0 = [uv.x.clamp(lower[0], upper[0]), uv.y.clamp(lower[1], upper[1])];
        let x = Newton::solve(
            |x: &[f64; 2]| {
                let d = s.derivatives(x[0], x[1], 1);
                let p = d.at(0, 0);
                let (su, sv) = (d.at(1, 0), d.at(0, 1));
                let (f, gradient) = distance.signed_distance(p);
                let (g, row) = match condition {
                    Condition::Plane { point, normal } => ((p - point).dot(normal), [su.dot(normal), sv.dot(normal)]),
                    Condition::Parameter { axis, value, .. } => {
                        let mut row = [0.0; 2];
                        row[axis] = 1.0;
                        (x[axis] - value, row)
                    }
                };
                ([f, g], [[gradient.dot(su), gradient.dot(sv)], row])
            },
            x0,
            lower,
            upper,
            target,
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
    /// # Errors
    /// [`SolveError`] if Newton does not converge to [`CORRECTOR_TARGET`].
    ///
    /// # Cost
    /// Newton with four unknowns, both surfaces with their second derivatives per step, no allocation.
    pub fn critical_point(&self, start: GuidePoint) -> Result<GuidePoint, SolveError> {
        let (ra, rb) = (self.range(Side::A), self.range(Side::B));
        let lower = [ra.min.x, ra.min.y, rb.min.x, rb.min.y];
        let upper = [ra.max.x, ra.max.y, rb.max.x, rb.max.y];
        let x0: [f64; 4] = std::array::from_fn(|i| {
            let uv = if i < 2 { start.uv_a } else { start.uv_b };
            uv.component(i % 2).clamp(lower[i], upper[i])
        });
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

    /// The node at the point `p` of both surfaces with the parameter t: tangent, curvature vector and the rates of
    /// (u, v), see the module. Empty where the surfaces do not cut across: their normals are parallel within the
    /// angular resolution, or a surface has no normal there.
    pub fn node(&self, p: GuidePoint, t: f64) -> Option<GuideNode> {
        let da = self.a.derivatives(p.uv_a.x, p.uv_a.y, 2);
        let db = self.b.derivatives(p.uv_b.x, p.uv_b.y, 2);
        let (na, nb) = (da.normal()?, db.normal()?);
        let (fa, fb) = (da.fundamental_forms()?, db.fundamental_forms()?);
        let cross = na.cross(nb);
        if cross.length() <= ANGULAR_RESOLUTION {
            return None;
        }
        let tangent = cross.normalized()?;
        let (rate_a, rate_b) = (da.parameters_of(tangent)?, db.parameters_of(tangent)?);
        let (ka, kb) = (fa.normal_curvature(rate_a), fb.normal_curvature(rate_b));
        let c = na.dot(nb);
        let det = 1.0 - c * c;
        let (alpha, beta) = ((ka - c * kb) / det, (kb - c * ka) / det);
        Some(GuideNode {
            t,
            position: p.position,
            tangent,
            curvature: na * alpha + nb * beta,
            uv_a: p.uv_a,
            uv_b: p.uv_b,
            rate_a,
            rate_b,
        })
    }

    /// The width of the next step from `node`: [`MARCH_MAX_ANGLE`] / |κ|, at most so large that (u, v) of each
    /// surface changes in each direction by at most 1 / [`MARCH_STEPS_PER_SPAN`] of its span, and at most the model
    /// extent.
    fn step_width(&self, node: &GuideNode) -> f64 {
        let kappa = node.curvature.length();
        let mut h = if kappa > 0.0 {
            MARCH_MAX_ANGLE / kappa
        } else {
            MODEL_EXTENT
        };
        h = h.min(MODEL_EXTENT);
        for side in [Side::A, Side::B] {
            let uv = node.point().uv(side);
            let widths = self.surface(side).span_widths(uv.x, uv.y);
            let rate = node.rate(side);
            for axis in 0..2 {
                let r = rate.component(axis).abs();
                if r > 0.0 {
                    h = h.min(widths.component(axis) / (MARCH_STEPS_PER_SPAN * r));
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
                    .unwrap_or(node.rate(side) * shift.dot(node.tangent));
            start = start.with_uv(side, moved);
        }
        start
    }

    /// The first bound of the range of a parametric surface that `start` lies beyond: (side, axis, bound, side of
    /// the range). The implicit surface has no parameters of its own while tracing.
    fn crossed_bound(&self, start: &GuidePoint) -> Option<(Side, usize, f64, SurfaceSide)> {
        for side in [Side::A, Side::B] {
            if self.implicit == Some(side) {
                continue;
            }
            let r = self.range(side);
            let uv = start.uv(side);
            let sides = [
                (0, uv.x < r.min.x, r.min.x, SurfaceSide::UMin),
                (0, uv.x > r.max.x, r.max.x, SurfaceSide::UMax),
                (1, uv.y < r.min.y, r.min.y, SurfaceSide::VMin),
                (1, uv.y > r.max.y, r.max.y, SurfaceSide::VMax),
            ];
            if let Some(&(axis, _, bound, s)) = sides.iter().find(|x| x.1) {
                return Some((side, axis, bound, s));
            }
        }
        None
    }

    /// One step of tracing from `node` in the direction `sign`, starting with the width `h0`, see the module.
    fn step(&self, node: &GuideNode, sign: f64, h0: f64) -> Step {
        let direction = node.tangent * sign;
        let mut h = h0;
        while h >= MARCH_MIN_STEP {
            let p = node.position + direction * h + node.curvature * (h * h / 2.0);
            let start = self.predict(node, p);
            let next = match self.crossed_bound(&start) {
                Some((side, axis, value, s)) => {
                    let clamped = start.with_uv(side, start.uv(side).with_component(axis, value));
                    let condition = Condition::Parameter { side, axis, value };
                    self.correct_with(clamped, condition).ok().and_then(|q| {
                        let along = (q.position - node.position).dot(direction);
                        let near = q.position.dist(node.position) <= h * (1.0 + MARCH_MAX_ANGLE);
                        let limit = self
                            .surface(side)
                            .domain(Box2::unbounded())
                            .limit(s)
                            .expect("a finite bound of the range of a surface has a reason");
                        (along > 0.0 && near).then_some((q, Some((limit, side, axis))))
                    })
                }
                None => self
                    .correct_with(
                        start,
                        Condition::Plane {
                            point: p,
                            normal: direction,
                        },
                    )
                    .ok()
                    .filter(|q| q.position.dist(p) <= h * MARCH_MAX_ANGLE)
                    .map(|q| (q, None)),
            };
            if let Some((q, limit)) = next
                && let Some(n) = self.node(q, node.t)
                && n.tangent.angle(node.tangent) <= MARCH_MAX_ANGLE
            {
                let n = GuideNode {
                    t: node.t + sign * step_length(node, n.position, n.tangent),
                    ..n
                };
                return match limit {
                    Some((DomainLimit::Pole, side, axis)) => {
                        Step::Bound(n.at_pole(node, side, axis), DomainLimit::Pole)
                    }
                    Some((limit, ..)) => Step::Bound(n, limit),
                    None => Step::Node(n),
                };
            }
            h /= 2.0;
        }
        Step::Singular(self.singular_end(node, sign, h0))
    }

    /// The last node where tracing ran into a singular point: the critical point of the distance near `node`, ahead
    /// of it within the width `h0` of the failed step and at least [`MARCH_MIN_STEP`] away, with the tangent and the
    /// curvature of `node`. Empty otherwise: `node` is the last.
    fn singular_end(&self, node: &GuideNode, sign: f64, h0: f64) -> Option<GuideNode> {
        let c = self.critical_point(node.point()).ok()?;
        let d = c.position.dist(node.position);
        let ahead = (c.position - node.position).dot(node.tangent) * sign > 0.0;
        (ahead && d >= MARCH_MIN_STEP && d <= h0).then_some(GuideNode {
            t: node.t + sign * d,
            position: c.position,
            uv_a: c.uv_a,
            uv_b: c.uv_b,
            ..*node
        })
    }

    /// `point` with (u, v) on each periodic surface unrolled to lie nearest to `near`.
    fn unrolled(&self, point: GuidePoint, near: &GuidePoint) -> GuidePoint {
        let mut out = point;
        for side in [Side::A, Side::B] {
            let (pu, pv) = self.surface(side).periods();
            let (uv, to) = (point.uv(side), near.uv(side));
            let u = pu.map_or(uv.x, |p| unroll(uv.x, to.x, p));
            let v = pv.map_or(uv.y, |p| unroll(uv.y, to.y, p));
            out = out.with_uv(side, Vec2::new(u, v));
        }
        out
    }
}

/// The length of a step of the guide from `from` to the point `to` with the tangent `tangent` there: the arc of a
/// circle that turns from the one tangent to the other, chord · (θ/2) / sin(θ/2) for the turn θ.
///
/// Deviation: the documentation counts the chord (the length of the polygon of the nodes). Then the speed of the guide
/// would be 1 at its nodes and about 1 + θ²/24 between them, a ripple from node to node in the parameter of the exact
/// points, which the fit would have to follow with ever finer spans; with the arc the guide runs at the speed 1 up to
/// terms of the order θ⁴.
fn step_length(from: &GuideNode, to: Vec3, tangent: Vec3) -> f64 {
    let chord = to.dist(from.position);
    let half = from.tangent.angle(tangent) / 2.0;
    if half == 0.0 { chord } else { chord * half / sin(half) }
}

/// The index of a parameter among the four unknowns (u_a, v_a, u_b, v_b).
fn parameter_index(side: Side, axis: usize) -> usize {
    assert!(axis <= 1, "a surface has the parameter axes 0 and 1, not {axis}");
    match side {
        Side::A => axis,
        Side::B => 2 + axis,
    }
}

/// A chunk of the guide: the nodes of up to [`GUIDE_CHUNK_STEPS`] steps.
///
/// Invariant: at least one node; the first is the last of the predecessor (or the seed); t grows ahead and falls
/// behind strictly from node to node; at most one of `limit` and `closes`, and with either it is the last chunk.
/// Established by the tracing of [`IntersectionCurve`].
#[derive(Clone, Debug, PartialEq)]
pub struct GuideChunk {
    nodes: Vec<GuideNode>,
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

    /// True if the branch is closed and its last node is the seed at t = period.
    pub fn closes(&self) -> bool {
        self.closes
    }

    /// The chunk moved by `placement`, with a and b swapped if `swapped`.
    fn placed(&self, placement: &Transform, swapped: bool) -> GuideChunk {
        GuideChunk {
            nodes: self.nodes.iter().map(|n| n.placed(placement, swapped)).collect(),
            limit: self.limit,
            closes: self.closes,
            away: self.away,
        }
    }
}

/// The zone of touch at a singular end of a branch: how far from its end only the foot of the guide counts as the
/// exact point, and where the branch ends.
///
/// Deviation: the documentation gives a zone only its length, and the last node of the guide is the critical point
/// of the distance of both surfaces near the last node tracing reached. Where two branches cross, every point of the
/// intersection is such a critical point, and the four branches would end apart, as far as tracing came before the
/// corrector failed (10⁻⁵ to 10⁻⁴ mm); their curves in the parameter plane would leave a gap at the common vertex.
/// The creator therefore fixes the point of the crossing as the end of every branch there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TouchZone {
    /// The length in t from the end of the guide.
    pub length: f64,
    /// The point at which the guide ends, if the creator fixed it: the last node, with the tangent and the curvature
    /// of the node before it. Empty: the guide ends where tracing ran into the singular point.
    pub end: Option<GuidePoint>,
}

/// The period of a closed branch and how far (u, v) wind on each surface over it.
#[derive(Clone, Copy, Debug)]
struct Closure {
    period: f64,
    winding_a: Vec2,
    winding_b: Vec2,
}

/// The branch in the order (a, b) in which it was built, in the space in which it was traced: its definition and the
/// caches of its guide and its fit.
///
/// Invariant: `seed` is a node of both surfaces at t = 0 where they cut across. Established by
/// [`IntersectionCurve::new`]. The caches only grow, from the definition.
#[derive(Debug)]
struct TracedBranch {
    pair: SurfacePair,
    seed: GuideNode,
    closed: bool,
    /// Per end of the branch (behind, ahead): the length in t of the zone at a singular end in which the surfaces
    /// only touch within the tolerance; empty where they cut across up to the end.
    zones: [Option<TouchZone>; 2],
    ahead: ChainCache<GuideChunk>,
    behind: ChainCache<GuideChunk>,
    fit_ahead: ChainCache<FitChunk>,
    fit_behind: ChainCache<FitChunk>,
    closure: Cache<Closure>,
    zone_ranges: Cache<[Option<(f64, f64)>; 2]>,
}

/// A chunk of the fit: the spline over the range of chunk `index` of the guide and its measured deviation.
#[derive(Debug)]
struct FitChunk {
    index: usize,
    spline: Nurbs<Joint>,
    error: f64,
}

impl PartialEq for TracedBranch {
    /// Equal definitions: the caches follow from them.
    fn eq(&self, other: &TracedBranch) -> bool {
        self.pair == other.pair && self.seed == other.seed && self.closed == other.closed && self.zones == other.zones
    }
}

/// A piece of the fit within a range of the curve: the spline of a chunk over [lo, hi] in its own parameter, which
/// is the parameter of the curve minus `offset`; on a closed branch `turns` periods on.
struct Piece<'b> {
    spline: &'b Nurbs<Joint>,
    error: f64,
    lo: f64,
    hi: f64,
    offset: f64,
    turns: f64,
}

impl TracedBranch {
    /// Ends the nodes of the last chunk in `direction` (`sign`) at `end`, the point fixed for its zone of touch: the
    /// nodes it does not lie ahead of give way, except the first of the chunk, which it shares with the chunk before;
    /// the end gets the tangent and the curvature of the node before it, its (u, v) unrolled next to that node.
    fn end_at(&self, nodes: &mut Vec<GuideNode>, end: GuidePoint, sign: f64) {
        while nodes.len() > 1 {
            let last = nodes[nodes.len() - 1];
            if (end.position - last.position).dot(last.tangent) * sign > 0.0 {
                break;
            }
            nodes.pop();
        }
        let last = *nodes.last().expect("a chunk has a node");
        let at = self.pair.unrolled(end, &last.point());
        let length = at.position.dist(last.position);
        if length == 0.0 {
            return;
        }
        nodes.push(GuideNode {
            t: last.t + sign * length,
            position: at.position,
            uv_a: at.uv_a,
            uv_b: at.uv_b,
            ..last
        });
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
        let (start, mut away) = match previous {
            None => (self.seed, false),
            Some(c) if c.limit.is_some() || c.closes => return None,
            Some(c) => (*c.nodes.last().expect("a chunk has a node"), c.away),
        };
        let sign = direction.sign();
        let pair = &self.pair;
        let mut nodes = vec![start];
        let (mut limit, mut closes) = (None, false);
        for _ in 0..GUIDE_CHUNK_STEPS {
            let node = *nodes.last().expect("a chunk has a node");
            let next = match pair.step(&node, sign, pair.step_width(&node)) {
                Step::Node(next) => next,
                Step::Bound(next, reason) => {
                    nodes.push(next);
                    limit = Some(reason);
                    break;
                }
                Step::Singular(next) => {
                    nodes.extend(next);
                    if let Some(end) = self.zones[direction.index()].and_then(|z| z.end) {
                        self.end_at(&mut nodes, end, sign);
                    }
                    limit = Some(DomainLimit::Singular);
                    break;
                }
            };
            let h = pair.step_width(&next);
            let gap = next.position.dist(self.seed.position);
            if away && gap < h && next.tangent.angle(self.seed.tangent) < MARCH_MAX_ANGLE {
                // Back at the seed: the last step ends exactly on it. A node closer to it than the smallest step
                // gives way to it, so that no two nodes come closer than that.
                let before = if gap < MARCH_MIN_STEP { node } else { next };
                if gap >= MARCH_MIN_STEP {
                    nodes.push(next);
                }
                let seed = pair.unrolled(self.seed.point(), &before.point());
                nodes.push(GuideNode {
                    t: before.t + sign * step_length(&before, seed.position, self.seed.tangent),
                    uv_a: seed.uv_a,
                    uv_b: seed.uv_b,
                    ..self.seed
                });
                if self.closed {
                    closes = true;
                } else {
                    limit = Some(DomainLimit::Loop);
                }
                break;
            }
            away = away || gap > RETURN_DISTANCE_STEPS * h;
            nodes.push(next);
            if next.position.max_norm() > MODEL_EXTENT {
                limit = Some(DomainLimit::ModelExtent);
                break;
            }
        }
        Some(GuideChunk {
            nodes,
            limit,
            closes,
            away,
        })
    }

    /// The point of the guide at t between two of `nodes` (in the order of tracing): position quintic after Hermite
    /// from position, tangent and curvature vector, (u, v) cubic after Hermite from their rates; with the unit
    /// tangent of the interpolation. Only a start value for the corrector.
    ///
    /// # Preconditions
    /// t lies between the first and the last node.
    fn guide_at(nodes: &[GuideNode], t: f64) -> (GuidePoint, Vec3) {
        let ascending = nodes[nodes.len() - 1].t >= nodes[0].t;
        let i = nodes
            .partition_point(|n| if ascending { n.t <= t } else { n.t >= t })
            .clamp(1, nodes.len() - 1);
        let (n0, n1) = (&nodes[i - 1], &nodes[i]);
        let l = n1.t - n0.t;
        let s = (t - n0.t) / l;
        let (s2, s3) = (s * s, s * s * s);
        let (s4, s5) = (s3 * s, s3 * s2);
        // The quintic Hermite basis and its derivatives in s.
        let h = [
            1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5,
            s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5,
            (s2 - 3.0 * s3 + 3.0 * s4 - s5) / 2.0,
            (s3 - 2.0 * s4 + s5) / 2.0,
            -4.0 * s3 + 7.0 * s4 - 3.0 * s5,
            10.0 * s3 - 15.0 * s4 + 6.0 * s5,
        ];
        let dh = [
            -30.0 * s2 + 60.0 * s3 - 30.0 * s4,
            1.0 - 18.0 * s2 + 32.0 * s3 - 15.0 * s4,
            (2.0 * s - 9.0 * s2 + 12.0 * s3 - 5.0 * s4) / 2.0,
            (3.0 * s2 - 8.0 * s3 + 5.0 * s4) / 2.0,
            -12.0 * s2 + 28.0 * s3 - 15.0 * s4,
            30.0 * s2 - 60.0 * s3 + 30.0 * s4,
        ];
        let terms = [
            n0.position,
            n0.tangent * l,
            n0.curvature * (l * l),
            n1.curvature * (l * l),
            n1.tangent * l,
            n1.position,
        ];
        let position = (0..6).fold(Vec3::ZERO, |sum, k| sum + terms[k] * h[k]);
        let derivative = (0..6).fold(Vec3::ZERO, |sum, k| sum + terms[k] * dh[k]);
        let tangent = (derivative * l.signum()).normalized().unwrap_or(n0.tangent);
        // The cubic Hermite basis.
        let c = [
            2.0 * s3 - 3.0 * s2 + 1.0,
            s3 - 2.0 * s2 + s,
            -2.0 * s3 + 3.0 * s2,
            s3 - s2,
        ];
        let uv = |a: Vec2, ra: Vec2, b: Vec2, rb: Vec2| a * c[0] + ra * (l * c[1]) + b * c[2] + rb * (l * c[3]);
        let point = GuidePoint {
            position,
            uv_a: uv(n0.uv_a, n0.rate_a, n1.uv_a, n1.rate_a),
            uv_b: uv(n0.uv_b, n0.rate_b, n1.uv_b, n1.rate_b),
        };
        (point, tangent)
    }

    /// The direction from the seed in which t lies on an open branch: ahead for t > 0, behind for t < 0; the seed
    /// itself ahead, unless the branch ends there ahead (it starts at a singular point).
    fn direction_of(&self, t: f64) -> Direction {
        let ahead = t > 0.0 || (t == 0.0 && self.chunk(Direction::Ahead, 0).is_some_and(|c| c.nodes.len() >= 2));
        if ahead { Direction::Ahead } else { Direction::Behind }
    }

    /// True if t lies in a zone of touch, see [`TracedBranch::zone_ranges`].
    fn in_zone(&self, t: f64) -> bool {
        self.zone_ranges().iter().flatten().any(|&(lo, hi)| lo <= t && t <= hi)
    }

    /// The ranges in t of the zones of touch (behind, ahead): from the end of the guide to its first node at least
    /// the length of the zone away, towards the other end (the other end itself if there is none). Ending at a node,
    /// the exact points are continuous where the zone begins: the foot of the guide there is its node, which the
    /// corrector gave; with a zone of the plain length the foot and the corrector would differ by as much as the
    /// intersection is undefined across the branch (up to the tolerance over the angle of the surfaces), and the fit
    /// could not converge across that jump.
    fn zone_ranges(&self) -> [Option<(f64, f64)>; 2] {
        *self.zone_ranges.get_or_build(|| {
            [Direction::Behind, Direction::Ahead].map(|direction| {
                let zone = self.zones[direction.index()]?.length;
                let nodes = self.nodes_from_end(direction);
                let end = nodes[0];
                let border = nodes
                    .iter()
                    .copied()
                    .find(|t| (t - end).abs() >= zone)
                    .unwrap_or(nodes[nodes.len() - 1]);
                Some((end.min(border), end.max(border)))
            })
        })
    }

    /// t of the nodes of the guide of an open branch from its end in `direction` to its other end.
    ///
    /// # Cost
    /// One pass over the guide, which it traces as far as it is not yet.
    fn nodes_from_end(&self, direction: Direction) -> Vec<f64> {
        let mut out = Vec::new();
        for first in [direction, direction.opposite()] {
            let mut chain = Vec::new();
            for k in 0.. {
                let Some(chunk) = self.chunk(first, k) else {
                    break;
                };
                chain.extend(chunk.nodes.iter().map(|n| n.t));
                if chunk.limit.is_some() {
                    break;
                }
            }
            if first == direction {
                out.extend(chain.into_iter().rev());
            } else {
                // The seed is the first node of both chains.
                out.extend(chain.into_iter().skip(1));
            }
        }
        out
    }

    /// The exact point at t within `chunk`: the point of the guide pulled onto both surfaces in the plane
    /// perpendicular to the tangent of the guide; in a zone of touch the foot of the guide on a and the foot of that
    /// on b. At a pole the parameter that does not determine the point is that of the guide, the limit along the
    /// branch (see [`SurfacePair::off_pole`]).
    ///
    /// Deviation: on an analytic surface the start value in (u, v) is the inverse of the position of the guide,
    /// unrolled next to its interpolated (u, v), not that interpolation itself. The interpolation of (u, v) is cubic,
    /// that of the position quintic; where a step is long (a branch running straight off, e.g. a parabola on a cone)
    /// and the branches lie close in (u, v), the cubic one can start the corrector on the other branch, and the exact
    /// points jump.
    fn exact_on(&self, chunk: &GuideChunk, t: f64) -> Result<GuidePoint, SolveError> {
        let (near, tangent) = TracedBranch::guide_at(&chunk.nodes, t);
        if self.in_zone(t) {
            // In the zone of touch: the foot of the guide on a, and its foot on b.
            let uv_a = self.pair.foot(Side::A, near.position, near.uv_a)?;
            let position = self.pair.a.eval(uv_a.x, uv_a.y);
            let uv_b = self.pair.foot(Side::B, position, near.uv_b)?;
            return Ok(GuidePoint { position, uv_a, uv_b });
        }
        let inverse = |s: &Surface, uv: Vec2| s.uv_of(near.position, uv).unwrap_or(uv);
        let (uv_a, uv_b) = (inverse(&self.pair.a, near.uv_a), inverse(&self.pair.b, near.uv_b));
        let exact = self.pair.correct(near.position, tangent, uv_a, uv_b)?;
        Ok(GuidePoint {
            uv_a: self.pair.off_pole(Side::A, exact.uv_a, near.uv_a),
            uv_b: self.pair.off_pole(Side::B, exact.uv_b, near.uv_b),
            ..exact
        })
    }

    /// The deviation of a fitted point from the exact one, by which the fit converges: the largest distance of the
    /// curve and of a ∘ pcurve_a from the exact point, and of b ∘ pcurve_b from the exact point on b. Outside a zone
    /// of touch the exact points on a and b are the same within the corrector; within it they lie up to the tolerance
    /// apart, which the fit cannot and need not reach, see [`TracedBranch::build_fit`].
    fn deviation(&self, fitted: Joint, exact: Joint) -> f64 {
        let on_a = self.pair.a.eval(fitted.a.x, fitted.a.y);
        let on_b = self.pair.b.eval(fitted.b.x, fitted.b.y);
        let exact_b = self.pair.b.eval(exact.b.x, exact.b.y);
        fitted
            .xyz
            .dist(exact.xyz)
            .max(on_a.dist(exact.xyz))
            .max(on_b.dist(exact_b))
    }

    /// Chunk `k` of the fit in `direction`, built if it is not yet; empty beyond the end of the branch or where the
    /// exact points cannot be fitted.
    fn fitted(&self, direction: Direction, k: usize) -> Option<&FitChunk> {
        let chain = match direction {
            Direction::Ahead => &self.fit_ahead,
            Direction::Behind => &self.fit_behind,
        };
        chain.get(k, |previous| {
            let index = previous.map_or(0, |p| p.index + 1);
            let (spline, error) = self.build_fit(direction, index, previous.map(|p| &p.spline))?;
            Some(FitChunk { index, spline, error })
        })
    }

    /// The fit of chunk `k` from its predecessor, see the module of the fit: ahead the first chunk is free at its
    /// start and every further one joins its predecessor; behind every chunk joins at its end (towards the seed) the
    /// chunk before it, the first the first chunk ahead if the branch goes on ahead of its seed; the chunk that closes a closed branch joins the start of the
    /// first chunk, one period on.
    fn build_fit(
        &self,
        direction: Direction,
        k: usize,
        previous: Option<&Nurbs<Joint>>,
    ) -> Option<(Nurbs<Joint>, f64)> {
        let chunk = self.chunk(direction, k)?;
        if chunk.nodes.len() < 2 {
            return None;
        }
        let mut breaks: Vec<f64> = chunk.nodes.iter().map(|n| n.t).collect();
        let (start, end) = match direction {
            Direction::Ahead => {
                let start = match previous {
                    None => End::Free,
                    Some(p) => End::Joined(joint_at(p, p.knots().range().1)),
                };
                let end = if chunk.closes {
                    let last = chunk.nodes[chunk.nodes.len() - 1];
                    let winding = Joint {
                        xyz: Vec3::ZERO,
                        a: last.uv_a - self.seed.uv_a,
                        b: last.uv_b - self.seed.uv_b,
                    };
                    if k == 0 {
                        End::Periodic(winding)
                    } else {
                        let first = &self.fitted(Direction::Ahead, 0)?.spline;
                        let [d0, d1, d2] = joint_at(first, first.knots().range().0);
                        End::Joined([d0 + winding, d1, d2])
                    }
                } else {
                    End::Free
                };
                (start, end)
            }
            Direction::Behind => {
                breaks.reverse();
                let next = match previous {
                    // A branch that ends at its seed ahead (it starts at a singular point) has no fit there to join.
                    None if self.chunk(Direction::Ahead, 0)?.nodes.len() < 2 => None,
                    None => Some(&self.fitted(Direction::Ahead, 0)?.spline),
                    Some(p) => Some(p),
                };
                let end = next.map_or(End::Free, |n| End::Joined(joint_at(n, n.knots().range().0)));
                (End::Free, end)
            }
        };
        // The largest distance of the exact points on a and b, which the error adds: within a zone of touch up to the
        // tolerance.
        let gap = Cell::new(0.0_f64);
        let fitted = fit(
            breaks,
            start,
            end,
            |t| {
                self.exact_on(chunk, t).map(|p| {
                    let on_b = self.pair.b.eval(p.uv_b.x, p.uv_b.y);
                    gap.set(gap.get().max(on_b.dist(p.position)));
                    Joint {
                        xyz: p.position,
                        a: p.uv_a,
                        b: p.uv_b,
                    }
                })
            },
            |_, f, e| self.deviation(f, e),
        )
        .ok()?;
        Some((fitted.spline, fitted.error + gap.get()))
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

    /// How far the branch reaches in `direction` towards `until`: `until` itself if it reaches it, otherwise the end
    /// of its guide (or of its fit) with the reason. Traces and fits as far as needed.
    fn reach(&self, direction: Direction, until: f64) -> (f64, Option<DomainLimit>) {
        let sign = direction.sign();
        for k in 0.. {
            let chunk = self
                .chunk(direction, k)
                .expect("an open branch ends with a reason in its last chunk");
            if self.fitted(direction, k).is_none() {
                return (chunk.nodes[0].t, Some(DomainLimit::Singular));
            }
            let end = chunk.nodes[chunk.nodes.len() - 1].t;
            if sign * (end - until) >= 0.0 {
                return (until, None);
            }
            if let Some(limit) = chunk.limit {
                return (end, Some(limit));
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// The pieces of the fit over [t0, t1], in the order of the parameter.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the branch and is finite.
    fn pieces(&self, t0: f64, t1: f64) -> Vec<Piece<'_>> {
        let mut out = Vec::new();
        let mut add = |direction: Direction, offset: f64, turns: f64, lo: f64, hi: f64| {
            for k in 0.. {
                let Some(chunk) = self.fitted(direction, k) else {
                    break;
                };
                let spline = &chunk.spline;
                let (a, b) = spline.knots().range();
                let (pl, ph) = (a.max(lo), b.min(hi));
                if pl <= ph {
                    out.push(Piece {
                        spline,
                        error: chunk.error,
                        lo: pl,
                        hi: ph,
                        offset,
                        turns,
                    });
                }
                let beyond = match direction {
                    Direction::Ahead => b >= hi,
                    Direction::Behind => a <= lo,
                };
                if beyond {
                    break;
                }
            }
        };
        if self.closed {
            let p = self.closure().period;
            let first = (t0 / p).floor();
            let mut m = first;
            while m * p <= t1 {
                let offset = m * p;
                add(Direction::Ahead, offset, m, t0 - offset, t1 - offset);
                m += 1.0;
            }
        } else {
            if t0 < 0.0 {
                add(Direction::Behind, 0.0, 0.0, t0, t1.min(0.0));
            }
            if t1 >= 0.0 {
                add(Direction::Ahead, 0.0, 0.0, t0.max(0.0), t1);
            }
        }
        out.sort_by(|x, y| (x.lo + x.offset).total_cmp(&(y.lo + y.offset)));
        out
    }

    /// The chunk of the fit that holds t, the parameter in it and the number of periods (on a closed branch); on the
    /// boundary of two chunks the one nearer to the seed.
    ///
    /// # Preconditions
    /// t lies in the domain of the branch.
    fn locate(&self, t: f64) -> (&FitChunk, f64, f64) {
        let (direction, local, turns) = if self.closed {
            let p = self.closure().period;
            let turns = (t / p).floor();
            (Direction::Ahead, (t - turns * p).clamp(0.0, p), turns)
        } else {
            (self.direction_of(t), t, 0.0)
        };
        for k in 0.. {
            let chunk = self
                .fitted(direction, k)
                .unwrap_or_else(|| panic!("t = {t} lies beyond the reach of the intersection curve"));
            let (a, b) = chunk.spline.knots().range();
            if a <= local && local <= b {
                return (chunk, local, turns);
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// The fitted point and its derivatives up to `order` at t, in the space and order of the branch, (u, v) moved
    /// by the winding of the periods on a closed branch.
    fn joint(&self, t: f64, order: usize) -> [Joint; MAX_DERIVATIVE_ORDER + 1] {
        let (chunk, local, turns) = self.locate(t);
        let mut d = chunk.spline.derivatives_at(local, order);
        if turns != 0.0 {
            let c = self.closure();
            d[0].a = d[0].a + c.winding_a * turns;
            d[0].b = d[0].b + c.winding_b * turns;
        }
        d
    }
}

/// The intersection curve of two surfaces: the branch of their intersection through its seed, as far as it reaches,
/// see the module.
///
/// Invariants: those of its branch; `a` and `b` are the surfaces of the branch in its order (swapped if `swapped`),
/// moved by `placement`. Established by [`IntersectionCurve::new`], kept by [`IntersectionCurve::swapped`] and
/// [`CurveEval::transformed`].
///
/// # Cost
/// Two surfaces, a pointer to the shared branch, a flag and a transform. The branch holds the guide (144 bytes per
/// node, about 64 nodes per chunk) and the fit (56 bytes per control point); both are built once, on demand.
#[derive(Clone, Debug)]
pub struct IntersectionCurve {
    a: Surface,
    b: Surface,
    branch: Arc<TracedBranch>,
    swapped: bool,
    placement: Transform,
}

impl IntersectionCurve {
    /// The branch of the intersection of the surfaces of `pair` through `seed`. `closed`: its creator saw the branch
    /// come back to the seed while tracing it.
    ///
    /// # Preconditions
    /// `seed` lies on both surfaces (as the corrector gives it) and they cut across there; if `closed`, tracing comes
    /// back to the seed.
    pub fn new(pair: SurfacePair, seed: GuidePoint, closed: bool) -> IntersectionCurve {
        for side in [Side::A, Side::B] {
            let uv = seed.uv(side);
            let gap = pair.surface(side).eval(uv.x, uv.y).dist(seed.position);
            assert!(
                gap <= LINEAR_RESOLUTION,
                "the seed of an intersection curve lies on both surfaces, {gap} off on {side:?}"
            );
        }
        let seed = pair
            .node(seed, 0.0)
            .unwrap_or_else(|| panic!("the surfaces of an intersection curve cut across at its seed {seed:?}"));
        IntersectionCurve::defined(pair, seed, closed, [None, None])
    }

    /// The curve of the definition, unplaced.
    fn defined(pair: SurfacePair, seed: GuideNode, closed: bool, zones: [Option<TouchZone>; 2]) -> IntersectionCurve {
        let (a, b) = (pair.a.clone(), pair.b.clone());
        IntersectionCurve {
            a,
            b,
            branch: Arc::new(TracedBranch {
                pair,
                seed,
                closed,
                zones,
                ahead: ChainCache::new(),
                behind: ChainCache::new(),
                fit_ahead: ChainCache::new(),
                fit_behind: ChainCache::new(),
                closure: Cache::new(),
                zone_ranges: Cache::new(),
            }),
            swapped: false,
            placement: Transform::IDENTITY,
        }
    }

    /// The same branch with zones of touch at its singular ends (behind, ahead), see [`TouchZone`]: the length in t
    /// from the end of the guide in which the surfaces only touch within the tolerance (where two branches cross, the
    /// root of the tolerance over the rate at which their normals turn apart), and the point where the branch ends.
    /// There the exact point is the foot of the guide on a, because the intersection is not defined more precisely
    /// than the tolerance; the corrector would be badly conditioned. Its creator knows the zones only after it has
    /// classified the singular points, and builds the curve again with them; the guide is the same up to its end.
    ///
    /// # Preconditions
    /// The branch is open, unplaced and not swapped; a zone only at an end where it runs into a singular point, its
    /// end (if fixed) within the zone of that end and on both surfaces within the tolerance.
    pub fn with_touch_zones(&self, zones: [Option<TouchZone>; 2]) -> IntersectionCurve {
        assert!(
            !self.branch.closed && !self.swapped && self.placement == Transform::IDENTITY,
            "zones of touch belong to an open branch as it was traced"
        );
        IntersectionCurve::defined(self.branch.pair.clone(), self.branch.seed, false, zones)
    }

    /// The zones of touch at the ends (behind, ahead), see [`IntersectionCurve::with_touch_zones`].
    pub fn touch_zones(&self) -> [Option<TouchZone>; 2] {
        self.branch.zones
    }

    /// The first surface, in the space of the curve.
    pub fn a(&self) -> &Surface {
        &self.a
    }

    /// The second surface, in the space of the curve.
    pub fn b(&self) -> &Surface {
        &self.b
    }

    /// The surface of `side`, in the space of the curve.
    pub fn surface(&self, side: Side) -> &Surface {
        match side {
            Side::A => &self.a,
            Side::B => &self.b,
        }
    }

    /// True if the branch is closed.
    pub fn is_closed(&self) -> bool {
        self.branch.closed
    }

    /// The seed, at t = 0.
    pub fn seed(&self) -> GuidePoint {
        self.branch.seed.point().placed(&self.placement, self.swapped)
    }

    /// (u, v) on the surface of `side` at t, from the fit.
    ///
    /// # Preconditions
    /// t lies in the domain of the curve.
    pub fn uv(&self, side: Side, t: f64) -> Vec2 {
        let d = self.branch.joint(t, 0);
        match side.swapped_if(self.swapped) {
            Side::A => d[0].a,
            Side::B => d[0].b,
        }
    }

    /// The exact point of the intersection at t: the point of the guide at t pulled onto both surfaces in the plane
    /// perpendicular to the tangent of the guide. For checks and for building the fit.
    ///
    /// # Preconditions
    /// t lies in the domain of the curve.
    ///
    /// # Errors
    /// [`SolveError`] if the corrector does not converge.
    pub fn exact(&self, t: f64) -> Result<GuidePoint, SolveError> {
        let branch = &self.branch;
        let (direction, local) = if branch.closed {
            let p = branch.closure().period;
            (Direction::Ahead, t - p * (t / p).floor())
        } else {
            (branch.direction_of(t), t)
        };
        let sign = direction.sign();
        for k in 0.. {
            let chunk = branch
                .chunk(direction, k)
                .unwrap_or_else(|| panic!("t = {t} lies beyond the reach of the intersection curve"));
            let end = chunk.nodes[chunk.nodes.len() - 1].t;
            if sign * (end - local) >= 0.0 {
                let point = branch.exact_on(chunk, local)?;
                return Ok(self.winded(point, t - local).placed(&self.placement, self.swapped));
            }
        }
        unreachable!("the loop over the chunks returns")
    }

    /// A point of the branch moved by the winding of `shift` / period periods on a closed branch.
    fn winded(&self, point: GuidePoint, shift: f64) -> GuidePoint {
        if shift == 0.0 {
            return point;
        }
        let c = self.branch.closure();
        let turns = (shift / c.period).round();
        GuidePoint {
            uv_a: point.uv_a + c.winding_a * turns,
            uv_b: point.uv_b + c.winding_b * turns,
            ..point
        }
    }

    /// The corrector of the curve (see [`SurfacePair::correct`]), in the space of its branch: position and tangent
    /// moved there and the result back.
    ///
    /// # Errors
    /// [`SolveError`] if Newton does not converge.
    pub fn correct(&self, near: Vec3, tangent: Vec3, uv_a: Vec2, uv_b: Vec2) -> Result<GuidePoint, SolveError> {
        let back = self.placement.inverse();
        let (uv_a, uv_b) = if self.swapped { (uv_b, uv_a) } else { (uv_a, uv_b) };
        let p = self
            .branch
            .pair
            .correct(back.apply_point(near), back.apply_vector(tangent), uv_a, uv_b)?;
        Ok(p.placed(&self.placement, self.swapped))
    }

    /// The same curve with the roles of a and b swapped: the same branch, so parameter, guide and fit stay the same
    /// bits.
    pub fn swapped(&self) -> IntersectionCurve {
        IntersectionCurve {
            a: self.b.clone(),
            b: self.a.clone(),
            branch: Arc::clone(&self.branch),
            swapped: !self.swapped,
            placement: self.placement,
        }
    }

    /// Chunk `k` of the guide in `direction`, traced if it is not yet, in the space and order of the curve. Empty
    /// beyond the end of the branch, and behind on a closed branch.
    pub fn guide_chunk(&self, direction: Direction, k: usize) -> Option<GuideChunk> {
        let chunk = self.branch.chunk(direction, k)?;
        Some(chunk.placed(&self.placement, self.swapped))
    }

    /// The largest deviation of the fit from the exact intersection over [t0, t1]: of the chunks it touches.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the curve and is finite.
    pub fn deviation(&self, t0: f64, t1: f64) -> f64 {
        self.branch.pieces(t0, t1).iter().fold(0.0, |m: f64, p| m.max(p.error))
    }

    /// The curve of `side` in its parameter plane, shared with this curve.
    pub fn pcurve(self: &Arc<IntersectionCurve>, side: Side) -> IntersectionPCurve {
        IntersectionPCurve {
            curve: Arc::clone(self),
            side,
            shift: Vec2::ZERO,
        }
    }

    /// The winding of (u, v) over one period on the surface of `side`; zero on an open branch.
    fn winding(&self, side: Side) -> Vec2 {
        if !self.branch.closed {
            return Vec2::ZERO;
        }
        let c = self.branch.closure();
        match side.swapped_if(self.swapped) {
            Side::A => c.winding_a,
            Side::B => c.winding_b,
        }
    }
}

impl PartialEq for IntersectionCurve {
    /// The same definition in the same space and order.
    fn eq(&self, other: &IntersectionCurve) -> bool {
        (Arc::ptr_eq(&self.branch, &other.branch) || self.branch == other.branch)
            && self.swapped == other.swapped
            && self.placement == other.placement
    }
}

impl CurveEval for IntersectionCurve {
    fn eval(&self, t: f64) -> Vec3 {
        self.placement.apply_point(self.branch.joint(t, 0)[0].xyz)
    }

    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let d = self.branch.joint(t, order);
        let mut out = CurveDerivatives::new(order);
        out.set(0, self.placement.apply_point(d[0].xyz));
        for (k, value) in d.iter().enumerate().take(order + 1).skip(1) {
            out.set(k, self.placement.apply_vector(value.xyz));
        }
        out
    }

    /// The length of the branch if it is closed.
    fn period(&self) -> Option<f64> {
        self.branch.closed.then(|| self.branch.closure().period)
    }

    /// The cone of the differences of the control points of the pieces over [t0, t1] (the hodograph of a B-spline
    /// lies in their cone), merged.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        let mut cone: Option<NormalCone> = None;
        for piece in self.branch.pieces(t0, t1) {
            let points = piece.spline.influencing(piece.lo, piece.hi);
            for w in points.windows(2) {
                if let Some(d) = self.placement.apply_vector(w[1].xyz - w[0].xyz).normalized() {
                    let one = NormalCone::new(d, 0.0);
                    cone = Some(cone.map_or(one, |c| c.merged(&one)));
                }
            }
        }
        cone.unwrap_or_else(NormalCone::all)
    }

    /// The reach of the branch, see [`IntersectionCurve`]; a closed branch everywhere.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if self.branch.closed {
            return CurveDomain::unlimited(t0, t1);
        }
        let (hi, end) = if t1 > 0.0 {
            self.branch.reach(Direction::Ahead, t1)
        } else {
            (t1, None)
        };
        let (lo, start) = if t0 < 0.0 {
            self.branch.reach(Direction::Behind, t0)
        } else {
            (t0, None)
        };
        CurveDomain {
            t0: t0.max(lo),
            t1: t1.min(hi),
            start,
            end,
        }
    }

    /// The boxes of the control points of the pieces over [t0, t1], merged; moved by the placement as a box of the
    /// eight corners.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        let mut b = Box3::empty();
        for piece in self.branch.pieces(t0, t1) {
            let points = piece.spline.influencing(piece.lo, piece.hi);
            b = b.union(&Box3::from_points(points.iter().map(|j| j.xyz)));
        }
        if self.placement == Transform::IDENTITY {
            b
        } else {
            b.transformed(&self.placement)
        }
    }

    /// The knots of the pieces of the fit in [t0, t1] with the boundaries of the pieces and t0 and t1: between two
    /// of them the curve is a polynomial, so that sampling, quadrature and the general ways meet it in smooth pieces.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let mut spans = vec![t0];
        for piece in self.branch.pieces(t0, t1) {
            for &k in piece.spline.knots().breaks().iter() {
                let t = k + piece.offset;
                if t > t0 && t < t1 {
                    spans.push(t);
                }
            }
        }
        spans.sort_by(f64::total_cmp);
        spans.dedup();
        if t1 > t0 {
            spans.push(t1);
        }
        spans
    }

    /// The knot interval of the fit that holds t.
    fn span_at(&self, t: f64) -> (f64, f64) {
        let (chunk, local, _) = self.branch.locate(t);
        let knots = chunk.spline.knots();
        let i = knots.span(local);
        let offset = t - local;
        (knots.knots()[i] + offset, knots.knots()[i + 1] + offset)
    }

    /// By the quadrature of the speed of the fit per span.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        quadrature_length(self, t0, t1)
    }

    /// The same branch, the placement followed by `t` and both surfaces transformed.
    fn transformed(&self, t: &Transform) -> Curve {
        Curve::Intersection(Arc::new(IntersectionCurve {
            a: self.a.transformed(t),
            b: self.b.transformed(t),
            branch: Arc::clone(&self.branch),
            swapped: self.swapped,
            placement: self.placement.then(t),
        }))
    }
}

impl BitHash for IntersectionCurve {
    /// The definition: the surfaces of the branch, the seed, closed and the implicit side; then swapped and the
    /// placement.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        let branch = &self.branch;
        branch.pair.a.bit_hash(state);
        branch.pair.b.bit_hash(state);
        let seed = branch.seed.point();
        seed.position.bit_hash(state);
        seed.uv_a.bit_hash(state);
        seed.uv_b.bit_hash(state);
        branch.closed.bit_hash(state);
        for zone in branch.zones {
            zone.is_some().bit_hash(state);
            if let Some(z) = zone {
                z.length.bit_hash(state);
                z.end.is_some().bit_hash(state);
                if let Some(end) = z.end {
                    end.position.bit_hash(state);
                    end.uv_a.bit_hash(state);
                    end.uv_b.bit_hash(state);
                }
            }
        }
        let implicit: Option<u32> = branch.pair.implicit.map(|s| match s {
            Side::A => 0,
            Side::B => 1,
        });
        implicit.bit_hash(state);
        self.swapped.bit_hash(state);
        self.placement.bit_hash(state);
    }
}

impl fmt::Display for IntersectionCurve {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "intersection of {} and {}", self.a, self.b)
    }
}

/// One side of an intersection curve as a curve in the parameter plane of the surface of that side.
///
/// Invariant: those of the curve. Established by [`IntersectionCurve::pcurve`].
///
/// # Cost
/// A pointer to the shared curve, a side and a shift.
#[derive(Clone, Debug, PartialEq)]
pub struct IntersectionPCurve {
    curve: Arc<IntersectionCurve>,
    side: Side,
    /// A shift by multiples of the periods of the surface, from aligning. It lies here and not in the curve, because
    /// two lanes of the same intersection curve on the same surface can be aligned differently.
    shift: Vec2,
}

impl IntersectionPCurve {
    /// The intersection curve.
    pub fn curve(&self) -> &Arc<IntersectionCurve> {
        &self.curve
    }

    /// The side.
    pub fn side(&self) -> Side {
        self.side
    }

    /// The shift by multiples of the periods of the surface.
    pub fn shift(&self) -> Vec2 {
        self.shift
    }
}

impl PCurveEval for IntersectionPCurve {
    fn eval(&self, t: f64) -> Vec2 {
        self.curve.uv(self.side, t) + self.shift
    }

    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let curve = &self.curve;
        let d = curve.branch.joint(t, order);
        let side = self.side.swapped_if(curve.swapped);
        let pick = |j: &Joint| match side {
            Side::A => j.a,
            Side::B => j.b,
        };
        let mut out = PCurveDerivatives::new(order);
        for (k, value) in d.iter().enumerate().take(order + 1) {
            out.set(k, if k == 0 { pick(value) + self.shift } else { pick(value) });
        }
        out
    }

    /// The period of the curve if (u, v) do not wind over it: a closed curve in the plane. A curve that winds around a
    /// periodic surface is no closed curve in the plane.
    fn period(&self) -> Option<f64> {
        self.curve
            .period()
            .filter(|_| self.curve.winding(self.side) == Vec2::ZERO)
    }

    /// The period of a closed branch, also where (u, v) wind over it.
    fn repeat(&self) -> Option<f64> {
        self.curve.period()
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        self.curve.domain(t0, t1)
    }

    /// The boxes of the control points of the pieces over [t0, t1], merged and moved by the shift and the windings.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        let curve = &self.curve;
        let side = self.side.swapped_if(curve.swapped);
        let winding = curve.winding(self.side);
        let mut b = Box2::empty();
        for piece in curve.branch.pieces(t0, t1) {
            let moved = self.shift + winding * piece.turns;
            let points = piece.spline.influencing(piece.lo, piece.hi);
            let uv = points.iter().map(|j| match side {
                Side::A => j.a + moved,
                Side::B => j.b + moved,
            });
            b = b.union(&Box2::from_points(uv));
        }
        b
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        self.curve.spans(t0, t1)
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        self.curve.span_at(t)
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Intersection(IntersectionPCurve {
            curve: Arc::clone(&self.curve),
            side: self.side,
            shift: self.shift + d,
        })
    }
}

impl BitHash for IntersectionPCurve {
    /// The curve, the side and the shift.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        self.curve.bit_hash(state);
        let side: u32 = match self.side {
            Side::A => 0,
            Side::B => 1,
        };
        side.bit_hash(state);
        self.shift.bit_hash(state);
    }
}
