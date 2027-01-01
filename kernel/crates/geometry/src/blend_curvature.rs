//! The curvature-continuous cross section of a blend ([`crate::BallCurve::Curvature`]): between the springs, the
//! contact points of the spring ball, two transitions and a middle arc in the plane of the centre of the ball and the
//! springs. The section meets each support at its spring with the tangent and the curvature of the trace of the
//! support in that plane, and with `g3` with the rate of that curvature too.
//!
//! **Layout.** In the plane the section runs from the spring A to the spring B and turns by θ, the angle A C B at the
//! centre C of the ball. The curvature of transition i runs linearly by arc length from the curvature kᵢ of its
//! support at the spring to the curvature κ of the middle over the length Lᵢ, so it turns by τᵢ = Lᵢ · (kᵢ + κ) / 2;
//! its end, the joint Jᵢ, is the integral of its tangent, by the Gauss–Legendre rule of [`CURVATURE_LAYOUT_NODES`]
//! nodes. The middle arc joins the joints with the curvature κ: the centres of the arc seen from both joints are one
//! point, κ · (J₀ − J₁) + m₀ − m₁ = 0 with mᵢ the unit normal at Jᵢ towards the centre, and the transitions turn by the
//! share `shape` of the whole, τ₀ + τ₁ = shape · θ. Three equations in L₀, L₁ and κ, solved by Newton from the arc of
//! the ball itself (κ = 1/R, each transition as long as the turn shape · θ on it).
//!
//! **Curve.** Each piece (transition, middle, transition) is the Hermite polynomial between the jets at its ends, the
//! position, the unit tangent, the curvature and with `g3` its rate (0 at a joint), as derivatives by the arc length
//! at both ends: of degree 5, or 7 with `g3`. The parameter v of the pieces runs over their lengths, so that the
//! derivatives agree at every joint and the pieces form a B-spline C2 (C3 with `g3`) with inner knots of the degree
//! less 2 (less 3). Where the middle has no length (shape 1, or a sliver of it), the transitions meet at one joint.
//!
//! **Place.** v runs from −T/2 at the spring A to T/2 at the spring B, T the sum of the lengths. Beyond the springs the
//! transitions continue as their polynomials by [`CURVATURE_REACH`] of their lengths, no farther than where the curve
//! stays a regular B-spline and its control points satisfy what the caller asks of them ([`CurvatureArc::within`]).

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_numerics::{
    CORRECTOR_TARGET, Comparison, JetScalar, LINEAR_RESOLUTION, LowerBound, Newton, PARAMETER_RESOLUTION, Range, Roots,
    Transform, UpperBound, Vec2, Vec3, atan2, classify, compare_exact, gauss_legendre, larger_exact, nth_order_reach,
    parameter_resolution_at, sin_cos, smaller_exact, solve_small,
};

use crate::bernstein::Segment;
use crate::blend_conic::{CONIC_REACH, CONIC_REACH_HALVINGS};
use crate::blend_surface::SectionSolution;
use crate::curve::Curve;
use crate::derivatives::{MAX_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::eval::SurfaceEval;
use crate::nurbs::NurbsCurve;
use crate::surface::Surface;

pub(crate) mod moving;

mod conic;
mod contacts;
mod projection;
mod strip;
pub use contacts::KeptContacts;
pub use moving::RowProofs;
pub use projection::{CurvatureFit, KeptProjections, SectionResidual};
pub use strip::{CurvatureBoundary, CurvatureBounds, CurvatureStrip, CurvatureTouch, ProvenRows, SpringOrder};

/// The nodes of the Gauss–Legendre rule over a transition. The tangent of a transition turns by at most shape · θ < π
/// over it, a quadratic of the arc length, and a rule of 16 nodes integrates the sine and the cosine of such a
/// quadratic to the rounding.
pub const CURVATURE_LAYOUT_NODES: usize = 16;

/// How far the curve of a curvature-continuous cross section reaches beyond each spring at most, as a share of the
/// length of the transition there: the share by which the conic continues its one rational quadratic beyond its band
/// ([`CONIC_REACH`]). A polynomial continued by half its interval grows its coefficients by at most 1.5 to the power
/// of its degree, and the transition stays near its support there.
pub const CURVATURE_REACH: f64 = CONIC_REACH;

/// What the layout needs of a support at its spring: its trace in the plane of the cross section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringJet {
    /// The curvature of the trace at the spring, positive where it bends towards the centre of the ball: 0 on a plane,
    /// the inverse radius of a circle of a cylinder whose inside holds the ball, its negative where the ball sits
    /// outside.
    pub curvature: f64,
    /// The rate of that curvature by the arc length, in the direction in which the cross section runs at the spring
    /// (from A towards B). 0 for a line or a circle, the traces of the supports a blend folds on.
    pub rate: f64,
}

/// Why a curvature-continuous section has no layout, or no rate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayoutError {
    /// Newton finds no lengths above 0 and no curvature of the middle above 0: a support curves towards the band about
    /// as tightly as the middle would, or the springs do not span a turn. No section at the place.
    NoLayout,
    /// The Jacobian of the layout by its unknowns is singular: the layout folds at the place, and its unknowns have no
    /// rate there ([`CurvatureArc::rate`]).
    Folds,
    /// A support has no normal at its spring or does not resolve the tangent of the section there
    /// ([`crate::SurfaceDerivatives::normal_curvature_motion`]), or the two joints of the middle
    /// do not resolve forward motion across it.
    Unresolved,
}

/// A node of the section in its plane: a spring or a joint, with what the pieces meet there.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Node {
    /// The point, in the coordinates of the plane about the centre of the ball.
    point: Vec2,
    /// The unit tangent, in the direction from A towards B.
    tangent: Vec2,
    /// The curvature, positive towards the centre (to the left of the tangent).
    curvature: f64,
    /// The rate of the curvature by the arc length.
    rate: f64,
}

impl Node {
    /// The value and the derivatives by the arc length up to the third, as vectors of the plane: the point, the
    /// tangent t, κ · n and κ′ · n − κ² · t, n the normal to the left of t.
    fn jet(&self) -> [Vec2; 4] {
        let normal = self.tangent.perpendicular();
        [
            self.point,
            self.tangent,
            normal * self.curvature,
            normal * self.rate - self.tangent * (self.curvature * self.curvature),
        ]
    }

    /// The rate of the first three entries of [`Node::jet`] for the rate `rate` of the node: the point, the tangent
    /// turned by the rate of its heading, and the curvature vector κ n with n′ = −h′ t.
    fn jet_rate(&self, rate: &NodeRate) -> [Vec2; G2_JET] {
        let normal = self.tangent.perpendicular();
        [
            rate.point,
            normal * rate.heading,
            normal * rate.curvature - self.tangent * (self.curvature * rate.heading),
        ]
    }
}

/// The position, first derivative and second derivative at one end of a G2 Hermite piece.
const G2_JET: usize = 3;

/// The rate of a node of a section by a parameter u: of its point in the plane, of the heading of its tangent and of
/// its curvature.
#[derive(Clone, Copy, Debug, PartialEq)]
struct NodeRate {
    point: Vec2,
    heading: f64,
    curvature: f64,
}

/// The rates by a parameter u of the inputs of a layout ([`CurvatureArc::rate`]): of the centre of the ball, of the
/// springs and of the curvatures of the traces of the supports at them. E.g. the derivatives along the edge of a blend
/// of the solution of its ball and of the normal curvatures of its supports.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayoutMotion {
    /// The rate of the centre of the ball.
    pub centre: Vec3,
    /// The rates of the springs A and B.
    pub springs: [Vec3; 2],
    /// The rates of the curvatures of the traces at A and at B ([`SpringJet::curvature`]).
    pub curvatures: [f64; 2],
}

/// The derivatives of a curvature-continuous section by a parameter u along which its inputs move
/// ([`CurvatureArc::rate`]): of its plane, of its nodes in the plane and of the lengths of its pieces.
///
/// A record of the derivatives of one section, without an invariant of its own; [`CurvatureArc::rate`] fills it.
///
/// # Cost
/// 224 bytes, `Copy` (measured by `the_size_of_a_curvature_section`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureArcRate {
    centre: Vec3,
    x: Vec3,
    y: Vec3,
    nodes: [NodeRate; 4],
    lengths: [f64; 3],
}

impl CurvatureArcRate {
    /// The rates of the lengths of the first transition, of the middle (0 where it is dropped) and of the second.
    ///
    /// # Cost
    /// O(1).
    pub fn lengths(&self) -> [f64; 3] {
        self.lengths
    }

    /// The rate of the curvature κ of the middle.
    ///
    /// # Cost
    /// O(1).
    pub fn middle_curvature(&self) -> f64 {
        self.nodes[1].curvature
    }

    /// The rates of the places of the nodes in v ([`CurvatureArc::breaks`]): v of A is −T/2.
    fn breaks(&self) -> [f64; 4] {
        let band: f64 = self.lengths.iter().sum();
        let lo = -band / 2.0;
        [
            lo,
            lo + self.lengths[0],
            lo + self.lengths[0] + self.lengths[1],
            lo + band,
        ]
    }
}

/// The curvature-continuous cross section at a solution of the system of a blend between two surfaces, with its
/// derivatives by u: the exact station from which the net of the procedural surface is fitted.
///
/// A record of one station without an invariant beyond those of its parts; [`CurvatureStation::at`] fills it, `rate`
/// the rate of `arc`.
///
/// # Cost
/// 536 bytes, `Copy` (measured by `the_size_of_a_curvature_section`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureStation {
    /// The section in space.
    pub arc: CurvatureArc,
    /// Its derivatives by u.
    pub rate: CurvatureArcRate,
}

impl CurvatureStation {
    /// The polynomial pieces over the band in order from spring A to B. Each pair holds the position and
    /// its derivative by u at a fixed normalized place, including the motion of the joints. The end pieces
    /// continue over the reach of the section. The position is C2, its rate at least C1 at a moving joint.
    ///
    /// # Preconditions
    /// The section and its rate belong to the same G2 layout, as returned by [`Self::at`].
    ///
    /// # Cost
    /// Two or three pairs of quintics, computed one at a time without allocation.
    pub fn normalized_pieces(&self) -> impl Iterator<Item = [Segment<Vec3>; 2]> + '_ {
        self.arc
            .spans()
            .iter()
            .map(|&span| self.arc.moving_piece(&self.rate, span))
    }

    /// The curvature-continuous cross section of the share `shape` at the solution `s` of a blend between the surfaces
    /// `supports`, left and right, with its derivatives by u.
    ///
    /// The section plane goes through the centre and both springs. The trace direction is the intersection of
    /// that plane with the support's tangent plane. The normal toward the ball signs the curvature. On an exact
    /// solution it is radial. A finite residual of the ball solve moves the radius off the normal, while the
    /// trace direction stays tangent to the support. Its rate includes both the turn of the section plane and
    /// the change of the support normal along the spring ([`crate::SurfaceDerivatives::normal_curvature_motion`]).
    ///
    /// # Errors
    /// [`LayoutError::NoLayout`] where the centre and the contact points span no plane or the section has no layout
    /// there ([`CurvatureArc::layout`]); [`LayoutError::Unresolved`] where a support has no normal at its contact point
    /// or does not resolve the tangent there; [`LayoutError::Folds`] where the layout has no rate
    /// ([`CurvatureArc::rate`]).
    ///
    /// # Preconditions
    /// `s` solves the system of a ball between `supports`, its places in their parameters; 0 < `shape` ≤ 1.
    ///
    /// # Cost
    /// The derivatives of both supports up to the third order, a layout and its rate.
    pub fn at(supports: [&Surface; 2], s: &SectionSolution, shape: f64) -> Result<CurvatureStation, LayoutError> {
        let derivatives = [0, 1].map(|i| {
            let uv = s.on_support(i)[0];
            supports[i].derivatives(uv.x, uv.y, MAX_DERIVATIVE_ORDER)
        });
        Self::from_derivatives(derivatives.each_ref(), s, shape)
    }

    /// Section and velocity at a stored station of one smooth interval.
    /// At either end take the limit from inside the interval. An end
    /// shared with another interval has its own velocity on each side.
    ///
    /// # Parameters
    /// - `supports` are the two Surfaces in the coordinates of the solve.
    /// - `s` is the ball solution at the requested station.
    /// - `shape` is the transition share of the curvature layout.
    /// - `interval` gives the first and last station keys of this fit.
    ///
    /// # Preconditions
    /// The interval has resolved length and contains the station. The
    /// end keys come from the same table as `s.u`. The hypotheses of
    /// [`Self::toward`] apply at each end and of [`Self::at`] inside.
    ///
    /// # Errors
    /// Those of [`Self::at`] or [`Self::toward`], including an unresolved
    /// incident cell at an end.
    ///
    /// # Cost
    /// One station evaluation. Only the ends query incident cells.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStation, SectionSolution, Surface};
    /// # use pm_numerics::Range;
    /// # fn first(walls: [&Surface; 2], start: &SectionSolution, end: f64) {
    /// let interval = Range::new(start.u, end);
    /// let section = CurvatureStation::on_interval(walls, start, 0.5, interval).unwrap();
    /// assert_eq!(section, CurvatureStation::toward(walls, start, 0.5, end).unwrap());
    /// # }
    /// ```
    pub fn on_interval(
        supports: [&Surface; 2],
        s: &SectionSolution,
        shape: f64,
        interval: Range,
    ) -> Result<CurvatureStation, LayoutError> {
        let (lo, hi) = interval.ends();
        assert!(
            !pm_numerics::same_parameter(lo, hi) && interval.holds(s.u) == pm_numerics::Placement::Within,
            "a resolved interval containing the section station"
        );
        for (end, other) in [(lo, hi), (hi, lo)] {
            if pm_numerics::equal_exact(&s.u, &end, "station keys of the same interpolation table") {
                return Self::toward(supports, s, shape, other);
            }
        }
        Self::at(supports, s, shape)
    }

    /// Evaluate [`Self::at`] with the support derivatives on the side
    /// entered by the springs as u moves toward `other`. Both velocities
    /// remain derivatives in increasing u on either side of the joint.
    ///
    /// # Parameters
    /// `other` is the opposite end of the prescribed smooth interval.
    /// The signed displacement predicted over this interval determines
    /// the incident side of each crossed parameter line.
    ///
    /// # Preconditions
    /// As for [`Self::at`]. The solution is shared through first order.
    /// The supports are C2 at the station and smooth up to third order
    /// on the incident cells. The interval has resolved length.
    ///
    /// # Errors
    /// As for [`Self::at`]. [`LayoutError::Unresolved`] also covers a
    /// spring whose velocity cannot identify a unique incident cell.
    ///
    /// # Cost
    /// The joint query and at most four incident cells per support,
    /// followed by the derivatives and one layout as in [`Self::at`].
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStation, SectionSolution, Surface};
    /// # fn right(walls: [&Surface; 2], start: &SectionSolution, end: f64) {
    /// let limit = CurvatureStation::toward(walls, start, 0.5, end).unwrap();
    /// assert!(limit.normalized_pieces().count() >= 2);
    /// # }
    /// ```
    pub fn toward(
        supports: [&Surface; 2],
        s: &SectionSolution,
        shape: f64,
        other: f64,
    ) -> Result<CurvatureStation, LayoutError> {
        assert!(!pm_numerics::same_parameter(s.u, other), "a resolved incident interval");
        let jet = |i: usize| {
            let [uv, rate] = s.on_support(i);
            let travel = rate * (other - s.u);
            let mut incident = supports[i]
                .smooth_sides(uv, crate::C2_JOINT_ORDER)
                .filter(|(_, signs)| {
                    signs.iter().enumerate().all(|(axis, sign)| {
                        sign.is_none_or(|side| {
                            let resolution = parameter_resolution_at(uv.component(axis).abs());
                            match classify(side * travel.component(axis), resolution) {
                                Comparison::Greater => true,
                                Comparison::Within | Comparison::Less => false,
                            }
                        })
                    })
                });
            let (place, _) = incident.next().ok_or(LayoutError::Unresolved)?;
            if incident.next().is_some() {
                return Err(LayoutError::Unresolved);
            }
            Ok(supports[i].derivatives(place.x, place.y, crate::C2_JOINT_ORDER))
        };
        Self::from_derivatives([&jet(0)?, &jet(1)?], s, shape)
    }

    /// The section and motion of [`Self::at`] using the given support derivatives.
    /// At a joint, use the limits from one incident cell of each support
    /// ([`Surface::smooth_sides`]). The ball, springs and their velocities
    /// stay at the station itself.
    ///
    /// # Parameters
    /// - `derivatives` contains the support jets in left and right order.
    /// - `s` supplies the rolling ball, spring locations and rates.
    /// - `shape` sets the fraction of the total turn contributed by the two transitions.
    ///
    /// # Returns
    /// The curvature-matched section and its rate at the given station.
    ///
    /// # Preconditions
    /// The solution and the support derivatives through third order apply to
    /// the same side of each spring in the same coordinates. 0 < `shape` ≤ 1.
    ///
    /// # Errors
    /// As for [`Self::at`]. Existence of a layout on one side implies
    /// neither existence nor agreement on the other side.
    ///
    /// # Cost
    /// Two normal curvature derivatives, one layout and its rate.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurvatureStation, Frame, Plane, SectionSolution, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A unit ball moves along z between the planes x = 1 and y = 1.
    /// # let wall = |n| Plane::new(Frame::new(n, n, Vec3::Z).expect("orthogonal axes"));
    /// let jets = [Vec3::X, Vec3::Y].map(|n| wall(n).derivatives(0.0, 0.0, 3));
    /// let s = SectionSolution {
    ///     u: 0.0, x: [0.0; 4], rate: [1.0, 0.0, 1.0, 0.0],
    ///     ball: Vec3::ZERO, ball_rate: Vec3::Z,
    ///     radius: 1.0, radius_rate: 0.0, radius_accel: 0.0,
    ///     contacts: [Vec3::X, Vec3::Y], contact_rates: [Vec3::Z; 2],
    /// };
    /// let station = CurvatureStation::from_derivatives(jets.each_ref(), &s, 0.5).expect("a right angle");
    /// // Two transitions enclose a middle piece when the shape is one half.
    /// assert_eq!(station.normalized_pieces().count(), 3);
    /// ```
    pub fn from_derivatives(
        derivatives: [&SurfaceDerivatives; 2],
        s: &SectionSolution,
        shape: f64,
    ) -> Result<CurvatureStation, LayoutError> {
        assert!(
            derivatives.iter().all(|d| d.order() >= MAX_DERIVATIVE_ORDER),
            "the rate of normal curvature requires third derivatives on both supports"
        );
        let plane = SectionPlane::new(s.ball, s.contacts).ok_or(LayoutError::NoLayout)?;
        let rate = plane.rate(s.ball_rate, s.contact_rates);
        let z = plane.x.cross(plane.y);
        let dz = rate.x.cross(plane.y) + plane.x.cross(rate.y);
        let mut traces = [(0.0, 0.0); 2];
        for (side, trace) in traces.iter_mut().enumerate() {
            let d = derivatives[side];
            let motion = s.on_support(side)[1];
            let support = d.oriented_normal_by(1.0).ok_or(LayoutError::Unresolved)?;
            let sign = match classify(support.n.dot(s.ball - s.contacts[side]), LINEAR_RESOLUTION) {
                Comparison::Less => -1.0,
                Comparison::Within => return Err(LayoutError::Unresolved),
                Comparison::Greater => 1.0,
            };
            let n = support.n * sign;
            let dn = support.rate(motion) * sign;
            // n points inward. At A it is −x on an exact solution, so n × z points toward B.
            let line = n.cross(z);
            let tangent = line.normalized().ok_or(LayoutError::Unresolved)?;
            let turning = (dn.cross(z) + n.cross(dz)).perpendicular_to(tangent) * (1.0 / line.length());
            *trace = d
                .normal_curvature_motion(n, tangent, motion, turning)
                .ok_or(LayoutError::Unresolved)?;
        }
        let jets = traces.map(|(curvature, _)| SpringJet { curvature, rate: 0.0 });
        let arc = CurvatureArc::layout(s.ball, s.contacts, jets, shape, false)?;
        let motion = LayoutMotion {
            centre: s.ball_rate,
            springs: s.contact_rates,
            curvatures: traces.map(|(_, rate)| rate),
        };
        Ok(CurvatureStation {
            rate: arc.rate(&motion)?,
            arc,
        })
    }
}

/// The curvature-continuous cross section at one place: the plane, the springs and the joints with their jets, the
/// lengths of the pieces, and how far the curve reaches beyond the springs.
///
/// Invariant: `x` and `y` are perpendicular unit vectors; the lengths of the transitions and the curvature of the
/// middle are positive; the nodes and the lengths solve the equations of the layout for the springs, the curvatures
/// of the springs and `shape` ([`LayoutSystem`]); the middle exceeds the resolution of the full length or
/// none, and then both joints are one node; 0 ≤ `reach` ≤ [`CURVATURE_REACH`]; the pieces over the reach form a
/// regular B-spline. Established by [`CurvatureArc::layout`], narrowed by [`CurvatureArc::within`], kept by
/// [`CurvatureArc::transformed`].
///
/// # Cost
/// 312 bytes, `Copy` (measured by `the_size_of_a_curvature_section`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvatureArc {
    /// The centre of the ball, the origin of the plane.
    centre: Vec3,
    /// The unit direction from the centre to the spring A.
    x: Vec3,
    /// The unit direction of the plane perpendicular to `x` on the side of the spring B.
    y: Vec3,
    /// The spring A, the joints J₀ and J₁, and the spring B.
    nodes: [Node; 4],
    /// The lengths of the first transition, of the middle (0 where it is dropped) and of the second transition.
    lengths: [f64; 3],
    /// The share of the turn that the transitions take together.
    shape: f64,
    /// Whether the rate of the curvature is continuous too: pieces of degree 7.
    g3: bool,
    /// How far the curve reaches beyond each spring, as a share of the length of the transition there.
    reach: f64,
}

/// The integrals of a transition over its share ξ ∈ [0, 1], with φ(ξ) = h + σ · L · (k ξ + (κ − k) ξ² / 2) its heading:
/// I = ∫ e(φ), K = ∫ e⊥(φ) · (k ξ + (κ − k) ξ² / 2), M = ∫ e⊥(φ) · ξ² / 2 and N = ∫ e⊥(φ) · (ξ − ξ² / 2), e(φ) =
/// (cos φ, sin φ) and e⊥ its turn by +90°. The end of the transition is its start plus σ · L · I; ∂I/∂h = I⊥, and
/// ∂I/∂L = σ · K, ∂I/∂κ = σ · L · M and ∂I/∂k = σ · L · N are what the end moves by per length, per curvature of the
/// middle and per curvature of the support, over σ · L.
struct Transition {
    integral: Vec2,
    per_length: Vec2,
    per_curvature: Vec2,
    per_support: Vec2,
}

/// The same Gauss–Legendre nodes and weights over [0, 1] for the
/// section solve, its derivative and the interval enclosure.
static LAYOUT_RULE: std::sync::LazyLock<[(f64, f64); CURVATURE_LAYOUT_NODES]> = std::sync::LazyLock::new(|| {
    let (nodes, weights) = gauss_legendre(CURVATURE_LAYOUT_NODES);
    std::array::from_fn(|i| ((nodes[i] + 1.0) / 2.0, weights[i] / 2.0))
});

/// The index of the piece of `pieces` that holds the place v: the first that does not end before it, the last beyond
/// the end; at a break both pieces agree.
fn piece_of(pieces: &[Segment<Vec2>], v: f64) -> usize {
    pieces
        .iter()
        .position(|p| {
            compare_exact(
                v,
                p.range().1,
                "a place against the break of a piece, where both pieces agree",
            ) != Ordering::Greater
        })
        .unwrap_or(pieces.len() - 1)
}

/// One end of a transition in the section plane. The direction is
/// measured from the first spring, even on the backward transition.
/// The integral is over a unit interval before scaling by the length.
struct Joint<S> {
    point: [S; 2],
    heading: S,
    turn: S,
    integral: [S; 2],
}

impl<S: JetScalar> Joint<S> {
    /// Integrate one transition. The observer accumulates the partial
    /// derivatives in the same pass when the scalar solve needs them.
    fn at(
        (point, heading): ([S; 2], S),
        (k, kappa): (S, S),
        (length, sign): (S, f64),
        direction: impl Fn(S) -> [S; 2],
        mut observe: impl FnMut([S; 2], S, f64, f64),
    ) -> Self {
        let travel = length.scaled(sign);
        let mut integral = [S::constant(0.0); 2];
        for &(xi, w) in LAYOUT_RULE.iter() {
            let turned = k.scaled(xi).plus(kappa.minus(k).scaled(xi).scaled(xi).scaled(0.5));
            let e = direction(heading.plus(travel.times(turned)));
            for i in 0..2 {
                integral[i] = integral[i].plus(e[i].scaled(w));
            }
            observe(e, turned, xi, w);
        }
        let turn = length.times(k.plus(kappa)).scaled(0.5);
        Self {
            point: std::array::from_fn(|i| point[i].plus(integral[i].times(travel))),
            heading: heading.plus(turn.scaled(sign)),
            turn,
            integral,
        }
    }

    /// The two components of the gap of the centres in units of the
    /// middle radius, and the difference from the prescribed turn.
    fn residual(joints: &[Self; 2], [e0, e1]: [[S; 2]; 2], kappa: S, target: S) -> [S; 3] {
        let [a, b] = joints;
        let gap = |i: usize| a.point[i].minus(b.point[i]).times(kappa);
        [
            gap(0).minus(e0[1]).plus(e1[1]),
            gap(1).plus(e0[0]).minus(e1[0]),
            a.turn.plus(b.turn).minus(target),
        ]
    }
}

/// Direction in the section plane at the given heading.
fn direction_at(heading: f64) -> [f64; 2] {
    let (sin, cos) = sin_cos(heading);
    [cos, sin]
}

/// The plane of a section about the centre of the ball, in directions from it: `x` towards the spring A, `y`
/// perpendicular to it on the side of the spring B, A at (r₀, 0) and B at `end` in their coordinates.
///
/// Invariant: `x` and `y` are perpendicular unit vectors; r₀ > 0; `end.y` > 0. Established by [`SectionPlane::new`].
struct SectionPlane {
    x: Vec3,
    y: Vec3,
    r0: f64,
    end: Vec2,
}

/// The rates of a [`SectionPlane`] by a parameter u: of its axes, of r₀, of the spring B in its coordinates and of the
/// turn θ, the angle of B.
struct SectionPlaneRate {
    x: Vec3,
    y: Vec3,
    r0: f64,
    end: Vec2,
    turn: f64,
}

impl SectionPlane {
    /// The plane of the centre `centre` and the springs `springs`; empty where a spring lies on the centre or the
    /// springs lie on one line with it.
    fn new(centre: Vec3, springs: [Vec3; 2]) -> Option<SectionPlane> {
        let (a, b) = (springs[0] - centre, springs[1] - centre);
        let x = a.normalized()?;
        let y = b.perpendicular_to(x).normalized()?;
        Some(SectionPlane {
            x,
            y,
            r0: a.length(),
            end: Vec2::new(b.dot(x), b.dot(y)),
        })
    }

    /// The rates of the plane for the rates `centre` of the centre and `springs` of the springs: x′ = (a′ − x (x · a′))
    /// / r₀ with a = A − C, and y′ the part of w′ normal to y over |w|, w = b − x (b · x) with b = B − C, so that B stays
    /// at (b · x, |w|); θ′ = end × end′ / |end|².
    fn rate(&self, centre: Vec3, springs: [Vec3; 2]) -> SectionPlaneRate {
        let (a_rate, b_rate) = (springs[0] - centre, springs[1] - centre);
        let r0 = self.x.dot(a_rate);
        let x = (a_rate - self.x * r0) * (1.0 / self.r0);
        let b = self.x * self.end.x + self.y * self.end.y;
        let w_rate = b_rate - self.x * (b_rate.dot(self.x) + b.dot(x)) - x * self.end.x;
        let y = (w_rate - self.y * self.y.dot(w_rate)) * (1.0 / self.end.y);
        let end = Vec2::new(b_rate.dot(self.x) + b.dot(x), self.y.dot(w_rate));
        SectionPlaneRate {
            x,
            y,
            r0,
            end,
            turn: self.end.cross(end) / self.end.dot(self.end),
        }
    }
}

/// The equations of a layout in the plane of the section (see the module), about the centre of the ball at the
/// origin: the spring A at `start` = (r₀, 0) with the heading π/2, the spring B at `end`, turned by θ from A, with the
/// heading π/2 + θ, the curvatures k₀ and k₁ of the traces of the supports there and the share `shape` of the turn
/// that the transitions take. G(L₀, L₁, κ) = (κ (J₀ − J₁) + m₀ − m₁, τ₀ + τ₁ − shape · θ), with Jᵢ the joints, mᵢ the
/// unit normals there and τᵢ the turns of the transitions.
///
/// Invariant: `turn` is the angle of `end`, in (0, π) for a layout.
struct LayoutSystem {
    start: Vec2,
    end: Vec2,
    turn: f64,
    curvatures: [f64; 2],
    shape: f64,
}

/// The rates by a parameter of the inputs of a [`LayoutSystem`] in its plane: of r₀, of the spring B, of the turn θ and
/// of the curvatures of the traces.
struct LayoutInputRates {
    start: f64,
    end: Vec2,
    turn: f64,
    curvatures: [f64; 2],
}

/// The two transitions of a layout at (L₀, L₁, κ): their integrals, the joints J₀ and J₁ and the headings there.
struct Transitions {
    first: Transition,
    second: Transition,
    joints: [Joint<f64>; 2],
}

impl LayoutSystem {
    /// The system for the springs `start` and `end` in the plane, the curvatures `curvatures` there and `shape`.
    fn new(start: Vec2, end: Vec2, curvatures: [f64; 2], shape: f64) -> LayoutSystem {
        LayoutSystem {
            start,
            end,
            turn: atan2(end.y, end.x),
            curvatures,
            shape,
        }
    }

    /// The headings of the section at the springs A and B.
    fn spring_headings(&self) -> [f64; 2] {
        [FRAC_PI_2, FRAC_PI_2 + self.turn]
    }

    /// The transitions at (L₀, L₁, κ): from A forward and from B backward.
    fn transitions(&self, [l0, l1, kappa]: [f64; 3]) -> Transitions {
        let [h0, h1] = self.spring_headings();
        let [k0, k1] = self.curvatures;
        let integrate = |p: Vec2, heading, k, length, sign| {
            let mut t = Transition {
                integral: Vec2::ZERO,
                per_length: Vec2::ZERO,
                per_curvature: Vec2::ZERO,
                per_support: Vec2::ZERO,
            };
            let joint = Joint::at(
                ([p.x, p.y], heading),
                (k, kappa),
                (length, sign),
                direction_at,
                |[x, y], turned, xi, w| {
                    let normal = Vec2::new(-y, x);
                    t.per_length = t.per_length + normal * (w * turned);
                    t.per_curvature = t.per_curvature + normal * (w * xi * xi / 2.0);
                    t.per_support = t.per_support + normal * (w * (xi - xi * xi / 2.0));
                },
            );
            t.integral = Vec2::new(joint.integral[0], joint.integral[1]);
            (t, joint)
        };
        let (first, a) = integrate(self.start, h0, k0, l0, 1.0);
        let (second, b) = integrate(self.end, h1, k1, l1, -1.0);
        Transitions {
            first,
            second,
            joints: [a, b],
        }
    }

    /// G at (L₀, L₁, κ) and its Jacobian by L₀, L₁ and κ.
    fn equations(&self, x: [f64; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
        let [l0, l1, kappa] = x;
        let [k0, k1] = self.curvatures;
        let t = self.transitions(x);
        let directions = t.joints.each_ref().map(|j| direction_at(j.heading));
        let [e0, e1] = directions.map(|[x, y]| Vec2::new(x, y));
        let [p0, p1] = t.joints.each_ref().map(|j| Vec2::new(j.point[0], j.point[1]));
        // ∂J₀/∂L₀ = I₀ + L₀ K₀, ∂J₁/∂L₁ = −I₁ + L₁ K₁, ∂Jᵢ/∂κ = Lᵢ² Mᵢ; ∂mᵢ/∂hᵢ = −e(hᵢ).
        let d_l0 = (t.first.integral + t.first.per_length * l0) * kappa - e0 * ((k0 + kappa) / 2.0);
        let d_l1 = (t.second.integral - t.second.per_length * l1) * kappa - e1 * ((k1 + kappa) / 2.0);
        let d_kappa = (p0 - p1) + (t.first.per_curvature * (l0 * l0) - t.second.per_curvature * (l1 * l1)) * kappa
            - e0 * (l0 / 2.0)
            - e1 * (l1 / 2.0);
        (
            Joint::residual(&t.joints, directions, kappa, self.shape * self.turn),
            [
                [d_l0.x, d_l1.x, d_kappa.x],
                [d_l0.y, d_l1.y, d_kappa.y],
                [(k0 + kappa) / 2.0, (k1 + kappa) / 2.0, (l0 + l1) / 2.0],
            ],
        )
    }

    /// The rate of G at (L₀, L₁, κ) held fixed, for the rates `rates` of the inputs: ∂G/∂r₀ = (κ, 0, 0), ∂G/∂B =
    /// (−κ, 0) per coordinate, ∂G/∂θ = (κ L₁ I₁⊥ + e₁, −shape), ∂G/∂k₀ = (κ L₀² N₀ − e₀ L₀ / 2, L₀ / 2) and ∂G/∂k₁ =
    /// (−κ L₁² N₁ − e₁ L₁ / 2, L₁ / 2).
    fn input_rate(&self, x: [f64; 3], rates: &LayoutInputRates) -> [f64; 3] {
        let [l0, l1, kappa] = x;
        let t = self.transitions(x);
        let directions = t.joints.each_ref().map(|j| direction_at(j.heading));
        let [e0, e1] = directions.map(|[x, y]| Vec2::new(x, y));
        let [k0_rate, k1_rate] = rates.curvatures;
        let gap = Vec2::new(rates.start * kappa, 0.0) - rates.end * kappa
            + (t.second.integral.perpendicular() * (kappa * l1) + e1) * rates.turn
            + (t.first.per_support * (kappa * l0 * l0) - e0 * (l0 / 2.0)) * k0_rate
            - (t.second.per_support * (kappa * l1 * l1) + e1 * (l1 / 2.0)) * k1_rate;
        let turned = -self.shape * rates.turn + (l0 * k0_rate + l1 * k1_rate) / 2.0;
        [gap.x, gap.y, turned]
    }
}

impl CurvatureArc {
    /// The layout of the section between the springs `springs` of the ball with the centre `centre`, for the traces
    /// `jets` of the supports there, the share `shape` of the turn that the transitions take, and with `g3` the rate
    /// of the curvature continuous: see the module.
    ///
    /// # Parameters
    /// - `centre`: the centre C of the ball.
    /// - `springs`: the springs A and B, where the ball touches the supports.
    /// - `jets`: the traces of the supports at A and at B.
    /// - `shape`: the share of the turn θ that the transitions take together.
    /// - `g3`: whether the pieces meet the rate of the curvature at the springs and the joints too.
    ///
    /// # Returns
    /// The section, with its reach at [`CURVATURE_REACH`] or narrowed to keep the curve regular.
    ///
    /// # Preconditions
    /// Finite jets; 0 < shape ≤ 1.
    ///
    /// # Errors
    /// [`LayoutError::NoLayout`] where the springs do not span a turn in (0, π) about the centre, where Newton does not
    /// converge, where a length of a transition is not above the linear resolution or the curvature of the middle not
    /// above the parameter resolution over the size of the ball, or where the curve of the band itself is not a
    /// regular B-spline. [`LayoutError::Unresolved`] where the middle has a length but its derivative
    /// cannot be proved to point along the chord throughout.
    ///
    /// # Cost
    /// Newton on three unknowns, a few steps of two transitions over [`CURVATURE_LAYOUT_NODES`] nodes each, and the
    /// curve once to check it: some hundreds of sines and cosines and a few allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurvatureArc, SpringJet, curvature_spring_ratio};
    /// use pm_numerics::Vec3;
    ///
    /// // The corner of two perpendicular planes, springs 1 from the corner: the middle has the radius 1 / q(shape).
    /// let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// let springs = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    /// let arc = CurvatureArc::layout(Vec3::ZERO, springs, [plane; 2], 0.5, false).expect("a right angle has a layout");
    /// assert!((arc.middle_radius() * curvature_spring_ratio(0.5) - 1.0).abs() < 1e-12);
    /// ```
    pub fn layout(
        centre: Vec3,
        springs: [Vec3; 2],
        jets: [SpringJet; 2],
        shape: f64,
        g3: bool,
    ) -> Result<CurvatureArc, LayoutError> {
        let SectionPlane { x, y, r0, end: b2, .. } = SectionPlane::new(centre, springs).ok_or(LayoutError::NoLayout)?;
        let size = (r0 + b2.length()) / 2.0;
        let start = Vec2::new(r0, 0.0);
        let system = LayoutSystem::new(start, b2, jets.map(|jet| jet.curvature), shape);
        let turn = system.turn;
        match classify(turn * size, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(LayoutError::NoLayout),
        }
        let circle = shape * turn * size;
        // The closure in units of the middle radius and the turn in radians are dimensionless.
        // Resolve both at the scale of the normalized knots before forming the Hermite pieces.
        let target = smaller_exact(
            CORRECTOR_TARGET / size,
            PARAMETER_RESOLUTION,
            "the layout must meet both the spatial and normalized targets",
        );
        let [l0, l1, kappa] = Newton::solve(
            |x: &[f64; 3]| system.equations(*x),
            [circle, circle, 1.0 / size],
            [0.0; 3],
            [f64::INFINITY; 3],
            target,
        )
        .map_err(|_| LayoutError::NoLayout)?;
        let positive = |value: f64, tol: f64| classify(value, tol) == Comparison::Greater;
        if !positive(l0, LINEAR_RESOLUTION)
            || !positive(l1, LINEAR_RESOLUTION)
            || !positive(kappa * size, PARAMETER_RESOLUTION)
        {
            return Err(LayoutError::NoLayout);
        }
        let transitions = system.transitions([l0, l1, kappa]);
        let headings = system.spring_headings();
        let joint = |point: Vec2, heading: f64| {
            let (sin, cos) = sin_cos(heading);
            Node {
                point,
                tangent: Vec2::new(cos, sin),
                curvature: kappa,
                rate: 0.0,
            }
        };
        let spring = |point: Vec2, heading: f64, jet: SpringJet| Node {
            curvature: jet.curvature,
            rate: jet.rate,
            ..joint(point, heading)
        };
        let middle = (1.0 - shape) * turn / kappa;
        let band = l0 + middle + l1;
        let at_joint = |j: &Joint<f64>| joint(Vec2::new(j.point[0], j.point[1]), j.heading);
        let j1 = at_joint(&transitions.joints[1]);
        // The two knots must be distinct across the full parameter interval, even
        // on a short section. Unresolved joints share the second node and its jet.
        let (j0, middle) = match classify(middle, parameter_resolution_at(band)) {
            Comparison::Greater => (at_joint(&transitions.joints[0]), middle),
            Comparison::Less | Comparison::Within => (j1, 0.0),
        };
        let arc = CurvatureArc {
            centre,
            x,
            y,
            nodes: [
                spring(start, headings[0], jets[0]),
                j0,
                j1,
                spring(b2, headings[1], jets[1]),
            ],
            lengths: [l0, middle, l1],
            shape,
            g3,
            reach: CURVATURE_REACH,
        };
        if arc.has_middle() {
            // The chord of the circular middle points along the bisector of its end tangents.
            // Project the unscaled control differences before division by the span. Closure
            // error relative to a short span can otherwise reverse the middle of the Curve.
            let (sin, cos) = sin_cos((transitions.joints[0].heading + transitions.joints[1].heading) / 2.0);
            let piece = arc.plane_piece([1, 2]);
            let advances = piece.points[..=piece.degree()].windows(2).all(|pair| {
                let x = Range::point(pair[1].x).minus(Range::point(pair[0].x));
                let y = Range::point(pair[1].y).minus(Range::point(pair[0].y));
                let projection = x.scaled(cos).plus(y.scaled(sin));
                LowerBound::new(projection.lo()).exceeds(UpperBound::ZERO)
            });
            if !advances {
                return Err(LayoutError::Unresolved);
            }
        }
        arc.within(|_| true).ok_or(LayoutError::NoLayout)
    }

    /// The fraction of the turn assigned to both transitions together.
    ///
    /// # Examples
    /// ```
    /// # fn fraction(section: &pm_geometry::CurvatureArc) {
    /// assert!((0.0..=1.0).contains(&section.shape()));
    /// # }
    /// ```
    pub fn shape(&self) -> f64 {
        self.shape
    }

    /// The radius of the middle arc, 1/κ.
    ///
    /// # Cost
    /// O(1).
    pub fn middle_radius(&self) -> f64 {
        1.0 / self.nodes[1].curvature
    }

    /// The lengths of the first transition, of the middle arc (0 where the transitions meet) and of the second
    /// transition, in v.
    ///
    /// # Cost
    /// O(1).
    pub fn lengths(&self) -> [f64; 3] {
        self.lengths
    }

    /// The derivatives of the section by a parameter u along which its inputs move at the rates `motion`: of its plane,
    /// of its nodes and of the lengths of its pieces.
    ///
    /// The plane follows the springs: x′ = (a′ − x (x · a′)) / r₀ with a = A − C, and y′ the part of w′ normal to y over
    /// |w|, w = b − x (b · x) with b = B − C, so that B stays at (b · x, |w|). The unknowns x = (L₀, L₁, κ) of the layout
    /// move as J x′ = −∂G/∂u, with J the Jacobian of the equations of the layout by them and ∂G/∂u their rate for the
    /// rates of r₀, B, θ and the curvatures of the traces ([`LayoutSystem`]). The joints, their headings and the length
    /// of the middle, (1 − shape) θ / κ, follow by the chain rule; a middle that is dropped stays dropped.
    ///
    /// # Parameters
    /// - `motion`: the rates of the centre, of the springs and of the curvatures of the traces at them.
    ///
    /// # Errors
    /// [`LayoutError::Folds`] where J is singular: the layout folds there, and its unknowns have no rate.
    ///
    /// # Preconditions
    /// The section is not `g3` (the rate of its curvature rates would need the fourth derivatives of the supports);
    /// `motion` is finite.
    ///
    /// # Cost
    /// The two transitions twice over [`CURVATURE_LAYOUT_NODES`] nodes and a solve of three equations.
    /// The shared rule allocates only on first use.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurvatureArc, LayoutMotion, SpringJet};
    /// use pm_numerics::Vec3;
    ///
    /// // The corner of two perpendicular planes, with springs that move away from the corner at the rate 1: the section
    /// // grows with them, its lengths at the rate of the lengths per unit of distance.
    /// let plane = SpringJet { curvature: 0.0, rate: 0.0 };
    /// let springs = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    /// let arc = CurvatureArc::layout(Vec3::ZERO, springs, [plane; 2], 0.5, false).expect("a right angle");
    /// let motion = LayoutMotion { centre: Vec3::ZERO, springs, curvatures: [0.0; 2] };
    /// let rate = arc.rate(&motion).expect("a regular layout");
    /// for (rate, length) in rate.lengths().iter().zip(arc.lengths()) {
    ///     assert!((rate - length).abs() < 1e-9);
    /// }
    /// ```
    pub fn rate(&self, motion: &LayoutMotion) -> Result<CurvatureArcRate, LayoutError> {
        assert!(
            !self.g3,
            "the rate of a section continuous in the rate of its curvature needs the fourth derivatives of its supports"
        );
        let (r0, end) = (self.nodes[0].point.x, self.nodes[3].point);
        let plane = self.plane().rate(motion.centre, motion.springs);
        let (r0_rate, end_rate, turn_rate) = (plane.r0, plane.end, plane.turn);
        let system = LayoutSystem::new(
            Vec2::new(r0, 0.0),
            end,
            [self.nodes[0].curvature, self.nodes[3].curvature],
            self.shape,
        );
        let unknowns = [self.lengths[0], self.lengths[2], self.nodes[1].curvature];
        let (_, jacobian) = system.equations(unknowns);
        let inputs = LayoutInputRates {
            start: r0_rate,
            end: end_rate,
            turn: turn_rate,
            curvatures: motion.curvatures,
        };
        let pushed = system.input_rate(unknowns, &inputs);
        let [l0_rate, l1_rate, kappa_rate] = solve_small(jacobian, pushed.map(|g| -g)).ok_or(LayoutError::Folds)?;
        let ([l0, l1, kappa], [k0, k1]) = (unknowns, system.curvatures);
        let [k0_rate, k1_rate] = motion.curvatures;
        let t = system.transitions(unknowns);
        let second = NodeRate {
            point: end_rate
                + (t.second.per_length * l1 - t.second.integral) * l1_rate
                + t.second.per_curvature * (l1 * l1 * kappa_rate)
                + t.second.per_support * (l1 * l1 * k1_rate)
                - t.second.integral.perpendicular() * (l1 * turn_rate),
            heading: turn_rate - (l1_rate * (k1 + kappa) + l1 * (k1_rate + kappa_rate)) / 2.0,
            curvature: kappa_rate,
        };
        let (first, middle_rate) = if self.has_middle() {
            (
                NodeRate {
                    point: Vec2::new(r0_rate, 0.0)
                        + (t.first.integral + t.first.per_length * l0) * l0_rate
                        + t.first.per_curvature * (l0 * l0 * kappa_rate)
                        + t.first.per_support * (l0 * l0 * k0_rate),
                    heading: (l0_rate * (k0 + kappa) + l0 * (k0_rate + kappa_rate)) / 2.0,
                    curvature: kappa_rate,
                },
                (1.0 - self.shape) * (turn_rate * kappa - system.turn * kappa_rate) / (kappa * kappa),
            )
        } else {
            (second, 0.0)
        };
        Ok(CurvatureArcRate {
            centre: motion.centre,
            x: plane.x,
            y: plane.y,
            nodes: [
                NodeRate {
                    point: Vec2::new(r0_rate, 0.0),
                    heading: 0.0,
                    curvature: k0_rate,
                },
                first,
                second,
                NodeRate {
                    point: end_rate,
                    heading: turn_rate,
                    curvature: k1_rate,
                },
            ],
            lengths: [l0_rate, middle_rate, l1_rate],
        })
    }

    /// The plane of the section, as its layout found it.
    fn plane(&self) -> SectionPlane {
        SectionPlane {
            x: self.x,
            y: self.y,
            r0: self.nodes[0].point.x,
            end: self.nodes[3].point,
        }
    }

    /// The point at the normalized place w = 2 v / T, −1 at the spring A and 1 at the spring B: [`CurvatureArc::point`]
    /// at v = w · T / 2, beyond the springs on the continued end pieces.
    ///
    /// # Cost
    /// As [`CurvatureArc::point`].
    pub fn point_normalized(&self, w: f64) -> Vec3 {
        self.point(w * self.band() / 2.0)
    }

    /// The derivative by u of the point at the normalized place w held fixed ([`CurvatureArc::point_normalized`]), for
    /// the rates `rate` of the section ([`CurvatureArc::rate`]).
    ///
    /// On its piece between the places a and b of its nodes, at t = (v − a) / (b − a), the point is Q(t), the Hermite
    /// polynomial over [0, 1] of the jets of the nodes scaled by (b − a)ᵏ for the k-th derivative. At w held fixed, v =
    /// w · T / 2 moves and the places of the nodes too: q′ = ∂Q/∂u at t, the Hermite polynomial of the rates of the
    /// scaled jets, plus dq/dv · (v′ − a′ − t (b − a)′). In space the plane moves with it: C′ + x′ q_x + y′ q_y + x q′_x
    /// + y q′_y.
    ///
    /// # Preconditions
    /// `rate` is the rate of this section; the section is not `g3`.
    ///
    /// # Cost
    /// Two Hermite quintics, a product of degrees one and four and a quintic evaluation, without allocation.
    pub fn point_normalized_rate(&self, rate: &CurvatureArcRate, w: f64) -> Vec3 {
        assert!(
            !self.g3,
            "the rate of a point of a section continuous in the rate of its curvature is not given"
        );
        let v = w * self.band() / 2.0;
        let (breaks, spans) = (self.breaks(), self.spans());
        let index = spans
            .iter()
            .position(|&[_, to]| {
                compare_exact(
                    v,
                    breaks[to],
                    "a place against the break of a piece, where both pieces agree",
                ) != Ordering::Greater
            })
            .unwrap_or(spans.len() - 1);
        self.moving_piece(rate, spans[index])[1].value(w)
    }

    /// The Hermite polynomial and its rate on one moving interval, reparametrized to the normalized band.
    fn moving_piece(&self, rate: &CurvatureArcRate, [from, to]: [usize; 2]) -> [Segment<Vec3>; 2] {
        let (band, band_rate) = (self.band(), rate.lengths.iter().sum::<f64>());
        let (breaks, break_rates) = (self.breaks(), rate.breaks());
        let width = breaks[to] - breaks[from];
        let width_rate = break_rates[to] - break_rates[from];
        let scaled = |node: usize| {
            let (jet, jet_rate) = (self.nodes[node].jet(), self.nodes[node].jet_rate(&rate.nodes[node]));
            let mut power = 1.0;
            let mut values = [Vec2::ZERO; G2_JET];
            let mut rates = [Vec2::ZERO; G2_JET];
            for k in 0..G2_JET {
                values[k] = jet[k] * power;
                // d(J wᵏ) = J′ wᵏ + k J wᵏ⁻¹ w′, with wᵏ⁻¹ the power before this one.
                let previous = if k == 0 { 0.0 } else { power / width };
                rates[k] = jet_rate[k] * power + jet[k] * (k as f64 * previous * width_rate);
                power *= width;
            }
            (values, rates)
        };
        let ((start, start_rate), (end, end_rate)) = (scaled(from), scaled(to));
        let [lo, hi] = [from, to].map(|i| 2.0 * breaks[i] / band);
        let q = Segment::hermite(0.0, 1.0, &start, &end);
        let moved = Segment::hermite(0.0, 1.0, &start_rate, &end_rate);
        // At fixed w, dt/du is affine in t. Multiply it by dQ/dt in Bernstein form on the unit interval.
        let dt = [
            (lo * band_rate / 2.0 - break_rates[from]) / width,
            (hi * band_rate / 2.0 - break_rates[to]) / width,
        ];
        let degree = q.degree();
        let mut shift = [Vec2::ZERO; 2 * G2_JET];
        pm_numerics::bernstein_product(&dt, &q.hodograph().points[..degree], &mut shift);
        let mut point = Segment::empty(degree, lo, hi, false);
        let mut velocity = Segment::empty(degree, lo, hi, false);
        for (i, offset) in shift.into_iter().enumerate() {
            let p = q.points[i];
            let v = moved.points[i] + offset;
            point.points[i] = self.lifted(p);
            velocity.points[i] = rate.centre + rate.x * p.x + rate.y * p.y + self.x * v.x + self.y * v.y;
        }
        [point, velocity]
    }

    /// The length T of the band in v: the sum of the lengths of the pieces.
    fn band(&self) -> f64 {
        self.lengths.iter().sum()
    }

    /// The places v of the springs A and B: ∓T/2.
    ///
    /// # Cost
    /// O(1).
    pub fn contact_places(&self) -> (f64, f64) {
        let half = self.band() / 2.0;
        (-half, half)
    }

    /// The range of v that the curve covers: the band and the reach beyond each spring.
    ///
    /// # Cost
    /// O(1).
    pub fn place_range(&self) -> (f64, f64) {
        let (a, b) = self.contact_places();
        (a - self.reach * self.lengths[0], b + self.reach * self.lengths[2])
    }

    /// How far the curve reaches beyond each spring, as a share of the length of the transition there.
    ///
    /// # Cost
    /// O(1).
    pub fn reach(&self) -> f64 {
        self.reach
    }

    /// The point of the plane in space.
    fn lifted(&self, q: Vec2) -> Vec3 {
        self.centre + self.x * q.x + self.y * q.y
    }

    /// One Hermite polynomial between consecutive nodes in the plane of the section.
    fn plane_piece(&self, [from, to]: [usize; 2]) -> Segment<Vec2> {
        let derivatives = if self.g3 { G2_JET + 1 } else { G2_JET };
        let breaks = self.breaks();
        Segment::hermite(
            breaks[from],
            breaks[to],
            &self.nodes[from].jet()[..derivatives],
            &self.nodes[to].jet()[..derivatives],
        )
    }

    /// The pieces of the Curve over the band in its plane. Two where the middle is dropped.
    fn plane_pieces(&self) -> Vec<Segment<Vec2>> {
        self.spans().iter().map(|&span| self.plane_piece(span)).collect()
    }

    /// The places v of the nodes: the spring A, the joints J₀ and J₁ (one place where the middle is dropped) and the
    /// spring B.
    fn breaks(&self) -> [f64; 4] {
        let (lo, _) = self.contact_places();
        [
            lo,
            lo + self.lengths[0],
            lo + self.lengths[0] + self.lengths[1],
            lo + self.band(),
        ]
    }

    /// The pieces of the band as the nodes each joins, the index of a node also that of its place among
    /// [`CurvatureArc::breaks`]: A to J₀, J₀ to J₁ and J₁ to B, or A to J₁ and J₁ to B where the middle is dropped.
    fn spans(&self) -> &'static [[usize; 2]] {
        if self.has_middle() {
            &[[0, 1], [1, 2], [2, 3]]
        } else {
            &[[0, 2], [2, 3]]
        }
    }

    /// Whether the middle arc has a length of its own.
    fn has_middle(&self) -> bool {
        compare_exact(
            self.lengths[1],
            0.0,
            "the length of the middle, set to 0 exactly where the layout drops it",
        ) == Ordering::Greater
    }

    /// The pieces of the curve in space over the place range with the reach `reach`, the end pieces continued beyond
    /// the springs ([`Segment::continued_over`]).
    fn pieces_over(&self, reach: f64) -> Vec<Segment<Vec3>> {
        let mut plane = self.plane_pieces();
        let last = plane.len() - 1;
        let (a0, b0) = plane[0].range();
        plane[0] = plane[0].continued_over(a0 - reach * self.lengths[0], b0);
        let (a1, b1) = plane[last].range();
        plane[last] = plane[last].continued_over(a1, b1 + reach * self.lengths[2]);
        plane
            .iter()
            .map(|p| {
                let (a, b) = p.range();
                let points: Vec<Vec3> = (0..=p.degree()).map(|k| self.lifted(p.points[k])).collect();
                Segment::polynomial(a, b, &points)
            })
            .collect()
    }

    /// The multiplicity of the inner knots: the degree less 2 for a join C2, less 3 for C3 with `g3`.
    fn multiplicity(&self) -> usize {
        if self.g3 { 4 } else { 3 }
    }

    /// The curve over the reach `reach` as a B-spline, if it is regular.
    fn curve_over(&self, reach: f64) -> Option<NurbsCurve> {
        NurbsCurve::from_joined_pieces(&self.pieces_over(reach), self.multiplicity()).ok()
    }

    /// The section with its reach narrowed so that its curve over the reach is a regular B-spline whose every control
    /// point satisfies `keep`, e.g. lies off the axis of a rotation that sweeps it: the largest reach up to the present
    /// one that does, found by halving it [`CONIC_REACH_HALVINGS`] times where it does not, as for a conic; empty where
    /// the band alone does not.
    ///
    /// # Preconditions
    /// The control points satisfy `keep` the less, the farther the reach.
    ///
    /// # Cost
    /// Up to [`CONIC_REACH_HALVINGS`] times the curve over a reach.
    pub fn within(&self, keep: impl Fn(Vec3) -> bool) -> Option<CurvatureArc> {
        let holds = |reach: f64| {
            self.curve_over(reach)
                .is_some_and(|curve| curve.points().iter().all(|p| keep(*p)))
        };
        if holds(self.reach) {
            return Some(*self);
        }
        if !holds(0.0) {
            return None;
        }
        let (mut near, mut far) = (0.0, self.reach);
        for _ in 0..CONIC_REACH_HALVINGS {
            let middle = (near + far) / 2.0;
            if holds(middle) {
                near = middle;
            } else {
                far = middle;
            }
        }
        Some(CurvatureArc { reach: near, ..*self })
    }

    /// The curve as a B-spline over the place v ([`CurvatureArc::place_range`]): quintic joined C2, septic joined C3
    /// with `g3`.
    ///
    /// # Cost
    /// One B-spline of 12 control points (16 with `g3`, one piece fewer without a middle) on the heap.
    pub fn curve(&self) -> Curve {
        Curve::Nurbs(Arc::new(self.curve_over(self.reach).expect(
            "the curve over the reach of a section is regular, as its layout and its narrowing established",
        )))
    }

    /// The point at the place v: the piece of v, the end pieces continued beyond the springs.
    ///
    /// # Cost
    /// The Hermite pieces of the band and one evaluation.
    pub fn point(&self, v: f64) -> Vec3 {
        let pieces = self.plane_pieces();
        self.lifted(pieces[piece_of(&pieces, v)].value(v))
    }

    /// The section moved by the rigid motion `t`.
    ///
    /// # Preconditions
    /// `t` is a rigid motion.
    ///
    /// # Cost
    /// O(1).
    pub fn transformed(&self, t: &Transform) -> CurvatureArc {
        CurvatureArc {
            centre: t.apply_point(self.centre),
            x: t.apply_vector(self.x),
            y: t.apply_vector(self.y),
            ..*self
        }
    }

    /// The place v where the ray from the centre of the ball through `p`, projected into the plane, meets the curve
    /// within its range: on the band first, else on the reach beyond either spring; empty where it meets it nowhere.
    /// The curve turns monotonically about the centre over the band, so the ray meets it there once. A place whose
    /// point lies within the target of the corrector of the line of the ray counts as on it.
    ///
    /// # Cost
    /// A root search over the pieces ([`Roots::find_in`]).
    fn ray_place(&self, p: Vec3) -> Option<f64> {
        let d = p - self.centre;
        let direction = Vec2::new(d.dot(self.x), d.dot(self.y)).normalized()?;
        let pieces = self.plane_pieces();
        let at = |v: f64| {
            let (point, slope) = pieces[piece_of(&pieces, v)].value_and_derivative(v);
            (point.cross(direction), slope.cross(direction))
        };
        let (lo, hi) = self.place_range();
        let (a, b) = self.contact_places();
        // A point of the curve on the line of the ray, on the side of the ray rather than behind the centre.
        let on_ray = |v: f64| {
            compare_exact(
                pieces[piece_of(&pieces, v)].value(v).dot(direction),
                0.0,
                "the side of the centre a point on the line of the ray lies on, a length far from zero on the curve",
            ) == Ordering::Greater
        };
        let at_target = |f: f64| classify(f, CORRECTOR_TARGET) == Comparison::Within;
        [(a, b), (lo, a), (b, hi)].into_iter().find_map(|(s, t)| {
            let (fs, ft) = (at(s), at(t));
            let root = if at_target(fs.0) {
                Some(s)
            } else if at_target(ft.0) {
                Some(t)
            } else if Roots::brackets(fs.0, ft.0) {
                Roots::find_in_from(at, (s, fs), (t, ft), CORRECTOR_TARGET).ok()
            } else {
                None
            };
            root.filter(|&v| on_ray(v))
        })
    }

    /// The place v of the point `p` of the curve, where the ray from the centre through it meets the curve; a point off
    /// the curve within a tolerance gives the place of a point of the curve near it. The ends of the range where the ray
    /// meets the curve nowhere: the nearer spring's side by the side of the ray.
    ///
    /// # Preconditions
    /// `p` lies on the curve or near it, within its range.
    ///
    /// # Cost
    /// A root search over the pieces.
    pub fn place_of(&self, p: Vec3) -> f64 {
        self.ray_place(p).unwrap_or_else(|| {
            let (lo, hi) = self.place_range();
            let d = p - self.centre;
            match compare_exact(
                d.dot(self.y),
                0.0,
                "the side of the axis towards the spring A, either at zero",
            ) {
                Ordering::Greater => hi,
                Ordering::Less | Ordering::Equal => lo,
            }
        })
    }

    /// The signed distance of `x` beyond the curve, seen from the centre of the ball, in the plane of the section:
    /// along the ray from the centre through x (projected into the plane), the distance of x from the centre less that
    /// of the point where the ray meets the curve. Positive beyond the curve, negative on the side of the centre. Where
    /// the ray meets the curve nowhere within its range, the distance from the line of the springs away from the
    /// centre, as on a chord.
    ///
    /// # Preconditions
    /// The section has been moved to the place of `x` ([`CurvatureArc::transformed`]).
    ///
    /// # Cost
    /// A root search over the pieces.
    pub fn beyond(&self, x: Vec3) -> f64 {
        let d = x - self.centre;
        let radial = (d - self.x.cross(self.y) * d.dot(self.x.cross(self.y))).length();
        match self.ray_place(x) {
            Some(v) => radial - (self.point(v) - self.centre).length(),
            None => {
                let (a, b) = (self.lifted(self.nodes[0].point), self.lifted(self.nodes[3].point));
                let middle = (a + b) * 0.5;
                let along = (b - a).normalized().expect("the springs of a section differ");
                let away = (middle - self.centre)
                    .perpendicular_to(along)
                    .normalized()
                    .expect("the centre of a section lies off the line of its springs");
                (x - middle).dot(away)
            }
        }
    }

    /// The point of the middle place v = 0, the shoulder of the section.
    ///
    /// # Cost
    /// As [`CurvatureArc::point`].
    pub fn shoulder(&self) -> Vec3 {
        self.point(0.0)
    }

    /// How far from a spring the section stays within `tol` of the trace of its support: the touch of the order one
    /// above the last the pieces meet ([`nth_order_reach`]). Without `g3` the third order, with the difference of the
    /// rates of the curvature of the section and of the trace at the spring; with `g3` the fourth, with the second rate
    /// of the curvature of the section against 0, that of a line or a circle, the traces of the supports a section
    /// folds on. The larger of the two springs, the flatter touch, as the reach of a chain takes its flattest section.
    ///
    /// # Preconditions
    /// `tol` ≥ 0.
    ///
    /// # Cost
    /// The derivatives of the two end pieces at the springs.
    pub fn touch_reach(&self, tol: f64) -> f64 {
        let pieces = self.plane_pieces();
        let last = pieces.len() - 1;
        let at_spring = |index: usize, v: f64, node: &Node| {
            // The derivatives by v at the spring, where the speed is 1 and the second derivative normal to the tangent.
            let mut derivatives = [Vec2::ZERO; 5];
            let mut piece = pieces[index];
            for derivative in &mut derivatives {
                *derivative = piece.value(v);
                piece = piece.hodograph();
            }
            if self.g3 {
                // κ″ = r″ × r‴ + r′ × r⁗ where |r′| = 1 and r′ · r″ = 0, r′ · r‴ = −κ².
                let second = derivatives[2].cross(derivatives[3]) + derivatives[1].cross(derivatives[4]);
                nth_order_reach(4, second, tol)
            } else {
                // κ′ = r′ × r‴ where |r′| = 1 and r′ · r″ = 0.
                nth_order_reach(3, derivatives[1].cross(derivatives[3]) - node.rate, tol)
            }
        };
        let (a, b) = self.contact_places();
        larger_exact(
            at_spring(0, a, &self.nodes[0]),
            at_spring(last, b, &self.nodes[3]),
            "the reaches of the two springs, the larger of which is the flatter touch; a tie changes nothing",
        )
    }
}

/// q(shape): the ratio of the radius of the spring ball to the radius of the middle arc on a right-angled wedge of
/// planes, the inverse of the middle radius that the layout gives there with springs 1 from the corner. A feature
/// gives the radius r of the middle at a right angle, and the ball of the section is that of r · q(shape): 1.080 at the
/// shape 0.1, 1.416 at 0.5 and 1.870 at 1, growing with the shape.
///
/// # Preconditions
/// 0 < `shape` ≤ 1.
///
/// # Cost
/// One layout.
///
/// # Examples
/// ```
/// use pm_geometry::curvature_spring_ratio;
///
/// assert!((curvature_spring_ratio(0.5) - 1.416).abs() < 1e-3);
/// ```
pub fn curvature_spring_ratio(shape: f64) -> f64 {
    let plane = SpringJet {
        curvature: 0.0,
        rate: 0.0,
    };
    let springs = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    let arc = CurvatureArc::layout(Vec3::ZERO, springs, [plane; 2], shape, false)
        .expect("a right angle between planes has a layout for every shape");
    1.0 / arc.middle_radius()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::eval::CurveEval;

    const PLANE: SpringJet = SpringJet {
        curvature: 0.0,
        rate: 0.0,
    };

    /// The springs of the ball of radius 1 about the origin whose contact points turn by `turn`: (1, 0, 0) and
    /// (cos turn, sin turn, 0).
    fn springs(turn: f64) -> [Vec3; 2] {
        let (sin, cos) = sin_cos(turn);
        [Vec3::new(1.0, 0.0, 0.0), Vec3::new(cos, sin, 0.0)]
    }

    fn wedge(turn: f64, jets: [SpringJet; 2], shape: f64, g3: bool) -> CurvatureArc {
        CurvatureArc::layout(Vec3::ZERO, springs(turn), jets, shape, g3).expect("a layout")
    }

    /// The signed curvature and its rate by the arc length of a piece at v, from its derivatives: κ = r′ × r″ / |r′|³.
    fn curvature_of(piece: &Segment<Vec2>, v: f64) -> (f64, f64) {
        let first = piece.hodograph();
        let second = first.hodograph();
        let third = second.hodograph();
        let (d1, d2, d3) = (first.value(v), second.value(v), third.value(v));
        let speed = d1.length();
        let kappa = d1.cross(d2) / (speed * speed * speed);
        // dκ/dt = (r′ × r‴) / |r′|³ − 3 κ (r′ · r″) / |r′|², by the arc length over the speed.
        let rate = (d1.cross(d3) / (speed * speed * speed) - 3.0 * kappa * d1.dot(d2) / (speed * speed)) / speed;
        (kappa, rate)
    }

    #[test]
    fn the_spring_ratio_has_the_values_of_the_earlier_application_and_grows_with_the_shape() {
        for (shape, q) in [(0.1, 1.080), (0.5, 1.416), (1.0, 1.870)] {
            assert!((curvature_spring_ratio(shape) - q).abs() < 5e-4, "q({shape})");
        }
        let ratios: Vec<f64> = (1..=10).map(|i| curvature_spring_ratio(f64::from(i) / 10.0)).collect();
        assert!(ratios.windows(2).all(|w| w[0] < w[1]) && ratios[0] > 1.0);
        // The middle of the layout of springs 1 from the corner of a right angle has the radius 1 / q.
        let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, false);
        assert!((arc.middle_radius() * curvature_spring_ratio(0.5) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_middle_of_a_wedge_of_sixty_degrees_is_a_twentieth_wider_than_at_a_right_angle() {
        // Faces at 60° turn the section by 120°; the ball of r · q(0.5) has the middle radius 1.05 · r there.
        let q = curvature_spring_ratio(0.5);
        let arc = CurvatureArc::layout(
            Vec3::ZERO,
            springs(2.0 * PI / 3.0).map(|p| p * q),
            [PLANE; 2],
            0.5,
            false,
        )
        .expect("a layout");
        assert!((arc.middle_radius() - 1.053).abs() < 1e-3, "{}", arc.middle_radius());
    }

    /// Whether the polynomial with the Bernstein coefficients `b` stays at or below `tol` over its interval: every
    /// coefficient is, or both halves are by de Casteljau, down to `depth` halvings.
    fn nowhere_above(b: &[f64], tol: f64, depth: usize) -> bool {
        if b.iter().all(|&c| c <= tol) {
            return true;
        }
        if depth == 0 || b[0] > tol || b[b.len() - 1] > tol {
            return false;
        }
        let (mut left, mut right) = (b.to_vec(), b.to_vec());
        pm_numerics::bernstein_split_left(&mut left, 0.5);
        pm_numerics::bernstein_split_right(&mut right, 0.5);
        nowhere_above(&left, tol, depth - 1) && nowhere_above(&right, tol, depth - 1)
    }

    #[test]
    fn a_section_between_a_curved_trace_and_a_line_meets_each_only_at_its_spring() {
        // The ball of radius 1 about the origin touches the circle of radius 3 about (−2, 0), which holds the ball, at
        // (1, 0) and the line y = 1 at (0, 1): the turn π/2, shape 0.3. An independent reconstruction of the layout
        // gives the lengths (0.40846388, 0.93530677, 0.27741164) and κ = 1.17561153. The section leaves each trace at
        // its spring towards the ball and meets it nowhere else: the side functions y − 1 and |p − c|² − 9, on the
        // Bernstein coefficients of every piece, stay at or below the rounding. A rule that keeps the jets of the
        // nodes but gives the pieces other intervals (the shares of a wedge of planes at a common speed) crosses the
        // line once more on the last transition and lies 4 · 10⁻⁵ beyond it. Checked in both orientations, scaled and
        // moved, and mirrored: none of these changes the lengths but by the scale.
        let lengths = [0.40846388, 0.93530677, 0.27741164];
        let kappa = 1.17561153;
        let circle = SpringJet {
            curvature: 1.0 / 3.0,
            rate: 0.0,
        };
        // (reversed, scale, offset, mirrored in x)
        for (reversed, scale, offset, mirror) in [
            (false, 1.0, Vec3::ZERO, false),
            (true, 1.0, Vec3::ZERO, false),
            (false, 7.5, Vec3::new(2.0, -5.0, 3.0), false),
            (false, 1.0, Vec3::ZERO, true),
            (true, 0.25, Vec3::new(-1.0, 4.0, 0.5), true),
        ] {
            let place = |p: Vec2| {
                let x = if mirror { -p.x } else { p.x };
                offset + Vec3::new(x, p.y, 0.0) * scale
            };
            let (centre, on_circle, on_line) = (
                place(Vec2::ZERO),
                place(Vec2::new(1.0, 0.0)),
                place(Vec2::new(0.0, 1.0)),
            );
            let scaled = SpringJet {
                curvature: circle.curvature / scale,
                rate: 0.0,
            };
            let arc = if reversed {
                CurvatureArc::layout(centre, [on_line, on_circle], [PLANE, scaled], 0.3, false)
            } else {
                CurvatureArc::layout(centre, [on_circle, on_line], [scaled, PLANE], 0.3, false)
            }
            .expect("a layout");
            let case = format!("reversed {reversed}, scale {scale}, mirrored {mirror}");
            let expected = if reversed {
                [lengths[2], lengths[1], lengths[0]]
            } else {
                lengths
            };
            for (got, want) in arc.lengths().iter().zip(expected) {
                assert!(
                    (got - want * scale).abs() < 1e-7 * scale,
                    "{case}: lengths {:?}",
                    arc.lengths()
                );
            }
            assert!((arc.middle_radius() * kappa - scale).abs() < 1e-7 * scale, "{case}: κ");
            let (circle_centre, radius) = (place(Vec2::new(-2.0, 0.0)), 3.0 * scale);
            let line = (on_line, place(Vec2::new(0.0, 0.0)) - on_line);
            for piece in arc.plane_pieces() {
                let points: Vec<Vec3> = piece.hull().map(|q| arc.lifted(q)).collect();
                // How far beyond the line a point lies: its distance from it, positive away from the ball.
                let towards_ball = line.1 * (1.0 / line.1.length());
                let beyond_line: Vec<f64> = points.iter().map(|&p| -(p - line.0).dot(towards_ball)).collect();
                assert!(
                    nowhere_above(&beyond_line, 1e-12 * scale, 8),
                    "{case}: beyond the line {beyond_line:?}"
                );
                let [dx, dy, dz]: [Vec<f64>; 3] = [0, 1, 2].map(|k| {
                    points
                        .iter()
                        .map(|&p| {
                            let d = p - circle_centre;
                            [d.x, d.y, d.z][k]
                        })
                        .collect()
                });
                let squared: Vec<f64> = [&dx, &dy, &dz]
                    .iter()
                    .map(|d| {
                        let mut square = vec![0.0; 2 * d.len() - 1];
                        pm_numerics::bernstein_product(d, d, &mut square);
                        square
                    })
                    .fold(vec![-radius * radius; 2 * points.len() - 1], |sum, part| {
                        sum.iter().zip(part).map(|(s, p)| s + p).collect()
                    });
                assert!(
                    nowhere_above(&squared, 1e-11 * scale * scale, 8),
                    "{case}: outside the circle {squared:?}"
                );
            }
        }
        // The same jets of the nodes over the shares of a wedge of planes, shape / (1 + shape) for each transition, at
        // the common speed T / 2 in v ∈ [−1, 1]: the last transition, from its joint to the spring on the line, crosses
        // the line a second time and lies up to 4.175 · 10⁻⁵ beyond it.
        let arc = wedge(PI / 2.0, [circle, PLANE], 0.3, false);
        let total: f64 = arc.lengths().iter().sum();
        let share = 0.3 / 1.3 * total;
        let last = Segment::hermite(0.0, share, &arc.nodes[2].jet()[..3], &arc.nodes[3].jet()[..3]);
        let beyond: Vec<f64> = last.hull().map(|q| q.y - 1.0).collect();
        assert!(
            !nowhere_above(&beyond, 1e-12, 8),
            "the wedge shares stay on the side of the ball"
        );
        let farthest = (0..=10_000)
            .map(|i| last.value(share * f64::from(i) / 10_000.0).y - 1.0)
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((farthest - 4.175e-5).abs() < 1e-8, "{farthest}");
    }

    #[test]
    fn a_section_between_a_curved_trace_and_a_line_takes_off_the_area_the_earlier_kernel_takes_off() {
        // The same corner as above in the plane: inside the circle of radius 3 about (−2, 0) and below the line y = 1,
        // with the corner K = (√8 − 2, 1). The round takes off what lies between K and the section: by Green's
        // theorem, ½ ∮ (x dy − y dx) along the arc of the circle from A to K, the line from K to B, and the section
        // back to A. The earlier kernel builds this corner, scaled by 3 and extruded 10, from its file, with the
        // radius 3 / q(shape) of the middle that gives the ball of radius 3, and loses 9.989961479660 with shape 0.3
        // and 8.638423310811 with shape 0.5 (of 1802.171362588862): the area over 3² · 10 is the area of the section
        // at the scale 1. Its surface is a fit within its own tolerance.
        let circle = SpringJet {
            curvature: 1.0 / 3.0,
            rate: 0.0,
        };
        let corner_x = pm_numerics::sqrt(8.0) - 2.0;
        let arc = 0.5 * (9.0 * pm_numerics::asin(1.0 / 3.0) - 6.0 / 3.0);
        let line = 0.5 * corner_x;
        let (nodes, weights) = gauss_legendre(8);
        for (shape, lost) in [(0.3, 9.989961479660), (0.5, 8.638423310811)] {
            let section = wedge(PI / 2.0, [circle, PLANE], shape, false);
            let mut along = 0.0;
            for piece in section.plane_pieces() {
                let (a, b) = piece.range();
                for (x, w) in nodes.iter().zip(&weights) {
                    let (q, d) = piece.value_and_derivative(a + (b - a) * (x + 1.0) / 2.0);
                    along += w * (b - a) / 2.0 * (q.x * d.y - q.y * d.x);
                }
            }
            let area = arc + line - 0.5 * along;
            assert!(
                (area - lost / 90.0).abs() < 1e-6,
                "shape {shape}: {area} against {}",
                lost / 90.0
            );
        }
    }

    /// The inputs of a layout that move with u: the centre, the springs at unequal distances from it, and the
    /// curvatures of the traces, one support curved towards the ball and one away.
    fn moving(u: f64) -> (Vec3, [Vec3; 2], [SpringJet; 2]) {
        let centre = Vec3::new(0.05 * u, -0.02 * u, 0.1 * u * u);
        let springs = [
            Vec3::new(1.0 + 0.2 * u, 0.1 * u, 0.05 * u * u),
            Vec3::new(0.3 * u - 0.1, 1.1 - 0.1 * u * u, 0.4 * u),
        ];
        let jet = |curvature: f64| SpringJet { curvature, rate: 0.0 };
        (centre, springs, [jet(1.0 / 3.0 + 0.1 * u), jet(-0.2 + 0.15 * u * u)])
    }

    #[test]
    fn one_transverse_basis_preserves_both_layouts_of_a_translating_section() {
        let motion = LayoutMotion {
            centre: Vec3::Z,
            springs: [Vec3::Z; 2],
            curvatures: [0.0; 2],
        };
        let stations = [0.5, 1.0].map(|shape| {
            let arc = wedge(PI / 2.0, [PLANE; 2], shape, false);
            CurvatureStation {
                arc,
                rate: arc.rate(&motion).unwrap(),
            }
        });
        let both = CurvatureFit::project(&stations).unwrap();
        assert!(!both.error.unresolved_orientation);
        assert!(both.error.position <= pm_numerics::TRANSVERSE_FIT_ACCURACY);
        assert!(both.error.velocity <= pm_numerics::CORRECTOR_TARGET);
        let reversed = CurvatureFit::project(&[stations[1], stations[0]]).unwrap();
        assert_eq!(both.basis, reversed.basis);
        for (i, s) in stations.iter().enumerate() {
            assert_eq!(both.rows[i], reversed.rows[1 - i]);
            let exact = s.arc.curve();
            let scale = s.arc.contact_places().1;
            for [position, velocity] in both.pieces(i) {
                let (l, h) = position.range();
                for v in [l, (l + h) / 2.0, h] {
                    let p = exact.eval(v * scale);
                    assert!(p.dist(position.value(v)) <= pm_numerics::TRANSVERSE_FIT_ACCURACY);
                    assert!(velocity.value(v).dist(Vec3::Z) <= pm_numerics::CORRECTOR_TARGET);
                }
            }
        }
        let [a, b] = stations.map(|s| CurvatureFit::project(&[s]).unwrap());
        assert_eq!(a.common_basis([]).unwrap(), a.basis);
        let common = a.common_basis([&b.basis]).unwrap();
        assert_eq!(common, b.common_basis([&a.basis]).unwrap());
        assert_eq!(common.range(), both.basis.range());
        for source in [&a.basis, &b.basis] {
            for (_, v, _) in source.intervals().skip(1) {
                assert!(common.intervals().any(|(_, t, _)| t == v));
            }
        }
    }

    #[test]
    fn a_section_between_stations_is_checked_on_the_delivered_net() {
        let station = |u, shape| {
            let motion = LayoutMotion {
                centre: Vec3::Z,
                springs: [Vec3::Z; 2],
                curvatures: [0.0; 2],
            };
            let centre = Vec3::Z * u;
            let contacts = springs(PI / 2.0).map(|p| p + centre);
            let arc = CurvatureArc::layout(centre, contacts, [PLANE; 2], shape, false).unwrap();
            CurvatureStation {
                arc,
                rate: arc.rate(&motion).unwrap(),
            }
        };
        let ts = [0.0, 0.5, 1.0];
        for shape in [0.5, 1.0] {
            let fit = CurvatureFit::project(&ts.map(|u| station(u, shape))).unwrap();
            let band = CurvatureFit::surface(&ts, Arc::new(fit.basis), &fit.rows, false, [None; 2]).unwrap();
            for u in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let bound = station(u, shape).residual(&band, u);
                assert!(!bound.unresolved_orientation);
                assert!(bound.position <= pm_numerics::TRANSVERSE_FIT_ACCURACY);
                assert!(bound.velocity <= pm_numerics::CORRECTOR_TARGET);
                let shifted = station(u + 1.0, shape).residual(&band, u);
                assert!(shifted.position >= 1.0);
            }
        }
    }

    #[test]
    #[should_panic(expected = "at least one station")]
    fn a_transverse_projection_requires_a_station() {
        let _ = CurvatureFit::project(&[]);
    }

    #[test]
    fn the_rates_of_a_section_are_those_of_differences_of_its_layouts_in_both_directions() {
        // For each shape (with a middle, and shape 1 without), the rates of the lengths, of κ and of the points at
        // fixed normalized places, beyond the springs too, against central differences of the layouts at u ± h. The
        // section from B to A is the same curve: its lengths reversed, its point at w that at −w, and the same rates.
        let (u, h) = (0.3, 1e-5);
        let central = |f: &dyn Fn(f64) -> f64| (f(u + h) - f(u - h)) / (2.0 * h);
        for shape in [0.3, 0.7, 1.0] {
            for reversed in [false, true] {
                let layout = |u: f64| {
                    let (centre, mut springs, mut jets) = moving(u);
                    if reversed {
                        springs.reverse();
                        jets.reverse();
                    }
                    CurvatureArc::layout(centre, springs, jets, shape, false).expect("a layout")
                };
                let (centre, mut springs, mut jets) = moving(u);
                let difference = |k: usize| {
                    let (_, s, _) = moving(u + h);
                    let (_, t, _) = moving(u - h);
                    (s[k] - t[k]) * (0.5 / h)
                };
                let mut spring_rates = [difference(0), difference(1)];
                let curvature_rates = |k: usize| central(&|u| moving(u).2[k].curvature);
                let mut curvatures = [curvature_rates(0), curvature_rates(1)];
                if reversed {
                    springs.reverse();
                    jets.reverse();
                    spring_rates.reverse();
                    curvatures.reverse();
                }
                let arc = CurvatureArc::layout(centre, springs, jets, shape, false).expect("a layout");
                let motion = LayoutMotion {
                    centre: (moving(u + h).0 - moving(u - h).0) * (0.5 / h),
                    springs: spring_rates,
                    curvatures,
                };
                let rate = arc.rate(&motion).expect("a regular layout");
                let case = format!("shape {shape}, reversed {reversed}");
                for k in 0..3 {
                    let expected = central(&|u| layout(u).lengths()[k]);
                    assert!((rate.lengths()[k] - expected).abs() < 1e-7, "{case}: length {k}");
                }
                let expected = central(&|u| layout(u).nodes[1].curvature);
                assert!((rate.middle_curvature() - expected).abs() < 1e-7, "{case}: κ");
                let station = CurvatureStation { arc, rate };
                let pieces: Vec<_> = station.normalized_pieces().collect();
                assert_eq!(pieces.len(), arc.spans().len());
                let mut end = -1.0;
                for [position, velocity] in pieces {
                    let (a, b) = position.range();
                    assert_eq!(velocity.range(), (a, b));
                    assert_eq!(a, end);
                    end = b;
                    for w in [a, (a + b) / 2.0, b] {
                        assert!(position.value(w).dist(arc.point_normalized(w)) < 1e-12);
                        let difference = layout(u + h).point_normalized(w) - layout(u - h).point_normalized(w);
                        assert!(velocity.value(w).dist(difference * (0.5 / h)) < 1e-7);
                    }
                }
                assert_eq!(end, 1.0);
                for w in [-1.4, -1.0, -0.6, -0.1, 0.0, 0.35, 0.8, 1.0, 1.3] {
                    let expected = (layout(u + h).point_normalized(w) - layout(u - h).point_normalized(w)) * (0.5 / h);
                    let got = arc.point_normalized_rate(&rate, w);
                    assert!(
                        (got - expected).length() < 1e-7,
                        "{case}: w {w}: {got:?} against {expected:?}"
                    );
                    let reverse =
                        CurvatureArc::layout(centre, [springs[1], springs[0]], [jets[1], jets[0]], shape, false)
                            .expect("a layout");
                    let reverse_motion = LayoutMotion {
                        centre: motion.centre,
                        springs: [motion.springs[1], motion.springs[0]],
                        curvatures: [motion.curvatures[1], motion.curvatures[0]],
                    };
                    let reverse_rate = reverse.rate(&reverse_motion).expect("a regular layout");
                    let mirrored = reverse.point_normalized_rate(&reverse_rate, -w);
                    // Without a middle the one joint is the end of the transition from B in one section and from A
                    // in the other: they agree within the target of Newton, which the continuation beyond a spring
                    // magnifies.
                    assert!(
                        (got - mirrored).length() < 1e-8,
                        "{case}: w {w} from the other spring: {}",
                        (got - mirrored).length()
                    );
                }
                assert!(rate.lengths()[0].abs() > 1e-2, "{case}: a rate worth testing");
            }
        }
    }

    /// A solution of a ball at rest: the ball `ball`, the contact points `contacts` at the places `x` on the supports.
    fn at_rest(ball: Vec3, contacts: [Vec3; 2], x: [f64; 4]) -> SectionSolution {
        SectionSolution {
            u: 0.0,
            x,
            rate: [0.0; 4],
            ball,
            ball_rate: Vec3::ZERO,
            radius: 1.0,
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts,
            contact_rates: [Vec3::ZERO; 2],
        }
    }

    /// A ball of radius 1 that moves along z between the walls x = 1 and y = 1 from z = 0 to 2: its cross sections and
    /// the stations of the strip at 0, 1 and 2.
    fn along_two_walls() -> ([SectionSolution; 3], [CurvatureStation; 3]) {
        use crate::{Frame, Plane};
        let walls = [Vec3::X, Vec3::Y].map(|n| Plane::new(Frame::new(n, n, Vec3::Z).unwrap()));
        let jets = walls.map(|p| p.derivatives(0.0, 0.0, 3));
        let balls = [0.0, 1.0, 2.0].map(|u| {
            let centre = Vec3::Z * u;
            SectionSolution {
                u,
                rate: [1.0, 0.0, 1.0, 0.0],
                ball_rate: Vec3::Z,
                contact_rates: [Vec3::Z; 2],
                ..at_rest(centre, [centre + Vec3::X, centre + Vec3::Y], [u, 0.0, u, 0.0])
            }
        });
        let stations = balls.map(|s| CurvatureStation::from_derivatives(jets.each_ref(), &s, 0.5).unwrap());
        (balls, stations)
    }

    #[test]
    fn a_joined_strip_is_proven_where_both_parts_are_and_otherwise_where_this_one_is() {
        let (balls, sections) = along_two_walls();
        let [a, m, b] = sections;
        let halves = CurvatureStrip::interpolate(
            &balls,
            &[a, m, m, b],
            &[1],
            false,
            [None; 2],
            &KeptProjections::default(),
        )
        .unwrap();
        let whole = Range::new(0.0, 2.0);
        let rows =
            |strip: &CurvatureStrip| Range::spanning(strip.net.u_knots().range().0, strip.net.u_knots().range().1);
        let proven = |strip: &CurvatureStrip, position: f64| {
            let (lo, hi) = strip.net.v_knots().range();
            let motion = CurvatureBounds {
                position: UpperBound::new(position),
                reach: [-1.0 - lo, hi - 1.0].map(LowerBound::new),
                forward: LowerBound::new(0.5),
                intervals: 1,
            };
            strip.clone().with_proof(rows(strip), motion)
        };
        for end in [0, 1] {
            // The other half, fitted to the end of this one.
            let kept = &halves[1 - end];
            let held = kept.boundary(end);
            let mut joins = [None; 2];
            joins[1 - end] = Some(&held);
            let added = CurvatureStrip::interpolate(
                &balls[end..=end + 1],
                &sections[end..=end + 1],
                &[],
                false,
                joins,
                &KeptProjections::default(),
            )
            .unwrap()
            .pop()
            .unwrap();
            assert_eq!(kept.continued_by(&added, end).unwrap().proven, None);
            for (joined, of) in [
                (proven(kept, 1e-7).continued_by(&added, end), kept),
                (kept.continued_by(&proven(&added, 1e-7), end), &added),
            ] {
                let joined = joined.unwrap();
                assert_eq!(joined.proven.expect("the proof of one half").rows, rows(of));
                assert_eq!(joined.unproven_rows(whole).len(), 1);
            }
            let both = proven(kept, 1e-7).continued_by(&proven(&added, 2e-7), end).unwrap();
            let carried = both.proven.expect("both halves are proven");
            assert_eq!(carried.rows, whole);
            assert_eq!(carried.motion.intervals, 2);
            let position = carried.motion.position.value();
            assert!((2e-7..2e-7 + CORRECTOR_TARGET).contains(&position), "{position}");
            assert!(both.unproven_rows(whole).is_empty());
        }
    }

    #[test]
    fn strip_limits_and_held_boundaries_preserve_the_same_translation() {
        let (balls, sections) = along_two_walls();
        let [a, m, b] = sections;
        let whole = CurvatureStrip::interpolate(&balls, &sections, &[], false, [None; 2], &KeptProjections::default())
            .unwrap()
            .pop()
            .unwrap();
        let halves = CurvatureStrip::interpolate(
            &balls,
            &[a, m, m, b],
            &[1],
            false,
            [None; 2],
            &KeptProjections::default(),
        )
        .unwrap();
        assert_eq!(halves.len(), 2);
        for i in [0, 1] {
            let held = halves[1 - i].boundary(i);
            let mut ends = [None; 2];
            ends[1 - i] = Some(&held);
            let added = CurvatureStrip::interpolate(
                &balls[i..=i + 1],
                &sections[i..=i + 1],
                &[],
                false,
                ends,
                &KeptProjections::default(),
            )
            .unwrap()
            .pop()
            .unwrap();
            let join = added.boundary(1 - i);
            assert_eq!(join.u, 1.0);
            assert_eq!(join.rows[0], held.rows[0]);
            for side in [0, 1] {
                assert_eq!(join.images[side][0], Vec2::X);
                assert!((join.images[side][1] - Vec2::X).length() < CORRECTOR_TARGET);
                assert!(join.images[side][2].length() < CORRECTOR_TARGET);
            }
            for strip in [&halves[i], &added] {
                let u = i as f64 + 0.5;
                for v in [-1.0, -0.5, 0.0, 0.5, 1.0] {
                    assert!(strip.net.eval(u, v).dist(whole.net.eval(u, v)) < CORRECTOR_TARGET);
                }
            }
        }
    }

    #[test]
    fn a_station_needs_a_plane_of_its_springs_and_supports_that_resolve_their_tangents() {
        use crate::{Cone, Frame, test_support::plane};
        // The corner of the planes z = 0 and x = 0 with the ball of radius 1 in it: a station at rest, its springs the
        // contact points, its traces lines.
        let (floor, wall) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::ZERO, Vec3::X));
        let ball = Vec3::new(1.0, 0.0, 1.0);
        let contacts = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0)];
        let x = [0, 1].map(|k| [&floor, &wall][k].uv_of(contacts[k], Vec2::ZERO).expect("on the plane"));
        let s = at_rest(ball, contacts, [x[0].x, x[0].y, x[1].x, x[1].y]);
        let station = CurvatureStation::at([&floor, &wall], &s, 0.5).expect("a station");
        for other in [-1.0, 1.0] {
            assert_eq!(
                CurvatureStation::toward([&floor, &wall], &s, 0.5, other).unwrap(),
                station
            );
        }
        for interval in [Range::new(-1.0, 0.0), Range::new(-1.0, 1.0), Range::new(0.0, 1.0)] {
            assert_eq!(
                CurvatureStation::on_interval([&floor, &wall], &s, 0.5, interval),
                Ok(station)
            );
        }
        assert!(station.arc.point_normalized(-1.0).dist(contacts[0]) < 1e-12);
        assert!((station.arc.middle_radius() * curvature_spring_ratio(0.5) - 1.0).abs() < 1e-9);
        assert!(station.rate.lengths().iter().all(|l| l.abs() < 1e-12), "at rest");
        // A residual within the target of the ball solve tilts the floor radius away from its normal.
        // The support trace is still a line and its curvature still vanishes.
        let shifted = at_rest(ball + Vec3::X * (CORRECTOR_TARGET / 2.0), contacts, s.x);
        let perturbed = CurvatureStation::at([&floor, &wall], &shifted, 0.5).expect("two resolved traces");
        assert_eq!(perturbed.arc.nodes[0].curvature, 0.0);
        assert!(perturbed.arc.point_normalized(-1.0).dist(contacts[0]) < CORRECTOR_TARGET);
        // Contact points on one line with the centre span no plane.
        let opposite = at_rest(ball, [contacts[0], Vec3::new(1.0, 0.0, 2.0)], s.x);
        assert_eq!(
            CurvatureStation::at([&floor, &wall], &opposite, 0.5),
            Err(LayoutError::NoLayout)
        );
        // A cone at its apex has no normal from its derivatives (S_u vanishes there): its trace has no curvature to
        // take.
        let cone = Surface::Cone(Cone::new(
            Frame::new(contacts[0], -Vec3::Z, Vec3::X).expect("a frame"),
            0.0,
            PI / 4.0,
        ));
        assert!(cone.eval(0.0, 0.0).dist(contacts[0]) < 1e-15);
        let at_apex = at_rest(ball, contacts, [0.0, 0.0, x[1].x, x[1].y]);
        assert_eq!(
            CurvatureStation::at([&cone, &wall], &at_apex, 0.5),
            Err(LayoutError::Unresolved)
        );
    }

    #[test]
    fn the_section_is_curvature_continuous_at_its_springs_and_joints_and_turns_by_the_shape_in_its_transitions() {
        let cylinder = SpringJet {
            curvature: 1.0 / 3.0,
            rate: 0.0,
        };
        let convex = SpringJet {
            curvature: -0.5,
            rate: 0.0,
        };
        for (jets, shape) in [([PLANE; 2], 0.5), ([cylinder, PLANE], 0.3), ([convex, cylinder], 0.8)] {
            let arc = wedge(PI / 2.0, jets, shape, false);
            let pieces = arc.plane_pieces();
            assert_eq!(pieces.len(), 3);
            let (a, b) = arc.contact_places();
            // At the springs the curvature of the trace of the support.
            assert!((curvature_of(&pieces[0], a).0 - jets[0].curvature).abs() < 1e-12);
            assert!((curvature_of(&pieces[2], b).0 - jets[1].curvature).abs() < 1e-12);
            // At the joints the curvature of the middle from both sides.
            let kappa = 1.0 / arc.middle_radius();
            for i in 0..2 {
                let at = pieces[i].range().1;
                assert!((curvature_of(&pieces[i], at).0 - kappa).abs() < 1e-12);
                assert!((curvature_of(&pieces[i + 1], at).0 - kappa).abs() < 1e-12);
            }
            // The tangent turns by shape · θ over both transitions together.
            let heading = |p: &Segment<Vec2>, v: f64| {
                let d = p.hodograph().value(v);
                atan2(d.y, d.x)
            };
            let first = heading(&pieces[0], pieces[0].range().1) - heading(&pieces[0], a);
            let second = heading(&pieces[2], b) - heading(&pieces[2], pieces[2].range().0);
            assert!((first + second - shape * PI / 2.0).abs() < 1e-9, "{jets:?}");
        }
    }

    #[test]
    fn with_g3_the_rate_of_the_curvature_is_continuous_too_and_the_curve_is_a_septic() {
        let rising = SpringJet {
            curvature: 0.1,
            rate: 0.2,
        };
        let arc = wedge(PI / 2.0, [rising, PLANE], 0.5, true);
        let pieces = arc.plane_pieces();
        assert_eq!(pieces[0].degree(), 7);
        let (a, b) = arc.contact_places();
        let (k, rate) = curvature_of(&pieces[0], a);
        assert!((k - 0.1).abs() < 1e-12 && (rate - 0.2).abs() < 1e-11, "{k} {rate}");
        assert!(curvature_of(&pieces[2], b).1.abs() < 1e-11);
        for i in 0..2 {
            let at = pieces[i].range().1;
            assert!(curvature_of(&pieces[i], at).1.abs() < 1e-11 && curvature_of(&pieces[i + 1], at).1.abs() < 1e-11);
        }
        let Curve::Nurbs(curve) = arc.curve() else {
            panic!("a B-spline");
        };
        assert_eq!(curve.knots().degree(), 7);
        // Without g3 the quintic joined C2 of a traced curve.
        let Curve::Nurbs(quintic) = wedge(PI / 2.0, [rising, PLANE], 0.5, false).curve() else {
            panic!("a B-spline");
        };
        assert_eq!(quintic.c2_quintic_layout(), Ok(()));
    }

    #[test]
    fn the_curve_is_its_pieces_and_continues_them_beyond_the_springs() {
        let bent = SpringJet {
            curvature: -0.2,
            rate: 0.0,
        };
        let arc = wedge(2.0, [PLANE, bent], 0.6, false);
        let curve = arc.curve();
        let (lo, hi) = arc.place_range();
        let (a, b) = arc.contact_places();
        assert!(lo < a && b < hi && (b - a - arc.lengths().iter().sum::<f64>()).abs() < 1e-15);
        for i in 0..=20 {
            let v = lo + (hi - lo) * f64::from(i) / 20.0;
            assert!(curve.eval(v).dist(arc.point(v)) < 1e-12, "at {v}");
        }
        assert!(arc.point(a).dist(springs(2.0)[0]) < 1e-15 && arc.point(b).dist(springs(2.0)[1]) < 1e-12);
    }

    #[test]
    fn the_short_middle_runs_towards_the_second_spring_in_both_orientations() {
        // The middle turns by the remaining share of the angle. A closure error small
        // compared to the ball can reverse a span whose length is of that same order.
        for (turn, curvature) in [(0.1, -0.5), (FRAC_PI_2, 1.0 / 3.0), (2.8, 0.1)] {
            for size in [1.0, 100.0] {
                for reverse in [false, true] {
                    let mut contacts = springs(turn).map(|p| p * size);
                    let mut jets = [
                        SpringJet {
                            curvature: curvature / size,
                            rate: 0.0,
                        },
                        PLANE,
                    ];
                    if reverse {
                        contacts.reverse();
                        jets.reverse();
                    }
                    for g3 in [false, true] {
                        // Hold the middle turn fixed across the different angles at the springs.
                        for angle in [1e-6, 1e-8, 1e-10, 1e-11, 0.0] {
                            let fraction = angle / turn;
                            let arc = CurvatureArc::layout(Vec3::ZERO, contacts, jets, 1.0 - fraction, g3)
                                .expect("a regular layout up to the join");
                            let [_, a, b, _] = arc.breaks();
                            let mid = (a + b) / 2.0;
                            let curve = arc.curve();
                            assert!(curve.eval(mid).dist(arc.point(mid)) < CORRECTOR_TARGET);
                            let along = contacts[1] - contacts[0];
                            assert!(curve.derivative(mid).dot(along) > 0.0);
                            assert_eq!(arc.has_middle(), fraction != 0.0);
                            if arc.has_middle() {
                                let forward = arc.nodes[1].tangent + arc.nodes[2].tangent;
                                assert!(arc.plane_piece([1, 2]).hodograph().hull().all(|v| v.dot(forward) > 0.0));
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_resolution_of_the_whole_section_separates_the_two_middle_knots() {
        let turn = 0.1;
        for (size, separate) in [(1.0, false), (100.0, true)] {
            let mut points = springs(turn).map(|p| p * size);
            let mut jets = [
                SpringJet {
                    curvature: -0.5 / size,
                    rate: 0.0,
                },
                PLANE,
            ];
            for _ in 0..2 {
                for g3 in [false, true] {
                    let section = |shape| {
                        CurvatureArc::layout(Vec3::ZERO, points, jets, shape, g3).expect("regular short section")
                    };
                    let arc = section(1.0 - 1e-11);
                    assert_eq!(arc.has_middle(), separate);
                    let limit = section(1.0);
                    let curve = arc.curve();
                    let [start, a, b, end] = arc.breaks();
                    assert_eq!(a < b, separate);
                    for t in [start, a, (a + b) / 2.0, b, end] {
                        assert!(curve.eval(t).dist(arc.point(t)) < CORRECTOR_TARGET);
                        assert!(curve.eval(t).dist(limit.point(t)) < CORRECTOR_TARGET);
                        assert!(curve.derivative(t).dot(points[1] - points[0]) > 0.0);
                    }
                }
                points.reverse();
                jets.reverse();
            }
        }
    }

    #[test]
    fn a_symmetric_wedge_gives_a_symmetric_section_and_shape_one_two_pieces() {
        let arc = wedge(1.2, [PLANE; 2], 0.4, false);
        let [l0, _, l1] = arc.lengths();
        assert!((l0 - l1).abs() < 1e-12);
        let full = wedge(1.2, [PLANE; 2], 1.0, false);
        assert_eq!(full.lengths()[1], 0.0);
        assert_eq!(full.plane_pieces().len(), 2);
        let (a, b) = full.contact_places();
        let pieces = full.plane_pieces();
        let at = pieces[0].range().1;
        assert!((curvature_of(&pieces[0], at).0 - curvature_of(&pieces[1], at).0).abs() < 1e-12);
        assert!(full.point(a).dist(springs(1.2)[0]) < 1e-15 && full.point(b).dist(springs(1.2)[1]) < 1e-12);
    }

    #[test]
    fn a_support_that_curves_towards_the_band_more_tightly_than_the_middle_has_no_layout() {
        let tight = SpringJet {
            curvature: 4.0,
            rate: 0.0,
        };
        assert_eq!(
            CurvatureArc::layout(Vec3::ZERO, springs(PI / 2.0), [tight, PLANE], 0.5, false),
            Err(LayoutError::NoLayout)
        );
        // Springs that turn by nothing span no section.
        assert_eq!(
            CurvatureArc::layout(Vec3::ZERO, springs(0.0), [PLANE; 2], 0.5, false),
            Err(LayoutError::NoLayout)
        );
    }

    #[test]
    fn the_place_of_a_point_inverts_the_curve_and_beyond_tells_the_sides() {
        let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, false).transformed(&Transform::from_translation(Vec3::Z));
        let (lo, hi) = arc.place_range();
        let (a, b) = arc.contact_places();
        let centre = Vec3::Z;
        for i in 0..=10 {
            let v = lo + (hi - lo) * f64::from(i) / 10.0;
            let p = arc.point(v);
            // The ray is met to the target of the corrector, at a speed of about 1.
            assert!((arc.place_of(p) - v).abs() < 2.0 * CORRECTOR_TARGET, "at {v}");
            assert!(arc.beyond(p).abs() < 2.0 * CORRECTOR_TARGET);
            if (a..=b).contains(&v) {
                assert!(arc.beyond(centre + (p - centre) * 1.01) > 0.0);
                assert!(arc.beyond(centre + (p - centre) * 0.99) < 0.0);
            }
        }
    }

    #[test]
    fn the_touch_of_a_curvature_continuous_section_reaches_farther_than_that_of_its_ball() {
        let tol = 1e-6;
        for g3 in [false, true] {
            let arc = wedge(PI / 2.0, [PLANE; 2], 0.5, g3);
            let reach = arc.touch_reach(tol);
            assert!(
                reach.is_finite() && reach > pm_numerics::second_order_reach(1.0, tol),
                "g3 {g3}: {reach}"
            );
            // Within the reach the section stays within the tolerance of the plane x = 1 of the spring (1, 0).
            let (a, _) = arc.contact_places();
            let p = arc.point(a + reach / 2.0);
            assert!((p.x - 1.0).abs() < tol, "g3 {g3}");
        }
    }

    #[test]
    fn the_size_of_a_curvature_section() {
        assert_eq!(std::mem::size_of::<CurvatureArc>(), 312);
        assert_eq!(std::mem::size_of::<CurvatureArcRate>(), 224);
        assert_eq!(std::mem::size_of::<CurvatureStation>(), 536);
    }
}
