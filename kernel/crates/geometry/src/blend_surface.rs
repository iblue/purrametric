//! The procedural surface of a blend: the cross sections of the balls along an edge, for every blend that does not
//! fold to an analytic type (see `Surface::blend` of the geometric algorithms).
//!
//! **Definition.** To every parameter u of the guide belongs a ball of radius r(u) whose centre lies in the plane
//! perpendicular to the guide there and on the side `centre` of both supports, at distance r from each. The cross
//! section at u is the cross section of the constant blend with the radius r(u) there: the great circle of the ball
//! through both contact points, in the plane of the centre and the contact points, with its centre M (the centre of
//! the ball), the radius vector X to the shoulder point (the origin given by [`BlendGuide`]) and Y a quarter
//! turn further in the direction of growing v, both of length r: S(u, v) = M(u) + cos v · X(u) + sin v · Y(u). The
//! surface reaches beyond the contact points (the whole circle), so that v measures the place on the cross section
//! independently of them; the face of a blend is the band between its contact curves. Where the radius does not change
//! the surface is the envelope of the balls, a channel surface; where it does, the band is tangent to both supports
//! along its contact curves and lies inside the balls of the places beside it between them, by the order r · r′² of
//! the rate r′ of the radius by arc length.
//!
//! **Two planes at u.** The circle lies in the plane of the centre and the contact points, which leans against the
//! motion of the ball where the radius changes and lies across it where it does not. The centre of the ball lies in
//! the plane perpendicular to the guide at u. Both planes agree where the ball moves along the guide. A constant
//! radius between supports that keep their shape along a line or about an axis, and every radius between two planes
//! along a line. Which cross section a point lies on is a question of the first plane
//! ([`BlendSurface::section_through`]), which ball has its centre at a point one of the second
//! (`Blended::ball_through`).
//!
//! **Evaluation and build.** The surface is its definition and its data ([`BlendDefinition`], [`BlendData`]); this
//! module evaluates them and solves no cross section. The build of the data (the exact cross sections, the march along
//! the edge, the limits at the run-outs and the fit in chunks) lies in the crate of the geometric algorithms, which
//! reads the definition and the data through [`BlendBuild`] and [`BlendCourse`] and hands its chunks back
//! ([`BlendSurface::with_chunks`], [`SectionFit::new`]).
//!
//! **Fit.** Evaluation runs on a fit of the curves M, X, Y over u, quintic pieces on common nodes ([`Pieces`]),
//! with the parameters of the contact points on both supports, the contact curves in the parameter planes of the
//! supports. In v the circle is exact.
//!
//! **The fit is the datum.** It is built in chunks that follow from the definition alone: the core over [t0, t1] (one
//! period for a closed edge, which repeats), and beyond each end chunks of doubling length at ends the definition fixes
//! ([`BLEND_FIRST_CHUNK_DIVISOR`]), each joined C2 to the one before. A surface holds the core
//! (`BlendSurface::new`) and as many chunks beyond each end as its creator asked for: `BlendSurface::extended`
//! gives the surface over a window, a new value that shares every chunk of the old one and holds the whole chunks up
//! to the first that reaches the window. No evaluation, bound or intersection builds a cross section. The data end
//! with the outermost chunk ([`DomainLimit::EndOfData`]), or before its end where the cross sections end, leave the
//! model space or fold (the reasons of [`DomainLimit`]); evaluating beyond the end of the data is a violated
//! precondition, never a point of a fit that grows. The chunks are whole, their ends those of the definition, never
//! those of a window: the bits of a surface are a function of its definition wherever it has data, whichever windows
//! were asked for and in which order, so two surfaces of one definition are the same surface ([`PartialEq`]) and a
//! surface extended twice is the surface extended once to the wider window.
//!
//! The supports belong to the definition as surfaces, not with the extent of their data. A support that is itself a
//! blend surface therefore has to hold data wherever a cross section of this one touches it: where its data end, the
//! Newton of the cross section is held at that end ([`Surface::search_bounds`]) and finds none, and the cross sections
//! of this surface end there as if the support did ([`DomainLimit::NoSection`]). Whoever builds a blend on such a
//! support extends the support first, or the blend ends where those data do.
//!
//! A support by a curve (a cliff edge) has the parameters (s, φ) of [`CurveSupport`] in the system, and its contact
//! curve lies on the surface of the face whose edge the curve is.
//!
//! **Run-out.** Where the supports become tangent at an end of [t0, t1] ([`BlendRunOuts`], [`RunOutEnd::Tangent`],
//! [`RunOutEnd::Modelled`]), the contact points fall together in the common point of the supports; the data hold the
//! limit cross section there, the full circle about its centre with both contact points at the shoulder, so the surface
//! stays regular and only the band between the contact curves closes in a point. Beside that end the supports are so
//! nearly one that they tell less and less of how a cross section moves along the edge, and then of where across the
//! edge it lies: with the limit the data hold ([`RunOutSection`]) what gives the motion where the solve of a cross
//! section does not resolve it, and at a [`RunOutEnd::Modelled`] end the ball of the cross sections themselves
//! ([`BesideRunOut`]). The surface has no cross section beyond that end ([`DomainLimit::NoSection`]). Where a contact
//! curve meets the edge at an end while the supports still open ([`RunOutEnd::Meets`]), that contact point lies at the
//! shoulder there, and the cross section is solved as anywhere else.
//!
//! **Chord.** A chamfer has the same system with one offset per side: the centre C lies at `left` from the left and at
//! `right` from the right support. Its cross section is the straight line through both contact points L and R, which
//! are the feet of C: S(u, v) = M(u) + v · X(u) with M = (L + R) / 2 and X = (R − L) / 2, so that the contact points
//! lie at v = −1 and v = 1 at every u. The fit carries the same 13 coordinates, its Y the unit normal of the chord in
//! the plane of the cross section, away from C, which the evaluation does not read; everything else about the fit holds
//! as for a circle. In v the line is exact, and it ends at [`CHORD_PLACE_REACH`]. With the half chord as X and the
//! fixed places ±1 the contact curves are straight in the parameter plane, and a fit of X also fits the width.
//!
//! **Chord from the edge.** A chamfer measured from its edge ([`crate::EdgeChord`]) has the same line, but a system of
//! its own without a ball: with E the point of the edge at u and T its unit tangent there, both contact points lie in
//! the plane across the edge, (L − E) · T = (R − E) · T = 0, each at its length from E, |L − E| = ℓ_left and
//! |R − E| = ℓ_right, or one at its length and the other on the line through it at the given angle to its way to E.
//! The point E takes the place of the centre in the record of a cross section, and Y points towards it.
//!
//! **Conic.** A conic of a constant ρ has the system of the circle, the same ball and contact points, and its cross
//! section is the rational quadratic of the folded conic between them ([`crate::ConicArc`]): with M and X as on a chord
//! and Y the apex P1 less M, S(u, v) = M(u) + (v · X(u) + w (1 − v²) / 2 · Y(u)) / D(v), D(v) = 1 + (w − 1) (1 − v²) /
//! 2, w = ρ / (1 − ρ), the contact points at v = ∓1 at every u. In v the conic is exact, and it ends at the reach of
//! the folded conic of that weight.
//!
//! **Profile.** The three are one form: S(u, v) = M(u) + a(v) · X(u) + b(v) · Y(u) with the profile (a, b) fixed for
//! the surface ([`SectionProfile`]): (cos v, sin v), (v, 0) and the conic in its frame. Every evaluation, bound and
//! search reads the profile; the closed forms of the circle are its special cases.
//!
//! Not covered: the curvature-continuous cross section, whose shape in any frame changes along the edge, and a conic
//! whose ρ varies.

use std::cell::{Cell, RefCell};
use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::fmt;
use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, CORRECTOR_TARGET, Comparison, Extremum, FIT_ACCURACY, InnerProductSpace, Jet, Jet3,
    LINEAR_RESOLUTION, Newton, Placement, Range, SolveError, SymmetricEigen2, Transform, UpperBound, Vec2, Vec3,
    VectorSpace, atan2, bernstein_value_and_slope, clamp_exact, classify, compare_exact, compare_parameters,
    compare_with_tolerance, equal_exact, is_sliver, larger_exact, largest_exact, same_parameter, smaller_exact, sqrt,
    total_order_key,
};

use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::{Coordinates, Patch, Segment, VectorNet, cross_product_cone, derivative_coefficient_ranges};
use crate::blend::{BallCurve, BallSize, BlendSection, BlendSupport, ContactPoint, SectionThroughError, SupportSide};
use crate::circle::Circle;
use crate::continued::ContinuedPieces;
use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, PCurveDerivatives, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain, DomainLimit, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, SurfaceEval};
use crate::fit::{FIT_SAMPLES_PER_SPAN, FitPoint};
use crate::frame::Frame;
use crate::knots::KnotVector;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::nurbs::{Nurbs, NurbsCurve};
use crate::pcurve::PCurve;
use crate::periodic::{ANGLE_SPAN, angle_spans, periods_between, periods_from, periods_up_to, representative_from};
use crate::piece_memo::PieceMemo;
use crate::pieces::{Coefficients, Join, PIECE_DEGREE, PIECE_POINTS, Pieces, hermite_points};
use crate::singularity::{C2_JOINT_ORDER, Singularity, across, canonical, joints_of_spans, seams_in};
use crate::surface::{Implicit, LEVEL_PATCH_POINTS, LEVEL_POINTS, Surface};
use crate::surface_curve::SurfaceCurve;
use crate::wave::Wave;
use course::ChunkEnds;

mod assembly;
mod course;
mod definition;
mod interpolation;
mod nearest;
mod profile;
mod spine;
mod tube;

pub use assembly::BlendBuild;
pub use course::BlendCourse;
pub use nearest::BLEND_FOOT_HALVINGS;
use nearest::SpanIndex;
use profile::{ARC_DEGREE, ARC_POINTS, PROFILE_ORDERS, SectionPiece};
pub use profile::{ArcPiece, SectionProfile};
pub use tube::{TUBE_CONE_HALVINGS, TUBE_PROOF_HALVINGS};

/// The divisor of the length L of [t0, t1] for the first chunk of the fit of a blend surface beyond each end
/// (`BlendSurface::extended`): chunk k ≥ 1 is 2ᵏ⁻¹ · L / 4 long and reaches (2ᵏ − 1) · L / 4 beyond the end.
///
/// An operation extends a blend beyond the end of its edge by a few widths of its strip (the reach of its sheet and of
/// its contact curves), usually a small fraction of L; the far questions come from edges shorter than the width of
/// their strip. A first chunk of L would fit a whole edge length for such a question and may run into a region of
/// strongly turning cross sections half an edge length away. A quarter keeps such a region out of the usual question.
/// The doubling keeps the number of chunks logarithmic in the reach, log₂(4 · d / L + 1) for a reach d beyond the end,
/// and the fitted length below twice the reach plus L / 4.
pub const BLEND_FIRST_CHUNK_DIVISOR: f64 = 4.0;

/// The largest deviation of a contact curve fitted through the contact points that the fit of the cross sections
/// carries ([`BlendSurface::contact_pcurves_with`]), in mm: twice [`pm_numerics::FIT_ACCURACY`]. Such a curve has two
/// approximations in series, the fit of the cross sections that carries the contact points and the fit of the curve
/// through them, each with the budget of a fit; their sum leaves a factor of 5 to the linear resolution, below which
/// the deviation does not raise the tolerance of the edge, for the underestimation of a maximum measured at places.
/// Beyond it the contact curve is fitted through exact contact points.
pub const CARRIED_CONTACT_ACCURACY: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// The order of the derivatives a piece of a contact curve takes at its ends: the second, with which neighbours join
/// C2 ([`Join`]).
const CONTACT_JOIN_ORDER: usize = 2;

/// A quintic piece of a curve along the blend, in a parameter plane or in space: its range in the parameter it was
/// built in, and its Bézier points.
type QuinticPiece<P> = (f64, f64, Coefficients<P>);

/// How often a span of the fit of the cross sections is halved at most for a piece of the contact curve on the blend
/// (`BlendSurface::contact_place_pieces`): 8. The error of a quintic through the value and the first two derivatives
/// at its ends falls by 2⁶ per halving, so eight halvings gain 2⁴⁸, nearly the precision of a number; a contact place
/// that still misses is not smooth over the span.
const CONTACT_PIECE_HALVINGS: usize = 8;

/// How far a chord reaches beyond its centre in the place v: four half chords, so one and a half widths of the band
/// beyond each contact point. What cuts a band crosses its contact curves near them, and an intersection with a support
/// needs a little of the surface beyond; a chord has no other end, and every bound of a span needs one. Depends on
/// nothing else: the unit of v is the half width of the band.
pub const CHORD_PLACE_REACH: f64 = 4.0;

/// The width to which the place is narrowed at which a contact point goes forward most
/// ([`BlendSurface::contact_runs_back_throughout_with`]), as a share of the spans about a knot: a ten-thousandth. The
/// motion is level there, so that its greatest value is found to about the square of that share of what it changes over
/// them, below what the accuracy of the fit leaves of it.
const MOST_FORWARD_WIDTH: f64 = 1e-4;

/// The cross section of a blend at u in the frame of its profile ([`SectionProfile`]): the circle and the contact
/// points on it, or the chord or the conic through them.
///
/// Invariant: on a circle `x` and `y` are perpendicular, of the same length ρ ≤ r; the contact points lie on it, the
/// left one at negative, the right one at positive place v. On a chord and a conic `x` is half of the vector from the
/// left to the right contact point, which lie at v = −1 and v = 1, and `centre` the middle between them; `y` is the
/// unit normal of a chord away from `ball`, and the apex of a conic less `centre`. Established by the build of the
/// blend surface, which solves it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrossSection {
    /// The centre of the ball, at distance r from both supports.
    pub ball: Vec3,
    /// The centre M of the frame: the centre of the circle, the centre of the ball for a constant radius; the middle of
    /// the contact points of a chord and a conic.
    pub centre: Vec3,
    /// The vector X of the frame: the radius vector to the shoulder point at v = 0; half the chord.
    pub x: Vec3,
    /// The vector Y of the frame: the radius vector at v = π/2; the normal of a chord, the apex of a conic less M.
    pub y: Vec3,
    /// The contact points left and right.
    pub contacts: [ContactPoint; 2],
    /// The derivative of each contact point by u: whether a contact curve runs backwards.
    pub contact_rates: [Vec3; 2],
}

/// The fitted cross section of a blend surface at one u in the world, the line u = const of the surface: S(u, v) =
/// centre + a(v) · x + b(v) · y with the profile (a, b) of the surface ([`SectionProfile`]): centre + cos v · x +
/// sin v · y on a circle, centre + v · x on a chord.
///
/// Invariant: on a circle `x` and `y` are perpendicular and of the same length within the accuracy of the fit, as the
/// exact cross section has them ([`CrossSection`]); on a chord and a conic `x` is no zero vector, and on a conic `y`
/// is none and perpendicular to `x` within that accuracy. Established by [`BlendSurface::circle`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionCircle {
    /// The centre M of the frame of the cross section.
    pub centre: Vec3,
    /// The vector X of the frame: the radius vector at v = 0 of a circle, half the chord of a chord or a conic.
    pub x: Vec3,
    /// The vector Y of the frame: the radius vector at v = π/2 of a circle, the apex less M of a conic; on a chord its
    /// unit normal, which is no part of the line.
    pub y: Vec3,
    /// The profile of the cross section.
    pub profile: SectionProfile,
}

impl SectionPoint {
    /// Unit normal of the fitted Surface at `v` in the space of the fit,
    /// from this section and its longitudinal derivative `rate`.
    /// Returns `None` if the two partials do not define a tangent plane.
    ///
    /// # Preconditions
    /// The section and its rate belong to the same station and `v` lies
    /// in the domain of `profile`.
    ///
    /// # Cost
    /// One evaluation of the partials and one normalization.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{SectionPoint, SectionProfile};
    /// use pm_numerics::{Vec3, VectorSpace};
    /// let section = SectionPoint { x: Vec3::X, y: Vec3::Y, ..SectionPoint::ZERO };
    /// let rate = SectionPoint { centre: Vec3::Z, ..SectionPoint::ZERO };
    /// assert_eq!(section.fitted_normal(&rate, SectionProfile::Circle, 0.0), Some(-Vec3::X));
    /// ```
    pub fn fitted_normal(&self, rate: &Self, profile: SectionProfile, v: f64) -> Option<Vec3> {
        let shape = [self.shape(), rate.shape(), SectionShape::ZERO, SectionShape::ZERO];
        section_derivatives(&shape, v, 1, &profile, std::convert::identity, std::convert::identity).normal()
    }

    /// The largest length of cos θ · X + sin θ · Y over all angles θ: the largest singular value of the matrix with the
    /// columns X and Y, the square root of the larger eigenvalue of [[X · X, X · Y], [X · Y, Y · Y]]. The radius of a
    /// circle (X ⊥ Y, |X| = |Y|), exactly; the larger of |X| and |Y| for X ⊥ Y.
    ///
    /// # Cost
    /// One square root for the eigenvalue and one for the result.
    pub fn largest_radius(&self) -> f64 {
        let (xx, xy, yy) = (self.x.dot(self.x), self.x.dot(self.y), self.y.dot(self.y));
        SymmetricEigen2::new(xx, xy, yy).larger_root()
    }

    /// The box of the points centre + cos v · x + sin v · y over all v (the circle of a cross section, an ellipse for
    /// any x and y): per coordinate the centre ± the amplitude of that coordinate of cos v · x + sin v · y
    /// ([`Wave::amplitude`]), where the wave reaches its extremes.
    ///
    /// # Cost
    /// Three square roots.
    pub fn circle_box(&self) -> Box3 {
        let reach = |axis: usize| {
            Wave::new(
                self.centre.component(axis),
                self.x.component(axis),
                self.y.component(axis),
            )
            .amplitude()
        };
        let reach = Vec3::new(reach(0), reach(1), reach(2));
        Box3::new(self.centre - reach, self.centre + reach)
    }
}

impl SectionCircle {
    /// The point at the place v: centre + a(v) · x + b(v) · y, on a circle centre + cos v · x + sin v · y, on a chord
    /// centre + v · x.
    ///
    /// # Preconditions
    /// v lies within the range of the profile ([`SectionProfile::place_range`]).
    ///
    /// # Cost
    /// O(1): a sine and a cosine on a circle, a quotient on a conic.
    pub fn at(&self, v: f64) -> Vec3 {
        let (a, b) = self.profile.point(v);
        self.centre + self.x * a + self.y * b
    }

    /// The direction in which the cross section moves along the blend as u grows: the unit normal of its plane on that
    /// side ([`SectionProfile::along_motion`]). Empty where X and Y are parallel and span no plane.
    ///
    /// # Cost
    /// A cross product and a square root.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{SectionCircle, SectionProfile};
    /// use pm_numerics::{Vec3, VectorSpace};
    /// // On a circle X points to the shoulder and Y to the right, on a chord X to the right and Y to the shoulder.
    /// let (shoulder, right) = (Vec3::X, Vec3::Y);
    /// let circle = SectionCircle { centre: Vec3::ZERO, x: shoulder, y: right, profile: SectionProfile::Circle };
    /// let chord = SectionCircle { x: right, y: shoulder, profile: SectionProfile::Chord, ..circle };
    /// assert_eq!(circle.motion(), Some(-Vec3::Z));
    /// assert_eq!(chord.motion(), circle.motion());
    /// ```
    pub fn motion(&self) -> Option<Vec3> {
        (self.x.cross(self.y) * self.profile.along_motion()).normalized()
    }

    /// The place v of `p` on the cross section by the inverse of the profile in closed form
    /// ([`SectionProfile::place_of`]), from the coordinates of p − M in the axes in the plane of the cross section: on
    /// a circle the angle in (−π, π], atan2((p − M) · Y, (p − M) · X), the nearest place of the whole circle, since the
    /// distance from p falls monotonically towards it along the circle in both directions (|p − S(v)|² = |p − M|² + ρ²
    /// − 2·ρ·d·cos(v − v*), with d the distance of p from the axis in the plane of the circle), and 0 for a point on
    /// the axis, from which every place lies equally far; on a chord (p − M) · X / |X|², the nearest place of the line
    /// as well. On a conic the place of the point of the conic on the line of p from the middle of its band towards its
    /// axis of symmetry, exact for a point of the conic and a place near the nearest one for a point near it; the
    /// nearest place over a range is [`SectionCircle::nearest_in`].
    ///
    /// Exact for a circle; on the fit, whose `x` and `y` are perpendicular and equally long only within its accuracy,
    /// the nearest point lies off by the relative error of the fit times the radius at most.
    ///
    /// # Cost
    /// O(1): an arc tangent on a circle, the coordinates in the plane on a conic.
    pub fn nearest_place(&self, p: Vec3) -> f64 {
        let d = p - self.centre;
        match self.profile {
            SectionProfile::Circle => atan2(d.dot(self.y), d.dot(self.x)),
            SectionProfile::Chord => d.dot(self.x) / self.x.dot(self.x),
            SectionProfile::Conic { .. } => {
                let (xi, eta) = self.coordinates(d);
                self.profile.place_of(xi, eta)
            }
        }
    }

    /// The coordinates (ξ, η) of the vector `d` in the axes of the cross section, d = ξ · x + η · y in their plane, by
    /// the normal equations of the axes; (0, 0) where the axes are parallel.
    ///
    /// # Cost
    /// Five scalar products and a quotient.
    fn coordinates(&self, d: Vec3) -> (f64, f64) {
        let (xx, xy, yy) = (self.x.dot(self.x), self.x.dot(self.y), self.y.dot(self.y));
        let (dx, dy) = (d.dot(self.x), d.dot(self.y));
        let determinant = xx * yy - xy * xy;
        // Only parallel axes leave the plane no coordinates; a fitted cross section has none.
        if compare_exact(determinant, 0.0, "a Gram determinant, zero only for parallel axes") == Ordering::Equal {
            return (0.0, 0.0);
        }
        ((dx * yy - dy * xy) / determinant, (dy * xx - dx * xy) / determinant)
    }

    /// The place of the point of the cross section over [v0, v1] nearest to `p`, and whether it is the nearest place
    /// of the whole profile there rather than an end of the range ([`SectionProfile::nearest_in`]): on a circle the
    /// representative of the nearest place in [v0, v1] where it lies on the arc, otherwise the end nearer to it in
    /// angle, at which the distance is least along the arc because it falls monotonically towards the nearest place
    /// in both directions; on a chord the projection, clamped; on a conic the nearest of the roots of the slope of the
    /// distance in the range and its ends.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; on a chord and a conic within the range of the profile.
    ///
    /// # Cost
    /// O(1): an arc tangent; on a conic the real roots of a quartic.
    pub fn nearest_in(&self, p: Vec3, v0: f64, v1: f64) -> (f64, bool) {
        self.profile.nearest_in((self.x, self.y), p - self.centre, v0, v1)
    }

    /// The circle through the fitted cross section, with the place v as its parameter: centre M, the frame of the
    /// axis X × Y with x along X (so y along the part of Y perpendicular to X), the radius ρ the mean of |X| and |Y|.
    /// Empty where the cross section contracts to a point within the linear resolution, or X and Y are parallel, and
    /// for a chord and a conic.
    ///
    /// The fit has X and Y perpendicular and of the same length only within its accuracy (see the invariant), so the
    /// circle deviates from [`SectionCircle::at`] by |cos v·(X − ρ·x) + sin v·(Y − ρ·y)| ≤ |X − ρ·x| + |Y − ρ·y|: half
    /// the difference of the lengths for X, and that plus the component of Y along X for Y, both of the order of the
    /// error of the fit ([`pm_numerics::FIT_ACCURACY`]), far below the linear resolution.
    ///
    /// # Cost
    /// Two lengths, a cross product and a frame.
    pub fn to_circle(&self) -> Option<Circle> {
        if !self.profile.is_circle() {
            return None;
        }
        let radius = (self.x.length() + self.y.length()) / 2.0;
        let axis = self.x.cross(self.y);
        // A radius within the linear resolution is a point; a radius is not negative.
        let contracted = match classify(radius, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if contracted || axis.normalized().is_none() {
            return None;
        }
        Frame::new(self.centre, axis, self.x).map(|frame| Circle::new(frame, radius))
    }

    /// The chord or the conic as a B-spline with the place v as its parameter, exactly the points of
    /// [`SectionCircle::at`]: the line between the ends of the chord, or the one rational piece of the conic
    /// ([`SectionCircle::pieces`]), over the range of the profile ([`SectionProfile::place_range`]) and ending there
    /// ([`DomainLimit::NoSection`]). Empty for a circle, whose place is an angle ([`SectionCircle::to_circle`]), and
    /// where the regularity of the curve is not proven, as for a chord without a length.
    ///
    /// # Cost
    /// The knots, the points and the weights are allocated; the proof of the regularity ([`NurbsCurve::new`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, SectionCircle, SectionProfile};
    /// use pm_numerics::Vec3;
    ///
    /// // The chord from (1, 0, 0) to (3, 0, 0), its contact points at v = ∓1.
    /// let centre = Vec3::new(2.0, 0.0, 0.0);
    /// let chord = SectionCircle { centre, x: Vec3::X, y: Vec3::Y, profile: SectionProfile::Chord };
    /// let line = chord.to_spline().expect("a chord with a length");
    /// assert!(line.eval(-1.0).dist(Vec3::X) < 1e-15);
    /// assert!(line.eval(1.0).dist(Vec3::X * 3.0) < 1e-15);
    /// ```
    pub fn to_spline(&self) -> Option<NurbsCurve> {
        let (lo, hi) = self.profile.place_range()?;
        let (points, weights) = match self.pieces(lo, hi)[..] {
            [conic] if self.profile.reads_y() => (conic.points.to_vec(), conic.weights.to_vec()),
            _ => (vec![self.at(lo), self.at(hi)], Vec::new()),
        };
        let knots = KnotVector::clamped(points.len() - 1, &[lo, hi]).expect("the clamped knots of a single span");
        let spline = NurbsCurve::new(Arc::new(knots), points, weights).ok()?;
        Some(spline.bounded([DomainLimit::NoSection; 2]))
    }

    /// The cross section over [v0, v1] as rational pieces of degree two, the pieces of the profile
    /// ([`SectionProfile`]: the quarters of a circle within a turn, the line of a chord raised to that degree, one
    /// piece of a conic): each with its Bernstein points and its weights.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite; on a chord and a conic within the range of the profile.
    ///
    /// # Cost
    /// Per quarter three sines and four cosines; one allocation.
    pub fn pieces(&self, v0: f64, v1: f64) -> Vec<ArcPiece> {
        let section = (self.centre, self.x, self.y);
        self.profile
            .pieces(v0, v1)
            .into_iter()
            .map(|piece| ArcPiece {
                points: std::array::from_fn(|k| piece.numerator(section, k) * (1.0 / piece.weights[k])),
                weights: piece.weights,
                piece,
            })
            .collect()
    }
}

/// A point of the fit of a blend surface: the curves of its cross section and the parameters of its contact points
/// on the supports, which start the exact cross sections near it. A vector space of 13 coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionPoint {
    /// The centre M of the circle.
    pub centre: Vec3,
    /// The radius vector X to the shoulder point.
    pub x: Vec3,
    /// The radius vector Y at a quarter turn.
    pub y: Vec3,
    /// (u, v) of the left contact point on its support.
    pub left: Vec2,
    /// (u, v) of the right contact point on its support.
    pub right: Vec2,
}

impl Add for SectionPoint {
    type Output = SectionPoint;
    fn add(self, o: SectionPoint) -> SectionPoint {
        SectionPoint {
            centre: self.centre + o.centre,
            x: self.x + o.x,
            y: self.y + o.y,
            left: self.left + o.left,
            right: self.right + o.right,
        }
    }
}

impl Sub for SectionPoint {
    type Output = SectionPoint;
    fn sub(self, o: SectionPoint) -> SectionPoint {
        SectionPoint {
            centre: self.centre - o.centre,
            x: self.x - o.x,
            y: self.y - o.y,
            left: self.left - o.left,
            right: self.right - o.right,
        }
    }
}

impl Mul<f64> for SectionPoint {
    type Output = SectionPoint;
    fn mul(self, k: f64) -> SectionPoint {
        SectionPoint {
            centre: self.centre * k,
            x: self.x * k,
            y: self.y * k,
            left: self.left * k,
            right: self.right * k,
        }
    }
}

impl VectorSpace for SectionPoint {
    const ZERO: SectionPoint = SectionPoint {
        centre: Vec3::ZERO,
        x: Vec3::ZERO,
        y: Vec3::ZERO,
        left: Vec2::ZERO,
        right: Vec2::ZERO,
    };
}

impl InnerProductSpace for SectionPoint {
    /// The sum of the scalar products of the parts.
    fn dot(self, o: SectionPoint) -> f64 {
        self.centre.dot(o.centre) + self.x.dot(o.x) + self.y.dot(o.y) + self.left.dot(o.left) + self.right.dot(o.right)
    }

    /// The angle in the space of all 13 coordinates.
    fn angle(self, o: SectionPoint) -> f64 {
        let (a, b) = (sqrt(self.dot(self)), sqrt(o.dot(o)));
        // Only a length of exactly zero has no direction; any other divides.
        if compare_exact(a, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal
            || compare_exact(b, 0.0, "a length, not negative, whose zero alone has no direction") == Ordering::Equal
        {
            return 0.0;
        }
        let d = self * (1.0 / a) - o * (1.0 / b);
        let s = self * (1.0 / a) + o * (1.0 / b);
        2.0 * atan2(sqrt(d.dot(d)), sqrt(s.dot(s)))
    }
}

impl FitPoint for SectionPoint {
    const COORDINATES: usize = 13;

    fn coordinate(&self, i: usize) -> f64 {
        match i {
            0..3 => self.centre.component(i),
            3..6 => self.x.component(i - 3),
            6..9 => self.y.component(i - 6),
            9..11 => self.left.component(i - 9),
            _ => self.right.component(i - 11),
        }
    }

    fn from_coordinates(c: &[f64]) -> SectionPoint {
        SectionPoint {
            centre: Vec3::new(c[0], c[1], c[2]),
            x: Vec3::new(c[3], c[4], c[5]),
            y: Vec3::new(c[6], c[7], c[8]),
            left: Vec2::new(c[9], c[10]),
            right: Vec2::new(c[11], c[12]),
        }
    }
}

impl SectionPoint {
    /// The centre and the axes, the part the surface is evaluated from.
    fn shape(&self) -> SectionShape {
        SectionShape {
            centre: self.centre,
            x: self.x,
            y: self.y,
        }
    }
}

/// The centre M and the axes X and Y of a cross section of the fit, or their derivatives by u: the part of a
/// [`SectionPoint`] the surface is evaluated from, without the places of the contact points on the supports. The
/// surface is evaluated on a spline of these nine coordinates ([`SectionFit::shape`]), not on that of all thirteen;
/// Horner's scheme takes each coordinate on its own, so the nine give the same values.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SectionShape {
    centre: Vec3,
    x: Vec3,
    y: Vec3,
}

impl Add for SectionShape {
    type Output = SectionShape;
    fn add(self, o: SectionShape) -> SectionShape {
        SectionShape {
            centre: self.centre + o.centre,
            x: self.x + o.x,
            y: self.y + o.y,
        }
    }
}

impl Sub for SectionShape {
    type Output = SectionShape;
    fn sub(self, o: SectionShape) -> SectionShape {
        SectionShape {
            centre: self.centre - o.centre,
            x: self.x - o.x,
            y: self.y - o.y,
        }
    }
}

impl Mul<f64> for SectionShape {
    type Output = SectionShape;
    fn mul(self, k: f64) -> SectionShape {
        SectionShape {
            centre: self.centre * k,
            x: self.x * k,
            y: self.y * k,
        }
    }
}

impl VectorSpace for SectionShape {
    const ZERO: SectionShape = SectionShape {
        centre: Vec3::ZERO,
        x: Vec3::ZERO,
        y: Vec3::ZERO,
    };
}

/// The number of coordinates of a [`SectionShape`]: three vectors in space.
const SHAPE_COORDINATES: usize = 9;

impl SectionShape {
    /// Upper bound for the largest radius of every circular section on
    /// a quintic span. X and Y are the two axes of the section. Form
    /// their Gram matrix in Bernstein form before enclosing its entries.
    /// A rotating pair of orthogonal axes can have constant Gram matrix.
    ///
    /// # Preconditions
    /// `rows` holds the Bernstein coefficients of the shape coordinates
    /// in increasing order on the requested part of the span.
    ///
    /// # Cost
    /// Nine products of quintics and three hulls. No allocation.
    fn radius_over(rows: &[[Range; SHAPE_COORDINATES]]) -> UpperBound {
        const SQUARE: usize = 2 * PIECE_DEGREE + 1;
        debug_assert_eq!(rows.len(), PIECE_POINTS);
        let dot = |a: usize, b: usize| {
            let mut sum = [Range::point(0.0); SQUARE];
            for d in 0..3 {
                let col = |j: usize| std::array::from_fn::<_, PIECE_POINTS, _>(|i| rows[i][j + d]);
                let mut product = [Range::point(0.0); SQUARE];
                pm_numerics::bernstein_product_of(&col(a), &col(b), &mut product);
                for (s, m) in sum.iter_mut().zip(product) {
                    *s = s.plus(m);
                }
            }
            sum.into_iter()
                .reduce(Range::union)
                .expect("a dot product has its constant coefficient")
        };
        let xy = dot(3, 6);
        UpperBound::matrix_norm_from_gram([[dot(3, 3), xy], [xy, dot(6, 6)]])
    }

    /// The shape with the coordinates `c` in the order of [`Coordinates::coordinates`].
    fn of_coordinates(c: [f64; SHAPE_COORDINATES]) -> SectionShape {
        SectionShape {
            centre: Vec3::new(c[0], c[1], c[2]),
            x: Vec3::new(c[3], c[4], c[5]),
            y: Vec3::new(c[6], c[7], c[8]),
        }
    }
}

impl Coordinates<SHAPE_COORDINATES> for SectionShape {
    /// The centre, then X, then Y, each x, y, z.
    fn coordinates(self) -> [f64; SHAPE_COORDINATES] {
        let c = [self.centre, self.x, self.y].map(|v| v.coordinates());
        std::array::from_fn(|d| c[d / 3][d % 3])
    }
}

/// How well the contact points with one support that a fit of the cross sections carries
/// ([`BlendDefinition::carried_contact`]) stand for the contact curve, in mm. Each has two images, the point of the
/// support at the place the fit carries and the point of the fitted circle nearest to it, and the contact curve is one
/// curve in both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactError {
    /// The largest distance of an image from the exact contact point, on the support from the place of the exact one
    /// there: what the fit adds to the exact cross sections. More accurate contact points come from the solver alone.
    pub off: f64,
    /// What the tolerance of a contact curve has to hold besides its own deviation because the two images are not of
    /// one point: the largest distance of them from each other, over the places at which the support has a point, where
    /// cross sections are modelled beside an end of the blend ([`RunOutEnd::Modelled`]), which touch their supports
    /// only within a tolerance; 0 where every exact cross section touches its supports, so that `off` holds both
    /// images.
    pub apart: f64,
}

impl ContactError {
    /// The errors of a fit whose contact points lie `off` the exact ones at most, where the exact ones lie on the
    /// support: both images of a contact point lie within `off` of one point.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::ContactError;
    ///
    /// assert_eq!(ContactError::on_support(1e-6), ContactError { off: 1e-6, apart: 0.0 });
    /// ```
    pub fn on_support(off: f64) -> ContactError {
        ContactError { off, apart: 0.0 }
    }
}

/// A chunk of the fit of a blend surface over [lo, hi] of u: the core over [t0, t1], or the k-th chunk beyond one of
/// its ends (`BlendSurface::extended`).
///
/// Invariant: `spline` is defined over [lo, hi] (for a closed edge one period, which repeats moved by `winding`, zero
/// otherwise) and deviates from the exact cross sections by `error` ≤ [`pm_numerics::FIT_ACCURACY`], measured as |ΔM| +
/// √(|ΔX|² + |ΔY|²), a bound over all v, at the middle of every span; the contact points it carries
/// ([`BlendDefinition::carried_contact`]) lie off the exact ones by at most [`pm_numerics::FIT_ACCURACY`] there, and as
/// `contact_error` says, per side, at the places of all its exact cross sections. A chunk beyond the core joins the
/// chunk before it C2. Never changes after its build. Established by the build of the data, which fits the chunk and
/// gives it to [`SectionFit::new`]; this crate checks what is cheap to check there and reads the chunk only.
#[derive(Debug)]
pub struct SectionFit {
    lo: f64,
    hi: f64,
    spline: Pieces<SectionPoint>,
    /// The centre and the axes of `spline`, the same pieces of nine of its coordinates, from which the surface is
    /// evaluated ([`SectionShape`]).
    shape: Pieces<SectionShape>,
    /// The winding of the parameters on periodic supports per period of a closed edge; zero otherwise.
    winding: SectionPoint,
    error: f64,
    /// Per side (left, right) how well the contact points the fit carries stand for the contact curve.
    contact_error: [ContactError; 2],
    /// Why the cross sections end at the outer side of this chunk before the end the definition fixes for it; empty
    /// where it reaches that end.
    limit: Option<DomainLimit>,
    /// The spans of the spline with their bounds for the search of the nearest point, built on first use.
    spans: Cache<SpanIndex>,
    /// The control points per span of the spline, in the order of [`Pieces::span_numbered`]: the table on first use, an
    /// entry when its span is first asked for. Used through [`SectionFit::hull_over`]. An entry depends only on the
    /// spline.
    ///
    /// # Cost
    /// 632 bytes per span of a chunk, about 22 KB for a chunk of 35 spans, allocated with the first question to the
    /// chunk; an entry costs a conversion to Bézier points and two steps of de Casteljau once, each question afterwards
    /// an atomic load and the copy of the 624 bytes.
    hulls: Cache<Box<[Cache<SpanHull>]>>,
    /// Per piece of `shape` its Bézier points and those of its hodograph as ranges that hold those of the datum
    /// ([`PieceRanges`]): the table on first use, an entry when its piece is first asked for. Used through
    /// [`SectionFit::piece_ranges`].
    ///
    /// # Cost
    /// 1.6 KB per piece, about 28 KB for a chunk of 35 spans (18 pieces), allocated with the first question; an entry
    /// costs one conversion and one hodograph on ranges once, each question afterwards an atomic load.
    pieces: Cache<Box<[Cache<PieceRanges>]>>,
    /// Per span of `shape` the bounds of the derivatives up to the fourth of the centre and the axes over it
    /// ([`SectionFit::higher_bounds_over`]), in the order of [`Pieces::span_numbered`]: the table on first use, an
    /// entry when its span is first asked for whole.
    ///
    /// # Cost
    /// 80 bytes per span; an entry costs the cuts once, each question afterwards an atomic load.
    span_bounds: Cache<Box<[Cache<HigherShapeBounds>]>>,
}

/// Bounds of the derivatives of the centre and the axes of a fit over a range of u: per order k ≤ 4 of |M⁽ᵏ⁾| and of
/// √(|X⁽ᵏ⁾|² + |Y⁽ᵏ⁾|²), or |X⁽ᵏ⁾| on a chord, whose Y is no part of the surface.
type HigherShapeBounds = [[UpperBound; 5]; 2];

/// The Bézier points of a piece of the centre and the axes of a fit ([`SectionFit::shape`]) and those of its hodograph,
/// as ranges that hold those of the datum, the coefficients of the piece ([`Pieces::bezier_ranges`]; the hodograph
/// the differences times the degree over the width of the piece on ranges rounded outward), with the range of the
/// piece.
///
/// Invariant: `points` hold the Bézier points of the exact piece over `range`, `rates` those of its derivative,
/// `radius`, once built, bounds the largest radius of its sections from `points` ([`SectionShape::radius_over`]).
/// Established by [`SectionFit::piece_ranges`] and [`PieceRanges::radius`].
///
/// # Cost
/// 1.6 KB.
#[derive(Clone, Debug)]
struct PieceRanges {
    range: (f64, f64),
    points: [[Range; SHAPE_COORDINATES]; PIECE_POINTS],
    rates: [[Range; SHAPE_COORDINATES]; PIECE_DEGREE],
    radius: Cache<UpperBound>,
}

impl PieceRanges {
    /// The bound of the largest radius of the sections of the piece from its points ([`SectionShape::radius_over`]),
    /// built on the first ask and kept.
    ///
    /// # Cost
    /// One atomic load; on the first ask that of [`SectionShape::radius_over`].
    fn radius(&self) -> UpperBound {
        *self.radius.get_or_build(|| SectionShape::radius_over(&self.points))
    }
}

impl SectionFit {
    /// The chunk over [lo, hi] from the fit `spline` of the cross sections there, its `winding` per period of a closed
    /// edge (zero otherwise), its largest deviation `error` from the exact cross sections and `contact_error` of the
    /// contact points it carries, per side, ending with `limit` at its outer side.
    ///
    /// # Preconditions
    /// lo < hi, `spline` is defined over [lo, hi] exactly and `error` is at most [`pm_numerics::FIT_ACCURACY`]
    /// (checked); the values are those of the fit of the
    /// cross sections of one definition over [lo, hi] as [`SectionFit`] states them, a chunk beyond the core joined
    /// C2 to the chunk before it (the build guarantees these).
    ///
    /// # Cost
    /// A copy of nine of the thirteen coordinates of the pieces of the fit.
    pub fn new(
        lo: f64,
        hi: f64,
        spline: Pieces<SectionPoint>,
        winding: SectionPoint,
        error: f64,
        contact_error: [ContactError; 2],
        limit: Option<DomainLimit>,
    ) -> SectionFit {
        let (a, b) = spline.range();
        assert!(
            compare_exact(lo, hi, "the ends of a chunk as given, whose order is the precondition") == Ordering::Less
                && equal_exact(
                    &[a, b],
                    &[lo, hi],
                    "the range of the fit against the range of its chunk: the fit is made over that range"
                ),
            "a chunk over [{lo}, {hi}] holds a fit over that range, got [{a}, {b}]"
        );
        assert!(
            compare_exact(
                error,
                pm_numerics::FIT_ACCURACY,
                "the error of a fit against the accuracy it met, decided as the fit decided it: at it meets it"
            ) != Ordering::Greater,
            "a chunk holds a fit within the accuracy, got an error of {error}"
        );
        SectionFit {
            lo,
            hi,
            shape: spline.mapped(|p| p.shape()),
            spline,
            winding,
            error,
            contact_error,
            limit,
            spans: Cache::new(),
            hulls: Cache::new(),
            pieces: Cache::new(),
            span_bounds: Cache::new(),
        }
    }

    /// The control points of the spline over [a, b] ([`Pieces::segment_over`]), kept where [a, b] is a whole span, its
    /// ends the span's within the parameter resolution ([`same_parameter`]): the hull of the whole span holds the
    /// spline over every part of it.
    ///
    /// # Preconditions
    /// a ≤ b, within the range of the spline.
    ///
    /// # Cost
    /// A binary search in the breaks and a copy; a conversion to Bézier points and two steps of de Casteljau where
    /// [a, b] is no whole span, or the first time.
    fn hull_over(&self, a: f64, b: f64) -> SpanHull {
        let hull_of = |a: f64, b: f64| {
            let mut hull = [SectionPoint::ZERO; PIECE_POINTS];
            for (slot, point) in hull.iter_mut().zip(self.spline.segment_over(a, b).hull()) {
                *slot = point;
            }
            hull
        };
        let (k, x, y) = self.spline.span_numbered((a + b) / 2.0);
        // Ends within the parameter resolution of the span's are the span's: a cut that short would leave a sliver.
        if !(same_parameter(a, x) && same_parameter(b, y)) {
            return hull_of(a, b);
        }
        let table = self
            .hulls
            .get_or_build(|| (0..self.spline.span_count()).map(|_| Cache::new()).collect());
        *table[k].get_or_build(|| hull_of(x, y))
    }

    /// The ranges of the piece of `shape` that holds t ([`PieceRanges`]), kept.
    ///
    /// # Preconditions
    /// t lies within the range of the spline.
    ///
    /// # Cost
    /// A binary search in the breaks; a conversion with the sums of magnitudes, a hodograph and the bound of the radius
    /// on ranges the first time.
    fn piece_ranges(&self, t: f64) -> &PieceRanges {
        self.ranges_of_piece(self.shape.piece(t))
    }

    /// As for [`SectionFit::piece_ranges`] by the index in the fit.
    fn ranges_of_piece(&self, piece: usize) -> &PieceRanges {
        let table = self
            .pieces
            .get_or_build(|| (0..self.shape.breaks().len() - 1).map(|_| Cache::new()).collect());
        table[piece].get_or_build(|| {
            let breaks = self.shape.breaks();
            let range = (breaks[piece], breaks[piece + 1]);
            let points = self.shape.bezier_ranges::<SHAPE_COORDINATES>(piece);
            let mut rates = [[Range::point(0.0); SHAPE_COORDINATES]; PIECE_DEGREE];
            // The hodograph with the cut to the whole piece, which keeps the ranges as derived.
            derivative_coefficient_ranges::<SHAPE_COORDINATES, 2>(&points, range, range, |k, c| {
                if k == 1 {
                    rates.copy_from_slice(c);
                }
            });
            PieceRanges {
                range,
                points,
                rates,
                radius: Cache::new(),
            }
        })
    }

    /// The bounds of the derivatives up to the fourth of the centre and the axes over [a, b] within one span
    /// ([`HigherShapeBounds`]): the piece that holds it as ranges ([`SectionFit::piece_ranges`]), derived whole and cut
    /// to [a, b] on ranges rounded outward ([`derivative_coefficient_ranges`]), the largest lengths of the
    /// coefficients, rounded up; kept where [a, b] is a whole span, its ends the span's within the parameter resolution
    /// ([`same_parameter`]): the bounds of the whole span hold over every part of it. `reads_y` says whether Y is a part of the surface
    /// ([`SectionProfile::reads_y`]): the bound of the axes is that of X and Y, on a chord of X alone.
    ///
    /// # Preconditions
    /// a ≤ b within one span of the spline; `reads_y` is the same for every question to this fit.
    ///
    /// # Cost
    /// A binary search; the hodographs and cuts of five orders on ranges where [a, b] is no whole span, or the first
    /// time.
    fn higher_bounds_over(&self, a: f64, b: f64, reads_y: bool) -> HigherShapeBounds {
        let bounds = |a: f64, b: f64| {
            let piece = self.piece_ranges((a + b) / 2.0);
            let (x, y) = piece.range;
            let part = (
                larger_exact(a, x, "a part within its piece; a tie changes nothing"),
                smaller_exact(b, y, "a part within its piece; a tie changes nothing"),
            );
            let mut out = [[UpperBound::ZERO; 5]; 2];
            derivative_coefficient_ranges::<SHAPE_COORDINATES, 5>(&piece.points, (x, y), part, |k, coefficients| {
                for c in coefficients {
                    out[0][k] = out[0][k].larger(UpperBound::length_over([c[0], c[1], c[2]]));
                    let along = if reads_y {
                        UpperBound::length_over([c[3], c[4], c[5], c[6], c[7], c[8]])
                    } else {
                        UpperBound::length_over([c[3], c[4], c[5]])
                    };
                    out[1][k] = out[1][k].larger(along);
                }
            });
            out
        };
        let (k, x, y) = self.shape.span_numbered((a + b) / 2.0);
        // Ends within the parameter resolution of the span's are the span's: a cut that short would leave a sliver.
        if !(same_parameter(a, x) && same_parameter(b, y)) {
            return bounds(a, b);
        }
        let table = self
            .span_bounds
            .get_or_build(|| (0..self.shape.span_count()).map(|_| Cache::new()).collect());
        *table[k].get_or_build(|| bounds(x, y))
    }
}

/// The control points of the cross section over a span of u, in the space of the definition.
type SpanHull = [SectionPoint; PIECE_POINTS];

/// The centre M and the axes X and Y of a control point of a cross section, or their rates, with the placement.
type PlacedSection = (Vec3, Vec3, Vec3);

/// The chunks of the fit of a blend surface, in the space of its definition: the data of the surface.
///
/// Invariant: `chunks` follow each other along u, each beginning where the one before ends and joined to it C2;
/// `chunks[core]` is the chunk over [t0, t1] (the whole fit of a closed edge, which has no other), and the k-th chunk
/// beyond it on either side ends where the definition fixes it ([`BlendDefinition::chunk_end`]) or before, with its
/// limit: each chunk follows from the definition and the chunk before it alone. `ends` says per end of the data,
/// before (0) and beyond (1), why they end there: the limit of the outermost chunk on that side, or
/// [`DomainLimit::EndOfData`] where that chunk reaches its end and nobody asked beyond it, or
/// [`DomainLimit::NoSection`] at a run-out of [t0, t1]; `ends` empty for a closed edge, whose data repeat. Empty only
/// in the data of a [`BlendBuild`] before its core. Never changes once built: an extension builds new data that share
/// the chunks. Established by the build, which fits the chunks; [`BlendBuild::finished`] and
/// [`BlendSurface::with_chunks`] put them together and check the cheap part (ranges, order and joints of the chunks,
/// the old chunks kept in an extension, the ends at the run-outs).
///
/// # Cost
/// A pointer per chunk; the chunks are shared by every surface extended from the same one.
#[derive(Debug, Default)]
struct BlendFits {
    chunks: Vec<Arc<SectionFit>>,
    core: usize,
    ends: [Option<DomainLimit>; 2],
}

/// The curve whose normal planes carry the balls of a blend surface: the cross section at u is the ball whose centre
/// lies in the plane through the point of this curve at u perpendicular to its tangent there (the fourth equation of
/// the system of the cross section). The shoulder at v = 0 lies towards the Edge at u on an Edge guide
/// and at a tangent run-out. On a regular spine it bisects the arc from left to right. At a shared section
/// the two angular coordinates can differ by a rotation and a reversal.
#[derive(Clone, Debug, PartialEq)]
pub enum BlendGuide {
    /// The blended edge itself: the plane of the cross section at u is perpendicular to the edge at edge(u), and a
    /// cross section has each contact point on its side of the shoulder.
    Edge,
    /// The spine, a curve through the centres of the balls: the plane of the cross section at u is perpendicular to the
    /// spine at spine(u), and a cross section has its contact points in their order around the circle.
    /// The parameter follows the ordered feet on the Edge for a tangent run-out. On an independent
    /// march it follows increasing travel of the centre scaled to the original interval. Its endpoints
    /// still name the prescribed sections. Only constant radii use this guide.
    Spine(Arc<Curve>),
}

/// What a blend surface is, in the space of its definition: the supports, the cross section, the edge, the range
/// [t0, t1] of its face, where its first cross section is found and the curve that guides its cross sections
/// ([`BlendGuide`]), and what follows from these without solving a cross section. Two surfaces of one definition (and
/// placement) are the same surface ([`PartialEq`] of [`BlendSurface`]), whatever data they hold.
///
/// Invariant: t0 < t1; a start at a cross section lies at t0 or t1, a start between run-outs strictly inside; a chord
/// ([`BlendSection::Chamfer`]) has constant offsets, lies on no curve and does not run out; a section of a ball has a
/// radius ([`BallSize::Radius`]) or a width ([`BallSize::Width`]) that does not run out, and as its curve the arc
/// ([`BallCurve::Arc`]) or a conic of a constant ρ ([`BallCurve::Conic`]) that lies on no curve and runs out nowhere in
/// a touch of its supports ([`RunOutEnd::Tangent`]), the curves whose profile the procedural surface has
/// ([`SectionProfile`]); `profile` is that of the cross section; `closed` is true exactly where the edge is
/// periodic and t1 lies one period on from t0 or beyond, within the parameter resolution; `offset_scale` is [1, 1] for
/// a ball and the two offsets over the larger one for a chord. These derived values follow from the others alone,
/// without data and without a continuation. Established by
/// [`BlendDefinition::new`]; a spine guides only a ball of constant radius with at least one Surface support,
/// with a start at a cross section, established by [`BlendDefinition::guided_by_spine`].
///
/// The supports are held as the solver of the cross sections parametrizes them. Where it parametrizes a support in a
/// frame of its own ([`BlendDefinition::solved_in`]: a sphere with a pole of its given frame near the piece), the
/// support as its caller gave it is kept beside it, and what the surface hands back on that support is in the
/// parameters of the given one ([`BlendDefinition::given_place`]). Its start is in the parameters of the solver.
///
/// # Cost
/// 616 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), almost half of it the two
/// supports by value (136 bytes each: a support surface is held, not shared); the cross section, the spine and a
/// support as given are shared.
#[derive(Clone, Debug)]
pub struct BlendDefinition {
    left: BlendSupport,
    right: BlendSupport,
    /// Per side the support as its caller gave it, where the solver parametrizes it in a frame of its own (`left` or
    /// `right` holds that one); empty where the solver takes the support as given.
    given: [Option<Arc<GivenSupport>>; 2],
    section: Arc<BlendSection>,
    edge: Curve,
    t0: f64,
    t1: f64,
    start: BlendStart,
    /// The curve whose normal planes carry the balls.
    guide: BlendGuide,
    /// Whether u is periodic ([`BlendSurface::is_closed`]), derived from the edge and [t0, t1]: every evaluation asks.
    closed: bool,
    /// Per side the distance of the centre from that support as a fraction of the larger one: 1 on both for a ball,
    /// the offsets over their larger one for a chord by offsets, whose `radius` is the larger one; 1 on both for a
    /// chord measured from the edge, which has no offsets. Derived from `section`.
    offset_scale: [f64; 2],
    /// The profile of the cross section ([`SectionProfile`]), derived from `section`: every evaluation asks.
    profile: SectionProfile,
}

impl BlendDefinition {
    /// The definition of the blend between `left` and `right` along `edge` over [t0, t1] with the cross section
    /// `section`, its first cross section found at `start`, with what follows from these alone: whether u is periodic,
    /// the scale of the offsets and the profile of the cross section ([`SectionProfile`]). The edge guides the cross
    /// sections ([`BlendGuide::Edge`]).
    ///
    /// # Preconditions
    /// t0 < t1; a start at a cross section lies at t0 or t1; a start of a blend that runs out as its
    /// [`RunOutStart`] names.
    ///
    /// # Errors
    /// [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary, or that lies on a curve or runs
    /// out: its cross section has no meaning where a support is a line in it, and a chord without a width has no cross
    /// section; for a conic whose ρ varies, which changes its shape along the edge and so has no profile, or that lies
    /// on a curve or runs out where its supports touch ([`RunOutEnd::Tangent`]), where it has no apex; for a width that
    /// runs out, which it cannot; for a ball whose curve is the curvature-continuous one, which the procedural surface
    /// does not have.
    ///
    /// # Cost
    /// O(1).
    pub fn new(
        left: BlendSupport,
        right: BlendSupport,
        section: Arc<BlendSection>,
        edge: Curve,
        (t0, t1): (f64, f64),
        start: BlendStart,
    ) -> Result<BlendDefinition, BlendSurfaceError> {
        assert!(
            compare_exact(
                t0,
                t1,
                "the ends of the range as given, whose order is the precondition"
            ) == Ordering::Less,
            "a blend surface lies over t0 < t1, got {t0} and {t1}"
        );
        assert!(
            match start {
                BlendStart::Edge(_) => true,
                BlendStart::Section(u, _) => {
                    compare_exact(u, t0, "a start as given, at an end of the range itself") == Ordering::Equal
                        || compare_exact(u, t1, "a start as given, at an end of the range itself") == Ordering::Equal
                }
                BlendStart::RunOuts(r) => {
                    let inside = |u: f64| {
                        compare_exact(t0, u, "a start as given, inside the range") == Ordering::Less
                            && compare_exact(u, t1, "a start as given, inside the range") == Ordering::Less
                    };
                    match r.start {
                        RunOutStart::Grown(u, _) => inside(u),
                        RunOutStart::Section(u, _) => {
                            let at_end = |k: usize, end: f64| {
                                r.ends[k].is_none()
                                    && compare_exact(u, end, "a start as given, at an end of the range itself")
                                        == Ordering::Equal
                            };
                            inside(u) || at_end(0, t0) || at_end(1, t1)
                        }
                    }
                }
            },
            "a blend surface starts at a cross section at an end of [{t0}, {t1}], got {start:?}"
        );
        let on_curve = matches!(left, BlendSupport::Curve(_)) || matches!(right, BlendSupport::Curve(_));
        let runs_out = matches!(start, BlendStart::RunOuts(_));
        let touches = matches!(start, BlendStart::RunOuts(ends) if ends.touches().iter().any(Option::is_some));
        let (profile, offset_scale) = match section.as_ref() {
            BlendSection::Ball {
                size: BallSize::Radius(_),
                curve: BallCurve::Arc,
            } => (SectionProfile::Circle, [1.0, 1.0]),
            // A width does not close where the supports become tangent: no run-out.
            BlendSection::Ball {
                size: BallSize::Width(_),
                curve: BallCurve::Arc,
            } if !runs_out => (SectionProfile::Circle, [1.0, 1.0]),
            // A conic of a ρ that varies changes its shape in its frame along the edge: no profile. Nor has a conic a
            // cross section where the supports touch and the contact points fall together, or on a curve, which gives
            // no tangent for its apex.
            BlendSection::Ball {
                size,
                curve: BallCurve::Conic { rho },
            } if rho.is_constant()
                && !on_curve
                && match size {
                    BallSize::Radius(_) => !touches,
                    BallSize::Width(_) => !runs_out,
                } =>
            {
                (SectionProfile::conic(rho.at(0.0)), [1.0, 1.0])
            }
            BlendSection::Chamfer(..) => {
                let (Some([l, r]), false, false) = (section.constant_offsets(), on_curve, runs_out) else {
                    return Err(BlendSurfaceError::Unsupported);
                };
                let larger = larger_exact(
                    l,
                    r,
                    "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
                );
                (SectionProfile::Chord, [l / larger, r / larger])
            }
            BlendSection::EdgeChord(_) if !on_curve && !runs_out => (SectionProfile::Chord, [1.0, 1.0]),
            BlendSection::EdgeChord(_) => return Err(BlendSurfaceError::Unsupported),
            BlendSection::Ball { .. } => return Err(BlendSurfaceError::Unsupported),
        };
        // An end one period on from the start within the parameter resolution is that end.
        let closed = edge.period().is_some_and(|p| match compare_parameters(t1, t0 + p) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        });
        Ok(BlendDefinition {
            left,
            right,
            given: [None, None],
            section,
            edge,
            t0,
            t1,
            start,
            guide: BlendGuide::Edge,
            closed,
            offset_scale,
            profile,
        })
    }
}

/// A support of a blend as its caller gave it, where the solver of the cross sections parametrizes it in a frame of its
/// own ([`BlendDefinition::solved_in`]).
///
/// Invariant: `support` is a sphere, the solver's support of its side as a set of points with the same normal and the
/// same side of the centre, in another frame; `reference` is a place on it, that of the start of the blend as its
/// caller gave it. Established by [`BlendDefinition::solved_in`].
///
/// # Cost
/// 152 bytes, held behind a shared pointer by the definition.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct GivenSupport {
    /// The support as given.
    pub(crate) support: BlendSupport,
    /// The place on it next to which every place handed back is unrolled.
    pub(crate) reference: Vec2,
}

/// What a blend surface holds of its definition, built from it and never changed: the chunks of the fit, the limits
/// of the cross section at the run-outs, the arc length of the edge, and the pieces that continue the edge beyond the
/// end of the data of its curve. An extension (`BlendSurface::extended`) holds new data that share all of these.
///
/// Invariant: every value follows from the definition, from the continuation its creator gave, which continues the
/// edge (the precondition of `BlendSurface::new_continued`), and from the data of a support that is itself a blend
/// surface; the chunks also from the windows the surface was extended to, as far as the definition fixes their ends.
/// Where two surfaces of one definition both hold data over a place, these are the same there, except where a support
/// that is a blend surface holds data over less in one than in the other: its supports are equal by their definition,
/// not by the extent of their data, and where the data of the support end, the cross sections of this surface end
/// there ([`DomainLimit::NoSection`]) and a chunk is cut short at its last cross section, with other bits, while
/// over the wider support it goes on (see the module: whoever builds on such a support extends it first, and until
/// every builder does, this exception stands). One surface may hold more than the other (an extension, or a
/// continuation where the other has none), and they are the same surface ([`PartialEq`] of [`BlendSurface`]).
/// Established by the build, which computes the values; they enter the data only through [`BlendBuild`] (begun from
/// the definition) and [`BlendSurface::with_chunks`] (from the data of the surface itself), which check the cheap part.
///
/// # Cost
/// 1256 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), 1232 of them the two
/// limits of the run-outs, held by value whether there are run-outs or not; the chunks and the pieces are shared.
#[derive(Clone)]
pub struct BlendData {
    fits: Arc<BlendFits>,
    /// Per end of [t0, t1] the limit of the cross section where the supports become tangent there, derived from the
    /// start of the definition.
    run_outs: [Option<RunOutSection>; 2],
    /// What continues the edge beyond the ends of the data of its curve, with the pieces asked of it: part of the data
    /// like the chunks of the fit, not of the definition. Empty where its creator gave no continuation: the edge then
    /// ends where its data end.
    beyond: Option<Arc<ContinuedPieces<ChunkEnds>>>,
    /// The arc length of the edge over [t0, t1] along its course, for the fraction of a course that is not constant; 0
    /// otherwise. Derived from the course of the edge, beyond the data of its curve from the continuation.
    length: f64,
}

/// The surface of a blend that does not fold: see the module. Its definition (what fixes the surface: supports, cross
/// section, edge, range and start) and its data (the fit and what is derived with it) are two values; the placement
/// maps both into the world. It is a rigid motion or, for the image of a blend that was scaled, a similarity with a
/// scale s: ball, edge, supports and fit are all of the space of the definition, and s times as large in the world. The
/// parameters stay those of the definition.
///
/// Invariant: at every u of [t0, t1] there is a cross section touching both supports, the centre on the sides
/// `centre` of both; the left contact point lies at negative, the right one at positive place on it; the fit covers
/// [t0, t1] and every window it was extended to as far as the cross sections reach. Established by the build, which
/// fits the chunk over [t0, t1] and those of the extensions, through [`BlendBuild::finished`] and
/// [`BlendSurface::with_chunks`].
///
/// # Cost
/// 1976 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`): the definition and the
/// data by value, the placement and a pointer to the values in place. The fit, built with the surface and shared by
/// its extensions, holds per span of a chunk the six points of a quintic of the 13 coordinates of the fit (104 bytes
/// each) and of the 9 of the shape (72 bytes each) and a break of each, 1072 bytes, so about 37 KB for a chunk of 35
/// spans; the index of the spans and the control points per span come on first use.
#[derive(Clone)]
pub struct BlendSurface {
    definition: BlendDefinition,
    data: BlendData,
    placement: Transform,
    /// The values that depend on the placement, kept after their first use; empty for a new placement.
    placed: Arc<PlacedValues>,
}

/// The bits of a region of the parameters, ([`total_order_key`] of u₀, v₀, u₁, v₁), the key of [`PlacedValues`].
type RegionKey = [i64; 4];

/// The values of the surface with its placement that are kept after their first use: over regions of more than one span
/// of the fit in u ([`BlendSurface::kept`]) its box, the cone of its normals and the bounds of its derivatives; and σ
/// of the tube distance ([`BlendSurface::tube_side`]), asked for with every value of the distance, and the bound of
/// the stretch of the placement ([`BlendSurface::stretch`]), asked for with every bound. A region within one span is
/// not kept.
///
/// Invariant: every value is the one computed without the cache; an entry never changes. Established by
/// [`BlendSurface::kept`], [`BlendSurface::tube_side`] and [`BlendSurface::stretch`], which build a value only from the
/// surface and the region.
///
/// # Cost
/// Per region kept its key and value in a map node, about a hundred bytes; three maps and two numbers per placed
/// surface, and the memo of the pieces ([`PieceMemo`]).
#[derive(Default)]
struct PlacedValues {
    boxes: KeyedCache<RegionKey, Box3>,
    cones: KeyedCache<RegionKey, NormalCone>,
    derivatives: KeyedCache<RegionKey, Option<Vec2>>,
    side: Cache<f64>,
    stretch: Cache<UpperBound>,
    /// What the searches asked of the surface piece by piece, within one span as well ([`BlendSurface::piece_memo`]).
    pieces: PieceMemo,
}

/// The limit of the cross section at a run-out, where the system of the cross section is singular, with what the cross
/// sections beside it take from there: over the last stretch that system tells their motion no longer.
///
/// A record of values without an invariant of its own: whoever computes it (the build of the data) fills it with the
/// limit at an end of [t0, t1] of one definition, `beside` for the kind of that end, and [`BlendBuild::set_run_out`]
/// keeps it with the data of that definition.
///
/// # Cost
/// 616 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct RunOutSection {
    /// The cross section at the run-out: both contact points in the point where the supports touch, as far as the
    /// supports meet in one.
    pub solution: SectionSolution,
    /// The cross sections beside it.
    pub beside: BesideRunOut,
}

/// Where the cross sections beside a run-out come from ([`RunOutSection`]), by the kind of the end.
///
/// # Cost
/// 376 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), `Copy`.
#[derive(Clone, Copy, Debug)]
pub enum BesideRunOut {
    /// At a [`RunOutEnd::Tangent`] end from both supports: each is solved, however near to the run-out, and only its
    /// motion is modelled where a solve does not resolve it.
    Solved {
        /// The derivative of the point of the fit by u at the run-out, from the cross sections beside.
        rate: SectionPoint,
        /// A cross section next to the part of the way to the run-out where the cross sections are not conditioned (by
        /// the least opening the build asks for there), at most as far again from it as that part is long, with the
        /// second derivative of its ball by u: where the motion of the ball is resolved, the start of the stretch over
        /// which the rates of the cross sections beside the run-out model it.
        anchor: (SectionSolution, Vec3),
    },
    /// At a [`RunOutEnd::Modelled`] end from the ball modelled up to it.
    Modelled(ModelledBall),
}

/// The ball of a blend on the way to a run-out where the supports do not tell the cross sections
/// ([`RunOutEnd::Modelled`]): its place across the edge as a function of u, from the last cross section that the system
/// tells with its motion up to the limit, and what the contact points lack to meet there.
///
/// A record of values without an invariant of its own, filled by the build of the data.
///
/// # Cost
/// 208 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct ModelledBall {
    /// The parameters at the ends of the way: that of the anchor, the last cross section towards the run-out whose
    /// system tells its motion, and that of the run-out.
    pub way: [f64; 2],
    /// The centre of the ball seen from the point of the guide, over the way: the coefficients of a cubic in the part
    /// of it ([`Self::part`]), that of the lowest power first.
    pub centre: [Vec3; 4],
    /// The unit normal both supports have nearly in common, towards the centre of the ball, at the anchor and at the
    /// run-out.
    pub normals: [Vec3; 2],
    /// By how much the contact points with the left and the right support move up to the run-out, so that both come to
    /// lie across the edge where the supports touch: nothing where these are exactly tangent there. On a support by a
    /// curve that of the centre of the ball that touches it alone, whose place across the edge its contact point tells
    /// nothing of.
    pub slip: [Vec3; 2],
}

impl ModelledBall {
    /// The part of the way that lies before u, with its first two derivatives by u: 0 at the anchor, 1 at the run-out,
    /// negative before the anchor.
    ///
    /// # Cost
    /// O(1).
    pub fn part(&self, u: f64) -> Jet<f64, 3> {
        let [anchor, end] = self.way;
        let length = end - anchor;
        Jet::new([(u - anchor) / length, 1.0 / length, 0.0])
    }
}

/// The ends of a blend surface where it runs out, with the place where its first cross section is found.
///
/// With both ends open the band passes a tangent end of the Edge for trimming on adjacent Faces.
///
/// Invariant: a start grown from the edge lies strictly inside [t0, t1], where the supports
/// open, and a start at a cross section inside it or at an end where the blend does not run out
/// ([`RunOutStart`]). Established by the operation, which knows the opening of the edge or the cross section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BlendRunOuts {
    /// Where the first cross section is found.
    pub start: RunOutStart,
    /// Per end of the range, t0 and t1, how the blend runs out there; none at an end where it does not.
    pub ends: [Option<RunOutEnd>; 2],
}

/// Where the first cross section of a blend that runs out is found ([`BlendRunOuts`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RunOutStart {
    /// Inside the range at u by continuation in the radius from edge(u), as [`BlendStart::Edge`] at t0: the parameters
    /// on the left and the right support of a point near edge(u). For an edge that lies on both supports.
    Grown(f64, [Vec2; 2]),
    /// At u with the full radius from the parameters on the left and the right support of the contact points of a
    /// cross section known there, as [`BlendStart::Section`]: inside the range, or at an end where the blend does not
    /// run out. A ball that rolls along a curve, which the edge does not lie on, starts so where the piece before it
    /// ends, and a blend over its spine ([`BlendGuide::Spine`]), whose point is the centre and no point of the
    /// supports, at the cross section of its seed.
    Section(f64, [Vec2; 2]),
}

impl RunOutStart {
    /// The parameter of the start.
    ///
    /// # Cost
    /// O(1).
    pub fn at(self) -> f64 {
        match self {
            RunOutStart::Grown(u, _) | RunOutStart::Section(u, _) => u,
        }
    }
}

/// How a blend surface runs out at an end of its range: a contact curve meets the edge there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RunOutEnd {
    /// The supports become tangent there: the parameters on the left and the right support of the point they share.
    /// Both contact curves meet the edge in it, and the system of the cross section is singular there; the data hold
    /// the limit of the cross section ([`RunOutSection`]), and the surface has no cross section beyond that end. Every
    /// cross section up to that end is solved from both supports, and the build succeeds only where they run into the
    /// limit.
    Tangent([Vec2; 2]),
    /// As [`RunOutEnd::Tangent`], for supports that do not tell the cross sections up to there: they are tangent only
    /// within the tolerance of the edge, or what they leave each other by beside that end decides where the cross
    /// sections lie. Those beside the end are modelled ([`ModelledBall`]) and close in the point.
    Modelled([Vec2; 2]),
    /// A contact curve meets the edge there while the supports still open: the cross section there is solved as
    /// anywhere else, with that contact point at the shoulder.
    Meets,
}

impl RunOutEnd {
    /// The parameters of the point where the supports touch at a [`RunOutEnd::Tangent`] or [`RunOutEnd::Modelled`] end;
    /// none at an end where they still open.
    ///
    /// # Cost
    /// O(1).
    pub fn touch(self) -> Option<[Vec2; 2]> {
        match self {
            RunOutEnd::Tangent(seeds) | RunOutEnd::Modelled(seeds) => Some(seeds),
            RunOutEnd::Meets => None,
        }
    }
}

impl BlendRunOuts {
    /// Per end of the range, the parameters of the point where the supports touch there ([`RunOutEnd::touch`]): the
    /// ends whose cross section is a limit.
    ///
    /// # Cost
    /// O(1).
    pub fn touches(&self) -> [Option<[Vec2; 2]>; 2] {
        self.ends.map(|end| end.and_then(RunOutEnd::touch))
    }
}

/// Where the first cross section of a blend surface is found, from which every other is marched.
///
/// The geometry names no start, but a procedural surface needs one for its Newton, as the intersection
/// curve has its seed; only the operation knows it from the topology.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlendStart {
    /// At t0 by continuation in the radius from 0, where both contact points are edge(t0) itself: the parameters on
    /// the left and the right support of a point near edge(t0). For an edge that lies on both supports.
    Edge([Vec2; 2]),
    /// At u, which is t0 or t1, with the full radius from the parameters on the left and the right support of the
    /// contact points of a cross section known there: the piece after a change of support starts at the cross
    /// section where the piece before it ends, and the edge does not lie on its new support.
    Section(f64, [Vec2; 2]),
    /// Where the blend runs out at an end of the range, from a start that is no such end ([`RunOutStart`]): the edge has
    /// no cross section to grow from there where the supports are tangent, and a contact point lies at the shoulder
    /// there where a contact curve meets the edge.
    RunOuts(BlendRunOuts),
}

/// Where construction of a section ended, in the coordinate of the guide.
///
/// Invariant: the builder records the extent used for trimming independently of the
/// calculation that failed. A better estimate of the extent cannot erase a rejection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionStop {
    /// The boundary of the sections found, or the requested parameter for a single section.
    pub at: f64,
    /// The original rejection if the calculation was inconclusive. Only a geometric limit
    /// leaves this empty.
    pub rejection: Option<SectionRejection>,
}

/// Evidence from a failed construction. The failing calculation records its own interval
/// before any bisection of the extent or change of starting point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionRejection {
    /// A single section or a derivative could not be solved.
    Solve {
        /// Parameter requested.
        at: f64,
        /// Error of the section equations.
        error: pm_numerics::SolveError,
    },
    /// Uniqueness of the parameter pair could not be established.
    Inverse {
        /// First unresolved pair in the order of [`crate::NurbsSurface::inverse_bounds`].
        patches: [usize; 2],
    },
    /// A spring could not be certified on the fitted strip or its support.
    Spring {
        /// The incident support in the orientation of the strip.
        side: SupportSide,
        /// The unresolved interval with the evidence gathered on it.
        failure: crate::UnverifiedContact,
    },
    /// The departure of a fitted strip from a support could not be established.
    Departure {
        /// The incident wall.
        side: SupportSide,
        /// Part of the fitted strip still in question.
        region: Box2,
        /// Signed height along the chart direction when available.
        bounds: Option<Range>,
    },
    /// The prescribed section or its motion could not be established.
    Layout {
        /// Guide parameter of the missing section.
        at: f64,
        /// Evidence from the layout equations and support derivatives.
        error: crate::LayoutError,
    },
    /// The first failed step of an unsuccessful march, in traversal order. When no corrector
    /// failed, the interval is the remaining request. A settled march reached its minimum
    /// step. An unsettled one exhausted the step budget.
    March {
        /// Last accepted guide parameter before this step.
        from: f64,
        /// Parameter sought by this step.
        to: f64,
        /// Error reported by the corrector or step control.
        error: pm_numerics::SolveError,
        /// Whether the minimum step was reached before exhausting the budget.
        settled: bool,
    },
    /// The march of the rolling centre could not reach its prescribed end.
    /// No Edge parameter is established for the failed step.
    Spine {
        /// Centre at the start of the first failed correction, or the
        /// last step attempted when only step control stopped the march.
        centre: Vec3,
        /// Signed predictor distance along the spine tangent, in model units.
        step: f64,
        /// Error of the corrector or step control.
        error: pm_numerics::SolveError,
        /// True at the minimum step, false on exhaustion of the attempt budget.
        settled: bool,
    },
    /// A spline solve or refinement failed on the indicated interval. A stalled refinement
    /// includes the measured maximum of section and contact deviations in model units.
    Fit {
        /// Affected span, or the full interval for a global solve.
        interval: (f64, f64),
        /// Error reported by interpolation or refinement.
        error: pm_numerics::SolveError,
        /// Largest measured discrepancy on the stalled span, if available.
        deviation: Option<f64>,
    },
    /// The construction left the domain of its data.
    Domain(DomainLimit),
    /// The guide could not establish a regular correspondence with the Edge.
    Guide,
    /// Interpolation of the guide or the fitted Surface failed.
    Interpolation(crate::NurbsError),
    /// The contact could not be represented on its support near this Point.
    Contact(Vec3),
    /// The Surfaces of both supports, which keep their shape along the Edge, hold no chord measured from it, at no place
    /// of the Edge. The Body may go on from them into other Faces that hold one.
    Supports {
        /// The support that ends at the axis of the Edge before its contact point: a cone at its apex.
        ends_at_axis: Option<SupportSide>,
    },
}

impl SectionStop {
    /// A geometric limit at the specified guide parameter.
    ///
    /// # Parameters
    /// - `at` locates the end of the regular sections on the guide.
    ///
    /// # Returns
    /// A stop with no pending numerical rejection.
    ///
    /// # Preconditions
    /// The construction established the limit independently of a failed numerical search.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionStop;
    ///
    /// // At a known geometric limit there is no unresolved calculation.
    /// let end = SectionStop::limit(3.0);
    /// assert_eq!(end.at, 3.0);
    /// assert!(end.rejection.is_none());
    /// ```
    pub fn limit(at: f64) -> Self {
        Self { at, rejection: None }
    }

    /// The unresolved calculation with the extent found for trimming.
    ///
    /// # Parameters
    /// - `at` locates the current trimming limit.
    /// - `rejection` records the first failed calculation.
    ///
    /// # Returns
    /// A stop retaining the evidence independently of the trimming limit.
    ///
    /// # Preconditions
    /// Both refer to the same guide and request.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{SectionRejection, SectionStop};
    ///
    /// let end = SectionStop::unresolved(3.0, SectionRejection::Guide);
    /// // The trimming station alone does not establish a geometric limit.
    /// assert_eq!(end.rejection, Some(SectionRejection::Guide));
    /// ```
    pub fn unresolved(at: f64, rejection: SectionRejection) -> Self {
        Self {
            at,
            rejection: Some(rejection),
        }
    }
}

/// Why a blend surface cannot be built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlendSurfaceError {
    /// The requested cross sections could not be supplied. The stop distinguishes a geometric
    /// limit from a failed calculation and carries the extent available for trimming.
    NoSection(SectionStop),
    /// At t the contact points of a chord lie closer than the minimum size, or on each other: no band to build. The
    /// operation turns it into its error `TooSmall`.
    TooNarrow(f64),
    /// The procedural surface has no such cross section: a chamfer whose offsets vary, lies on a curve or runs out, or a
    /// conic that does not fold. The operation reports the edge as not supported.
    Unsupported,
}

impl BlendSurfaceError {
    /// Failure of a contact fit over a whole guide interval.
    pub(crate) fn contact_fit(interval: (f64, f64), error: SolveError) -> Self {
        let fit = SectionRejection::Fit {
            interval,
            error,
            deviation: None,
        };
        Self::NoSection(SectionStop::unresolved(interval.0, fit))
    }
}

/// A solution of the system of the cross section at u, with its derivatives by u, in the space of the definition.
///
/// A record of values without an invariant of its own: whoever solves the system (the build of the data) fills it; the
/// data hold it only in the limits of the run-outs ([`RunOutSection`]).
///
/// # Cost
/// 240 bytes on 64-bit targets (measured by `the_sizes_of_a_blend_surface_and_its_parts`), `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct SectionSolution {
    /// The parameter of the cross section, that of its guide ([`BlendGuide`]).
    pub u: f64,
    /// (u, v) on the left support, then on the right one.
    pub x: [f64; 4],
    /// dx/du.
    pub rate: [f64; 4],
    /// The centre of the ball; for a chord measured from the edge the point of the edge.
    pub ball: Vec3,
    /// The derivative of the centre of the ball by u.
    pub ball_rate: Vec3,
    /// The radius of the ball (for a chord the larger offset, or measured from the edge the lever of its lengths,
    /// [`crate::EdgeChord::lever`]).
    pub radius: f64,
    /// The derivative of the radius by u.
    pub radius_rate: f64,
    /// The second derivative of the radius by u.
    pub radius_accel: f64,
    /// The contact points left and right.
    pub contacts: [Vec3; 2],
    /// The derivatives of the contact points by u.
    pub contact_rates: [Vec3; 2],
}

impl BlendSurface {
    /// The bounds of the derivatives of the centre and the axes of the fit per order k ≤ 4 over the spans of the fit in
    /// `region` ([`SectionFit::higher_bounds_over`], kept per whole span), the largest over the spans; the bounds of the
    /// profile over the range of v of `region` ([`SectionProfile::reaches`]); and whether `region` holds more than one
    /// piece of the fit ([`BlendSurface::breaks`]), at whose joins a third derivative may jump; the spans of one piece
    /// are parts of one polynomial. A range of u without width (a cross section) takes
    /// the bounds of the span that holds it. Empty where a span lies outside the fit.
    ///
    /// # Cost
    /// The spans of the region and per span a lookup, or the hodographs and cuts of five orders where the span is cut.
    fn shape_bounds(&self, region: Box2) -> Option<(HigherShapeBounds, [UpperBound; PROFILE_ORDERS], bool)> {
        let (us, _) = self.spans(region);
        let mut centre = [UpperBound::ZERO; 5];
        let mut axes = [UpperBound::ZERO; 5];
        let profile = self.profile();
        for w in us.windows(2) {
            // A range without width (a cross section) has its derivatives in u from the span that holds it, whose
            // bounds hold at every place of it; its own cut of the fit carries none.
            let (a, b) = match compare_exact(w[0], w[1], "the ends of a span of the region, as given") {
                Ordering::Equal => self.span_around(w[0]),
                Ordering::Less | Ordering::Greater => (w[0], w[1]),
            };
            let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
            let [c, x] = chunk.higher_bounds_over(ra, rb, profile.reads_y());
            for k in 0..5 {
                centre[k] = centre[k].larger(c[k]);
                axes[k] = axes[k].larger(x[k]);
            }
        }
        let reach = profile.reaches(Range::new(region.min.y, region.max.y));
        let joined = self
            .boundaries_in(region.min.x, region.max.x, |u0, u1| self.breaks(u0, u1))
            .len()
            > 2;
        Some(([centre, axes], reach, joined))
    }

    /// The boundaries `of` gives over [u0, u1] ([`BlendSurface::knots`], [`BlendSurface::breaks`]) with u0 and u1, but
    /// none within the parameter resolution of u0 or u1: one that leaves a sliver to an end ([`is_sliver`]) is no
    /// boundary. A range without width is its two ends.
    fn boundaries_in(&self, u0: f64, u1: f64, of: impl Fn(f64, f64) -> Vec<f64>) -> Vec<f64> {
        let mut us = match compare_exact(
            u1,
            u0,
            "the bounds of the region as given, and the knots built from them, the same values",
        ) {
            Ordering::Greater => of(u0, u1),
            Ordering::Equal | Ordering::Less => vec![u0, u1],
        };
        us.retain(|&k| {
            compare_exact(
                k,
                u0,
                "the bounds of the region as given, and the knots built from them, the same values",
            ) == Ordering::Equal
                || compare_exact(
                    k,
                    u1,
                    "the bounds of the region as given, and the knots built from them, the same values",
                ) == Ordering::Equal
                || !(is_sliver(u0, k) || is_sliver(k, u1))
        });
        us
    }
}

impl BlendSurface {
    /// The edge as the cross sections read it: its curve, continued beyond the ends of its data where a continuation
    /// is given (`BlendSurface::new_continued`).
    fn course(&self) -> BlendCourse<'_> {
        BlendCourse::of(&self.definition, &self.data)
    }

    /// Whether the supports become tangent at the end `k` of [t0, t1] (0 at t0, 1 at t1), where the band between the
    /// contact curves closes in a point and the surface ends.
    pub fn runs_out(&self, k: usize) -> bool {
        self.data.run_outs[k].is_some()
    }

    /// The left support, as its caller gave it ([`BlendDefinition::given_support`]): the places on it that the surface
    /// hands back are in its parameters.
    pub fn left(&self) -> &BlendSupport {
        self.definition.given_support(0)
    }

    /// The right support, as its caller gave it ([`BlendDefinition::given_support`]).
    pub fn right(&self) -> &BlendSupport {
        self.definition.given_support(1)
    }

    /// The support of `side`, as its caller gave it ([`BlendDefinition::given_support`]).
    pub fn support(&self, side: SupportSide) -> &BlendSupport {
        self.definition.given_support(side.index())
    }

    /// The cross section, shared with the face.
    pub fn section(&self) -> &Arc<BlendSection> {
        &self.definition.section
    }

    /// The blended edge, in the space of the definition.
    pub fn edge(&self) -> &Curve {
        &self.definition.edge
    }

    /// The length of the blended edge over [t0, t1] as the cross sections read it: along its curve, and beyond the end
    /// of the data of its curve along the continuation the surface holds (`BlendSurface::new_continued`).
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the edge as the surface reads it, as far as the continuation reaches.
    ///
    /// # Errors
    /// As for [`CurveEval::length`].
    ///
    /// # Cost
    /// That of [`CurveEval::length`] over the parts; beyond the data the pieces of the continuation up to t1, on first
    /// use.
    pub fn edge_length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.course().length(t0, t1)
    }

    /// The domain of the blended edge over [t0, t1] as the cross sections read it: that of its curve, continued beyond
    /// the end of its data along the continuation the surface holds (`BlendSurface::new_continued`), up to where the
    /// continuation ends, with its reason.
    ///
    /// # Cost
    /// Beyond the data the pieces of the continuation up to the ends of the request, on first use.
    pub fn edge_domain(&self, t0: f64, t1: f64) -> CurveDomain {
        self.course().domain(t0, t1)
    }

    /// The derivatives of the blended edge at t up to `order` as the cross sections read it: on its curve, and beyond
    /// the end of its data on the piece of the continuation that holds t.
    ///
    /// # Preconditions
    /// t lies in the domain of the edge as the surface reads it ([`BlendSurface::edge_domain`]).
    ///
    /// # Cost
    /// One evaluation of the curve or the piece; beyond the data the pieces up to t, on first use.
    pub fn edge_derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.course().derivatives(t, order)
    }

    /// The range of the blended edge on its curve.
    pub fn range(&self) -> (f64, f64) {
        (self.definition.t0, self.definition.t1)
    }

    /// What continues the edge beyond the ends of the data of its curve, as the creator of the surface gave it
    /// (`BlendSurface::new_continued`); nothing where it gave none and the edge ends with its data. For another
    /// surface along the same edge, e.g. the round of another radius between the offsets of the supports.
    ///
    /// # Cost
    /// O(1), a shared pointer.
    pub fn continuation(&self) -> Option<Arc<dyn crate::curve::Continuation>> {
        self.data.beyond.as_ref().map(|beyond| beyond.continuation().clone())
    }

    /// The similarity from the space of the definition into the world: a rigid motion, or for the image of a scaled
    /// blend one with a scale. What the surface hands out in the space of its definition (the supports, the edge, the
    /// sizes of the cross section, its exact cross sections) lies in the world under it; a length is its
    /// [`Transform::length_factor`] times as long there.
    pub fn placement(&self) -> &Transform {
        &self.placement
    }

    /// The length in the space of the definition of what is `length` long in the world: a tolerance, an accuracy or a
    /// distance asked for in the world, for a search that runs in the space of the definition.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSurface, Surface, SurfaceEval};
    /// use pm_numerics::Transform;
    ///
    /// # fn inspect(round: &BlendSurface) {
    /// // A round twice as large: what is 3 long on it is 1.5 long in the space it was defined in, and back.
    /// let Some(Surface::Blend(large)) = round.similar(&Transform::from_scale(2.0)) else {
    ///     unreachable!("a blend surface has an image under every similarity");
    /// };
    /// assert_eq!(large.length_in_definition(3.0), 1.5);
    /// assert_eq!(large.length_in_world(1.5), 3.0);
    /// # }
    /// ```
    pub fn length_in_definition(&self, length: f64) -> f64 {
        length / self.placement.length_factor()
    }

    /// The length in the world of what is `length` long in the space of the definition, the inverse of
    /// [`BlendSurface::length_in_definition`], where an example shows both.
    ///
    /// # Cost
    /// O(1).
    pub fn length_in_world(&self, length: f64) -> f64 {
        length * self.placement.length_factor()
    }

    /// A bound s with |placed(d)| ≤ s · |d| for every vector d of the space of the definition: by how much the bound of
    /// a length there grows in the world at most. The norm of the linear part of the placement, rounded up; kept with
    /// the placement ([`PlacedValues`]).
    ///
    /// # Cost
    /// On first use that of [`UpperBound::matrix_norm_over`]; then a load.
    fn stretch(&self) -> UpperBound {
        *self.placed.stretch.get_or_build(|| {
            UpperBound::matrix_norm_over(std::array::from_fn(|i| {
                Range::coordinates_of(self.placement.linear().column(i))
            }))
        })
    }

    /// Whether u is periodic: the edge is closed and [t0, t1] one period of it.
    ///
    /// # Cost
    /// O(1).
    pub fn is_closed(&self) -> bool {
        self.definition.closed
    }

    /// The surface of a support, 0 left, 1 right.
    fn support_surface(&self, side: usize) -> &Surface {
        self.definition.support_at(side).surface()
    }

    /// Whether the cross section is a chord ([`BlendSection::Chamfer`]), not the curve of a ball.
    pub fn is_chord(&self) -> bool {
        self.definition.is_chord()
    }

    /// The profile of the cross section ([`SectionProfile`]): the curve in the frame of its fitted vectors, which every
    /// evaluation reads.
    ///
    /// # Cost
    /// O(1).
    pub fn profile(&self) -> SectionProfile {
        self.definition.profile()
    }

    /// The range of u over which the fit has data, [lo, hi]: [t0, t1] and the chunks beyond it that hold the windows it
    /// was extended to (`BlendSurface::extended` of the build), as far as the cross sections reach; for a closed edge
    /// one period, which repeats.
    ///
    /// # Cost
    /// O(1).
    pub fn data_range(&self) -> (f64, f64) {
        let chunks = &self.data.fits.chunks;
        let (first, last) = (
            chunks.first().expect("the data of a blend surface hold its core"),
            chunks.last().expect("the data of a blend surface hold its core"),
        );
        (first.lo, last.hi)
    }

    /// The box `b` cut in u at the ends of the data ([`Self::data_range`]), beyond which the surface is not evaluated
    /// ([`Surface::held_at_ends`]); for a closed edge, whose data repeat, `b` itself. Empty in u where `b` lies wholly
    /// beyond the data.
    ///
    /// # Cost
    /// O(1).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        if self.is_closed() {
            return b;
        }
        let (lo, hi) = self.data_range();
        Box2::new(
            Vec2::new(
                larger_exact(
                    b.min.x,
                    lo,
                    "a side of a box and the end of the data that cuts it; a tie changes nothing",
                ),
                b.min.y,
            ),
            Vec2::new(
                smaller_exact(
                    b.max.x,
                    hi,
                    "a side of a box and the end of the data that cuts it; a tie changes nothing",
                ),
                b.max.y,
            ),
        )
    }

    /// The chunk over [t0, t1], built by the constructor.
    fn core_fit(&self) -> &SectionFit {
        self.data
            .fits
            .chunks
            .get(self.data.fits.core)
            .expect("the constructor built the chunk over [t0, t1]")
    }

    /// The chunks that meet [u0, u1], with the shift of their parameter, ordered along u: for a closed edge the core
    /// once per period it meets, shifted by whole periods; otherwise the chunks that overlap the range, and the core
    /// also where it only touches it.
    fn chunks_over(&self, u0: f64, u1: f64) -> Vec<(&SectionFit, f64)> {
        let core = self.core_fit();
        if self.is_closed() {
            let period = self.definition.t1 - self.definition.t0;
            let first = periods_up_to(self.definition.t0, u0, period) as i64;
            let last = (periods_from(self.definition.t0, u1, period) as i64).max(first + 1);
            return (first..last).map(|k| (core, k as f64 * period)).collect();
        }
        // Ranges of the same parameter: a chunk that only touches the range adds no piece, a tie changing nothing; the
        // core holds a range that touches it.
        let order = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "ends of ranges of the same parameter, of which a touch is no overlap",
            )
        };
        self.data
            .fits
            .chunks
            .iter()
            .enumerate()
            .filter(|&(i, c)| {
                if i == self.data.fits.core {
                    order(c.hi, u0) != Ordering::Less && order(c.lo, u1) != Ordering::Greater
                } else {
                    order(c.hi, u0) == Ordering::Greater && order(c.lo, u1) == Ordering::Less
                }
            })
            .map(|(_, c)| (c.as_ref(), 0.0))
            .collect()
    }

    /// The chunk that holds u, and u reduced to its range for a closed edge: the core, or the chunk beyond it; beyond
    /// the end of the data the outermost chunk on that side.
    fn chunk_at(&self, u: f64) -> (&SectionFit, f64) {
        let core = self.core_fit();
        if self.is_closed() {
            let period = self.definition.t1 - self.definition.t0;
            return (core, representative_from(u, self.definition.t0, period));
        }
        let order = |a: f64, b: f64| {
            compare_exact(
                a,
                b,
                "a parameter against the ends of the core and the chunks, which join there",
            )
        };
        // On an end of the core the core, which the chunks beyond join C2.
        let ahead = order(u, self.definition.t1) == Ordering::Greater;
        if !ahead && order(u, self.definition.t0) != Ordering::Less {
            return (core, u);
        }
        let (chunks, at) = (&self.data.fits.chunks, self.data.fits.core);
        let holds = |c: &SectionFit| order(c.lo, u) != Ordering::Greater && order(u, c.hi) != Ordering::Greater;
        let found = if ahead {
            chunks[at + 1..].iter().find(|c| holds(c)).or(chunks.last())
        } else {
            chunks[..at].iter().rev().find(|c| holds(c)).or(chunks.first())
        };
        (found.map_or(core, |c| c.as_ref()), u)
    }

    /// The fitted point of the cross section at u and its derivatives by u up to `order`, in the space of the
    /// definition; for a closed edge the periodic fit at u itself, whose parameters on periodic supports move by their
    /// winding per period, so that the contact curves stay continuous in the parameter planes of the supports beyond
    /// one period. Within the parameter resolution of an end of the data the cross section at that end.
    ///
    /// # Preconditions
    /// u lies within the data ([`Self::data_range`]), within the parameter resolution of its ends: the surface has no
    /// points beyond them, and its domain says so ([`SurfaceEval::domain`]).
    fn fitted(&self, u: f64, order: usize) -> [SectionPoint; 4] {
        let (chunk, at) = self.located(u);
        let mut d = chunk.spline.derivatives_at(at, order);
        if self.is_closed() {
            d[0] = d[0] + chunk.winding * periods_between(at, u, self.definition.t1 - self.definition.t0);
        }
        d
    }

    /// The centre and the axes of the fitted cross section at u and their derivatives by u up to `order`
    /// ([`Self::fitted`] without the contact points, [`SectionShape`]), from which the surface is evaluated.
    ///
    /// # Preconditions
    /// As for [`Self::fitted`].
    fn shaped(&self, u: f64, order: usize) -> [SectionShape; 4] {
        let (chunk, at) = self.located(u);
        chunk.shape.derivatives_at(at, order)
    }

    /// ∂uⁱ∂vʲ S up to `order` at the place v of the profile, from the centre and the axes `shaped` of the cross section
    /// and their derivatives by u ([`Self::shaped`] at u of at least that order), with the placement.
    fn placed_derivatives(&self, shaped: &[SectionShape; 4], v: f64, order: usize) -> SurfaceDerivatives {
        section_derivatives(
            shaped,
            v,
            order,
            &self.profile(),
            |p| self.placement.apply_point(p),
            |d| self.placement.apply_vector(d),
        )
    }

    /// The area density ([`SurfaceEval::area_density`]) at the place v of the profile, from the centre and the axes
    /// `shaped` of the cross section and their first derivatives by u ([`Self::shaped`] at u of at least the first
    /// order), which are in the space of the definition: |S_u × S_v| in the world, the area there times the square of
    /// the length factor of the placement, with the sign of the side of the radius it lies on, the normal of the cross
    /// section away from the centre of the ball: on a circle the radius vector, on a chord its unit normal Y, on a
    /// conic (X × Y) × S_v in the plane of the section, which points along Y at the shoulder.
    fn density_of(&self, shaped: &[SectionShape; 4], v: f64) -> f64 {
        let [p, rate, ..] = shaped;
        let [(a, b), (da, db), ..] = self.profile().values(v, 1);
        let along_u = rate.centre + rate.x * a + rate.y * b;
        let along_v = p.x * da + p.y * db;
        let radius = match self.profile() {
            SectionProfile::Circle => p.x * a + p.y * b,
            // The normal of the chord away from its centre takes the place of the radius.
            SectionProfile::Chord => p.y,
            SectionProfile::Conic { .. } => p.x.cross(p.y).cross(along_v),
        };
        let area = along_u.cross(along_v);
        let size = self.length_in_world(self.length_in_world(area.length()));
        match compare_exact(
            area.dot(radius),
            0.0,
            "the side of the area vector, on which only the sign of a length hangs: a tie is an area vector of no length",
        ) {
            Ordering::Less => -size,
            Ordering::Equal | Ordering::Greater => size,
        }
    }

    /// The value of [`Self::shaped`] alone: the centre and the axes of the fitted cross section at u.
    ///
    /// # Preconditions
    /// As for [`Self::fitted`].
    fn shape_at(&self, u: f64) -> SectionShape {
        let (chunk, at) = self.located(u);
        chunk.shape.eval(at)
    }

    /// The chunk that holds u and the place of u in it: for a closed edge u reduced to the period of the core, else u
    /// held to the range of its chunk (within the parameter resolution of an end of the data that end).
    ///
    /// # Preconditions
    /// As for [`Self::fitted`].
    fn located(&self, u: f64) -> (&SectionFit, f64) {
        let (chunk, reduced) = self.chunk_at(u);
        if self.is_closed() {
            return (chunk, reduced);
        }
        let (lo, hi) = self.data_range();
        assert!(
            Range::new(lo, hi).holds(u) == Placement::Within,
            "a blend surface is evaluated within its data [{lo}, {hi}], got u = {u}; the data end with {:?}",
            self.data.fits.ends
        );
        let at = clamp_exact(
            reduced,
            chunk.lo,
            chunk.hi,
            "a parameter clamped into the range of a chunk, whose ends are the ends of the fit",
        );
        (chunk, at)
    }

    /// A bound of |S_uv| over [u0, u1] and the whole range of v (the turn of a circle): how fast the tangents of the
    /// cross sections turn along u. S_uv = a′(v) · X′(u) + b′(v) · Y′(u), −sin v · X′(u) + cos v · Y′(u) on a circle,
    /// X′(u) on a chord, and X′, Y′ over a span [a, b] of the fit are convex combinations of the differences of its
    /// control points times n / (b − a), n the degree of the pieces; the largest length of α · A + β · B over the
    /// unit circle of (α, β) is the largest singular value of (A, B) ([`SectionPoint::largest_radius`]), convex in
    /// (A, B), so its largest value over the differences, times the bound of √(a′² + b′²) over the range of the
    /// profile ([`SectionProfile::reaches`]), bounds it; on a chord |A| times 1. The placement scales lengths by its
    /// factor, which the placed points carry. Spans outside the fit count nothing, as for
    /// [`SurfaceEval::derivative_bounds`].
    ///
    /// # Preconditions
    /// u0 < u1, both finite.
    ///
    /// # Cost
    /// Per span of the fit over [u0, u1] its control points ([`BlendSurface::span_hull`]) placed, and a singular value
    /// per difference.
    pub fn turn_rate_bound(&self, u0: f64, u1: f64) -> f64 {
        assert!(
            u0.is_finite() && u1.is_finite() && compare_exact(u0, u1, "the ends of a range as given") == Ordering::Less,
            "the turn of the tangents of a blend surface is bounded over a range with width, got [{u0}, {u1}]"
        );
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, 0.0), Vec2::new(u1, 0.0)));
        let profile = self.profile();
        let turning = match profile.place_range() {
            Some((lo, hi)) => profile.reaches(Range::new(lo, hi))[1].value(),
            None => 1.0,
        };
        let mut bound: f64 = 0.0;
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            let per_u = PIECE_DEGREE as f64 / (w[1] - w[0]);
            for pair in hull.windows(2) {
                let (_, ax, ay) = self.placed(&pair[0]);
                let (_, bx, by) = self.placed(&pair[1]);
                let difference = SectionPoint {
                    x: bx - ax,
                    y: by - ay,
                    ..SectionPoint::ZERO
                };
                let length = if profile.reads_y() {
                    difference.largest_radius()
                } else {
                    difference.x.length()
                };
                bound = larger_exact(
                    bound,
                    turning * length * per_u,
                    "bounds of the differences, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        bound
    }

    /// Bounds (A, B) of |S_uu| and |S_uuv| over [u0, u1] and the whole turn of v, for the second order of a distance
    /// along the surface: S_uu = M″ + cos v · X″ + sin v · Y″ and S_uuv = −sin v · X″ + cos v · Y″. Over a span [a, b]
    /// of the fit M″, X″ and Y″ are convex combinations of the second differences of its control points times the
    /// factor n · (n − 1) / (b − a)², n the degree of the pieces. The largest length of cos v · A + sin v · B over v,
    /// and so of −sin v · A + cos v · B, is the largest singular value of (A, B) ([`SectionPoint::largest_radius`]),
    /// and the largest length of the sum of C and cos v · A + sin v · B is at most |C| plus it; both are convex in the
    /// differences, so their largest values over the second differences bound them. As for
    /// [`BlendSurface::turn_rate_bound`], the placement scales lengths and spans outside the fit count nothing.
    ///
    /// # Preconditions
    /// u0 < u1, both finite; the cross sections are circles ([`SectionProfile::is_circle`]).
    ///
    /// # Cost
    /// Per span of the fit over [u0, u1] its control points placed, and a singular value per second difference.
    pub fn acceleration_bounds(&self, u0: f64, u1: f64) -> (f64, f64) {
        assert!(
            u0.is_finite() && u1.is_finite() && compare_exact(u0, u1, "the ends of a range as given") == Ordering::Less,
            "the second order of a blend surface is bounded over a range with width, got [{u0}, {u1}]"
        );
        assert!(
            self.profile().is_circle(),
            "the second order is bounded for circles, the cross sections are {:?}",
            self.profile()
        );
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, 0.0), Vec2::new(u1, 0.0)));
        let (mut along, mut turn): (f64, f64) = (0.0, 0.0);
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            let per_u2 = (PIECE_DEGREE * (PIECE_DEGREE - 1)) as f64 / ((w[1] - w[0]) * (w[1] - w[0]));
            for triple in hull.windows(3) {
                let [p0, p1, p2] = [0, 1, 2].map(|i| self.placed(&triple[i]));
                let second = |i: usize| match i {
                    0 => p2.0 - p1.0 * 2.0 + p0.0,
                    1 => p2.1 - p1.1 * 2.0 + p0.1,
                    _ => p2.2 - p1.2 * 2.0 + p0.2,
                };
                let rotating = SectionPoint {
                    x: second(1),
                    y: second(2),
                    ..SectionPoint::ZERO
                }
                .largest_radius();
                turn = larger_exact(
                    turn,
                    rotating * per_u2,
                    "bounds of the second differences, the largest of which bounds all; a tie changes nothing",
                );
                along = larger_exact(
                    along,
                    (second(0).length() + rotating) * per_u2,
                    "bounds of the second differences, the largest of which bounds all; a tie changes nothing",
                );
            }
        }
        (along, turn)
    }

    /// The fitted cross section at u as a circle in the world, the line u = const of the surface: [`SurfaceEval::eval`]
    /// at (u, v) is its point at v.
    ///
    /// # Preconditions
    /// u lies within the data of the fit ([`BlendSurface::data_range`]), as for the evaluation.
    ///
    /// # Cost
    /// One evaluation of the fit.
    pub fn circle(&self, u: f64) -> SectionCircle {
        let c = self.local_circle(u);
        SectionCircle {
            centre: self.placement.apply_point(c.centre),
            x: self.placement.apply_vector(c.x),
            y: self.placement.apply_vector(c.y),
            profile: c.profile,
        }
    }

    /// World position of the fitted section centre and its first three derivatives by u.
    /// At a knot the third derivative belongs to the same span as [`SurfaceEval::derivatives`].
    ///
    /// # Preconditions
    /// The parameter lies within [`Self::data_range`].
    ///
    /// # Cost
    /// One evaluation of the fitted section with derivatives, without allocation.
    pub fn centre_jet(&self, u: f64) -> [Vec3; 4] {
        let [point, first, second, third] = self.shaped(u, 3);
        [
            self.placement.apply_point(point.centre),
            self.placement.apply_vector(first.centre),
            self.placement.apply_vector(second.centre),
            self.placement.apply_vector(third.centre),
        ]
    }

    /// Arc length of the path of the fitted section centre M in space. For circular sections of
    /// constant radius this is the distance travelled by the rolling centre.
    ///
    /// # Parameters
    /// - `start` and `end` bound the interval along the Surface.
    ///
    /// # Returns
    /// The sum of the lengths of its spans, zero on an interval of zero extent.
    ///
    /// # Preconditions
    /// The parameters are finite, ordered and in the domain of the fit.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the quadrature does not reach its target.
    ///
    /// # Cost
    /// One list of the knots and a quadrature of the first derivative over each span.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::BlendSurface;
    /// # fn length_of_path(surface: &BlendSurface) {
    /// let (a, b) = surface.range();
    /// let length = surface.centre_length(a, b).expect("a regular path");
    /// assert!(length >= 0.0);
    /// # }
    /// ```
    pub fn centre_length(&self, start: f64, end: f64) -> Result<f64, SolveError> {
        let spans = self.knots(start, end);
        crate::eval::length_over_spans(
            &spans,
            |u| self.placement.apply_point(self.shape_at(u).centre),
            |u| self.placement.apply_vector(self.shaped(u, 1)[1].centre).length(),
        )
    }

    /// The fitted cross section at u as a circle in the space of the definition, without the placement: what
    /// [`BlendSurface::circle`] places.
    ///
    /// # Cost
    /// One evaluation of the fit.
    fn local_circle(&self, u: f64) -> SectionCircle {
        self.definition.section_line(&self.shape_at(u))
    }

    /// The parameter u of the cross section whose plane holds `p`: the plane of the fitted cross section at u, through
    /// its centre M(u) and spanned by its axes X(u) and Y(u), in which the line u = const of the surface lies. Every
    /// point S(u, v) of the surface gives its own u back, and so does every point of the plane at u off the surface, as
    /// near as the plane at u lies to it. Sought by Newton from `near_u` (clamped into the reach) to
    /// [`CORRECTOR_TARGET`] over the reach: the range of the blend grown by its length on both sides, cut to the data of
    /// an open edge ([`BlendSurface::data_range`]), beyond which the surface has no cross section to ask; for a closed
    /// edge the period about `near_u`. A point far off the band may lie in the planes of several cross sections, in
    /// front of each; the search finds one next to `near_u`.
    ///
    /// The plane is that of the circle (see the module): through the centre of the ball and both contact points, not
    /// across the edge. The centre of the ball at u lies in the plane perpendicular to the edge at u, and the two planes
    /// agree only where the ball moves along the edge (a constant radius along a line between planes, or about the axis
    /// of a rotation, and every radius along a line between two planes); elsewhere the cross section through a point of
    /// the surface lies at another u than the plane of the edge through it: by up to 0.09 along the rim of a hole in a
    /// round, rounded with r = 1.
    ///
    /// The point lies in front of the plane at u by g(u) = (p − M) · n, with n the unit normal of the plane in the
    /// direction in which the cross sections move; g′ = −M′ · n + (p − M) · n′. The plane passes through the point
    /// going forward where g′ < 0: the point lies nearer to the plane than the line about which the planes turn
    /// (M′ · n over |n′| away), the counterpart of the foot of a point on a curve, which lies nearer to it than its
    /// centre of curvature. Beyond that line the plane through the point is the plane at u seen from its back, which
    /// holds the cross section on the other side of the line (the half plane half a turn on about the axis of a ring):
    /// no cross section through the point. Within the linear resolution times |n′| of it the side is not decided. The
    /// search minimizes φ with φ′ = −g, whose minimum is that place ([`Newton::minimize`]), with φ″ = −g′ where the point
    /// lies in front of the line about which the plane at the iterate turns (φ″ > 0), and with M′ · n, the motion of the
    /// plane alone, where it lies beyond that line: the step then still moves the plane towards the point, by the
    /// distance of the point from the plane over its speed, instead of away from it.
    ///
    /// Where the plane at an end of the reach lies within the linear resolution of the point, the point lies on the
    /// cross section there up to the resolution beyond it, which Newton, held at that end, may not reach: where it
    /// fails, that end is the answer (the one nearer to the start where both are).
    ///
    /// # Preconditions
    /// `near_u` is finite.
    ///
    /// # Errors
    /// [`SectionThroughError::Solve`] with [`SolveError::NotConverged`] where Newton does not converge or converges to
    /// a plane that holds the point from its back (a point beyond the line about which the planes turn, e.g. near the
    /// axis of a ring), and with [`SolveError::Beyond`] where Newton ends held on an end of the grown range, beyond
    /// which the cross section lies; [`SectionThroughError::Ends`] with the reason where it ends held on an end of the
    /// data inside the grown range with the point in front of the plane there (beyond it): the cross section, if there
    /// is one, lies beyond the data.
    ///
    /// # Cost
    /// A few evaluations of the first derivatives of the fit; on a failure two more at the ends.
    pub fn section_through(&self, p: Vec3, near_u: f64) -> Result<f64, SectionThroughError> {
        assert!(
            near_u.is_finite(),
            "a cross section is sought from a finite start, got {near_u}"
        );
        let (t0, t1) = self.range();
        let period = t1 - t0;
        let reach = if self.is_closed() {
            Range::new(near_u - period / 2.0, near_u + period / 2.0)
        } else {
            Range::new(t0 - period, t1 + period)
        };
        self.solve_section(p, near_u, reach)
    }

    /// The forward cross section through a point. On a closed run start at the nearest fitted
    /// section in the requested interval, independent of the seam. On an open run start at
    /// the middle of the interval, which may lie on a continuation of the fitted Surface.
    ///
    /// # Parameters
    /// - `p` is the point in space.
    /// - `range` bounds the search in the parameter along the Surface, including both ends.
    ///
    /// # Returns
    /// The parameter of a section whose plane contains the point within the linear resolution.
    ///
    /// # Preconditions
    /// The interval is finite and has positive length.
    ///
    /// # Errors
    /// As for [`Self::section_through`]. The search ends at `range` or the fitted data, whichever
    /// ends first. A disjoint range gives [`SolveError::Beyond`].
    ///
    /// # Cost
    /// A Newton solve with first derivatives of the cross section. On a closed run add
    /// the bounded search of [`Self::nearest`] over the fitted sections.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendSurface, SurfaceEval};
    /// # use pm_numerics::Range;
    /// # fn at_middle(surface: &BlendSurface) {
    /// let (lo, hi) = surface.range();
    /// let interval = Range::new(lo, hi);
    /// let p = surface.eval(interval.middle(), 0.0);
    /// let u = surface.section_through_in(p, interval).expect("a regular section");
    /// assert!((u - interval.middle()).abs() < pm_numerics::LINEAR_RESOLUTION);
    /// # }
    /// ```
    pub fn section_through_in(&self, p: Vec3, range: Range) -> Result<f64, SectionThroughError> {
        assert!(
            range.lo().is_finite() && range.hi().is_finite() && !is_sliver(range.lo(), range.hi()),
            "a section is sought over a finite interval with extent"
        );
        let near = if self.is_closed() {
            let (v0, v1) = self.profile().place_range().unwrap_or((-PI, PI));
            let region = Box2::new(Vec2::new(range.lo(), v0), Vec2::new(range.hi(), v1));
            self.nearest(p, region, LINEAR_RESOLUTION).0.x
        } else {
            range.middle()
        };
        self.solve_section(p, near, range)
    }

    /// Inverts the fitted section planes over the part of `requested` supplied by the data.
    ///
    /// The search runs in the space of the definition, with the resolution and the target of the world as long as they
    /// are there.
    fn solve_section(&self, p: Vec3, near_u: f64, requested: Range) -> Result<f64, SectionThroughError> {
        let q = self.placement.inverse().apply_point(p);
        let resolution = self.length_in_definition(LINEAR_RESOLUTION);
        let (reach, limits) = if self.is_closed() {
            (requested.ends(), [None, None])
        } else {
            let (d0, d1) = self.data_range();
            let reach = requested
                .meet_exact(Range::new(d0, d1))
                .ok_or(SectionThroughError::Solve(SolveError::Beyond))?;
            let ends = self.data.fits.ends;
            let limits = [
                ends[0].filter(|_| compare_parameters(requested.lo(), d0) == Comparison::Less),
                ends[1].filter(|_| compare_parameters(requested.hi(), d1) == Comparison::Greater),
            ];
            (reach.ends(), limits)
        };
        // X × Y points against the motion of the ball on a circle (Y a quarter turn from X towards e × a, see the
        // build), along it on a chord and a conic (X from the left to the right contact point, Y away from the centre
        // of the ball).
        let along_motion = self.profile().along_motion();
        // The plane at u: (g, (q − M) · n′, M′ · n, |n′|).
        let plane = |u: f64| {
            let [s, rate, ..] = self.shaped(u, 1);
            let axis = s.x.cross(s.y) * along_motion;
            let axis_rate = (rate.x.cross(s.y) + s.x.cross(rate.y)) * along_motion;
            let length = axis.length();
            let n = axis
                .normalized()
                .expect("fitted axes are not parallel: a circle has a radius, a chord and a conic a width");
            let n_rate = (axis_rate - n * n.dot(axis_rate)) * (1.0 / length);
            let d = q - s.centre;
            (d.dot(n), d.dot(n_rate), rate.centre.dot(n), n_rate.length())
        };
        let forward = |u: f64| {
            let (_, turned, advance, turn) = plane(u);
            compare_with_tolerance(turned, advance, resolution * turn) == Comparison::Less
        };
        let start = clamp_exact(
            near_u,
            reach.0,
            reach.1,
            "the start of Newton into the range it searches, whose ends are the bounds of the search",
        );
        let solved = Newton::minimize(
            |x: &[f64; 1]| {
                let (g, turned, advance, turn) = plane(x[0]);
                // φ″ = M′ · n − (q − M) · n′ in front of the line of turning, as `forward` decides it, the motion of
                // the plane alone beyond it (see the documentation); the root is the same, only the steps towards it
                // differ.
                let slope = match compare_with_tolerance(turned, advance, resolution * turn) {
                    Comparison::Less => advance - turned,
                    Comparison::Within | Comparison::Greater => advance,
                };
                ([-g], [[slope]])
            },
            [start],
            [reach.0],
            [reach.1],
            self.length_in_definition(CORRECTOR_TARGET),
        );
        let error = match solved {
            Ok([u]) if forward(u) => return Ok(u),
            Ok(_) => SolveError::NotConverged,
            Err(e) => e,
        };
        // Per end of the reach whether the point lies beyond its plane, away from the reach (Greater), on it within
        // the linear resolution (Within), or on the side of the reach (Less).
        let ends = [reach.0, reach.1];
        let sides = [0, 1].map(|k| {
            let (g, ..) = plane(ends[k]);
            classify(if k == 1 { g } else { -g }, resolution)
        });
        if let Some(limit) = (0..2).find_map(|k| limits[k].filter(|_| sides[k] == Comparison::Greater)) {
            return Err(SectionThroughError::Ends(limit));
        }
        (0..2)
            .filter(|&k| sides[k] == Comparison::Within && forward(ends[k]))
            .min_by(|&i, &j| {
                compare_exact(
                    (ends[i] - start).abs(),
                    (ends[j] - start).abs(),
                    "distances in the parameter from the same start to two ends; a tie keeps the lower end",
                )
            })
            .map(|k| ends[k])
            .ok_or(SectionThroughError::Solve(error))
    }

    /// Coefficients of the fitted velocity along the normal of the section plane, in the space of the definition: there
    /// u is a length along the guide, and the velocity a ratio of lengths, which no scale of the placement changes.
    /// Use them with [`SectionProfile::least_motion`] on each retained part of the section.
    /// Returns none where the plane is undefined.
    ///
    /// # Preconditions
    /// The parameter is in [`Self::data_range`]. The two axes describe the section at u
    /// in the frame of the definition, before applying [`Self::placement`].
    ///
    /// # Cost
    /// One evaluation of the fitted first derivatives, without allocation.
    pub fn section_motion(&self, u: f64, x: Vec3, y: Vec3) -> Option<(f64, f64, f64)> {
        // On a circle X × Y points against the advance. On a chord and a conic it points along it.
        let a = (x.cross(y) * self.profile().along_motion()).normalized()?;
        let rate = self.shaped(u, 1)[1];
        Some((rate.centre.dot(a), rate.x.dot(a), rate.y.dot(a)))
    }

    /// The least motion along the edge of the points of the cross section `section` at u between its contact points, per
    /// u: the least component of their derivatives by u along the direction a in which the cross section moves, the
    /// normal of its plane. Where it is not above 0 ([`Self::runs_forward`]) the band folds over itself (a
    /// swallowtail): for a constant radius r that component is |M′| · (1 − r · κ · cos θ), κ the curvature of the path M
    /// of the centre and θ the angle between the radius vector to the point and the principal normal of M, so it
    /// vanishes where the path of the centre is curved more tightly than the radius reaches towards its centre of
    /// curvature. At the contact points it is the check that a contact curve runs backwards; between them a full round
    /// of a curved wall folds at its shoulder while both contact curves still run forward. None where the section spans
    /// no plane.
    ///
    /// Along u the component is A + B · cos v + C · sin v with A = M′ · a, B = X′ · a, C = Y′ · a, the derivatives of
    /// the fit at u, over the arc of v between the exact contact points: its least value in closed form
    /// ([`Wave::range`]).
    ///
    /// A surface whose supports become tangent at both ends ([`BlendRunOuts::touches`]) is asked at its contact
    /// points only: its band closes at both run-outs in the limit of its cross section, so that no blend beside it
    /// takes over and nothing cuts it between its contact curves, and it goes through a fold of its shoulder as the
    /// rolled surface. An end where a contact curve meets the edge ([`RunOutEnd::Meets`]) has a cross section solved as
    /// anywhere else, no limit, and counts as any other end.
    ///
    /// A surface whose supports become tangent at one end only is asked across its band as any other. Where the
    /// chain goes on at its other end into a blend beside it, which cuts the band between its contact curves, a fold of
    /// the shoulder there stays in the face: a round of r = 1.5 that runs on from a round of r = 1 into its run-out
    /// along an arc whose centre path bends more tightly than the radius at the joint (1 − r · κ · cos θ = −0.2 at the
    /// shoulder) folded its face there, an invalid body, where asked at its contact points only.
    ///
    /// # Preconditions
    /// u lies in [`Self::data_range`], and `section` is the exact cross section of this surface there.
    ///
    /// # Cost
    /// The first derivatives of the fit at u.
    fn band_motion(&self, u: f64, section: &CrossSection) -> Option<f64> {
        let profile = self.profile();
        let motion = self.section_motion(u, section.x, section.y)?;
        let (vl, vr) = (section.contacts[0].v, section.contacts[1].v);
        Some(
            if matches!(self.definition.start, BlendStart::RunOuts(r) if r.touches().iter().all(Option::is_some)) {
                smaller_exact(
                    profile.least_motion(motion, vl, vl),
                    profile.least_motion(motion, vr, vr),
                    "the motion at both contact points, the smaller of which decides; a tie changes nothing",
                )
            } else {
                profile.least_motion(motion, vl, vr)
            },
        )
    }

    /// Whether a band whose least motion is `motion` ([`Self::band_motion`]) goes forward. u runs along the spine as a
    /// length, so the motion per u is a ratio of lengths, the sine of an angle: below the angular resolution the band
    /// stands still, which folds as well.
    fn runs_forward(motion: f64) -> bool {
        match classify(motion, ANGULAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }

    /// The first knot of the fit from `from` towards `to`, in either direction along u, at which the band between the
    /// contact points does not move forward everywhere ([`Self::band_motion`]): there it folds. Empty where the band
    /// moves forward at every knot or a knot has no cross section (where the fit ends, which the domain reports).
    ///
    /// A band that moves forward by a small margin is regular but badly conditioned: |S_u| is small, and the parameters
    /// of a point on it move fast along u. A round of r = 18 over the rounds of a cut spindle folds at a knot where
    /// 1 − r · κ · cos θ = −0.022, and beside it, where the factor was about 0.05, the corrector of an intersection on
    /// the band no longer converged; the check fails only the fold, a band that moves forward everywhere passes.
    ///
    /// The exact cross section comes from `section`; this function solves none itself. A knot where `section` gives
    /// an error has no cross section to fold: it is passed over, and where every knot fails, nothing is said to fold.
    ///
    /// # Preconditions
    /// `section` gives the exact cross section of this surface at u, or the error where it has none.
    ///
    /// # Cost
    /// Per knot an exact cross section from `section` and the first derivatives of the fit.
    pub fn band_folds_with(
        &self,
        from: f64,
        to: f64,
        section: impl Fn(f64) -> Result<CrossSection, BlendSurfaceError>,
    ) -> Option<f64> {
        let on_the_way = match compare_exact(from, to, "the ends of a way along u, whose order is its direction") {
            Ordering::Less | Ordering::Equal => self.knots(from, to),
            Ordering::Greater => {
                let mut knots = self.knots(to, from);
                knots.reverse();
                knots
            }
        };
        on_the_way.into_iter().find(|&u| {
            section(u)
                .ok()
                .and_then(|c| self.band_motion(u, &c))
                .is_some_and(|motion| !Self::runs_forward(motion))
        })
    }

    /// Whether the contact point with the support on `side` goes forward nowhere from `from` to `to`: the motion of the
    /// cross section in it ([`Self::section_motion`]) is above 0 at no place ([`Self::runs_forward`]). It is asked at
    /// the knots of the fit and, for the places between them, where the point goes forward most: in the two spans about
    /// every knot at which it goes no less forward than at the knots beside it, narrowed to [`MOST_FORWARD_WIDTH`] of
    /// them ([`Extremum::maximize`]). Over a span the fit is one polynomial. That the point goes forward somewhere
    /// inside a span and less at both its ends than at the knots beside them is not seen.
    ///
    /// The exact cross section comes from `section`. Where it gives an error, nothing is said of that place, and so not
    /// that the point goes forward nowhere.
    ///
    /// # Preconditions
    /// `from` < `to`; `section` as for [`Self::band_folds_with`].
    ///
    /// # Cost
    /// Per knot, and some tens of times per knot of the most motion, an exact cross section from `section` and the first
    /// derivatives of the fit.
    pub fn contact_runs_back_throughout_with(
        &self,
        side: SupportSide,
        from: f64,
        to: f64,
        section: impl Fn(f64) -> Result<CrossSection, BlendSurfaceError>,
    ) -> bool {
        let motion_at = |u: f64| {
            let c = section(u).ok()?;
            let v = c.contacts[side.index()].v;
            Some(self.profile().least_motion(self.section_motion(u, c.x, c.y)?, v, v))
        };
        let knots = self.knots(from, to);
        let Some(motions) = knots.iter().map(|&u| motion_at(u)).collect::<Option<Vec<f64>>>() else {
            return false;
        };
        if motions.iter().any(|&motion| Self::runs_forward(motion)) {
            return false;
        }
        let no_less = |k: usize, beside: usize| {
            compare_exact(
                motions[k],
                motions[beside],
                "the motions at two knots beside each other; where both are the same, the spans about both are asked",
            ) != Ordering::Less
        };
        let last = knots.len() - 1;
        (0..=last).all(|k| {
            let (before, after) = (k.saturating_sub(1), (k + 1).min(last));
            if !no_less(k, before) || !no_less(k, after) {
                return true;
            }
            let mut told = true;
            let (_, most) = Extremum::maximize(
                |u| {
                    motion_at(u).unwrap_or_else(|| {
                        told = false;
                        f64::NEG_INFINITY
                    })
                },
                knots[before],
                knots[after],
                (knots[after] - knots[before]) * MOST_FORWARD_WIDTH,
            );
            told && !Self::runs_forward(most)
        })
    }

    /// The contact curve with a support in the parameter plane of the blend over [u0, u1]: (u, v_side(u)) as a fitted
    /// `Nurbs2` with the parameter u; and the curve on the support, (u, v) of the contact point on it, fitted the same
    /// way; with their deviation, measured in space: a bound of the distance of both from the exact contact points and
    /// from each other, of which the images of the contact points on both surfaces have a part of their own
    /// ([`ContactError::apart`]). The range is a parameter because the continuation of a fit is no longer the contact
    /// curve.
    ///
    /// On a closed edge over one period (u1 − u0 the period within the parameter resolution) both fits are periodic
    /// over [u0, u0 + period], so that the contact curve is closed and runs on around the edge without a seam, as the
    /// curve of a ring edge must: on the blend wound by the period in u, along which the surface repeats itself; on
    /// the support wound as the contact point of the fit of the cross sections is, whose parameters on a periodic
    /// support move by whole periods once around. Otherwise clamped at u0 and u1.
    ///
    /// Where the fit of the cross sections carries the contact points accurately enough, the curves come from the
    /// contact points it carries ([`BlendDefinition::carried_contact`]): on the support the spline of its coordinates
    /// `left` or `right` itself, which the fit of the cross sections fits along with M, X and Y on the same knots, as a
    /// quintic [`crate::NurbsCurve2`] ([`Self::contact_quintic`]); on the blend a quintic per span of that fit through the
    /// place of that point on the fitted circle and its first two derivatives at the ends of the span
    /// ([`Self::contact_place_quintic`]), C2 as well. Both consist of pieces that follow from the fit over their span
    /// alone: over a longer range the curves have the same pieces and more of them. On a support that is a curve, or
    /// where a quintic misses, both are fits through the carried points. Neither solves an exact cross section.
    /// Accurate enough means that the deviation of these curves, that of their pieces or fits plus the largest
    /// [`ContactError::off`] of the chunks over [u0, u1], is at most [`CARRIED_CONTACT_ACCURACY`]; the contact errors
    /// are checked before the fits, the sum after them. Otherwise, or where a fit through the carried points does not
    /// converge, both are fitted through the exact contact points, solved once per place from the fitted contact point
    /// there (`BlendSurface::section_at` of the build), and serving both fits and the deviation on the blend, which all
    /// ask at the same places.
    ///
    /// # Preconditions
    /// `contact` gives the exact contact point of this surface with the support `side` at u, or the error where there
    /// is no cross section.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a cross section is missing or a fit does not converge.
    ///
    /// # Cost
    /// Two quintics from the carried contact points, with an evaluation of the fit of the cross sections and of the
    /// support per place; otherwise two fits and an exact contact point from `contact` per place of either.
    pub fn contact_pcurves_with(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        contact: impl Fn(f64) -> Result<ContactPoint, BlendSurfaceError>,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let carried_error = self.carried_error(side, u0, u1);
        // An error at the accuracy has met it, and the carried contact points are used; above it the exact ones,
        // which meet it as well: the accuracy is the decision.
        let met = |error: f64| {
            compare_exact(
                error,
                CARRIED_CONTACT_ACCURACY,
                "an error against the accuracy it is to meet: an error at it has met it",
            ) != Ordering::Greater
        };
        let (on_blend, on_support, deviation) = if met(carried_error)
            && let Ok((on_blend, on_support, deviation)) = self.carried_contact_pcurves(side, u0, u1, carried_error)
            && met(deviation)
        {
            let deviation = larger_exact(
                deviation,
                self.fit_error(u0, u1),
                "deviations, the largest of which bounds all; a tie changes nothing",
            );
            (on_blend, on_support, deviation)
        } else {
            self.exact_contact_pcurves(side, u0, u1, contact)?
        };
        Ok((on_blend, on_support, deviation + self.images_apart(side, u0, u1)))
    }

    /// The largest distance in the world of the two images of a contact point with the support `side` that the chunks
    /// of the fit over [u0, u1] carry ([`ContactError::apart`]).
    ///
    /// # Cost
    /// A pass over the chunks.
    fn images_apart(&self, side: SupportSide, u0: f64, u1: f64) -> f64 {
        self.length_in_world(largest_exact(
            self.chunks_over(u0, u1)
                .iter()
                .map(|(c, _)| c.contact_error[side.index()].apart),
            0.0,
            "stored errors, the largest of which bounds all; a tie changes nothing",
        ))
    }

    /// The largest distance in the world of the contact points with the support `side` that the chunks of the fit over
    /// [u0, u1] carry from the exact ones ([`ContactError::off`]): the deviation the special case of the contact curves
    /// ([`Self::carried_contact_pcurves`]) starts from.
    ///
    /// One of a group of three with [`Self::carried_contact_pcurves`] and [`Self::exact_contact_pcurves`]:
    /// [`Self::contact_pcurves_with`] takes the special case where this deviation and that of its fits are within
    /// [`CARRIED_CONTACT_ACCURACY`], else the general one. Public so that the cases can be tested against each other;
    /// every other caller asks the build for the contact curves (`contact_pcurves`).
    ///
    /// # Cost
    /// A pass over the chunks.
    pub fn carried_error(&self, side: SupportSide, u0: f64, u1: f64) -> f64 {
        self.length_in_world(largest_exact(
            self.chunks_over(u0, u1)
                .iter()
                .map(|(c, _)| c.contact_error[side.index()].off),
            0.0,
            "stored errors, the largest of which bounds all; a tie changes nothing",
        ))
    }

    /// The contact curves of [`Self::contact_pcurves_with`] from the contact points the fit of the cross sections
    /// carries, which lie off the exact ones by `carried_error`; their deviation from the exact contact points is that
    /// of the fits plus `carried_error`. The quintic on a support ([`Self::contact_quintic`]) is the spline of those
    /// points and adds no deviation of its own. The special case of the group of [`Self::carried_error`]: valid where
    /// its deviation is within [`CARRIED_CONTACT_ACCURACY`]; callers outside the tests take the contact curves.
    ///
    /// # Preconditions
    /// `carried_error` is [`Self::carried_error`] over [u0, u1] for `side`.
    ///
    /// # Errors
    /// As for [`Self::contact_pcurves_with`].
    ///
    /// # Cost
    /// The quintics on the blend and on the support, or two fits where there is none; an evaluation of the fit of the
    /// cross sections and of the support per place.
    pub fn carried_contact_pcurves(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        carried_error: f64,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let carried = |u: f64| self.definition.carried_contact(&self.fitted(u, 0)[0], side.index()).0;
        let on_blend = |u: f64| Ok(Vec2::new(u, carried(u).v));
        let on_blend_deviation = |u: f64, f: Vec2, e: Vec2| self.eval(f.x, f.y).dist(self.eval(u, e.y));
        if let Some(on_support) = self.contact_quintic(side, u0, u1)
            && let Some((on_blend, deviation)) = self.contact_place_quintic(side, u0, u1)
        {
            return Ok((on_blend, on_support, deviation + carried_error));
        }
        let (on_blend, on_support, e1, e2) = self.contact_fits(side, u0, u1, on_blend, on_blend_deviation, |u| {
            Ok(self.definition.on_support_surface(side.index(), carried(u).uv))
        })?;
        Ok((
            on_blend,
            on_support,
            larger_exact(
                e1,
                e2,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ) + carried_error,
        ))
    }

    /// The contact curves of [`Self::contact_pcurves_with`] fitted through the exact contact points from `contact`,
    /// each asked once: its general case, which it takes where the fit of the cross sections does not carry the contact
    /// points accurately enough (the group of [`Self::carried_error`]); callers outside the tests take the contact
    /// curves.
    ///
    /// # Preconditions
    /// As for [`Self::contact_pcurves_with`].
    ///
    /// # Errors
    /// As for [`Self::contact_pcurves_with`].
    ///
    /// # Cost
    /// Two fits, an exact contact point per place of either.
    pub fn exact_contact_pcurves(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        contact: impl Fn(f64) -> Result<ContactPoint, BlendSurfaceError>,
    ) -> Result<(PCurve, PCurve, f64), BlendSurfaceError> {
        let known: RefCell<BTreeMap<i64, Result<ContactPoint, SolveError>>> = RefCell::new(BTreeMap::new());
        let exact = |u: f64| -> Result<ContactPoint, SolveError> {
            let key = total_order_key(u);
            if let Some(&c) = known.borrow().get(&key) {
                return c;
            }
            let c = contact(u).map_err(|_| SolveError::NotConverged);
            known.borrow_mut().insert(key, c);
            c
        };
        let (on_blend, on_support, e1, e2) = self.contact_fits(
            side,
            u0,
            u1,
            |u| exact(u).map(|c| Vec2::new(u, c.v)),
            |u, f: Vec2, _| {
                let c = exact(u).map(|c| c.position).unwrap_or(Vec3::ZERO);
                self.eval(f.x, f.y).dist(c)
            },
            |u| exact(u).map(|c| self.definition.on_support_surface(side.index(), c.uv)),
        )?;
        let deviation = larger_exact(
            larger_exact(
                e1,
                e2,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ),
            self.fit_error(u0, u1),
            "deviations, the largest of which bounds all; a tie changes nothing",
        );
        Ok((on_blend, on_support, deviation))
    }

    /// The curve on the support `side` over [u0, u1] as the fit of the cross sections carries it, without a fit of its
    /// own: its pieces cut to the range and put together ([`Self::quintic_over`]), periodic over a period of a closed
    /// edge. Empty on a support that is a curve, whose parameters are not those of the surface of its face, and where
    /// the pieces make no regular curve (knots too close to each other or a piece that stands still).
    ///
    /// # Cost
    /// The chunks over the range, a conversion to Bézier points per piece and the check of the curve.
    fn contact_quintic(&self, side: SupportSide, u0: f64, u1: f64) -> Option<PCurve> {
        let BlendSupport::Surface(..) = self.definition.support_at(side.index()) else {
            return None;
        };
        let place = |p: SectionPoint| match side {
            SupportSide::Left => p.left,
            SupportSide::Right => p.right,
        };
        let winding = place(self.chunk_at(u0).0.winding);
        self.quintic_over(u0, u1, winding, |chunk, i, _, turns| {
            let knots = chunk.spline.breaks();
            let mut points = [Vec2::ZERO; PIECE_POINTS];
            for (slot, p) in points.iter_mut().zip(chunk.spline.segment(i).hull()) {
                *slot = place(p) + winding * turns;
            }
            Some(vec![(knots[i], knots[i + 1], points)])
        })
        .map(|curve| PCurve::Nurbs2(Arc::new(curve)))
    }

    /// The contact curve with the support `side` in the parameter plane of the blend over [u0, u1], (u, v(u)) with
    /// the place v of the carried contact point on the fitted circle, as a C2 quintic without a fit: the pieces of
    /// every span of the fit of the cross sections ([`Self::contact_place_pieces`]) cut to the range and put together
    /// ([`Self::quintic_over`]), periodic over a period of a closed edge, along which u winds by the period. With the
    /// largest deviation of a piece from the carried contact point, in space. Empty on a support that is a curve and
    /// where a piece misses the place however often its span is halved.
    ///
    /// # Cost
    /// Per piece two evaluations of the fit of the cross sections with the second derivatives of the support, and
    /// [`FIT_SAMPLES_PER_SPAN`] places measured.
    fn contact_place_quintic(&self, side: SupportSide, u0: f64, u1: f64) -> Option<(PCurve, f64)> {
        let worst = Cell::new(0.0);
        let period = self.definition.t1 - self.definition.t0;
        let curve = self.quintic_over(u0, u1, Vec2::new(period, 0.0), |chunk, i, shift, _| {
            let (pieces, deviation) = self.contact_place_pieces(chunk, i, shift, side)?;
            worst.set(larger_exact(
                worst.get(),
                deviation,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ));
            Some(pieces)
        })?;
        Some((PCurve::Nurbs2(Arc::new(curve)), worst.get()))
    }

    /// A C2 quintic curve over [u0, u1] along the blend, in a parameter plane or in space, put together from pieces
    /// that follow from the fit of the cross sections span by span ([`Nurbs::from_c2_quintics`]): `pieces_of` gives the
    /// pieces over the span i of a chunk, ascending, each with its range in the parameter of the chunk and its Bézier
    /// points, for the chunk moved by `shift` in u, which on a closed edge is that many periods (`turns`). Each piece
    /// is cut to the range; over a period of a closed edge the curve is periodic, wound by `winding` per period.
    /// Ending with its data otherwise. Empty where `pieces_of` is, and where the pieces make no regular curve (knots
    /// too close to each other or a piece that stands still).
    ///
    /// # Preconditions
    /// The pieces join C2, across the spans and the chunks as well.
    ///
    /// # Cost
    /// The chunks over the range, `pieces_of` per span, a cut per piece at an end of the range and the check of the
    /// curve.
    fn quintic_over<P: FitPoint>(
        &self,
        u0: f64,
        u1: f64,
        winding: P,
        pieces_of: impl Fn(&SectionFit, usize, f64, f64) -> Option<Vec<QuinticPiece<P>>>,
    ) -> Option<Nurbs<P>> {
        let period = self.definition.t1 - self.definition.t0;
        let closed = self.is_closed() && same_parameter(u1 - u0, period);
        let end = if closed { u0 + period } else { u1 };
        let mut breaks = vec![u0];
        let mut pieces = Vec::new();
        for (chunk, shift) in self.chunks_over(u0, end) {
            let (lo, hi) = Range::new(u0 - shift, end - shift).inner_ends(Range::new(chunk.lo, chunk.hi));
            if compare_exact(hi, lo, "ends of ranges of the same parameter, intersected") != Ordering::Greater {
                continue;
            }
            let turns = if self.is_closed() {
                periods_between(0.0, shift, period)
            } else {
                0.0
            };
            for i in chunk.spline.pieces_over(lo, hi) {
                for (start, stop, points) in pieces_of(chunk, i, shift, turns)? {
                    let a = larger_exact(
                        start,
                        lo,
                        "a break against the range, of the same parameter; a tie is that end",
                    );
                    let b = smaller_exact(
                        stop,
                        hi,
                        "a break against the range, of the same parameter; a tie is that end",
                    );
                    // A piece beside the range is none, and neither is a sliver: the next one begins at its end, and
                    // a knot beside it would be refused.
                    if compare_exact(b, a, "the ends of a piece cut to the range, of the same parameter")
                        != Ordering::Greater
                        || is_sliver(a, b)
                    {
                        continue;
                    }
                    let mut cut = [P::ZERO; PIECE_POINTS];
                    let whole = Segment::polynomial(start, stop, &points);
                    for (slot, p) in cut.iter_mut().zip(whole.subdivided(a, b).hull()) {
                        *slot = p;
                    }
                    pieces.push(cut);
                    breaks.push(b + shift);
                }
            }
        }
        // The curve ends at the end of the range and not at a rounding of the shifted end of its last chunk.
        *breaks.last_mut()? = end;
        if pieces.is_empty() || (closed && pieces.len() < 2) {
            return None;
        }
        let curve = Nurbs::from_c2_quintics(&breaks, &pieces, closed.then_some(winding)).ok()?;
        Some(if closed { curve } else { ending_with_its_data(curve) })
    }

    /// The place v of the contact point with the support `side` on the fitted circle of a cross section, with the first
    /// and second derivative of v along the edge: what the contact curve on the blend, (u, v(u)), has at that cross
    /// section ([`Join`]). `d` is the fitted point of the cross section with its derivatives by u; the contact point is
    /// the one it carries ([`BlendDefinition::carried_contact`]), the point p of the support at the parameters the fit
    /// has for it. On a circle v = atan2(n, c) with n = (p − M) · Y and c = (p − M) · X, so that v′ = (n′ c − n c′) /
    /// (n² + c²), and v″ is the derivative of that; on a chord v = (p − M) · X / X²; on a conic the place of
    /// [`SectionCircle::nearest_place`] of the coordinates (ξ, η) of p − M in the axes. All by the rules of
    /// differentiation on jets. Empty for a support that is a curve, for a contact point on the axis of the circle,
    /// which has no place, and for axes without a plane.
    ///
    /// # Preconditions
    /// `d` holds the derivatives up to the second order.
    ///
    /// # Cost
    /// The second derivatives of the support at one point and O(1) arithmetic.
    fn carried_place(&self, d: &[SectionPoint; MAX_DERIVATIVE_ORDER + 1], side: SupportSide) -> Option<Join<f64>> {
        let BlendSupport::Surface(support, _) = self.definition.support_at(side.index()) else {
            return None;
        };
        let place = |p: &SectionPoint| match side {
            SupportSide::Left => p.left,
            SupportSide::Right => p.right,
        };
        let mut on = PCurveDerivatives::new(CONTACT_JOIN_ORDER);
        for (k, p) in d.iter().enumerate().take(CONTACT_JOIN_ORDER + 1) {
            on.set(k, place(p));
        }
        let at = place(&d[0]);
        let p = support.derivatives(at.x, at.y, CONTACT_JOIN_ORDER).along_curve(&on);
        let jet = |of: fn(&SectionPoint) -> Vec3| Jet3::<f64, 3>::of([of(&d[0]), of(&d[1]), of(&d[2])]);
        let from_centre = Jet3::<f64, 3>::of([p.at(0), p.at(1), p.at(2)]).minus(jet(|p| p.centre));
        let x = jet(|p| p.x);
        let exists = |squared: f64| {
            compare_exact(
                squared,
                0.0,
                "a sum of squares against zero, which it is only for the point on the axis or a chord without length",
            ) == Ordering::Greater
        };
        match self.profile() {
            SectionProfile::Chord => {
                let length = x.dot(x);
                return exists(length.value()).then(|| from_centre.dot(x).over(length).derivatives());
            }
            SectionProfile::Conic { weight, .. } => {
                let y = jet(|p| p.y);
                let (xx, xy, yy) = (x.dot(x), x.dot(y), y.dot(y));
                let (dx, dy) = (from_centre.dot(x), from_centre.dot(y));
                let determinant = xx.times(yy).minus(xy.times(xy));
                if !exists(determinant.value()) {
                    return None;
                }
                let xi = dx.times(yy).minus(dy.times(xy)).over(determinant);
                let eta = dy.times(xx).minus(dx.times(xy)).over(determinant);
                return Some(profile::conic_place(weight, xi, eta).derivatives());
            }
            SectionProfile::Circle => {}
        }
        let [n0, n1, n2] = from_centre.dot(jet(|p| p.y)).derivatives();
        let [c0, c1, c2] = from_centre.dot(x).derivatives();
        if !exists(n0 * n0 + c0 * c0) {
            return None;
        }
        let (n, c) = (Jet::<f64, 2>::new([n0, n1]), Jet::<f64, 2>::new([c0, c1]));
        let (rate_n, rate_c) = (Jet::<f64, 2>::new([n1, n2]), Jet::<f64, 2>::new([c1, c2]));
        let [v1, v2] = rate_n
            .times(c)
            .minus(n.times(rate_c))
            .over(n.times(n).plus(c.times(c)))
            .derivatives();
        Some([atan2(n0, c0), v1, v2])
    }

    /// The pieces of the contact curve on the blend with the support `side` over the span i of the fit `chunk`,
    /// which lies moved by `shift` in u: (u, v(u)) as quintics through the place v of the carried contact point and
    /// its first two derivatives at their ends ([`Self::carried_place`], [`hermite_points`]), ascending, each with
    /// its range in the parameter of the chunk; with the largest deviation measured. A piece is measured at
    /// [`FIT_SAMPLES_PER_SPAN`] places inside it against the carried contact point there, in space, and where it
    /// misses by more than [`FIT_ACCURACY`] its range is halved, at most [`CONTACT_PIECE_HALVINGS`] times. The pieces
    /// follow from the fit over the span alone, whatever range a curve is asked over, and neighbours join C2: they
    /// share the place and its derivatives at their common end. Empty where a place has none
    /// ([`Self::carried_place`]) or a piece still misses after the last halving.
    ///
    /// # Preconditions
    /// i is a piece of the fit of `chunk`.
    ///
    /// # Cost
    /// Per piece two places with their derivatives and [`FIT_SAMPLES_PER_SPAN`] places measured, each an evaluation of
    /// the fit and of the support; an allocation for the pieces.
    fn contact_place_pieces(
        &self,
        chunk: &SectionFit,
        i: usize,
        shift: f64,
        side: SupportSide,
    ) -> Option<(Vec<QuinticPiece<Vec2>>, f64)> {
        let knots = chunk.spline.breaks();
        let join = |at: f64| -> Option<Join<Vec2>> {
            let [v, rate, second] = self.carried_place(&chunk.spline.derivatives_at(at, CONTACT_JOIN_ORDER), side)?;
            Some([Vec2::new(at + shift, v), Vec2::new(1.0, rate), Vec2::new(0.0, second)])
        };
        let mut pieces = Vec::new();
        let mut worst = 0.0;
        // The ranges still to do, the first on top, each with what the curve has at its ends and the halvings left.
        let mut open = vec![(
            knots[i],
            join(knots[i])?,
            knots[i + 1],
            join(knots[i + 1])?,
            CONTACT_PIECE_HALVINGS,
        )];
        while let Some((a, at_a, b, at_b, halvings)) = open.pop() {
            let points = hermite_points(b - a, at_a, at_b);
            let deviation = largest_exact(
                (1..=FIT_SAMPLES_PER_SPAN).map(|k| {
                    let s = k as f64 / (FIT_SAMPLES_PER_SPAN + 1) as f64;
                    let at = a + (b - a) * s;
                    let (on_piece, _) = bernstein_value_and_slope(&points, s);
                    let carried = self.definition.carried_contact(&chunk.spline.eval(at), side.index()).0;
                    self.eval(at + shift, on_piece.y).dist(self.eval(at + shift, carried.v))
                }),
                0.0,
                "deviations, the largest of which bounds all; a tie changes nothing",
            );
            match compare_exact(
                deviation,
                FIT_ACCURACY,
                "a deviation against the accuracy it is to meet: a deviation at it has met it",
            ) {
                Ordering::Less | Ordering::Equal => {
                    pieces.push((a, b, points));
                    worst = larger_exact(
                        worst,
                        deviation,
                        "deviations, the largest of which bounds all; a tie changes nothing",
                    );
                }
                Ordering::Greater => {
                    let middle = (a + b) / 2.0;
                    if halvings == 0 || is_sliver(a, middle) {
                        return None;
                    }
                    let at_middle = join(middle)?;
                    open.push((middle, at_middle, b, at_b, halvings - 1));
                    open.push((a, at_a, middle, at_middle, halvings - 1));
                }
            }
        }
        Some((pieces, worst))
    }

    /// The fit of the contact curve with the support `side` on the blend over [u0, u1] through `on_blend`, with the
    /// deviation `on_blend_deviation` (see [`Self::contact_pcurves_with`]): periodic over a period of a closed edge,
    /// clamped otherwise.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at u0 where the fit does not converge or a point fails.
    ///
    /// # Cost
    /// One fit.
    fn blend_contact_fit(
        &self,
        u0: f64,
        u1: f64,
        on_blend: impl Fn(f64) -> Result<Vec2, SolveError>,
        on_blend_deviation: impl Fn(f64, Vec2, Vec2) -> f64,
    ) -> Result<(PCurve, f64), BlendSurfaceError> {
        let failed = |error| BlendSurfaceError::contact_fit((u0, u1), error);
        let period = self.definition.t1 - self.definition.t0;
        if self.is_closed() && same_parameter(u1 - u0, period) {
            let (curve, error) = Nurbs::fit_closed(
                self.knots(u0, u0 + period),
                Vec2::new(period, 0.0),
                on_blend,
                on_blend_deviation,
            )
            .map_err(failed)?;
            return Ok((PCurve::Nurbs2(Arc::new(curve)), error));
        }
        let (curve, error) = Nurbs::fit(self.knots(u0, u1), on_blend, on_blend_deviation).map_err(failed)?;
        Ok((PCurve::Nurbs2(Arc::new(ending_with_its_data(curve))), error))
    }

    /// The fits of the contact curve with the support `side` over [u0, u1] (see [`Self::contact_pcurves_with`]): on the
    /// blend through `on_blend` with the deviation `on_blend_deviation`, on the support through `on_support` with the
    /// distance in space on the support as deviation; periodic over a period of a closed edge, clamped otherwise. With
    /// the largest deviation of each.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at u0 where a fit does not converge or a point fails.
    ///
    /// # Cost
    /// Two fits.
    fn contact_fits(
        &self,
        side: SupportSide,
        u0: f64,
        u1: f64,
        on_blend: impl Fn(f64) -> Result<Vec2, SolveError>,
        on_blend_deviation: impl Fn(f64, Vec2, Vec2) -> f64,
        on_support: impl Fn(f64) -> Result<Vec2, SolveError>,
    ) -> Result<(PCurve, PCurve, f64, f64), BlendSurfaceError> {
        let failed = |error| BlendSurfaceError::contact_fit((u0, u1), error);
        let support = self.support_surface(side.index());
        let period = self.definition.t1 - self.definition.t0;
        let (blend_curve, e1) = self.blend_contact_fit(u0, u1, on_blend, on_blend_deviation)?;
        let (support_curve, e2) = if self.is_closed() && same_parameter(u1 - u0, period) {
            let winding = self.chunk_at(u0).0.winding;
            let winding_of_support = match side {
                SupportSide::Left => winding.left,
                SupportSide::Right => winding.right,
            };
            // On a curve the parameters are not those of the surface of its face.
            let on_support_winding = match self.definition.support_at(side.index()) {
                BlendSupport::Surface(..) => winding_of_support,
                BlendSupport::Curve(c) => c.on_surface(winding_of_support.x) - c.on_surface(0.0),
            };
            support
                .fit_pcurve(self.knots(u0, u0 + period), Some(on_support_winding), on_support)
                .map_err(failed)?
        } else {
            let (curve, error) = support
                .fit_pcurve(self.knots(u0, u1), None, on_support)
                .map_err(failed)?;
            let PCurve::Nurbs2(curve) = curve else {
                unreachable!("a fit in a parameter plane is a NURBS curve");
            };
            let curve = ending_with_its_data(Arc::unwrap_or_clone(curve));
            (PCurve::Nurbs2(Arc::new(curve)), error)
        };
        // The support is that of the definition, and so is the distance on it.
        Ok((blend_curve, support_curve, e1, self.length_in_world(e2)))
    }

    /// The knots of the fit within [u0, u1], with u0 and u1: the start breaks of fits along the blend and the spans
    /// of the surface in u.
    ///
    /// # Cost
    /// A pass over the chunks of the fit over [u0, u1].
    pub fn knots(&self, u0: f64, u1: f64) -> Vec<f64> {
        self.boundaries(u0, u1, |spline, lo, hi| spline.spans(lo, hi))
    }

    /// The breaks of the pieces of the fit within [u0, u1], with u0 and u1: the start breaks of fits along the blend
    /// and the joins of the pieces of each, across which a derivative of the order [`C2_JOINT_ORDER`] may jump; the
    /// spans ([`BlendSurface::knots`]) divide a piece further into parts of one polynomial. The joint lines the surface
    /// names ([`SurfaceEval::singularities`]) are at every knot, for they bound the patches of its search.
    ///
    /// # Cost
    /// A pass over the chunks of the fit over [u0, u1].
    pub fn breaks(&self, u0: f64, u1: f64) -> Vec<f64> {
        self.boundaries(u0, u1, |spline, lo, hi| {
            let over = spline.pieces_over(lo, hi);
            let breaks = spline.breaks();
            let mut out = vec![lo, hi];
            out.extend(breaks[*over.start()..=*over.end() + 1].iter().copied());
            out
        })
    }

    /// The boundaries `of` gives per chunk of the fit within [u0, u1] (over the part of the range in the chunk, in its
    /// own parameter), moved into the parameter of the blend, with u0 and u1, ascending and each once.
    fn boundaries(&self, u0: f64, u1: f64, of: impl Fn(&Pieces<SectionPoint>, f64, f64) -> Vec<f64>) -> Vec<f64> {
        let mut out = vec![u0, u1];
        for (chunk, shift) in self.chunks_over(u0, u1) {
            // Ranges of the same parameter, intersected exactly: a range of one point has no spans.
            let (lo, hi) = Range::new(u0 - shift, u1 - shift).inner_ends(Range::new(chunk.lo, chunk.hi));
            if compare_exact(hi, lo, "ends of ranges of the same parameter, intersected") == Ordering::Greater {
                out.extend(of(&chunk.spline, lo, hi).into_iter().map(|k| k + shift));
            }
        }
        out.retain(|&k| {
            compare_exact(
                u0,
                k,
                "knots against the ends of the range they were found in, of the same parameter",
            ) != Ordering::Greater
                && compare_exact(
                    k,
                    u1,
                    "knots against the ends of the range they were found in, of the same parameter",
                ) != Ordering::Greater
        });
        out.sort_by(|a, b| compare_exact(*a, *b, "knots, sorted exactly: a tolerance would not be transitive"));
        out.dedup();
        out
    }

    /// The largest error of the fit over [u0, u1], in the world.
    fn fit_error(&self, u0: f64, u1: f64) -> f64 {
        self.length_in_world(largest_exact(
            self.chunks_over(u0, u1).iter().map(|(c, _)| c.error),
            0.0,
            "stored errors, the largest of which bounds all; a tie changes nothing",
        ))
    }

    /// The number of longitudinal intervals proving the signed clearance
    /// `minimum` of the whole fitted image from `support` in direction `side`.
    /// A positive level on every rational piece proves the bound, including
    /// between stations. An inconclusive coefficient gives no evidence that
    /// a point is on the other side.
    ///
    /// # Parameters
    /// - `region` specifies an interval along the guide and one across the section.
    /// - `support` defines the signed distance level.
    /// - `side` chooses the positive direction of the measurement.
    /// - `minimum` is the required signed clearance in length units.
    ///
    /// # Returns
    /// The number of verified longitudinal intervals covering the requested rectangle.
    ///
    /// # Preconditions
    /// The rectangle is finite, nonempty and in the domain of the Surface.
    /// The minimum is finite, in model units.
    ///
    /// # Errors
    /// The original longitudinal span on which refinement stopped at
    /// parameter resolution or at the fit budget. The whole request where
    /// no such span is available. The returned rectangle needs a different
    /// bound before either sign can be asserted.
    ///
    /// # Cost
    /// On circles first bound the largest singular value of the two axes
    /// and one level along the centre per longitudinal span. One cut of
    /// each span and one level on a quintic by quadratic net per remaining
    /// span and transverse piece, up to the first unproved level. The level is bounded row by row across the section.
    /// One list of chunks, one of profile pieces and a stack of pending cuts.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{BlendBuild, BlendDefinition, BlendSection, BlendStart, BlendSupport, ContactError, Curve};
    /// # use pm_geometry::{Frame, Law, Line, NormalSide, Pieces, Plane, SectionFit, SectionPoint, Surface};
    /// # use pm_numerics::{Box2, Vec2, Vec3};
    /// # use std::sync::Arc;
    /// # let wall = |n| {
    /// #     let frame = Frame::new(Vec3::ZERO, n, Vec3::Z).expect("perpendicular axes");
    /// #     BlendSupport::Surface(Surface::Plane(Plane::new(frame)), NormalSide::Positive)
    /// # };
    /// # let definition = BlendDefinition::new(
    /// #     wall(Vec3::X), wall(Vec3::Y), Arc::new(BlendSection::circular(Law::Constant(1.0))),
    /// #     Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), (0.0, 1.0), BlendStart::Edge([Vec2::ZERO; 2]),
    /// # ).expect("unit round between two planes");
    /// # let centre = Vec3::X + Vec3::Y;
    /// # let x = -centre.normalized().expect("nonzero");
    /// # let start = SectionPoint { centre, x, y: x.cross(Vec3::Z), left: -Vec2::Y, right: Vec2::Y };
    /// # let zero = start * 0.0;
    /// # let velocity = SectionPoint { centre: Vec3::Z, left: Vec2::X, right: Vec2::X, ..zero };
    /// # let fit = Pieces::from_power(vec![0.0, 1.0], vec![[start, velocity, zero, zero, zero, zero]]);
    /// # let core = SectionFit::new(0.0, 1.0, fit, zero, 0.0, [ContactError::on_support(0.0); 2], None);
    /// # let band = BlendBuild::new(definition, None).expect("constant size").finished(core);
    /// let frame = Frame::new(Vec3::Z * -2.0, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let floor = Surface::Plane(Plane::new(frame));
    /// let support = floor.implicit().expect("signed distance to a plane");
    /// let region = Box2::new(Vec2::new(0.0, -0.5), Vec2::new(1.0, 0.5));
    /// // A section moving from z = 0 to z = 1 stays at least one unit above z = −2.
    /// let spans = band.clearance_spans(region, support, NormalSide::Positive, 1.0).expect("above the floor");
    /// assert!(spans > 0);
    /// let us = pm_numerics::Range::new(0.0, 1.0);
    /// assert!(band.centre_clearance(us, support, NormalSide::Positive, 1.5).is_ok());
    /// ```
    pub fn clearance_spans(
        &self,
        region: Box2,
        support: Implicit<'_>,
        side: crate::NormalSide,
        minimum: f64,
    ) -> Result<usize, Box2> {
        assert!(
            region.is_finite() && !region.is_empty() && minimum.is_finite(),
            "a clearance needs a finite rectangle and minimum"
        );
        let across = self.profile().pieces_of::<Range>(region.min.y, region.max.y);
        if across.is_empty()
            || across.iter().any(|p| {
                p.weights.iter().any(|w| {
                    compare_exact(
                        w.lo(),
                        0.0,
                        "a lower bound on the denominator must be strictly positive",
                    ) != Ordering::Greater
                })
            })
        {
            return Err(region);
        }
        let sign = side.sign();
        let mut buffer = [Range::point(0.0); LEVEL_PATCH_POINTS];
        let scale = matches!(self.profile(), SectionProfile::Circle).then(|| self.stretch());
        // Signed distance is 1-Lipschitz. On a circle it suffices to
        // prove the clearance of the centre plus the largest radius.
        // If that fails the full net still covers the requested arc.
        let encloses = |rows: &[[Range; SHAPE_COORDINATES]], whole: Option<&PieceRanges>| {
            let Some(scale) = scale else {
                return false;
            };
            let radius = whole.map_or_else(|| SectionShape::radius_over(rows), |piece| piece.radius()) * scale;
            let offset = Range::point(minimum).plus(Range::point(radius.value())).hi() * sign;
            self.centre_level(rows, support, sign, offset)
        };
        let mut holds = |piece: &SectionPiece<Range>, rows: &[[Range; SHAPE_COORDINATES]]| {
            let at = |i: usize| {
                let control = rows[i / ARC_POINTS];
                let j = i % ARC_POINTS;
                let x = piece.xs[j].over(piece.weights[j]);
                let y = piece.ys[j].over(piece.weights[j]);
                self.placement.apply_point_over(std::array::from_fn(|k| {
                    control[k].plus(control[k + 3].times(x)).plus(control[k + 6].times(y))
                }))
            };
            let n = support.level_over_net(
                (PIECE_DEGREE, ARC_DEGREE),
                at,
                |i| piece.weights[i % ARC_POINTS],
                minimum * sign,
                &mut buffer,
            );
            n.is_some_and(|(count, cols)| {
                // In u the value is a convex combination of the rows.
                // Each row is a univariate polynomial in v. Its upper
                // coefficients enclose it from above at every parameter.
                let mut upper = [0.0; pm_numerics::BERNSTEIN_BOUND_CAPACITY];
                buffer[..count].chunks_exact(cols).all(|row| {
                    for (slot, c) in upper.iter_mut().zip(row) {
                        *slot = c.scaled(-sign).hi();
                    }
                    upper[..cols].iter().all(|c| c.is_finite())
                        && matches!(
                            pm_numerics::bernstein_within(&upper[..cols], 0.0),
                            pm_numerics::BernsteinBound::Within
                        )
                })
            })
        };
        self.covered_spans(region, |rows, whole| {
            encloses(rows, whole) || across.iter().all(|profile| holds(profile, rows))
        })
    }

    /// Proves a minimum signed clearance of the fitted centres from a Surface on `side`.
    /// For a roll of radius r, a lower bound of r keeps every ball on that side.
    /// Returns the number of accepted intervals.
    ///
    /// # Preconditions
    /// The profile is circular. The interval lies in the fit. All limits are finite.
    ///
    /// # Errors
    /// Returns the first unresolved part of the interval when the bound fails,
    /// subdivision runs out of resolution or the fitting budget is exhausted.
    ///
    /// # Cost
    /// One level bound per visited interval and a stack of pending intervals,
    /// bounded by [`crate::FIT_MAX_SPANS`].
    pub fn centre_clearance(
        &self,
        interval: Range,
        support: Implicit<'_>,
        side: crate::NormalSide,
        minimum: f64,
    ) -> Result<usize, Range> {
        let region = Box2::new(Vec2::new(interval.lo(), 0.0), Vec2::new(interval.hi(), 0.0));
        assert!(
            self.profile().is_circle() && region.is_finite() && minimum.is_finite(),
            "a centre clearance needs a circular profile, finite interval and finite minimum"
        );
        let sign = side.sign();
        self.covered_spans(region, |rows, _| self.centre_level(rows, support, sign, minimum * sign))
            .map_err(|part| Range::new(part.min.x, part.max.x))
    }

    /// Test the signed level at the whole Bernstein net of the section centres, a polynomial in u alone
    /// ([`Implicit::level_along_net`]).
    fn centre_level(&self, rows: &[[Range; SHAPE_COORDINATES]], support: Implicit<'_>, sign: f64, offset: f64) -> bool {
        let mut level = [Range::point(0.0); LEVEL_POINTS];
        let at = |i: usize| self.placement.apply_point_over(std::array::from_fn(|j| rows[i][j]));
        offset.is_finite()
            && support
                .level_along_net(PIECE_POINTS, at, |_| Range::point(1.0), offset, &mut level)
                .is_some_and(|len| {
                    level[..len].iter().all(|c| {
                        compare_exact(
                            c.scaled(sign).lo(),
                            0.0,
                            "lower bound on the centre level over the complete span",
                        ) != std::cmp::Ordering::Less
                    })
                })
    }

    /// Subdivide only the longitudinal intervals for which the enclosing net
    /// has yet to establish the required bound. `covers` takes the rows of
    /// the net over an interval and, where the interval is a whole piece of
    /// the fit, that piece with what is kept of it.
    fn covered_spans(
        &self,
        region: Box2,
        mut covers: impl FnMut(&[[Range; SHAPE_COORDINATES]], Option<&PieceRanges>) -> bool,
    ) -> Result<usize, Box2> {
        let us = Range::new(region.min.x, region.max.x);
        let mut spans = 0;
        let mut pending = Vec::new();
        for (fit, shift) in self.chunks_over(region.min.x, region.max.x) {
            let Some(u) = us.minus(Range::point(shift)).meet_exact(Range::new(fit.lo, fit.hi)) else {
                continue;
            };
            for i in fit.shape.pieces_over(u.lo(), u.hi()) {
                let piece = fit.ranges_of_piece(i);
                let original = u.meet_exact(Range::new(piece.range.0, piece.range.1)).ok_or(region)?;
                let unresolved = || {
                    let span = original.plus(Range::point(shift));
                    let section = Box2::new(Vec2::new(span.lo(), region.min.y), Vec2::new(span.hi(), region.max.y));
                    let part = region.intersection(&section);
                    if part.is_empty() { region } else { part }
                };
                pending.push(original);
                while let Some(cut) = pending.pop() {
                    if spans + pending.len() >= crate::FIT_MAX_SPANS {
                        return Err(unresolved());
                    }
                    let mut proven = false;
                    let whole = equal_exact(&cut.ends(), &piece.range, "a cut of a piece against the whole piece");
                    derivative_coefficient_ranges::<SHAPE_COORDINATES, 1>(
                        &piece.points,
                        piece.range,
                        cut.ends(),
                        |_, rows| {
                            proven = covers(rows, whole.then_some(piece));
                        },
                    );
                    if proven {
                        spans += 1;
                    } else {
                        let m = cut.resolved_middle().ok_or_else(unresolved)?;
                        pending.extend([Range::new(m, cut.hi()), Range::new(cut.lo(), m)]);
                    }
                }
            }
        }
        (spans > 0).then_some(spans).ok_or(region)
    }

    /// The patches in Bernstein form of the surface over `region`: per span of the fit in u and piece of the profile
    /// in v ([`SectionProfile::pieces`]), a rational patch of degree (5, 2) whose control net bounds it (a circular arc
    /// of angle θ ≤ π/2 is the rational quadratic with the weights 1, cos(θ/2), 1; a piece of a conic within its reach
    /// has positive weights). A region without width in u (a cross curve) has the patches of its cross section, of no
    /// width in u. Visited in order, u outer.
    ///
    /// Each patch is visited with the control points of the fit over its span in u ([`BlendSurface::span_hull`]), from
    /// which it is built.
    fn patches(&self, region: Box2, mut visit: impl FnMut(&Patch, &[SectionPoint])) {
        let (us, _) = self.spans(region);
        let pieces = self.pieces_within(region);
        for w in us.windows(2) {
            let Some(hull) = self.span_hull(w[0], w[1]) else {
                continue;
            };
            for piece in &pieces {
                visit(&self.patch(w[0], w[1], piece, &hull), &hull);
            }
        }
    }

    /// The control points of the patches over `region` as [`Patch::hull`] gives them, projected and in the order of
    /// [`BlendSurface::patches`], each span and piece without a [`Patch`].
    ///
    /// # Cost
    /// 18 points per span and piece, one allocation per question for the pieces.
    fn control_points(&self, region: Box2, mut visit: impl FnMut(Vec3)) {
        let (us, _) = self.spans(region);
        let pieces = self.pieces_within(region);
        for w in us.windows(2) {
            if let Some(hull) = self.span_hull(w[0], w[1]) {
                let sections = hull.map(|p| self.placed(&p));
                for piece in &pieces {
                    piece_control_points(&sections, piece, &mut visit);
                }
            }
        }
    }

    /// The line of constant v = `v` over [u0, u1] as quintic pieces, one per span of the fit in u: each with its range
    /// [a, b] of u and its Bézier points in the world. S(u, v) = M(u) + a(v) · X(u) + b(v) · Y(u) has constant factors
    /// at a fixed v, so its Bézier points over a span are M + a(v) · X + b(v) · Y of the control points of the fit,
    /// placed: the line exactly as the surface evaluates it. Spans outside the fit have none.
    ///
    /// # Preconditions
    /// u0 < u1, both finite; `v` is finite, within the range of the profile.
    ///
    /// # Cost
    /// Per span the control points of the fit over it ([`BlendSurface::span_hull`]), a point of the profile; one
    /// allocation.
    pub fn line_pieces(&self, v: f64, u0: f64, u1: f64) -> Vec<(f64, f64, [Vec3; PIECE_POINTS])> {
        assert!(
            u0.is_finite() && u1.is_finite() && v.is_finite(),
            "the pieces of a line of a blend surface are asked over a finite range, got [{u0}, {u1}] at {v}"
        );
        let (a, b) = self.profile().point(v);
        let point = |p: &SectionPoint| p.centre + p.x * a + p.y * b;
        let (us, _) = self.spans(Box2::new(Vec2::new(u0, v), Vec2::new(u1, v)));
        us.windows(2)
            .filter_map(|w| {
                let hull = self.span_hull(w[0], w[1])?;
                Some((w[0], w[1], hull.map(|p| self.placement.apply_point(point(&p)))))
            })
            .collect()
    }

    /// The cross section at u = `u` over [v0, v1] as rational pieces of degree two ([`SectionCircle::pieces`]) in the
    /// world, from the fitted cross section at u ([`BlendSurface::circle`]): the line of constant u exactly as the
    /// surface evaluates it.
    ///
    /// # Preconditions
    /// v0 < v1, both finite; u is finite.
    ///
    /// # Cost
    /// An evaluation of the fit and that of [`SectionCircle::pieces`].
    pub fn cross_pieces(&self, u: f64, v0: f64, v1: f64) -> Vec<ArcPiece> {
        assert!(
            u.is_finite() && v0.is_finite() && v1.is_finite(),
            "the pieces of a cross section are asked over a finite range, got [{v0}, {v1}] at {u}"
        );
        self.circle(u).pieces(v0, v1)
    }

    /// The pieces of the cross section over the range of v of `region` ([`SectionProfile::pieces`]): of a circle its
    /// quarters within a turn, of a chord and a conic one piece over the whole range.
    ///
    /// # Cost
    /// O(quarters), one allocation per list.
    fn pieces_within(&self, region: Box2) -> Vec<SectionPiece> {
        self.profile().pieces(region.min.y, region.max.y)
    }

    /// The centre and the axes of `p` with the placement.
    fn placed(&self, p: &SectionPoint) -> PlacedSection {
        (
            self.placement.apply_point(p.centre),
            self.placement.apply_vector(p.x),
            self.placement.apply_vector(p.y),
        )
    }

    /// The range of the chunk that holds the span [a, b] of u, cut to it, with the chunk; empty where the span lies
    /// outside the chunk at its middle.
    fn span_in_chunk(&self, a: f64, b: f64) -> Option<(&SectionFit, f64, f64)> {
        if compare_exact(
            b,
            a,
            "ends of ranges of the same parameter, intersected; a range of one point is a span",
        ) == Ordering::Less
        {
            return None;
        }
        let (chunk, reduced) = self.chunk_at((a + b) / 2.0);
        let shift = (a + b) / 2.0 - reduced;
        // A range of one point is a span.
        let (ra, rb) = Range::new(a - shift, b - shift)
            .meet_exact(Range::new(chunk.lo, chunk.hi))?
            .ends();
        Some((chunk, ra, rb))
    }

    /// The control points of the fit of the cross section over the span [a, b] of u: the Bézier points of the piece of
    /// the chunk that holds it, cut to it ([`SectionFit::hull_over`]); empty where the span lies outside the chunk at
    /// its middle.
    ///
    /// # Cost
    /// A look at the chunk and [`SectionFit::hull_over`], no allocation.
    fn span_hull(&self, a: f64, b: f64) -> Option<SpanHull> {
        let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
        Some(chunk.hull_over(ra, rb))
    }

    /// The control net of the fit of the cross section over the span [a, b] of u ([`SpanNet`]), from the piece of the
    /// chunk that holds it, cut to it ([`Segment::subdivided`]); empty where the span lies outside the chunk at its
    /// middle.
    ///
    /// # Cost
    /// A conversion to Bézier points and four steps of de Casteljau, no allocation.
    fn span_net(&self, a: f64, b: f64) -> Option<SpanNet> {
        let (chunk, ra, rb) = self.span_in_chunk(a, b)?;
        Some(SpanNet::of(chunk.piece_ranges((ra + rb) / 2.0), ra, rb))
    }

    /// The patch over [a, b] × `piece` from the control points `hull` of the span [a, b] ([`BlendSurface::span_hull`]).
    fn patch(&self, a: f64, b: f64, piece: &SectionPiece, hull: &[SectionPoint]) -> Patch {
        let region = Box2::new(Vec2::new(a, piece.start), Vec2::new(b, piece.end));
        let mut patch = Patch::new(PIECE_DEGREE, ARC_DEGREE, region, true);
        for (i, p) in hull.iter().enumerate() {
            let section = self.placed(p);
            for k in 0..ARC_POINTS {
                let at = patch.index(i, k);
                patch.points[at] = piece.numerator(section, k);
                patch.weights[at] = piece.weights[k];
            }
        }
        patch
    }

    /// The span of the fit in u that holds u, [a, b] in the parameter of the surface: of a closed edge in the period of
    /// u; beyond the range of the fit the span at its end, where the evaluation clamps.
    ///
    /// # Cost
    /// A look at the chunk and a binary search in its breaks.
    fn span_around(&self, u: f64) -> (f64, f64) {
        let (chunk, reduced) = self.chunk_at(u);
        let (a, b) = chunk.spline.span_at(clamp_exact(
            reduced,
            chunk.lo,
            chunk.hi,
            "a parameter clamped into the range of a chunk, whose ends are the ends of the fit",
        ));
        let shift = u - reduced;
        (a + shift, b + shift)
    }

    /// The memo of the pieces the searches asked for, shared by the clones of the surface with its placement.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn piece_memo(&self) -> &PieceMemo {
        &self.placed.pieces
    }

    /// The value of `cache` for `region`, built by `build` on first use, where the region reaches beyond the span of
    /// the fit in u at its start ([`PlacedValues`]); otherwise `build` itself.
    ///
    /// # Cost
    /// The span at the start of the region (a binary search); for a region of several spans a lookup in the map.
    fn kept<V: Clone>(&self, region: Box2, cache: &KeyedCache<RegionKey, V>, build: impl FnOnce() -> V) -> V {
        let (_, end) = self.span_around(region.min.x);
        let beyond = compare_exact(
            region.max.x,
            end,
            "the end of a region against the end of the span at its start, of the same parameter",
        ) == Ordering::Greater;
        if !beyond {
            return build();
        }
        cache.get_or_build(region.total_order_key(), build)
    }

    /// The cone of the normals over `net` × `arc`: the numerator of the normal in Bernstein form of the degree (9, 4)
    /// in u and the parameter t of the arc.
    ///
    /// With C(t), S(t), W(t) the numerators of the circle over the arc ([`SectionPiece`]), W · S_u = W · M′ + C · X′ +
    /// S · Y′ has the degree (4, 2) and W · S_v = C · Y − S · X the degree (5, 2), and W² · S_u × S_v is their product:
    /// the normal times a positive factor, a sum of its coefficients with non-negative weights. The general way
    /// ([`Patch::normal_coefficients`]) forms the numerator of a rational surface of the degree (14, 5) from three
    /// products of 90 coefficients, the same polynomial raised in degree, and holds the normals only a little more
    /// tightly, by 0.6 % of the half angle on average, for a fifth of all the instructions of the rounds of the part
    /// tests.
    ///
    /// # Preconditions
    /// `arc` is an arc of a circle or the line of a chord ([`SectionPiece::is_arc`]), not a piece of a conic.
    ///
    /// # Cost
    /// 270 cross products, no allocation.
    fn quarter_cone(&self, net: &SpanNet, arc: &SectionPiece) -> NormalCone {
        let vector = |d: Vec3| self.placement.apply_vector(d);
        let mut along = [[Vec3::ZERO; ARC_POINTS]; PIECE_DEGREE];
        for (row, rate) in along.iter_mut().zip(&net.rates) {
            let (m, x, y) = (vector(rate.centre), vector(rate.x), vector(rate.y));
            for (k, slot) in row.iter_mut().enumerate() {
                *slot = arc.numerator((m, x, y), k);
            }
        }
        let mut across = [[Vec3::ZERO; ARC_POINTS]; PIECE_POINTS];
        for (row, point) in across.iter_mut().zip(&net.points) {
            let (x, y) = (vector(point.x), vector(point.y));
            for (k, slot) in row.iter_mut().enumerate() {
                *slot = arc.across((x, y), k);
            }
        }
        // The noise of a coefficient of the product: the errors of the net, each times the other factor with its own
        // error, and the roundings of the cone itself ([`NET_ROUNDINGS`]), with A and B of the net. The placement
        // stretches both factors, and the noise with each.
        let up = UpperBound::new;
        let stretch = self.stretch();
        let (along_size, across_size) = (net.along_size, net.across_size);
        let noise = net.rate_rounding * (across_size + net.point_rounding)
            + along_size * net.point_rounding
            + up(NET_ROUNDINGS * f64::EPSILON / 2.0) * (along_size * across_size);
        cross_product_cone(
            VectorNet::new((PIECE_DEGREE - 1, ARC_DEGREE), along.as_flattened()),
            VectorNet::new((PIECE_DEGREE, ARC_DEGREE), across.as_flattened()),
            (stretch * stretch * noise).value(),
        )
    }
}

/// The roundings of a coefficient of the numerator of the normal over a span and a quarter
/// ([`BlendSurface::quarter_cone`]) beyond those of the net, in units u = 2⁻⁵³ of A · B, with A the largest sum |M′| +
/// |X′| + |Y′| of a rate of the net and B the largest sum |X| + |Y| of a point, counted at the formulas: the placement,
/// a product with an orthogonal matrix times its factor, errs by √3 γ₃ of the length of a vector; a coefficient of W ·
/// S_u, w M′ + c X′ + s Y′ with |w|, |c|, |s| ≤ 1, by γ₄ (|M′| + |X′| + |Y′|), and one of W · S_v, c Y − s X, by γ₂
/// (|X| + |Y|); a cross product by 2 γ₂ of the product of the lengths; a coefficient of the product
/// ([`cross_product_cone`]) sums up to fifteen pairs with weights that sum to 1, each weight a ratio of binomials and a
/// product of two (three roundings) and its product with the pair (one), so γ₁₈ of the largest pair. Together (√3 γ₃ +
/// γ₄) + (√3 γ₃ + γ₂) + 2 γ₂ + γ₁₈ ≈ 38.4u; rounded up for the second order of the γ and the products of the errors of
/// both factors with each other. Follows from the formulas of the cone and the degrees.
const NET_ROUNDINGS: f64 = 48.0;

/// The control net of the fit of the cross section over a span of u.
///
/// Invariant: `points` and `rates` lie within `point_rounding` and `rate_rounding` of the Bernstein coefficients of
/// the piece of the datum over the span ([`Pieces::bezier_ranges`]) and of its derivative: per coefficient the sum of
/// the distances of M, X and Y (of M′, X′ and Y′) from theirs. Established by [`SpanNet::of`].
///
/// # Cost
/// 0.8 KB, `Copy`, no allocation.
#[derive(Clone, Copy, Debug)]
struct SpanNet {
    /// The control points of the cross section over the span.
    points: [SectionShape; PIECE_POINTS],
    /// The Bernstein coefficients of the derivative by u over the span, the hodograph of the piece cut to the span and
    /// not the differences of `points`: these are as wide as the span and lose all digits the position has beyond its
    /// width, where de Casteljau on the hodograph only forms convex combinations.
    rates: [SectionShape; PIECE_DEGREE],
    /// A bound of |ΔM| + |ΔX| + |ΔY| of a point of `points` from the exact one, in mm.
    point_rounding: UpperBound,
    /// A bound of |ΔM′| + |ΔX′| + |ΔY′| of a rate of `rates` from the exact one, in mm per unit of u.
    rate_rounding: UpperBound,
    /// The largest |M′| + |X′| + |Y′| of a rate of `rates`.
    along_size: UpperBound,
    /// The largest |X| + |Y| of a point of `points`.
    across_size: UpperBound,
}

impl SpanNet {
    /// The net over [a, b] of the piece `piece` ([`PieceRanges`]): its points and its rates cut to [a, b] on ranges
    /// rounded outward ([`derivative_coefficient_ranges`]), their midpoints as the net and the reach of the ranges from
    /// them as its rounding. So the bound of the rounding comes from the data, the coefficients of the piece, however
    /// the conversion and the cut are conditioned.
    ///
    /// # Preconditions
    /// [a, b] ⊆ the range of the piece, which has a positive width.
    ///
    /// # Cost
    /// Two cuts on midpoints, of the points and of the rates, and a length per vector; no allocation.
    fn of(piece: &PieceRanges, a: f64, b: f64) -> SpanNet {
        let mut net = SpanNet {
            points: [SectionShape::ZERO; PIECE_POINTS],
            rates: [SectionShape::ZERO; PIECE_DEGREE],
            point_rounding: UpperBound::ZERO,
            rate_rounding: UpperBound::ZERO,
            along_size: UpperBound::ZERO,
            across_size: UpperBound::ZERO,
        };
        let middles = |slots: &mut [SectionShape], rounding: &mut UpperBound, cut: &[[Range; SHAPE_COORDINATES]]| {
            for (slot, ranges) in slots.iter_mut().zip(cut) {
                let middles = ranges.map(|r| (r.lo() + r.hi()) / 2.0);
                let reach: [UpperBound; SHAPE_COORDINATES] = std::array::from_fn(|d| ranges[d].reach_from(middles[d]));
                // The sum of the lengths of the reaches of M, X and Y.
                let off = (0..3)
                    .map(|v| {
                        let r = &reach[3 * v..3 * v + 3];
                        (r[0] * r[0] + r[1] * r[1] + r[2] * r[2]).root()
                    })
                    .sum();
                *rounding = rounding.larger(off);
                *slot = SectionShape::of_coordinates(middles);
            }
        };
        derivative_coefficient_ranges::<SHAPE_COORDINATES, 1>(&piece.points, piece.range, (a, b), |_, cut| {
            middles(&mut net.points, &mut net.point_rounding, cut)
        });
        derivative_coefficient_ranges::<SHAPE_COORDINATES, 1>(&piece.rates, piece.range, (a, b), |_, cut| {
            middles(&mut net.rates, &mut net.rate_rounding, cut)
        });
        let length = UpperBound::length;
        net.along_size = net
            .rates
            .iter()
            .map(|r| length(r.centre) + length(r.x) + length(r.y))
            .fold(UpperBound::ZERO, UpperBound::larger);
        net.across_size = net
            .points
            .iter()
            .map(|p| length(p.x) + length(p.y))
            .fold(UpperBound::ZERO, UpperBound::larger);
        net
    }
}

/// The control points over `sections`, the placed cross sections of a span ([`BlendSurface::placed`]), × `piece` as
/// [`Patch::hull`] gives them.
///
/// # Cost
/// 18 points, no allocation.
fn piece_control_points(sections: &[PlacedSection; PIECE_POINTS], piece: &SectionPiece, mut visit: impl FnMut(Vec3)) {
    for &section in sections {
        for k in 0..ARC_POINTS {
            visit(piece.numerator(section, k) * (1.0 / piece.weights[k]));
        }
    }
}

/// The derivatives up to `order` at the place v of the surface whose cross section and its derivatives by u are
/// `fitted` (as [`BlendSurface::fitted`] gives them): ∂uⁱ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + a⁽ʲ⁾(v) · X⁽ⁱ⁾ + b⁽ʲ⁾(v) · Y⁽ⁱ⁾ with the
/// profile (a, b) of `profile` (cos⁽ʲ⁾ v and sin⁽ʲ⁾ v on a circle), the point mapped by `point` and the derivatives by
/// `vector` (the placement, or nothing in the space of the definition).
///
/// # Preconditions
/// `order` ≤ [`crate::derivatives::MAX_DERIVATIVE_ORDER`], the derivatives `fitted` holds; v within the range of the
/// profile.
///
/// # Cost
/// The values of the profile once for all orders ([`SectionProfile::values`]), O(order²) operations on vectors, no
/// allocation.
fn section_derivatives(
    fitted: &[SectionShape; 4],
    v: f64,
    order: usize,
    profile: &SectionProfile,
    point: impl Fn(Vec3) -> Vec3,
    vector: impl Fn(Vec3) -> Vec3,
) -> SurfaceDerivatives {
    let ab = profile.values(v, order);
    SurfaceDerivatives::from_fn(order, |i, j| {
        let pi = &fitted[i];
        let (a, b) = ab[j];
        let mut value = pi.x * a + pi.y * b;
        if j == 0 {
            value = value + pi.centre;
        }
        if i + j == 0 { point(value) } else { vector(value) }
    })
}

/// The outer end of chunk k ≥ 1 beyond the range [t0, t1] of a blend surface ([`BlendDefinition::chunk_end`]), from the
/// range alone: for the pieces of the continuation of its edge, which end where the chunks do.
///
/// # Preconditions
/// k ≥ 1.
///
/// # Cost
/// O(k).
fn chunk_end_of((t0, t1): (f64, f64), ahead: bool, k: usize) -> f64 {
    let length = t1 - t0;
    // 2ᵏ by doublings, each exact.
    let doubled = (0..k).fold(1.0, |n, _| 2.0 * n);
    let reach = (doubled - 1.0) * length / BLEND_FIRST_CHUNK_DIVISOR;
    if ahead { t1 + reach } else { t0 - reach }
}

impl SurfaceEval for BlendSurface {
    /// M(u) + a(v) · X(u) + b(v) · Y(u) from the fit and the profile (a, b), with the placement: M + cos v · X +
    /// sin v · Y on a circle.
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let p = self.shape_at(u);
        let (a, b) = self.profile().point(v);
        self.placement.apply_point(p.centre + p.x * a + p.y * b)
    }

    /// ∂uⁱ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + a⁽ʲ⁾(v) · X⁽ⁱ⁾ + b⁽ʲ⁾(v) · Y⁽ⁱ⁾, the derivatives of the fit in u and of the profile in v
    /// ([`section_derivatives`]), with the placement.
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        self.placed_derivatives(&self.shaped(u, order), v, order)
    }

    /// (S_u × S_v) / |S_u × S_v| from the derivatives with the placement, which keeps the orientation of a mirror
    /// (see the procedural types of the geometry).
    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.normal_off_folds(u, v)
            .expect("a blend surface is regular in its domain: the circle moves along its axis")
    }

    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        self.derivatives(u, v, 1).normal()
    }

    /// |S_u × S_v|, with the sign of its side of the radius of the cross section at (u, v), which a mirror in the
    /// placement keeps. S_u × S_v is a smooth length times the normal away from the centre of the ball, which keeps its
    /// side of the radius and passes smoothly through a fold, while the length vanishes and turns negative there: that
    /// length is the density. X × Y points against the motion of the ball, which goes forward (the cross section as the
    /// build solves it), so that S_u × S_v points out along the radius where the surface is regular, and the density is
    /// positive there.
    ///
    /// # Cost
    /// One evaluation of the first derivatives of the fit, a sine and a cosine.
    fn area_density(&self, u: f64, v: f64) -> f64 {
        self.density_of(&self.shaped(u, 1), v)
    }

    /// The derivatives and the density from one evaluation of the first derivatives of the fit, each as
    /// [`SurfaceEval::derivatives`] and [`SurfaceEval::area_density`] form it from that evaluation.
    ///
    /// # Cost
    /// One evaluation of the first derivatives of the fit, two sines and cosines.
    fn derivatives_and_area_density(&self, u: f64, v: f64) -> (SurfaceDerivatives, f64) {
        let shaped = self.shaped(u, 1);
        (self.placed_derivatives(&shaped, v, 1), self.density_of(&shaped, v))
    }

    /// (the period of the edge if it is closed, 2π).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (
            self.is_closed().then_some(self.definition.t1 - self.definition.t0),
            self.profile().period(),
        )
    }

    /// The range of the data in u ([`BlendSurface::data_range`]) times the cross section in v, a turn about the
    /// middle of a circle or the range of the profile of a chord and a conic ([`SectionProfile::place_range`]), as the
    /// domain holds it.
    fn defined_region(&self) -> Option<Box2> {
        let (lo, hi) = self.data_range();
        let (v0, v1) = self.profile().place_range().unwrap_or((-PI, PI));
        Some(self.domain(Box2::new(Vec2::new(lo, v0), Vec2::new(hi, v1))).range)
    }

    /// In u the data of the fit ([`BlendSurface::data_range`]), with why they end on each side
    /// ([`DomainLimit::EndOfData`] at the end of their outermost chunk, beyond which nobody asked); in v unbounded on a
    /// circle and up to the range of the profile on a chord and a conic ([`SectionProfile::place_range`]), beyond which
    /// they have no cross section ([`DomainLimit::NoSection`]). A closed edge is unbounded in u.
    fn domain(&self, within: Box2) -> Domain {
        let mut domain = Domain::unlimited(within);
        if let Some((lo, hi)) = self.profile().place_range() {
            // A window up to the end of the profile asks nothing beyond it, a tie changing nothing.
            if compare_exact(within.max.y, hi, "a place against the fixed end of a profile") == Ordering::Greater {
                domain.range.max.y = hi;
                domain.limits[SurfaceSide::VMax.index()] = Some(DomainLimit::NoSection);
            }
            if compare_exact(within.min.y, lo, "a place against the fixed end of a profile") == Ordering::Less {
                domain.range.min.y = lo;
                domain.limits[SurfaceSide::VMin.index()] = Some(DomainLimit::NoSection);
            }
        }
        if self.is_closed() {
            return domain;
        }
        // A window that ends within the parameter resolution of an end of the data asks nothing beyond it.
        let (lo, hi) = self.data_range();
        if compare_parameters(within.max.x, hi) == Comparison::Greater {
            domain.range.max.x = hi;
            domain.limits[SurfaceSide::UMax.index()] = self.data.fits.ends[1];
        }
        if compare_parameters(within.min.x, lo) == Comparison::Less {
            domain.range.min.x = lo;
            domain.limits[SurfaceSide::UMin.index()] = self.data.fits.ends[0];
        }
        domain
    }

    /// The union of the hulls of the patches over `region`: a hard bound, because the patches are the surface. Over the
    /// part of `region` in the domain, and empty where `region` lies wholly beyond it: the surface has no points there.
    ///
    /// Kept for a region of several spans ([`PlacedValues`]).
    fn bounding_box(&self, region: Box2) -> Box3 {
        self.kept(region, &self.placed.boxes, || {
            let mut out = Box3::empty();
            self.control_points(region, |p| out = out.union(&Box3::from_point(p)));
            out
        })
    }

    /// The range of the control points of the patches over `region` along d.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        self.extents_along(region, &[d])[0]
    }

    /// The ranges of the control points of the patches over `region` along each of `ds`, from one pass over the
    /// patches.
    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        let mut out = vec![(f64::INFINITY, f64::NEG_INFINITY); ds.len()];
        self.control_points(region, |q| {
            for (&d, (lo, hi)) in ds.iter().zip(out.iter_mut()) {
                let x = q.dot(d);
                *lo = smaller_exact(*lo, x, "extents of control points, the least of which bounds them");
                *hi = larger_exact(*hi, x, "extents of control points, the greatest of which bounds them");
            }
        });
        out
    }

    /// The boxes of the patches over the span areas of [`SurfaceEval::spans`], the control points of each span of
    /// the fit in u found once for all its pieces of the profile in v; the empty box for an area outside the fit.
    fn span_boxes(&self, region: Box2) -> Vec<Box3> {
        let (us, vs) = self.spans(region);
        let pieces = self.profile().pieces_between(&vs);
        let mut out = Vec::with_capacity(us.len() * pieces.len());
        for w in us.windows(2) {
            let sections = self.span_hull(w[0], w[1]).map(|hull| hull.map(|p| self.placed(&p)));
            for piece in &pieces {
                let mut area = Box3::empty();
                if let Some(sections) = &sections {
                    piece_control_points(sections, piece, |p| area = area.union(&Box3::from_point(p)));
                }
                out.push(area);
            }
        }
        out
    }

    /// The union of the cones of the normals over the spans of the fit in u and the pieces of the profile in v, up to
    /// the first union that makes no statement, which no further cone changes: over an arc of a circle and the line of
    /// a chord the closed product of [`BlendSurface::quarter_cone`]; over a piece of a conic the cone of the numerator
    /// of the normal of its rational patch ([`Patch::normal_coefficients`]). Kept for a region of several spans
    /// ([`PlacedValues`]).
    ///
    /// # Cost
    /// 270 cross products per span and quarter, no allocation per span; per span and piece of a conic the numerator of
    /// a rational patch of the degree (5, 2).
    fn normal_cone(&self, region: Box2) -> NormalCone {
        self.kept(region, &self.placed.cones, || {
            let (us, _) = self.spans(region);
            let pieces = self.pieces_within(region);
            let mut cone: Option<NormalCone> = None;
            for w in us.windows(2) {
                let Some(net) = self.span_net(w[0], w[1]) else {
                    continue;
                };
                let hull = self.span_hull(w[0], w[1]);
                for piece in &pieces {
                    let next = match (piece.is_arc() || self.is_chord(), &hull) {
                        (true, _) => self.quarter_cone(&net, piece),
                        (false, Some(hull)) => self
                            .patch(w[0], w[1], piece, hull)
                            .normal_coefficients([false; 4])
                            .cone(),
                        (false, None) => continue,
                    };
                    let union = cone.map_or(next, |c| c.merged(&next));
                    if union.is_all() {
                        return union;
                    }
                    cone = Some(union);
                }
            }
            cone.unwrap_or_else(NormalCone::all)
        })
    }

    /// The largest bounds of the patches over `region` ([`Patch::derivative_bounds`]), walked like the normal cone; in
    /// v the smaller of that and the closed form of the profile: S_v = a′(v) · X(u) + b′(v) · Y(u), and X, Y over a
    /// span of the fit are convex combinations of its control points (Xₖ, Yₖ) by the Bernstein polynomials, so |S_v| ≤
    /// maxₖ [`SectionPoint::largest_radius`] times the bound of √(a′² + b′²) over the range of v
    /// ([`SectionProfile::reaches`]), 1 on a circle (S_v = −sin v · X + cos v · Y), and |X| on a chord, stretched by
    /// the placement ([`BlendSurface::stretch`]). The closed form holds for any range of v, also one without width,
    /// where the patches carry no derivative in v; the patches bound the rational quarter arcs only within a factor of
    /// up to about two. Over a range of u without width (a cross section) the patches carry no derivative in u: ∞
    /// there.
    ///
    /// Kept for a region of several spans ([`PlacedValues`]).
    ///
    /// # Cost
    /// One pass over the patches of `region`, and a singular value per control point of the fit and patch.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        self.kept(region, &self.placed.derivatives, || {
            let mut patches = Vec2::ZERO;
            let mut circle: f64 = 0.0;
            let profile = self.profile();
            let turning = profile.reaches(Range::new(region.min.y, region.max.y))[1].value();
            self.patches(region, |p, hull| {
                let b = p.derivative_bounds();
                patches = Vec2::new(
                    larger_exact(
                        patches.x,
                        b.x,
                        "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                    ),
                    larger_exact(
                        patches.y,
                        b.y,
                        "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                    ),
                );
                circle = largest_exact(
                    hull.iter().map(|q| {
                        turning
                            * if profile.reads_y() {
                                q.largest_radius()
                            } else {
                                q.x.length()
                            }
                    }),
                    circle,
                    "bounds of the patches, the largest of which bounds all; a tie changes nothing",
                );
            });
            Some(Vec2::new(
                patches.x,
                smaller_exact(
                    patches.y,
                    (self.stretch() * UpperBound::new(circle)).value(),
                    "two bounds of the same speed, both of which hold: the smaller; a tie changes nothing",
                ),
            ))
        })
    }

    /// A chord is linear across the section and quintic along the fit.
    fn has_fourth_derivatives(&self) -> bool {
        matches!(self.profile(), SectionProfile::Chord)
    }

    /// For S(u,v) = M(u) + v X(u) only the fourth derivative in u and the mixed third in u and first in v remain.
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; crate::FOURTH_DERIVATIVES]> {
        if !self.has_fourth_derivatives() {
            return None;
        }
        let (chunk, at) = self.located(u);
        let [_, _, _, third, fourth] = chunk.shape.derivatives_through(at, 4);
        Some([
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::ZERO,
            self.placement.apply_vector(third.x),
            self.placement.apply_vector(fourth.centre + fourth.x * v),
        ])
    }

    /// ∂uⁱ ∂vʲ S = δⱼ₀ · M⁽ⁱ⁾ + a⁽ʲ⁾(v) · X⁽ⁱ⁾ + b⁽ʲ⁾(v) · Y⁽ⁱ⁾ with the profile (a, b), at most δⱼ₀ · |M⁽ⁱ⁾| +
    /// √(a⁽ʲ⁾² + b⁽ʲ⁾²) · √(|X⁽ⁱ⁾|² + |Y⁽ⁱ⁾|²) by the inequality of Cauchy and Schwarz, the first factor bounded over the range
    /// of v of `region` ([`SectionProfile::reaches`]): 1 on a circle (cos² + sin² = 1); on a chord S = M + v · X, so
    /// δⱼ₀ · (|M⁽ⁱ⁾| + |v| · |X⁽ⁱ⁾|) + δⱼ₁ · |X⁽ⁱ⁾|; on a conic the enclosures of its jets over the range. The
    /// derivatives of M, X and Y from the hodographs of the Bézier points of the piece of the fit that holds each span
    /// of `region` in u, as ranges that hold those of its coefficients, the datum ([`Pieces::bezier_ranges`]), derived
    /// over the whole piece and cut to the part on ranges rounded outward ([`derivative_coefficient_ranges`]), whose
    /// hulls hold them; every bound rounded up ([`UpperBound`]), and stretched by the placement
    /// ([`BlendSurface::stretch`]). The fourth ∞ where `region` holds more than one piece of the fit, at whose joins a
    /// third derivative may jump. A range of u without width (a cross section) takes the bounds of the span that holds
    /// it. Empty where a span lies outside the fit.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let [.., third, fourth] = self.partial_bounds_to_fourth(region)?;
        Some(HigherDerivativeBounds {
            third: [third[0], third[1], third[2], third[3]],
            fourth,
        })
    }

    /// All four orders from the one enclosure of [`SurfaceEval::higher_derivative_bounds`]: ∂uⁱ ∂vʲ S at most δⱼ₀ ·
    /// |M⁽ⁱ⁾| + reachⱼ · axesᵢ for every i + j ≤ 4, from the kept bounds of the spans of the fit in `region`
    /// ([`BlendSurface::shape_bounds`]); the fourth ∞ where `region` holds more than one piece of the fit.
    fn partial_bounds_to_fourth(&self, region: Box2) -> Option<[[UpperBound; 5]; 4]> {
        let ([centre, axes], reach, joined) = self.shape_bounds(region)?;
        let stretch = self.stretch();
        let partial = |i: usize, j: usize| {
            let along = reach[j] * axes[i];
            stretch * if j == 0 { along + centre[i] } else { along }
        };
        let mut partials: [[UpperBound; 5]; 4] = std::array::from_fn(|m| {
            std::array::from_fn(|i| {
                if i <= m + 1 {
                    partial(i, m + 1 - i)
                } else {
                    UpperBound::ZERO
                }
            })
        });
        if joined {
            partials[3] = [UpperBound::INFINITY; 5];
        }
        Some(partials)
    }

    /// None: the cross section is a circle of the radius of the ball or a chord between the contact points, of
    /// positive size over the domain. Where the surface runs out ([`BlendSurface::runs_out`]) the contact points meet,
    /// which ends the face on it, not the surface: its cross section there is a whole circle.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// Across u the knots of the fit ([`BlendSurface::knots`]) as joints of [`C2_JOINT_ORDER`], at whose joins a third
    /// derivative may jump (see [`SurfaceEval::higher_derivative_bounds`]), and the seams of a closed edge from the
    /// start of its range; across v the seams of the angle of the circle, at the multiples of 2π.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        let (u0, u1) = across(region, ParameterAxis::V);
        if compare_exact(u0, u1, "the ends of a region as given") == Ordering::Less {
            joints_of_spans(&mut out, ParameterAxis::V, &self.knots(u0, u1), C2_JOINT_ORDER);
        }
        let (pu, pv) = self.periods();
        if let Some(period) = pu {
            seams_in(&mut out, ParameterAxis::V, (u0, u1), self.definition.t0, period);
        }
        if let Some(period) = pv {
            seams_in(
                &mut out,
                ParameterAxis::U,
                across(region, ParameterAxis::U),
                0.0,
                period,
            );
        }
        canonical(out)
    }

    /// In u the knots of the chunks of the fit within the region with its bounds, but no knot within the parameter
    /// resolution of a bound: a knot that leaves a sliver to a bound ([`is_sliver`]) is no boundary. In v the quarters
    /// of the period on a circle; the range of the region on a chord and a conic, whose profile is one piece.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let (u0, u1) = (region.min.x, region.max.x);
        let us = self.boundaries_in(u0, u1, |u0, u1| self.knots(u0, u1));
        let vs = match self.profile() {
            SectionProfile::Circle => angle_spans(region.min.y, region.max.y),
            SectionProfile::Chord | SectionProfile::Conic { .. } => vec![region.min.y, region.max.y],
        };
        (us, vs)
    }

    /// The knot span of the fit at u; in v a quarter period on a circle, the whole range of the profile on a chord and
    /// a conic.
    fn span_widths(&self, u: f64, _v: f64) -> Vec2 {
        let (a, b) = self.span_around(u);
        Vec2::new(
            b - a,
            match self.profile().place_range() {
                Some((lo, hi)) => hi - lo,
                None => ANGLE_SPAN,
            },
        )
    }

    /// Along v (the line u = `at`, the cross section) a curve of a simpler type, so that intersections and projections
    /// take its closed forms: on a round the circle of the fitted cross section ([`SectionCircle::to_circle`]), within
    /// the accuracy of the fit, empty where it contracts to a point; on a chord and a conic its B-spline
    /// ([`SectionCircle::to_spline`]), exactly on the surface. Along u (the line v = `at`), and on a chord or a conic
    /// whose B-spline is not proven regular, the curve of the surface along the line of its parameter plane, exactly on
    /// the surface.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let on_surface = |start: Vec2, direction: Vec2| {
            Curve::Surface(Arc::new(SurfaceCurve::new(
                Surface::Blend(Arc::new(self.clone())),
                PCurve::Line2(Line2::new(start, direction)),
            )))
        };
        match axis {
            ParameterAxis::U => Some(on_surface(Vec2::new(0.0, at), Vec2::new(1.0, 0.0))),
            ParameterAxis::V if self.profile().is_circle() => self.circle(at).to_circle().map(Curve::Circle),
            ParameterAxis::V => Some(self.circle(at).to_spline().map_or_else(
                || on_surface(Vec2::new(at, 0.0), Vec2::new(0.0, 1.0)),
                |spline| Curve::Nurbs(Arc::new(spline)),
            )),
        }
    }

    /// u the parameter of the edge of the definition, v the place on the profile (the angle of the circle, the place on
    /// the chord or the conic): neither changes when the placement does, whose scale stretches the edge under its
    /// parameter.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, false]
    }

    /// The same definition and fit, the placement followed by `t`: ball, edge, supports and fit are mapped as one, so
    /// the image is the blend of their images, its fit as far off the exact cross sections as the length factor of `t`
    /// makes of the deviation here.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Blend(Arc::new(BlendSurface {
            placement: self.placement.then(t),
            placed: Arc::new(PlacedValues::default()),
            ..self.clone()
        })))
    }
}

impl PartialEq for BlendDefinition {
    /// The same supports as the solver takes them and as they were given, cross section, edge, range, start and guide;
    /// the derived values follow from these.
    fn eq(&self, o: &BlendDefinition) -> bool {
        self.left == o.left
            && self.right == o.right
            && self.given == o.given
            && self.section == o.section
            && self.edge == o.edge
            && compare_exact(
                self.t0,
                o.t0,
                "the definition as stored: the same range is the same surface",
            ) == Ordering::Equal
            && compare_exact(
                self.t1,
                o.t1,
                "the definition as stored: the same range is the same surface",
            ) == Ordering::Equal
            && self.start == o.start
            && self.guide == o.guide
    }
}

impl PartialEq for BlendSurface {
    /// The same definition and placement: the fit follows from the definition wherever a surface has data
    /// (`BlendSurface::extended`), so that a surface and its extension to a larger window are the same surface.
    fn eq(&self, o: &BlendSurface) -> bool {
        self.definition == o.definition
            && equal_exact(
                &self.placement,
                &o.placement,
                "a placement compared as a part of a definition",
            )
    }
}

impl fmt::Debug for BlendSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let d = &self.definition;
        f.debug_struct("BlendSurface")
            .field("left", &d.left)
            .field("right", &d.right)
            .field("given", &d.given)
            .field("section", &d.section)
            .field("edge", &d.edge)
            .field("guide", &d.guide)
            .field("t0", &d.t0)
            .field("t1", &d.t1)
            .field("placement", &self.placement)
            .finish_non_exhaustive()
    }
}

/// A fitted curve along the blend that ends where its data end: over the range it was fitted to it is the curve, and
/// beyond that range the blend has more of it, not the fit.
fn ending_with_its_data<P: FitPoint>(curve: Nurbs<P>) -> Nurbs<P> {
    curve.bounded([DomainLimit::EndOfData; 2])
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;
    use crate::bernstein::Segment;
    use crate::eval::{NoRegion, PCurveEval, each_enclosure};
    use crate::test_support::blend_fixtures as fixtures;
    use crate::test_support::*;
    use pm_numerics::{cos, parameter_resolution_at, sin, sin_cos};

    pub(super) use crate::test_support::blend_fixtures::{circular, seeds};

    #[test]
    fn the_extent_of_a_section_does_not_replace_the_rejected_station() {
        let rejection = SectionRejection::Solve {
            at: 1.0,
            error: SolveError::Singular,
        };
        let limit = SectionStop::limit(0.5);
        let stopped = SectionStop::unresolved(limit.at, rejection);
        assert_eq!(stopped.at, limit.at);
        assert_eq!(limit.rejection, None);
        assert_eq!(stopped.rejection, Some(rejection));
        let fit = BlendSurfaceError::contact_fit((0.5, 1.0), SolveError::NotConverged);
        assert_eq!(
            fit,
            BlendSurfaceError::NoSection(SectionStop::unresolved(
                0.5,
                SectionRejection::Fit {
                    interval: (0.5, 1.0),
                    error: SolveError::NotConverged,
                    deviation: None,
                }
            ))
        );
    }

    #[test]
    fn a_cross_section_has_the_higher_derivative_bounds_of_the_span_that_holds_it() {
        // The special case against the general one: a range of u without width against the span around it.
        let s = crate::test_support::blend_fixtures::growing();
        let (t0, t1) = s.range();
        let u = t0 + 0.37 * (t1 - t0);
        let (a, b) = s.span_around(u);
        let point = s
            .higher_derivative_bounds(Box2::new(Vec2::new(u, -1.0), Vec2::new(u, 1.0)))
            .expect("bounds of a cross section");
        let span = s
            .higher_derivative_bounds(Box2::new(Vec2::new(a, -1.0), Vec2::new(b, 1.0)))
            .expect("bounds of its span");
        assert_eq!(point, span);
        assert!(a <= u && u < b, "{u} in [{a}, {b}]");
    }

    #[test]
    fn a_whole_piece_has_the_larger_bounds_of_its_spans_and_a_finite_fourth_order() {
        // The special case against the general one: the spans of one piece of the fit are parts of one polynomial, so
        // over the piece the bounds are those of its spans, each the larger; across a break the fourth is unbounded.
        let s = fixtures::rim_round();
        let (t0, t1) = s.range();
        let breaks = s.breaks(t0, t1);
        let knots = s.knots(t0, t1);
        let (a, b) = (breaks[1], breaks[2]);
        let inside: Vec<f64> = knots.iter().copied().filter(|&k| a <= k && k <= b).collect();
        assert!(inside.len() > 2, "a piece of more than one span: {inside:?}");
        let over = |u0: f64, u1: f64| {
            s.higher_derivative_bounds(Box2::new(Vec2::new(u0, -1.0), Vec2::new(u1, 1.0)))
                .expect("bounds")
        };
        let piece = over(a, b);
        let spans: Vec<_> = inside.windows(2).map(|w| over(w[0], w[1])).collect();
        for k in 0..4 {
            let largest = spans.iter().map(|x| x.third[k].value()).fold(0.0, f64::max);
            assert_eq!(piece.third[k].value(), largest);
        }
        for k in 0..5 {
            let largest = spans.iter().map(|x| x.fourth[k].value()).fold(0.0, f64::max);
            assert!(largest.is_finite());
            assert_eq!(piece.fourth[k].value(), largest);
        }
        check_higher_derivative_bounds(&s, Box2::new(Vec2::new(a, -1.0), Vec2::new(b, 1.0)));
        let across = over(inside[1], breaks[3]);
        assert!(across.fourth.iter().all(|x| !x.is_finite()));
    }

    #[test]
    fn a_parameter_beside_the_seam_of_a_closed_edge_is_reduced_into_its_range() {
        // The surface of the fixture, the round of r = 1.5 of the whole rim, which the test above compares with its
        // folded blend.
        let b = &crate::test_support::blend_fixtures::closed_rim_of_one_and_a_half();
        let period = b.definition.t1 - b.definition.t0;
        for u in [
            b.definition.t0 - f64::EPSILON,
            b.definition.t0 - period,
            b.definition.t1 + period,
            b.definition.t0 + 3.0 * period,
            1.0 - 2.0 * period,
        ] {
            let (_, reduced) = b.chunk_at(u);
            assert!(
                b.definition.t0 <= reduced && reduced < b.definition.t1,
                "{u} reduced to {reduced} outside [{}, {})",
                b.definition.t0,
                b.definition.t1
            );
        }
    }

    #[test]
    fn the_quintic_on_a_support_is_the_curve_the_fit_of_the_sections_carries() {
        // The moving blends with their data a third beyond the end of an open edge.
        let mut blends = fixtures::moving_blends_of([
            fixtures::box_round_beyond(),
            fixtures::rim_round_beyond(),
            fixtures::growing(),
            fixtures::hole_rim(),
        ]);
        blends.push((fixtures::closed_rim(), Vec::new()));
        for (b, _) in blends {
            let (t0, t1) = b.range();
            let third = (t1 - t0) / 3.0;
            // Off the knots and, on an open edge, beyond its end into the next chunks of the fit, which the fixtures of
            // the open edges hold up to a third beyond it.
            let reach = if b.is_closed() { t1 } else { t1 + third };
            for (u0, u1) in [(t0, t1), (t0 + third, t1 - third), (t0 + third, reach)] {
                for side in [SupportSide::Left, SupportSide::Right] {
                    let curve = b.contact_quintic(side, u0, u1).expect("a regular curve");
                    let carried = |u: f64| b.definition.carried_contact(&b.fitted(u, 0)[0], side.index()).0.uv;
                    let general = b
                        .support_surface(side.index())
                        .fit_pcurve(b.knots(u0, u1), None, |u| Ok(carried(u)));
                    let (general, _) = general.expect("a fit through the same points");
                    for k in 0..=64 {
                        let u = u0 + (u1 - u0) * f64::from(k) / 64.0;
                        let on = PCurveEval::eval(&curve, u);
                        assert!((on - carried(u)).length() < 1e-9, "{on:?} at {u} off the pieces");
                        let (p, q) = (
                            b.support_surface(side.index()).eval(on.x, on.y),
                            PCurveEval::eval(&general, u),
                        );
                        let fitted = b.support_surface(side.index()).eval(q.x, q.y);
                        assert!(
                            p.dist(fitted) <= 2.0 * pm_numerics::FIT_ACCURACY,
                            "against the fit at {u}"
                        );
                    }
                    let (lo, hi) = (u0 + (u1 - u0) / 7.0, u0 + (u1 - u0) / 2.0);
                    let bounds = PCurveEval::bounding_box(&curve, lo, hi);
                    assert!(bounds.contains(PCurveEval::eval(&curve, (lo + hi) / 2.0)));
                }
            }
        }
    }

    /// The blends the tests of the contact curve on the blend run on: moving ones with their data a third beyond the
    /// end of an open edge, and a closed one.
    fn blends_with_contact_curves() -> Vec<BlendSurface> {
        let mut blends: Vec<BlendSurface> = fixtures::moving_blends_of([
            fixtures::box_round_beyond(),
            fixtures::rim_round_beyond(),
            fixtures::growing(),
            fixtures::hole_rim(),
        ])
        .into_iter()
        .map(|(b, _)| b)
        .collect();
        blends.push(fixtures::closed_rim());
        blends
    }

    #[test]
    fn the_place_of_a_carried_contact_has_the_derivatives_of_its_difference_quotients() {
        // v(u) of the contact point on the fitted circle, with v′ and v″ by the rules of differentiation, against
        // central differences of the place itself, off the knots of the fit.
        const STEP: f64 = 1e-4;
        for b in blends_with_contact_curves() {
            let (t0, t1) = b.range();
            for side in [SupportSide::Left, SupportSide::Right] {
                let place = |u: f64| b.definition.carried_contact(&b.fitted(u, 0)[0], side.index()).0.v;
                for k in 1..8 {
                    let u = t0 + (t1 - t0) * (f64::from(k) + 0.37) / 9.0;
                    let [v, rate, second] = b
                        .carried_place(&b.fitted(u, CONTACT_JOIN_ORDER), side)
                        .expect("a support that is a surface");
                    let (before, after) = (place(u - STEP), place(u + STEP));
                    assert!((v - place(u)).abs() < 1e-12, "the place at {u}");
                    let quotient = (after - before) / (2.0 * STEP);
                    assert!(
                        (rate - quotient).abs() < 1e-6 * (1.0 + rate.abs()),
                        "v′ = {rate} against {quotient} at {u}"
                    );
                    let quotient = (after - 2.0 * v + before) / (STEP * STEP);
                    assert!(
                        (second - quotient).abs() < 1e-4 * (1.0 + second.abs()),
                        "v″ = {second} against {quotient} at {u}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_contact_curve_on_the_blend_is_a_quintic_through_the_carried_contact_points() {
        for b in blends_with_contact_curves() {
            let (t0, t1) = b.range();
            let third = (t1 - t0) / 3.0;
            let reach = if b.is_closed() { t1 } else { t1 + third };
            for (u0, u1) in [(t0, t1), (t0 + third, t1 - third), (t0 + third, reach)] {
                for side in [SupportSide::Left, SupportSide::Right] {
                    let (curve, deviation) = b.contact_place_quintic(side, u0, u1).expect("a regular curve");
                    assert!(deviation <= pm_numerics::FIT_ACCURACY, "{deviation}");
                    let PCurve::Nurbs2(quintic) = &curve else {
                        panic!("a quintic is a NURBS curve");
                    };
                    assert_eq!(quintic.knots().degree(), PIECE_DEGREE);
                    let carried = |u: f64| b.definition.carried_contact(&b.fitted(u, 0)[0], side.index()).0.v;
                    // The special case (pieces through the place and its derivatives) against the general one (a fit
                    // through the places).
                    let (general, _) = b
                        .blend_contact_fit(
                            u0,
                            u1,
                            |u| Ok(Vec2::new(u, carried(u))),
                            |u, f: Vec2, e: Vec2| b.eval(f.x, f.y).dist(b.eval(u, e.y)),
                        )
                        .expect("a fit through the same places");
                    for k in 0..=64 {
                        let u = u0 + (u1 - u0) * f64::from(k) / 64.0;
                        let on = PCurveEval::eval(&curve, u);
                        assert!((on.x - u).abs() < 1e-9, "the curve runs in u: {on:?} at {u}");
                        let off = b.eval(u, on.y).dist(b.eval(u, carried(u)));
                        assert!(off <= pm_numerics::FIT_ACCURACY, "{off} off the contact at {u}");
                        let fitted = PCurveEval::eval(&general, u);
                        let off = b.eval(u, on.y).dist(b.eval(fitted.x, fitted.y));
                        assert!(off <= 2.0 * pm_numerics::FIT_ACCURACY, "{off} against the fit at {u}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_pieces_of_a_contact_curve_do_not_depend_on_the_range_it_is_asked_over() {
        // Over a range and over a longer one, both ending off the knots: the same curve where both have it, on the
        // blend and on the support, because every piece follows from the fit over its span alone.
        for b in blends_with_contact_curves().into_iter().filter(|b| !b.is_closed()) {
            let (t0, t1) = b.range();
            let third = (t1 - t0) / 3.0;
            let (u0, u1) = (t0 + 0.4 * third, t1 - 0.3 * third);
            for side in [SupportSide::Left, SupportSide::Right] {
                let error = b.carried_error(side, t0, t1 + third);
                let (short_blend, short_support, _) =
                    b.carried_contact_pcurves(side, u0, u1, error).expect("contact curves");
                let (long_blend, long_support, _) = b
                    .carried_contact_pcurves(side, t0, t1 + third, error)
                    .expect("contact curves");
                for k in 0..=64 {
                    let u = u0 + (u1 - u0) * f64::from(k) / 64.0;
                    for (short, long) in [(&short_blend, &long_blend), (&short_support, &long_support)] {
                        let (p, q) = (PCurveEval::eval(short, u), PCurveEval::eval(long, u));
                        assert!(crate::test_support::same_vector2(p, q), "{p:?} against {q:?} at {u}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_deviation_of_a_contact_curve_holds_what_the_images_of_its_points_lie_apart() {
        // The same fit, told that its images lie farther apart: the same curves with a deviation larger by as much,
        // over the whole range and over a part of it.
        const FARTHER: f64 = 3e-6;
        let b = fixtures::closed_rim();
        let told = {
            let mut told = b.clone();
            let chunks = b.data.fits.chunks.iter().map(|c| {
                let contact_error = c.contact_error.map(|error| ContactError {
                    apart: error.apart + FARTHER,
                    ..error
                });
                Arc::new(SectionFit::new(
                    c.lo,
                    c.hi,
                    c.spline.clone(),
                    c.winding,
                    c.error,
                    contact_error,
                    c.limit,
                ))
            });
            told.data.fits = Arc::new(BlendFits {
                chunks: chunks.collect(),
                core: b.data.fits.core,
                ends: b.data.fits.ends,
            });
            told
        };
        let (t0, t1) = b.range();
        for (u0, u1) in [(t0, t1), (t0 + 0.2 * (t1 - t0), t0 + 0.7 * (t1 - t0))] {
            for side in [SupportSide::Left, SupportSide::Right] {
                let curves = |b: &BlendSurface| {
                    b.contact_pcurves_with(side, u0, u1, |u| {
                        panic!("the fit carries its contact points accurately enough, none is solved at {u}")
                    })
                    .expect("contact curves")
                };
                let ((on_blend, on_support, deviation), farther) = (curves(&b), curves(&told));
                assert_eq!((&on_blend, &on_support), (&farther.0, &farther.1));
                assert!(
                    (farther.2 - deviation - FARTHER).abs() < 1e-15,
                    "{deviation:e} and {:e}",
                    farther.2
                );
            }
        }
    }

    #[test]
    fn a_contact_curve_on_the_blend_around_a_closed_edge_is_closed_and_winds_along_u() {
        let b = fixtures::closed_rim();
        let (t0, t1) = b.range();
        let period = t1 - t0;
        for u0 in [t0, t0 + period / 3.0] {
            for side in [SupportSide::Left, SupportSide::Right] {
                let (curve, _) = b.contact_place_quintic(side, u0, u0 + period).expect("a regular curve");
                assert_eq!(curve.repeat(), Some(period));
                assert_eq!(curve.repeat_shift(), Some(Vec2::new(period, 0.0)));
            }
        }
    }

    #[test]
    fn a_closed_edge_has_a_closed_quintic_and_a_support_curve_has_none() {
        let b = crate::test_support::blend_fixtures::closed_rim();
        let (t0, t1) = b.range();
        let period = t1 - t0;
        for u0 in [t0, t0 + period / 3.0] {
            for side in [SupportSide::Left, SupportSide::Right] {
                let curve = b.contact_quintic(side, u0, u0 + period).expect("a regular curve");
                let winding = b.chunk_at(u0).0.winding;
                let turn = if side == SupportSide::Left {
                    winding.left
                } else {
                    winding.right
                };
                assert_eq!(curve.repeat(), Some(period));
                assert_eq!(curve.repeat_shift(), Some(turn));
            }
        }
    }

    #[test]
    #[cfg(target_pointer_width = "64")]
    fn the_sizes_of_a_blend_surface_and_its_parts() {
        // The bytes the costs of the types name (64-bit targets): the definition with its two supports by value, the
        // data with the two limits of the run-outs, the surface with both, its placement and a pointer, the build with
        // the definition and the data, a run-out and a solved cross section, and the two points of the fit per control
        // point. A tripwire for the costs in the doc comments: the layout of a Rust type
        // depends on the toolchain, and a change here asks for those costs to be read again.
        assert_eq!(
            (
                size_of::<BlendDefinition>(),
                size_of::<BlendSupport>(),
                size_of::<BlendData>(),
                size_of::<[Option<RunOutSection>; 2]>(),
                size_of::<BlendSurface>()
            ),
            (616, 136, 1256, 1232, 1976)
        );
        assert_eq!(
            (
                size_of::<BlendBuild>(),
                size_of::<RunOutSection>(),
                size_of::<BesideRunOut>(),
                size_of::<ModelledBall>(),
                size_of::<SectionSolution>()
            ),
            (1872, 616, 376, 208, 240)
        );
        assert_eq!((size_of::<SectionPoint>(), size_of::<SectionShape>()), (104, 72));
    }

    #[test]
    fn a_fitted_normal_uses_both_the_motion_and_the_profile() {
        let p = SectionPoint {
            x: Vec3::X,
            y: Vec3::Y,
            ..SectionPoint::ZERO
        };
        let rate = SectionPoint {
            centre: Vec3::Z,
            ..SectionPoint::ZERO
        };
        for profile in [SectionProfile::Circle, SectionProfile::Chord] {
            let at = 0.5;
            let (a, b) = profile.values(at, 1)[1];
            let across = Vec3::X * a + Vec3::Y * b;
            assert_eq!(p.fitted_normal(&rate, profile, at), Vec3::Z.cross(across).normalized());
            let stationary = SectionPoint {
                centre: across,
                ..SectionPoint::ZERO
            };
            assert_eq!(p.fitted_normal(&stationary, profile, at), None);
        }
    }

    #[test]
    fn the_largest_radius_of_a_section_point_is_that_of_its_circle() {
        let point = |x: Vec3, y: Vec3| SectionPoint {
            centre: Vec3::new(1.0, 2.0, 3.0),
            x,
            y,
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        let bound = |p: SectionPoint| {
            let c = SectionShape {
                centre: p.centre,
                x: p.x,
                y: p.y,
            }
            .coordinates()
            .map(Range::point);
            SectionShape::radius_over(&[c; PIECE_POINTS]).value()
        };
        let circle = point(Vec3::new(0.0, 3.0, 4.0), Vec3::X * 5.0);
        assert!(bound(circle) >= circle.largest_radius() && bound(circle) < 5.0 + 1e-12);
        // A circle: X ⊥ Y of the same length, the radius.
        assert!((point(Vec3::new(0.0, 3.0, 4.0), Vec3::new(5.0, 0.0, 0.0)).largest_radius() - 5.0).abs() < 1e-14);
        // Perpendicular of different lengths: the longer; oblique: the largest length over a dense walk of angles.
        assert!((point(Vec3::X * 2.0, Vec3::Y * 3.0).largest_radius() - 3.0).abs() < 1e-14);
        let oblique = point(Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.8, 1.0, -0.3));
        assert!(bound(oblique) >= oblique.largest_radius());
        let walk = (0..20_000)
            .map(|k| {
                let (s, c) = sin_cos(TAU * k as f64 / 20_000.0);
                (oblique.x * c + oblique.y * s).length()
            })
            .fold(0.0, f64::max);
        let radius = oblique.largest_radius();
        assert!(radius >= walk && radius - walk < 1e-7, "{radius} against {walk}");
    }

    #[test]
    fn the_box_of_the_circle_of_a_section_point_is_that_of_a_dense_walk() {
        // A circle and an oblique ellipse: every point of a dense walk in the box, and the box no larger than the walk.
        for (x, y) in [
            (Vec3::new(0.0, 3.0, 4.0), Vec3::new(5.0, 0.0, 0.0)),
            (Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.8, 1.0, -0.3)),
        ] {
            let p = SectionPoint {
                centre: Vec3::new(1.0, 2.0, 3.0),
                x,
                y,
                left: Vec2::ZERO,
                right: Vec2::ZERO,
            };
            let bounds = p.circle_box();
            let walk = Box3::from_points((0..20_000).map(|k| {
                let (s, c) = sin_cos(TAU * k as f64 / 20_000.0);
                p.centre + p.x * c + p.y * s
            }));
            assert!(bounds.expanded(1e-12).contains(walk.min) && bounds.expanded(1e-12).contains(walk.max));
            assert!(walk.expanded(1e-7).contains(bounds.min) && walk.expanded(1e-7).contains(bounds.max));
        }
    }

    #[test]
    fn a_section_circle_without_extent_has_no_circle() {
        let flat = SectionCircle {
            centre: Vec3::new(1.0, 2.0, 3.0),
            x: Vec3::X * 2.0,
            y: Vec3::X * -2.0,
            profile: SectionProfile::Circle,
        };
        assert_eq!(flat.to_circle(), None, "X and Y parallel");
        let point = SectionCircle {
            centre: Vec3::ZERO,
            x: Vec3::X * 1e-6,
            y: Vec3::Y * 1e-6,
            profile: SectionProfile::Circle,
        };
        assert_eq!(point.to_circle(), None, "a point within the linear resolution");
        // X and Y a hair off a circle: the mean radius, the frame along X.
        let near = SectionCircle {
            centre: Vec3::ZERO,
            x: Vec3::new(2.0, 0.0, 0.0),
            y: Vec3::new(1e-7, 2.0 + 2e-7, 0.0),
            profile: SectionProfile::Circle,
        };
        let circle = near.to_circle().expect("a circle");
        assert!((circle.radius() - (2.0 + 1e-7)).abs() < 1e-14);
        assert_eq!(circle.frame().x(), Vec3::X);
        for v in [0.0, 0.5, 2.0, -1.0] {
            assert!(circle.eval(v).dist(near.at(v)) <= 3e-7, "at {v}");
        }
    }

    #[test]
    fn a_chord_and_a_conic_are_splines_with_their_place_as_the_parameter() {
        let section = |profile| SectionCircle {
            centre: Vec3::new(1.0, 2.0, 3.0),
            x: Vec3::new(0.5, 0.0, 0.2),
            y: Vec3::new(-0.1, 0.4, 0.3),
            profile,
        };
        for (profile, degree) in [
            (SectionProfile::Chord, 1),
            (SectionProfile::conic(0.2), 2),
            (SectionProfile::conic(0.5), 2),
            (SectionProfile::conic(0.9), 2),
        ] {
            let c = section(profile);
            let spline = c.to_spline().expect("a regular curve");
            assert_eq!(spline.knots().degree(), degree);
            let (lo, hi) = profile.place_range().expect("a range");
            for k in 0..=16 {
                let v = lo + (hi - lo) * k as f64 / 16.0;
                assert!(spline.eval(v).dist(c.at(v)) < 1e-14, "{profile:?} at {v}");
            }
            // It ends where the profile does.
            let domain = spline.domain(lo - 1.0, hi + 1.0);
            assert_eq!(domain.range, Some(Range::new(lo, hi)));
            assert_eq!([domain.start, domain.end], [Some(DomainLimit::NoSection); 2]);
        }
        assert_eq!(
            section(SectionProfile::Circle).to_spline(),
            None,
            "its place is an angle"
        );
        let point = SectionCircle {
            x: Vec3::ZERO,
            ..section(SectionProfile::Chord)
        };
        assert_eq!(point.to_spline(), None, "a chord without a length");
    }

    #[test]
    fn the_pieces_of_a_cross_section_are_its_points_at_their_places() {
        for (profile, (v0, v1), count) in [
            (SectionProfile::Circle, (-1.0, 2.5), 3),
            (SectionProfile::Chord, (-1.0, 3.0), 1),
            (SectionProfile::conic(0.4), (-1.0, 1.0), 1),
        ] {
            let c = SectionCircle {
                centre: Vec3::new(1.0, 2.0, 3.0),
                x: Vec3::X * 2.0,
                y: Vec3::Y * 2.0,
                profile,
            };
            let pieces = c.pieces(v0, v1);
            assert_eq!(pieces.len(), count, "{profile:?}");
            assert_eq!((pieces[0].range().0, pieces[count - 1].range().1), (v0, v1));
            for piece in &pieces {
                for t in [0.0, 0.3, 1.0] {
                    let basis = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
                    let (sum, weight) = (0..3).fold((Vec3::ZERO, 0.0), |(sum, weight), k| {
                        let w = basis[k] * piece.weights[k];
                        (sum + piece.points[k] * w, weight + w)
                    });
                    assert!(
                        (sum * (1.0 / weight)).dist(c.at(piece.place(t))) < 1e-14,
                        "{profile:?} at {t}"
                    );
                }
            }
        }
    }

    /// Samples per direction of a span and quarter in the tests of the cones.
    const SAMPLES: i32 = 8;

    /// How much wider the cone of the numerator of the lower degree may be than that of the general numerator, which
    /// is the same polynomial raised in degree and so has its coefficients closer to it.
    const LOWER_DEGREE_WIDENING: f64 = 1.25;

    /// The blends of [`moving_blends_of`] as fixtures, for the tests of the evaluation.
    fn moving_blends() -> Vec<(BlendSurface, Vec<f64>)> {
        use crate::test_support::blend_fixtures as fixtures;
        fixtures::moving_blends_of([
            fixtures::box_round(),
            fixtures::rim_round(),
            fixtures::growing(),
            fixtures::hole_rim(),
        ])
    }

    #[test]
    fn a_blend_keeps_its_pieces_for_its_placement() {
        for (blend, us) in moving_blends() {
            let surface = Surface::Blend(Arc::new(blend.clone()));
            let moved = Surface::Blend(Arc::new(BlendSurface {
                placement: motion(),
                placed: Arc::new(PlacedValues::default()),
                ..blend.clone()
            }));
            let piece = Box2::new(Vec2::new(us[0], 0.2), Vec2::new((us[0] + us[1]) / 2.0, 0.4));
            let first = surface.kept_approximation(piece);
            let again = Surface::Blend(Arc::new(blend)).kept_approximation(piece);
            match (&first, &again) {
                (Some(first), Some(again)) => assert!(Arc::ptr_eq(first, again), "a clone shares the pieces"),
                (first, again) => assert_eq!(first.is_some(), again.is_some()),
            }
            let enclosures = surface.first_order_enclosures(piece);
            assert_eq!(enclosures, surface.first_order_enclosures(piece), "asked again");
            assert_eq!(enclosures, each_enclosure(&surface, piece), "as without the memo");
            // The same surface elsewhere is another one to the searches.
            assert_ne!(enclosures.space, moved.first_order_enclosures(piece).space);
        }
    }

    #[test]
    fn the_cross_section_through_a_point_of_the_surface_is_its_u() {
        // Every point S(u, v) of the moving blends, also placed by a motion, lies in the plane of its cross section at
        // u, whatever the start; along a closed edge u lies in the period about the start. Newton stops at a hundredth
        // of the accuracy of the fit, and the cross sections move by about a millimetre or more per unit of u.
        let tol = 1e-7;
        for (b, us) in moving_blends() {
            let placed = BlendSurface {
                placement: motion(),
                ..b.clone()
            };
            for s in [b, placed] {
                for &u in &us {
                    for v in [-1.0, 0.0, 0.7, 2.0] {
                        let p = s.eval(u, v);
                        for near in [u - 0.5, u + 0.5] {
                            let section = s
                                .section_through(p, near)
                                .expect("a cross section through a point of it");
                            assert!((section - u).abs() < tol, "({u}, {v}) from {near}: {section}");
                        }
                    }
                }
            }
        }
        let closed = crate::test_support::blend_fixtures::closed_rim();
        let period = closed.definition.t1 - closed.definition.t0;
        let p = closed.eval(1.0, 0.3);
        for k in [-1.0, 0.0, 2.0] {
            let section = closed.section_through(p, 1.2 + k * period).expect("a cross section");
            assert!((section - (1.0 + k * period)).abs() < tol, "period {k}: {section}");
        }
    }

    #[test]
    fn the_section_moves_along_the_normal_of_its_plane_on_every_profile() {
        // Along a rolled round it is the direction in which the centre of the ball goes.
        let round = fixtures::rim_round();
        let (lo, hi) = round.range();
        for u in [lo, (lo + hi) / 2.0, hi] {
            let motion = round.circle(u).motion().expect("the section spans a plane");
            let [_, forward, ..] = round.centre_jet(u);
            let forward = forward.normalized().expect("the ball rolls");
            assert!(motion.dist(forward) < 1e-6, "at {u}: {motion:?} against {forward:?}");
        }
        // The same section as a circle, a chord and a conic: X and Y change their places, and the motion stays.
        let circle = round.circle(lo);
        for profile in [SectionProfile::Chord, SectionProfile::conic(0.4)] {
            let other = SectionCircle {
                x: circle.y,
                y: circle.x,
                profile,
                ..circle
            };
            assert_eq!(other.motion(), circle.motion(), "{profile:?}");
        }
        let flat = SectionCircle { y: circle.x, ..circle };
        assert_eq!(flat.motion(), None);
    }

    #[test]
    fn section_motion_projects_the_velocity_in_the_plane_normal_at_each_profile_point() {
        let surface = fixtures::rim_round();
        let (lo, hi) = surface.range();
        let u = (lo + hi) / 2.0;
        let c = surface.local_circle(u);
        let motion = surface.section_motion(u, c.x, c.y).unwrap();
        let along = surface.placement().apply_vector(c.y.cross(c.x).normalized().unwrap());
        for v in [-0.5, 0.0, 0.5] {
            let forward = surface.derivatives(u, v, 1).at(1, 0).dot(along);
            assert!((forward - surface.profile().least_motion(motion, v, v)).abs() < ANGULAR_RESOLUTION);
        }
        assert!(surface.section_motion(u, Vec3::X, Vec3::X).is_none());
    }

    #[test]
    fn the_centre_jet_is_the_midpoint_jet_of_opposite_stations_even_at_knots() {
        for surface in [fixtures::rim_round(), fixtures::growing()] {
            let (a, b) = surface.range();
            for u in surface.knots(a, b).into_iter().chain([(a + b) / 2.0]) {
                let left = surface.derivatives(u, 0.0, 3);
                let right = surface.derivatives(u, std::f64::consts::PI, 3);
                for (i, d) in surface.centre_jet(u).into_iter().enumerate() {
                    let mean = (left.at(i, 0) + right.at(i, 0)) * 0.5;
                    assert!(d.coincides(mean, LINEAR_RESOLUTION), "order {i} at {u}");
                }
            }
        }
    }

    #[test]
    fn the_path_of_the_section_centre_has_its_own_length() {
        // The ball of radius one on the rim of a cylinder of radius five follows a circle of radius four.
        let b = fixtures::rim_round();
        let (a, z) = b.range();
        let m = (a + z) / 2.0;
        let length = b.centre_length(a, z).expect("a circular path");
        assert!((length - 4.0 * (z - a)).abs() < LINEAR_RESOLUTION);
        let parts = b.centre_length(a, m).unwrap() + b.centre_length(m, z).unwrap();
        assert!((parts - length).abs() < pm_numerics::MODEL_SPACING);
        assert_eq!(b.centre_length(m, m), Ok(0.0));
        let b = fixtures::growing();
        let (a, z) = b.range();
        let chord = b.circle(a).centre.dist(b.circle(z).centre);
        assert!((b.centre_length(a, z).unwrap() - chord).abs() < LINEAR_RESOLUTION);
    }

    #[test]
    fn a_section_is_sought_over_the_given_part_of_the_surface_including_its_ends() {
        let b = fixtures::growing();
        let (a, z) = b.range();
        let middle = (a + z) / 2.0;
        let left = Range::new(a, middle);
        let right = Range::new(middle, z);
        let p = b.eval(middle, 0.0);
        let u = b.section_through(p, middle).expect("section of the whole Surface");
        for interval in [left, right] {
            let t = b.section_through_in(p, interval).expect("section at the joint");
            assert!(b.eval(t, 0.0).dist(b.eval(u, 0.0)) < LINEAR_RESOLUTION);
        }
        let p = b.eval(right.middle(), 0.0);
        assert!(b.section_through_in(p, right).is_ok());
        assert_eq!(
            b.section_through_in(p, left),
            Err(SectionThroughError::Solve(SolveError::Beyond))
        );
    }

    #[test]
    fn the_control_points_without_a_patch_are_those_of_the_patches() {
        for (b, _) in moving_blends() {
            let placed = BlendSurface {
                placement: motion(),
                ..b.clone()
            };
            let (t0, t1) = b.range();
            let middle = (t0 + t1) / 2.0;
            for s in [b, placed] {
                for region in [
                    Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 3.0)),
                    Box2::new(Vec2::new(middle, 0.2), Vec2::new(middle + 0.01, 0.3)),
                    Box2::new(Vec2::new(middle, 0.2), Vec2::new(middle, 0.3)),
                ] {
                    let mut general = Vec::new();
                    s.patches(region, |p, _| general.extend(p.hull()));
                    let mut direct = Vec::new();
                    s.control_points(region, |p| direct.push(p));
                    assert_eq!(direct.len(), general.len(), "the points over {region:?}");
                    for (p, q) in direct.iter().zip(&general) {
                        assert!(
                            crate::test_support::same_vector(*p, *q),
                            "over {region:?}: {p:?} against {q:?}"
                        );
                    }
                }
                let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 3.0));
                let (us, vs) = s.spans(region);
                let arcs = SectionProfile::Circle.pieces_between(&vs);
                let boxes = s.span_boxes(region);
                assert_eq!(boxes.len(), (us.len() - 1) * arcs.len());
                for (w, row) in us.windows(2).zip(boxes.chunks(arcs.len())) {
                    let hull = s.span_hull(w[0], w[1]).expect("a span of the fit");
                    for (arc, area) in arcs.iter().zip(row) {
                        let patch = s.patch(w[0], w[1], arc, &hull);
                        assert_eq!(*area, Box3::from_points(patch.hull()), "over {w:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn the_control_points_of_a_span_do_not_depend_on_who_asked_first() {
        for (b, _) in moving_blends() {
            let chunk = b.core_fit();
            let spans = chunk.spline.spans(chunk.lo, chunk.hi);
            let direct = |a: f64, e: f64| -> Vec<SectionPoint> { chunk.spline.segment_over(a, e).hull().collect() };
            // From the last span to the first, each twice: built, then kept.
            for w in spans.windows(2).rev() {
                for _ in 0..2 {
                    assert_eq!(chunk.hull_over(w[0], w[1]).to_vec(), direct(w[0], w[1]));
                }
            }
            assert!(chunk.hulls.get().is_some(), "whole spans are kept");
            // Part of a span is not kept, and comes from the piece as well.
            let (a, e) = (spans[0] + (spans[1] - spans[0]) / 3.0, spans[1]);
            assert_eq!(chunk.hull_over(a, e).to_vec(), direct(a, e));
        }
    }

    #[test]
    fn the_cone_of_a_span_and_quarter_holds_the_normals_as_tightly_as_the_general_way() {
        for (b, _) in moving_blends() {
            let (t0, t1) = b.range();
            for w in b.knots(t0, t1).windows(2) {
                let net = b.span_net(w[0], w[1]).expect("a span of the fit");
                for arc in SectionProfile::Circle.pieces(0.3, 0.3 + TAU) {
                    let cone = b.quarter_cone(&net, &arc);
                    let general = b
                        .patch(w[0], w[1], &arc, &b.span_hull(w[0], w[1]).expect("a span of the fit"))
                        .normal_coefficients([false; 4])
                        .cone();
                    assert_eq!(cone.is_all(), general.is_all(), "both say something or neither");
                    assert!(
                        cone.half_angle() <= general.half_angle() * LOWER_DEGREE_WIDENING,
                        "{} against the general {} over {w:?}",
                        cone.half_angle(),
                        general.half_angle()
                    );
                    for i in 0..=SAMPLES {
                        for j in 0..=SAMPLES {
                            let s = f64::from(i) / f64::from(SAMPLES);
                            let t = f64::from(j) / f64::from(SAMPLES);
                            let n = b.normal(w[0] + (w[1] - w[0]) * s, arc.start + (arc.end - arc.start) * t);
                            assert!(cone.contains(n), "{n:?} outside the cone over {w:?}");
                            assert!(general.contains(n), "{n:?} outside the general cone over {w:?}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_cone_of_a_narrow_region_holds_its_normals() {
        // Regions as narrow as a subdivision reaches, in u and in v, and without width: the normals and the point stay
        // in the bounds.
        for (b, us) in moving_blends() {
            for u in us {
                for width in [1e-3, 1e-6, 1e-9] {
                    check_surface_bounds(&b, Box2::new(Vec2::new(u, 0.4), Vec2::new(u + width, 0.4 + width)));
                }
                for line in [
                    Box2::new(Vec2::new(u, 0.4), Vec2::new(u, 0.9)),
                    Box2::new(Vec2::new(u, 0.4), Vec2::new(u + 0.1, 0.4)),
                ] {
                    let cone = b.normal_cone(line);
                    assert!(!cone.is_all(), "a line of the surface has normals over {line:?}");
                    assert!(cone.contains(b.normal(line.max.x, line.max.y)));
                }
            }
        }
    }

    #[test]
    fn the_cone_next_to_a_fold_far_from_the_origin_holds_the_normals() {
        // S_u all but along S_v: at v = 0 the circle runs along y, and the centre moves along y with a rise a millionth
        // of that. The rates keep their digits over a span of 10⁻⁷ a thousand millimetres from the origin, where the
        // rise between its control points lies below the rounding of the position.
        let rise = 1e-6;
        let radius = 20.0;
        let section = |y: f64, z: f64| SectionPoint {
            centre: Vec3::new(1000.0, 1000.0 + y, 1000.0 + z),
            x: Vec3::X * radius,
            y: Vec3::Y * radius,
            left: Vec2::ZERO,
            right: Vec2::ZERO,
        };
        let points: Vec<SectionPoint> = (0..PIECE_POINTS)
            .map(|k| {
                let s = k as f64 / PIECE_DEGREE as f64;
                section(0.3 * s, rise * (s + s * s))
            })
            .collect();
        let piece = Segment::polynomial(0.0, 1.0, &points);
        let (a, e) = (0.4, 0.4 + 1e-7);
        let rates = piece.hodograph();
        let shape = std::array::from_fn(|k| points[k].shape().coordinates().map(Range::point));
        let exact = PieceRanges {
            range: (0.0, 1.0),
            points: shape,
            rates: std::array::from_fn(|k| rates.points[k].shape().coordinates().map(Range::point)),
            radius: Cache::new(),
        };
        // The radius of the piece, built on the first ask, is that of its points and stays so.
        let radius = SectionShape::radius_over(&exact.points);
        assert_eq!(exact.radius(), radius);
        assert_eq!(exact.clone().radius(), radius);
        assert!(points.iter().all(|p| radius.value() >= p.x.length().max(p.y.length())));
        let net = SpanNet::of(&exact, a, e);
        let arc = SectionPiece::arc(-1e-7, 1e-7);
        let cone = crate::test_support::blend_fixtures::box_round().quarter_cone(&net, &arc);
        assert!(cone.half_angle() < 0.2, "the cone says something: {cone:?}");
        for i in 0..=SAMPLES {
            for j in 0..=SAMPLES {
                let u = a + (e - a) * f64::from(i) / f64::from(SAMPLES);
                let v = arc.start + (arc.end - arc.start) * f64::from(j) / f64::from(SAMPLES);
                let (p, rate) = (piece.value_and_derivative(u).0, rates.value_and_derivative(u).0);
                let (c, s) = (cos(v), sin(v));
                let su = rate.centre + rate.x * c + rate.y * s;
                let sv = p.y * c - p.x * s;
                let n = su.cross(sv).normalized().expect("not parallel");
                assert!(cone.contains(n), "{n:?} outside the cone at ({u}, {v})");
            }
        }
    }

    #[test]
    fn the_rates_of_a_span_are_the_derivative_of_its_points() {
        let b = crate::test_support::blend_fixtures::box_round();
        let (t0, t1) = b.range();
        let knots = b.knots(t0, t1);
        let (lo, hi) = (knots[1], knots[2]);
        let (a, e) = (lo + (hi - lo) * 0.25, lo + (hi - lo) * 0.75);
        let net = b.span_net(a, e).expect("a span of the fit");
        let scale = PIECE_DEGREE as f64 / (e - a);
        for (k, rate) in net.rates.iter().enumerate() {
            let off = (net.points[k + 1] - net.points[k]) * scale - *rate;
            assert!(
                off.centre.length() + off.x.length() + off.y.length() <= 1e-9,
                "rate {k}: {rate:?}"
            );
            assert!(net.rate_rounding.value() > 0.0 && net.point_rounding.value() > 0.0);
        }
    }

    #[test]
    fn the_numerators_of_an_arc_give_the_circle() {
        let arc = SectionPiece::arc(0.4, 0.4 + ANGLE_SPAN);
        for k in 0..=8 {
            let t = f64::from(k) / 8.0;
            let bernstein = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
            let sum = |c: &[f64; ARC_POINTS]| c.iter().zip(&bernstein).map(|(c, b)| c * b).sum::<f64>();
            let w = sum(&arc.weights);
            let (c, s) = (sum(&arc.xs) / w, sum(&arc.ys) / w);
            assert!((c * c + s * s - 1.0).abs() < 1e-14, "on the circle at {t}");
            let v = atan2(s, c);
            assert!((0.4..=0.4 + ANGLE_SPAN + 1e-14).contains(&v), "{v} within the arc");
        }
    }

    /// The half length of the v lines across a blend in the tests of the region about a line: within the cross section.
    const ACROSS_HALF_LENGTH: f64 = 0.5;

    #[test]
    fn the_region_about_a_line_at_the_end_of_the_data_of_a_blend_lies_in_its_domain() {
        // A v line across the blend at the end of its data in u: the side of rising u has no room, the region lies on
        // the falling side and wholly in the domain; so for a line within the parameter resolution beyond the end,
        // which lies on it; a line beyond the resolution has none.
        let b = fixtures::box_round();
        let (lo, hi) = b.data_range();
        let v_line = |u: f64| Box2::new(Vec2::new(u, -ACROSS_HALF_LENGTH), Vec2::new(u, ACROSS_HALF_LENGTH));
        let length = 2.0 * ACROSS_HALF_LENGTH;
        let at_end = b.region_about_line(v_line(hi)).expect("a region on the falling side");
        assert_eq!(
            at_end,
            Box2::new(Vec2::new(hi - length, -ACROSS_HALF_LENGTH), v_line(hi).max)
        );
        assert!(b.domain(at_end).is_whole(at_end), "{at_end:?}");
        let resolution = parameter_resolution_at(hi);
        let just_beyond = b
            .region_about_line(v_line(hi + resolution / 2.0))
            .expect("a line within the resolution of the end lies on it");
        assert!(b.domain(just_beyond).is_whole(just_beyond), "{just_beyond:?}");
        assert_eq!(
            compare_parameters(just_beyond.max.x, hi),
            Comparison::Within,
            "{just_beyond:?}"
        );
        assert_eq!(
            b.region_about_line(v_line(hi + 2.0 * resolution)),
            Err(NoRegion::BeyondDomain)
        );
        // At the other end the rising side reaches the whole width.
        let at_start = b.region_about_line(v_line(lo)).expect("a region on the rising side");
        assert_eq!(
            at_start,
            Box2::new(v_line(lo).min, Vec2::new(lo + length, ACROSS_HALF_LENGTH))
        );
        assert!(b.domain(at_start).is_whole(at_start), "{at_start:?}");
    }

    #[test]
    fn a_blend_is_approximated_within_its_bounds_and_its_bounds_hold_its_derivatives() {
        for b in [fixtures::rim_round(), fixtures::growing()] {
            let (t0, t1) = b.range();
            let middle = (t0 + t1) / 2.0;
            let width = (t1 - t0) / 64.0;
            let within = Box2::new(Vec2::new(middle, -0.6), Vec2::new(middle + width, 0.6));
            check_higher_derivative_bounds(&b, within);
            check_higher_derivative_bounds(&b, Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0)));
            check_partial_bounds(&b, within);
            check_partial_bounds(&b, Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0)));
            let s = Surface::Blend(Arc::new(b));
            let mut before = check_approximation(&s, within).deviation.position.value();
            for k in 1..=3 {
                let half = width / f64::from(1 << k);
                let r = Box2::new(
                    Vec2::new(middle, -0.6 / f64::from(1 << k)),
                    Vec2::new(middle + half, 0.6 / f64::from(1 << k)),
                );
                let now = check_approximation(&s, r).deviation.position.value();
                assert!(before / now >= 7.9, "the bound fell by {} per halving", before / now);
                before = now;
            }
            // Over the whole edge, across the spans of the fit: coarse, but certified.
            check_approximation(&s, Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0)));
        }
    }

    #[test]
    fn the_derivative_bounds_hold_the_fit_and_are_exact_on_the_circle() {
        let b = fixtures::growing();
        // In u the patches of the quintic fit; in v the closed form of the circle, which the sampled |S_v| reaches
        // where the circle is widest. Placed by a motion, the bounds stay.
        let region = Box2::new(Vec2::new(1.0, -1.0), Vec2::new(9.0, 2.5));
        let bounds = check_surface_derivative_bounds(&b, region, Vec2::new(3.0, 1.0 + 1e-6));
        let moved = b.transformed(&motion());
        let moved_bounds = moved.derivative_bounds(region).expect("bounds");
        assert!(
            (moved_bounds - bounds).length() < 1e-12 * bounds.length(),
            "{moved_bounds:?}"
        );
        // The closed form in v against the circle: |S_v| is the radius ρ(u) = |X(u)| for every v, largest at the end
        // of the range where the radius of the blend is largest.
        let widest = (0..=400)
            .map(|k| b.circle(1.0 + 8.0 * k as f64 / 400.0).x.length())
            .fold(0.0, f64::max);
        assert!(
            bounds.y >= widest * (1.0 - 1e-12) && bounds.y <= widest * (1.0 + 1e-6),
            "{} against {widest}",
            bounds.y
        );
        // A cross section, a region without width in u: no bound across it from the patches, the radius along it.
        let section = b
            .derivative_bounds(Box2::new(Vec2::new(4.0, -1.0), Vec2::new(4.0, 2.0)))
            .expect("bounds");
        let radius = b.circle(4.0).x.length();
        assert!(
            section.x == f64::INFINITY && (section.y - radius).abs() < 1e-9 * radius,
            "{section:?}"
        );
    }

    #[test]
    fn clearance_covers_a_moved_closed_band_on_both_sides_of_the_seam() {
        use crate::NormalSide;
        let round = fixtures::closed_rim();
        let (mantle, top, _) = fixtures::rim_parts();
        let whole = Box2::new(Vec2::new(-TAU / 2.0, -PI), Vec2::new(TAU / 2.0, PI));
        for placement in [Transform::IDENTITY, motion(), motion().then(&scaling())] {
            let Surface::Blend(fit) = round.similar(&placement).unwrap() else {
                unreachable!()
            };
            for support in [&mantle, &top] {
                let placed = support.similar(&placement).unwrap();
                let level = placed.implicit().unwrap();
                for region in [whole, Box2::from_point(Vec2::ZERO)] {
                    let us = Range::new(region.min.x, region.max.x);
                    let radius = fit.tube_radius().unwrap();
                    fit.centre_clearance(us, level, NormalSide::Negative, radius - LINEAR_RESOLUTION)
                        .unwrap();
                    let missed = fit
                        .centre_clearance(us, level, NormalSide::Negative, radius + LINEAR_RESOLUTION)
                        .unwrap_err();
                    assert!(missed.lo() >= us.lo() && missed.hi() <= us.hi());
                    fit.clearance_spans(region, level, NormalSide::Negative, -LINEAR_RESOLUTION)
                        .unwrap();
                    let open = fit
                        .clearance_spans(region, level, NormalSide::Positive, LINEAR_RESOLUTION)
                        .unwrap_err();
                    assert!(!open.is_empty() && region.contains(open.min) && region.contains(open.max));
                }
            }
        }
    }

    /// The image of `blend` under `t`.
    fn image(blend: &BlendSurface, t: &Transform) -> BlendSurface {
        let Some(Surface::Blend(image)) = blend.similar(t) else {
            panic!("every blend surface has an image under a similarity")
        };
        Arc::unwrap_or_clone(image)
    }

    /// Whether `a` is `b` up to a rounding relative to it.
    fn as_long(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9 * (1.0 + b.abs())
    }

    /// The similarities of the tests of scaled blends, with their length factors: a scaling after a motion, one that
    /// shrinks, and one after a reflection.
    fn scalings() -> [(Transform, f64); 3] {
        [
            (motion().then(&scaling()), 2.5),
            (Transform::from_scale(0.1), 0.1),
            (reflection().then(&scaling()), 2.5),
        ]
    }

    #[test]
    fn a_blend_has_its_image_under_every_similarity_in_its_own_parameters() {
        for blend in [fixtures::box_round(), fixtures::growing(), fixtures::closed_rim()] {
            check_surface_transform(&blend, &motion(), 0.3, 0.4);
            for (t, s) in scalings() {
                assert_eq!(blend.parameter_factors(&t), Vec2::new(1.0, 1.0));
                let scaled = image(&blend, &t);
                assert_eq!(scaled.definition(), blend.definition());
                let (t0, t1) = blend.range();
                let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.5));
                check_surface_bounds(&scaled, region);
                check_surface_derivatives(&scaled, t0 + 0.4 * (t1 - t0), 0.7);
                check_partial_bounds(&scaled, region);
                let u = t0 + 0.6 * (t1 - t0);
                let density = scaled.area_density(u, 0.2);
                assert!(as_long(density, s * s * blend.area_density(u, 0.2)), "{density}");
                let across = scaled.derivatives(u, 0.2, 1);
                let area = across.at(1, 0).cross(across.at(0, 1)).length();
                assert!(as_long(density.abs(), area), "the density is the area in the world");
            }
        }
    }

    #[test]
    fn a_scaled_blend_is_as_long_as_its_blend_times_the_factor() {
        for blend in [fixtures::rim_round(), fixtures::growing(), fixtures::closed_rim()] {
            let (t0, t1) = blend.range();
            for (t, s) in scalings() {
                let scaled = image(&blend, &t);
                assert!(as_long(
                    scaled.centre_length(t0, t1).unwrap(),
                    s * blend.centre_length(t0, t1).unwrap()
                ));
                assert!(as_long(
                    scaled.turn_rate_bound(t0, t1),
                    s * blend.turn_rate_bound(t0, t1)
                ));
                let (a, b) = (scaled.acceleration_bounds(t0, t1), blend.acceleration_bounds(t0, t1));
                assert!(as_long(a.0, s * b.0) && as_long(a.1, s * b.1));
                assert_eq!(scaled.fit_error(t0, t1), s * blend.fit_error(t0, t1));
                for side in [SupportSide::Left, SupportSide::Right] {
                    assert_eq!(
                        scaled.carried_error(side, t0, t1),
                        s * blend.carried_error(side, t0, t1)
                    );
                    assert_eq!(scaled.images_apart(side, t0, t1), s * blend.images_apart(side, t0, t1));
                }
                let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.5));
                let (a, b) = (
                    scaled.derivative_bounds(region).unwrap(),
                    blend.derivative_bounds(region).unwrap(),
                );
                assert!(as_long(a.x, s * b.x) && as_long(a.y, s * b.y), "{a:?} against {b:?}");
                let c = blend.local_circle(0.5 * (t0 + t1));
                // A length per length along the edge, which no scale changes.
                assert_eq!(
                    scaled.section_motion(0.5 * (t0 + t1), c.x, c.y),
                    blend.section_motion(0.5 * (t0 + t1), c.x, c.y)
                );
                assert_eq!(scaled.length_in_world(2.0), 2.0 * s);
                assert!(as_long(scaled.length_in_definition(2.0 * s), 2.0));
            }
        }
    }

    #[test]
    fn a_scaled_blend_finds_the_places_of_its_blend() {
        for blend in [fixtures::rim_round(), fixtures::growing(), fixtures::closed_rim()] {
            let (t0, t1) = blend.range();
            let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.5));
            let us = Range::new(t0, t1);
            for (t, s) in scalings() {
                let scaled = image(&blend, &t);
                for (k, off) in [(1, 0.0), (2, 0.3), (3, -0.2), (4, 0.05)] {
                    let u = t0 + (t1 - t0) * k as f64 / 5.0;
                    let p = blend.eval(u, 0.25) + blend.normal(u, 0.25) * off;
                    let q = t.apply_point(p);
                    let ((at, d), (own, own_d)) = (scaled.nearest(q, region, 1e-9), blend.nearest(p, region, 1e-9));
                    assert!(
                        (at - own).length() < 1e-7 && as_long(d, s * own_d),
                        "{at:?} against {own:?}"
                    );
                    // A distance to decide against is one of the world.
                    assert!(scaled.within(q, region, d + 1e-6, 1e-9));
                    assert!(off == 0.0 || !scaled.within(q, region, d - 1e-6, 1e-9));
                    let through = scaled.section_through(q, u).unwrap();
                    assert!((through - blend.section_through(p, u).unwrap()).abs() < 1e-7);
                    let ((foot, d), (own, own_d)) = (scaled.spine_foot(q, us, 1e-9), blend.spine_foot(p, us, 1e-9));
                    assert!((foot - own).abs() < 1e-6 && as_long(d, s * own_d));
                }
            }
        }
    }

    #[test]
    fn a_scaled_round_has_the_tube_of_its_round_times_the_factor() {
        for blend in [fixtures::box_round(), fixtures::rim_round(), fixtures::closed_rim()] {
            let (t0, t1) = blend.range();
            let us = Range::new(t0, t1);
            let middle = 0.5 * (t0 + t1);
            for (t, s) in scalings() {
                let scaled = image(&blend, &t);
                let radius = scaled.tube_radius().unwrap();
                assert!(as_long(radius, s * blend.tube_radius().unwrap()));
                assert!((scaled.circle(middle).x.length() - radius).abs() < s * 1e-6);
                let p = blend.eval(middle, 0.3) + blend.normal(middle, 0.3) * 0.2;
                let q = t.apply_point(p);
                let ((d, gradient), (own, own_gradient)) = (scaled.tube_distance(q, us), blend.tube_distance(p, us));
                // A reflection turns the normal of the image against the image of the normal, and σ with it.
                let sense = if t.is_mirror() { -1.0 } else { 1.0 };
                assert!(as_long(d, sense * s * own), "{d} against {own}");
                assert!((gradient - t.apply_direction(own_gradient) * sense).length() < 1e-9);
                assert!((gradient.length() - 1.0).abs() < 1e-12);
                let around = Box3::from_point(q).expanded(0.01 * s);
                assert!(scaled.tube_gradient_cone(&around, us).contains(gradient));
                let region = Box2::new(Vec2::new(t0, -1.0), Vec2::new(t1, 1.0));
                assert_eq!(
                    scaled.on_its_tube(region, &scaled.bounding_box(region), crate::TUBE_PROOF_HALVINGS),
                    blend.on_its_tube(region, &blend.bounding_box(region), crate::TUBE_PROOF_HALVINGS),
                );
                assert!(scaled.rolls_same_ball(&scaled.clone()) && !scaled.rolls_same_ball(&blend));
                // The curve of the centres keeps the parameter of the surface, which on a scaled line is no length.
                let spine = scaled.spine().unwrap();
                for k in 0..=6 {
                    let u = t0 + (t1 - t0) * k as f64 / 6.0;
                    assert!(spine.eval(u).dist(scaled.circle(u).centre) < 1e-9, "at {u}");
                }
            }
        }
    }
}
