//! The loft surface: S(u, v) = Σⱼ Lⱼ(v) · Pⱼ(u) with Pⱼ(u) = Cⱼ(φⱼ(u)), j = 0 … n, the surface through a stack of
//! n + 1 pieces of curves, one per section. u runs along the pieces over [0, 1], v from section to section over the
//! nodes v₀ < … < vₙ.
//!
//! - **The pieces** ([`LoftSection`]): per section a curve (of a sketch, or an image of an edge between whose images
//!   a side is ruled) and the map φⱼ from u to its parameter
//!   ([`SectionMap`]), strictly monotone, affine or a monotone cubic. The map decides which point of a section belongs
//!   to which point of the next, so it decides the shape; where every section is smooth at a matched vertex, a cubic
//!   map gives both pieces beside it the same S_u there, and the side faces join tangentially.
//! - **The weights** ([`LoftBlend`]): the cardinal functions of the interpolation in v, Lⱼ(vᵢ) = δᵢⱼ, as B-spline
//!   functions over one shared knot vector: for two sections the lines of degree 1, so the surface is ruled; for more
//!   the cubic interpolation with simple knots at the nodes and natural ends (Lⱼ″ = 0 at v₀ and vₙ), C2 across every
//!   inner section. S(u, vⱼ) is the piece of section j.
//!
//! The curves of the sections stay exact, so the edges along the sections lie on the surface exactly. Like the sweep
//! surface the type computes from its parts:
//! derivatives in closed form by the chain rule (Faà di Bruno for Cⱼ ∘ φⱼ), boxes and cones by interval arithmetic
//! from those of the curves, the maps and the weights, which shrink with the region; nothing is sampled, and no
//! solver runs in an evaluation.
//!
//! Beyond u ∈ [0, 1] each map continues by the rule of the extension of a NURBS (a C2 transition, then a ray), beyond
//! [v₀, vₙ] each weight likewise; the natural ends and the lines of degree 1 have no bend there, so the surface runs
//! on along its tangents in v. The rule is linear in the data at the end, so the continuation of the sum is the sum of
//! the continuations. [`LoftSurface::straight_beyond`] gives the surface that runs straight on in u instead, from the
//! ends of a range that lies on it.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_numerics::{
    Box2, Box3, Comparison, Matrix, Range, Roots, Transform, UpperBound, Vec2, Vec3, Vector, compare_exact,
    compare_parameters, is_sliver, larger_exact, parameter_resolution_at, same_parameter, smaller_exact,
};

use crate::analytic_box::{box3, ranges3, segment};
use crate::approximation::{HigherDerivativeBounds, composed_bounds};
use crate::bernstein::{cone_of_ranges, derivative_coefficient_ranges, magnitude_of};
use crate::closed_form::SectionForm;
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{CurveDomain, Domain, DomainLimit, ParameterAxis, SurfaceSide};
use crate::eval::{CurveEval, DerivativeEnclosures, SurfaceEval};
use crate::knots::KnotVector;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::nurbs::{Extension, Nurbs, NurbsCurve};
use crate::pcurve::PCurve;
use crate::piece_memo::PieceMemo;
use crate::singularity::{
    C1_JOINT_ORDER, C2_JOINT_ORDER, Singularity, SingularityKind, across, canonical, lines_in, poles_in, seams_in,
};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// The largest slope of a cubic map at either end relative to the slope of its secant, (t_end − t_start) / 1: up to
/// it a cubic with these values and slopes at u = 0 and u = 1 is monotone (Fritsch and Carlson: the square [0, 3]² of
/// the relative slopes lies in the region of monotone cubics, which it touches only at its corner (3, 3), where the
/// derivative vanishes in the middle). Follows from the mathematics of the cubic.
const MONOTONE_SLOPE: f64 = 3.0;

/// The degree of the weights of a loft through three or more sections: cubic, the lowest degree of an interpolation
/// that is C2 across its nodes. Follows from the continuity every surface has within a face.
const INTERPOLATION_DEGREE: usize = 3;

/// The most weights whose derivatives at one v [`LoftBlend::with_derivatives_at`] keeps on the stack: eight, more
/// sections than the lofts of the parts have (two to four); a loft of more takes one allocation per evaluation. Depends
/// on nothing else.
const INLINE_WEIGHTS: usize = 8;

/// The map φ: [0, 1] → [t_start, t_end] from the parameter u of a loft surface to the parameter of the curve of one
/// section, strictly monotone; t_start > t_end where the piece runs against its curve. Beyond [0, 1] it continues by
/// the rule of the extension of a NURBS, of which a cubic over [0, 1] is one knot interval: an affine map as its line,
/// a cubic map with a C2 transition into a ray, regular as long as its derivative does not vanish
/// ([`SectionMap::regular_range`]).
///
/// The map is affine in the parameter of the curve, not in its arc length: a loft matches the points of two sections
/// in proportion to their parameters, and on lines and arcs that is the same as in proportion to their lengths.
///
/// Invariant: t_start ≠ t_end, both finite; a cubic has the slopes at both ends of the sign of t_end − t_start, each at
/// most [`MONOTONE_SLOPE`] times t_end − t_start, and not both that large: a monotone cubic whose derivative vanishes
/// nowhere in [0, 1]. Established by [`LoftSection::new`], which asserts it.
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionMap {
    /// t_start + (t_end − t_start) · u: the special case of `Hermite` with both slopes t_end − t_start, and its fast
    /// path.
    Affine {
        /// The parameter of the curve at u = 0.
        t_start: f64,
        /// The parameter of the curve at u = 1.
        t_end: f64,
    },
    /// The cubic with the values t_start and t_end and the slopes `slope_start` and `slope_end` at u = 0 and u = 1:
    /// t_start · h₀₀ + t_end · h₀₁ + slope_start · h₁₀ + slope_end · h₁₁ with the Hermite basis h₀₀ = 2u³ − 3u² + 1,
    /// h₀₁ = −2u³ + 3u², h₁₀ = u³ − 2u² + u, h₁₁ = u³ − u², monotone by its invariant.
    Hermite {
        /// The parameter of the curve at u = 0.
        t_start: f64,
        /// The parameter of the curve at u = 1.
        t_end: f64,
        /// dt/du at u = 0.
        slope_start: f64,
        /// dt/du at u = 1.
        slope_end: f64,
    },
}

/// Where a parameter u lies against the cubic of a [`SectionMap`] over [0, 1].
enum Place {
    /// Before 0, at s = −u ≥ 0 on the extension at the start.
    Before(f64),
    /// In [0, 1].
    Inside,
    /// Beyond 1, at s = u − 1 ≥ 0 on the extension at the end.
    Beyond(f64),
}

impl SectionMap {
    /// The map onto the parameter of a curve multiplied by `factor`: every value and slope times k, so that φ′(u) =
    /// k · φ(u) and the relative slopes of the invariant stay. E.g. the map of a section whose curve's parameter is a
    /// length a scaling multiplies.
    ///
    /// # Preconditions
    /// `factor` is positive and finite.
    ///
    /// # Cost
    /// O(1).
    pub fn scaled(&self, factor: f64) -> SectionMap {
        match *self {
            SectionMap::Affine { t_start, t_end } => SectionMap::Affine {
                t_start: t_start * factor,
                t_end: t_end * factor,
            },
            SectionMap::Hermite {
                t_start,
                t_end,
                slope_start,
                slope_end,
            } => SectionMap::Hermite {
                t_start: t_start * factor,
                t_end: t_end * factor,
                slope_start: slope_start * factor,
                slope_end: slope_end * factor,
            },
        }
    }

    /// The parameter of the curve at u = 0.
    pub fn t_start(&self) -> f64 {
        match *self {
            SectionMap::Affine { t_start, .. } | SectionMap::Hermite { t_start, .. } => t_start,
        }
    }

    /// The parameter of the curve at u = 1.
    pub fn t_end(&self) -> f64 {
        match *self {
            SectionMap::Affine { t_end, .. } | SectionMap::Hermite { t_end, .. } => t_end,
        }
    }

    /// The slopes dt/du at u = 0 and u = 1: for an affine map both t_end − t_start.
    pub fn slopes(&self) -> (f64, f64) {
        match *self {
            SectionMap::Affine { t_start, t_end } => (t_end - t_start, t_end - t_start),
            SectionMap::Hermite {
                slope_start, slope_end, ..
            } => (slope_start, slope_end),
        }
    }

    /// True for an affine map.
    pub fn is_affine(&self) -> bool {
        matches!(self, SectionMap::Affine { .. })
    }

    /// True if the map runs with the parameter of its curve: t_end > t_start.
    pub fn is_increasing(&self) -> bool {
        compare_exact(
            self.t_end(),
            self.t_start(),
            "the ends of a map as given, apart by its invariant",
        ) == Ordering::Greater
    }

    /// Asserts the invariant of the type.
    fn assert_valid(&self) {
        let (t_start, t_end) = (self.t_start(), self.t_end());
        assert!(
            t_start.is_finite()
                && t_end.is_finite()
                && compare_exact(t_start, t_end, "the ends of a map as given, checked as its invariant")
                    != Ordering::Equal,
            "a map of a section runs between two different finite parameters, got {self:?}"
        );
        if let SectionMap::Hermite {
            slope_start, slope_end, ..
        } = *self
        {
            let secant = t_end - t_start;
            let (alpha, beta) = (slope_start / secant, slope_end / secant);
            let within = |r: f64| {
                compare_exact(r, 0.0, "a relative slope as given, checked as the invariant") == Ordering::Greater
                    && compare_exact(r, MONOTONE_SLOPE, "a relative slope as given, checked as the invariant")
                        != Ordering::Greater
            };
            assert!(
                within(alpha)
                    && within(beta)
                    && compare_exact(
                        alpha + beta,
                        2.0 * MONOTONE_SLOPE,
                        "relative slopes as given, checked as the invariant",
                    ) == Ordering::Less,
                "a cubic map of a section has slopes in (0, {MONOTONE_SLOPE}] times its secant, not both at the bound, \
                 got {self:?}"
            );
        }
    }

    /// Where `u` lies against the cubic over [0, 1].
    fn place(u: f64) -> Place {
        if compare_exact(
            u,
            0.0,
            "a parameter against the end of the cubic, where the extension joins it C2",
        ) == Ordering::Less
        {
            return Place::Before(-u);
        }
        if compare_exact(
            u,
            1.0,
            "a parameter against the end of the cubic, where the extension joins it C2",
        ) == Ordering::Greater
        {
            return Place::Beyond(u - 1.0);
        }
        Place::Inside
    }

    /// The extensions of a cubic map at its start (s = −u, pointing outwards, D = −φ′(0)) and at its end (s = u − 1),
    /// with the data of the cubic there and the width 1 of its one knot interval; for an affine map its line, which
    /// has no bend and runs on for every s.
    fn extensions(&self) -> [Extension<f64>; 2] {
        let (t_start, t_end) = (self.t_start(), self.t_end());
        let (m0, m1) = self.slopes();
        let bend_start = -6.0 * t_start + 6.0 * t_end - 4.0 * m0 - 2.0 * m1;
        let bend_end = 6.0 * t_start - 6.0 * t_end + 2.0 * m0 + 4.0 * m1;
        [
            Extension::new(t_start, -m0, bend_start, 1.0),
            Extension::new(t_end, m1, bend_end, 1.0),
        ]
    }

    /// The parameter of the curve at `u` with its derivatives by u up to the third: in closed form over [0, 1], and
    /// beyond by the extension (see the type).
    ///
    /// # Parameters
    /// - `u`: the parameter of the loft surface.
    ///
    /// # Returns
    /// [φ, φ′, φ″, φ‴] at `u`; φ(0) = t_start and φ(1) = t_end exactly.
    ///
    /// # Preconditions
    /// `u` is finite and lies in [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// O(1); beyond [0, 1] a cubic map builds its extension, a square root at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    ///
    /// // From 2 down to 1: the piece runs against its curve.
    /// let map = SectionMap::Affine { t_start: 2.0, t_end: 1.0 };
    /// assert_eq!(map.derivatives(0.25), [1.75, -1.0, 0.0, 0.0]);
    /// ```
    pub fn derivatives(&self, u: f64) -> [f64; MAX_DERIVATIVE_ORDER + 1] {
        let (t_start, t_end) = (self.t_start(), self.t_end());
        if self.is_affine() {
            return [t_start * (1.0 - u) + t_end * u, t_end - t_start, 0.0, 0.0];
        }
        let (m0, m1) = self.slopes();
        match SectionMap::place(u) {
            Place::Inside => {
                let (u2, u3) = (u * u, u * u * u);
                let h = [
                    2.0 * u3 - 3.0 * u2 + 1.0,
                    -2.0 * u3 + 3.0 * u2,
                    u3 - 2.0 * u2 + u,
                    u3 - u2,
                ];
                let h1 = [
                    6.0 * u2 - 6.0 * u,
                    -6.0 * u2 + 6.0 * u,
                    3.0 * u2 - 4.0 * u + 1.0,
                    3.0 * u2 - 2.0 * u,
                ];
                let h2 = [12.0 * u - 6.0, -12.0 * u + 6.0, 6.0 * u - 4.0, 6.0 * u - 2.0];
                let h3 = [12.0, -12.0, 6.0, 6.0];
                let combine = |h: [f64; 4]| t_start * h[0] + t_end * h[1] + m0 * h[2] + m1 * h[3];
                [combine(h), combine(h1), combine(h2), combine(h3)]
            }
            Place::Before(s) => {
                let d = self.extensions()[0].at(s);
                [d[0], -d[1], d[2], -d[3]]
            }
            Place::Beyond(s) => self.extensions()[1].at(s),
        }
    }

    /// The parameter of the curve at `u`: [`SectionMap::derivatives`] without the derivatives, the same values.
    ///
    /// # Preconditions
    /// As for [`SectionMap::derivatives`].
    pub fn eval(&self, u: f64) -> f64 {
        self.derivatives(u)[0]
    }

    /// The range in u in which the map is regular, its derivative vanishing nowhere: everything for an affine map; for
    /// a cubic map as far as its extensions reach at both ends, where the domain of a surface built on it ends with
    /// [`DomainLimit::Folds`].
    ///
    /// # Returns
    /// The range, ±∞ at an end without a fold.
    ///
    /// # Cost
    /// O(1), a square root per end at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(SectionMap::Affine { t_start: 0.0, t_end: 3.0 }.regular_range(), Range::ALL);
    /// ```
    pub fn regular_range(&self) -> Range {
        if self.is_affine() {
            return Range::ALL;
        }
        let [start, end] = self.extensions();
        Range::new(-start.reach, 1.0 + end.reach)
    }

    /// The range of the parameter of the curve over [u0, u1]: the images of the ends, the map being monotone; an end at
    /// ±∞ maps to the end of the parameter in the direction of the map.
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// The range of t = φ(u).
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// Two evaluations of the map.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    /// use pm_numerics::Range;
    ///
    /// let map = SectionMap::Affine { t_start: 2.0, t_end: 1.0 };
    /// assert_eq!(map.image(0.0, 0.5), Range::new(1.5, 2.0));
    /// ```
    pub fn image(&self, u0: f64, u1: f64) -> Range {
        let sign = if self.is_increasing() { 1.0 } else { -1.0 };
        let at = |u: f64| if u.is_finite() { self.eval(u) } else { u * sign };
        Range::spanning(at(u0), at(u1))
    }

    /// The range of the derivative φ′ over [u0, u1]: over [0, 1] a quadratic, so its values at the ends and at its
    /// vertex; on the extensions φ′ is monotone over the transition and constant on the ray, so its values at the ends
    /// of those pieces.
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u, also −∞.
    /// - `u1`: its end, also ∞.
    ///
    /// # Returns
    /// The range of φ′, up to rounding exact.
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// O(1): at most seven evaluations of the map.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    /// use pm_numerics::Range;
    ///
    /// // Slopes 1 and 3 times the secant 2: the derivative runs from 2 down and up to 6.
    /// let map = SectionMap::Hermite { t_start: 0.0, t_end: 2.0, slope_start: 2.0, slope_end: 6.0 };
    /// let r = map.slope_range(0.0, 1.0);
    /// assert!(r.hi() == 6.0 && r.lo() > 0.0 && r.lo() < 2.0);
    /// ```
    pub fn slope_range(&self, u0: f64, u1: f64) -> Range {
        if self.is_affine() {
            return Range::point(self.t_end() - self.t_start());
        }
        let breaks = self.breaks().expect("a cubic map has pieces");
        // An end at infinity lies on a ray, whose slope is that where it begins.
        let lo = if u0.is_finite() {
            u0
        } else {
            smaller_exact(breaks[0], u1, "a place on a ray; a tie is that place")
        };
        let hi = if u1.is_finite() {
            u1
        } else {
            larger_exact(breaks[3], lo, "a place on a ray; a tie is that place")
        };
        let slope = |u: f64| self.derivatives(u)[1];
        let mut range = Range::spanning(slope(lo), slope(hi));
        let inside = |u: f64| {
            compare_exact(u, lo, "a place of the map against an end of the range asked") == Ordering::Greater
                && compare_exact(u, hi, "a place of the map against an end of the range asked") == Ordering::Less
        };
        for b in breaks {
            if inside(b) {
                range = range.union(Range::point(slope(b)));
            }
        }
        // The vertex of the quadratic φ′ = A·u² + B·u + C over [0, 1], at −B / (2A).
        let (t_start, t_end) = (self.t_start(), self.t_end());
        let (m0, m1) = self.slopes();
        let a = -6.0 * (t_end - t_start) + 3.0 * m0 + 3.0 * m1;
        let b = 6.0 * (t_end - t_start) - 4.0 * m0 - 2.0 * m1;
        if compare_exact(a, 0.0, "a coefficient as computed: only exactly 0 has no vertex") != Ordering::Equal {
            let vertex = -b / (2.0 * a);
            let on_cubic = compare_exact(vertex, 0.0, "the vertex against the ends of the cubic") == Ordering::Greater
                && compare_exact(vertex, 1.0, "the vertex against the ends of the cubic") == Ordering::Less;
            if on_cubic && inside(vertex) {
                range = range.union(Range::point(slope(vertex)));
            }
        }
        range
    }

    /// Bounds of |φ⁽ᵏ⁾| over [u0, u1] for k = 1 … 4 (entry k − 1), on ranges rounded outward from the numbers that
    /// define the map: over [0, 1] the hulls of the coefficients of the hodographs of the cubic in Bernstein form (t_start,
    /// t_start + m₀/3, t_end − m₁/3, t_end), cut to the part ([`derivative_coefficient_ranges`]); beyond, the extension
    /// B + D s + E φ(s) at the distance s from the end: over the transition (s ≤ ℓ) the derivatives D + E φ′, E φ″ and
    /// E φ‴ with φ′ = s − s²/(2ℓ) rising and φ″ = 1 − s/ℓ falling, so their values at the ends of the part bound them,
    /// and φ‴ = −1/ℓ; on the ray D + E ℓ/2 and nothing above. φ⁗ is zero on every piece and ∞ where a break lies
    /// within the range, at which φ‴ jumps (see [`CurveEval::derivative_bounds_to_fourth`]).
    ///
    /// The bounds of the higher derivatives of a loft surface ([`SurfaceEval::higher_derivative_bounds`]).
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// The four bounds, rounded up.
    ///
    /// # Preconditions
    /// u0 ≤ u1, both finite; [u0, u1] lies in [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// O(1): a few dozen operations on ranges.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    /// use pm_numerics::UpperBound;
    ///
    /// let map = SectionMap::Affine { t_start: 2.0, t_end: 1.0 };
    /// assert_eq!(map.derivative_bounds_to_fourth(0.0, 1.0), [1.0, 0.0, 0.0, 0.0].map(UpperBound::new));
    /// ```
    pub fn derivative_bounds_to_fourth(&self, u0: f64, u1: f64) -> [UpperBound; 4] {
        let point = Range::point;
        let (t_start, t_end) = (point(self.t_start()), point(self.t_end()));
        let zero = UpperBound::ZERO;
        if self.is_affine() {
            return [
                UpperBound::new(t_end.minus(t_start).largest_magnitude()),
                zero,
                zero,
                zero,
            ];
        }
        let breaks = self.breaks().expect("a cubic map has pieces");
        let mut bounds = [zero; 4];
        let mut take = |k: usize, r: Range| bounds[k] = bounds[k].larger(UpperBound::new(r.largest_magnitude()));
        let order = |a: f64, b: f64| compare_exact(a, b, "a place of the map against an end of the range asked");
        // The cubic over [0, 1].
        let (lo, hi) = (
            larger_exact(u0, 0.0, "the part of the range on the cubic; a tie changes nothing"),
            smaller_exact(u1, 1.0, "the part of the range on the cubic; a tie changes nothing"),
        );
        if order(lo, hi) != Ordering::Greater {
            let (m0, m1) = self.slopes();
            let third = point(1.0).over(point(3.0));
            let control = [
                [t_start],
                [t_start.plus(point(m0).times(third))],
                [t_end.minus(point(m1).times(third))],
                [t_end],
            ];
            derivative_coefficient_ranges::<1, 4>(&control, (0.0, 1.0), (lo, hi), |k, c| {
                if k > 0 {
                    for r in c {
                        take(k - 1, r[0]);
                    }
                }
            });
        }
        // The extensions, at s = −u before 0 and s = u − 1 beyond 1.
        for (side, extension) in self.extensions().into_iter().enumerate() {
            let (sa, sb) = if side == 0 {
                (
                    larger_exact(-u1, 0.0, "a distance on the extension; a tie changes nothing"),
                    -u0,
                )
            } else {
                (
                    larger_exact(u0 - 1.0, 0.0, "a distance on the extension; a tie changes nothing"),
                    u1 - 1.0,
                )
            };
            if order(sa, sb) == Ordering::Greater {
                continue;
            }
            let (d, e, ell) = (point(extension.outward), point(extension.bend), point(extension.length));
            let transition_end = smaller_exact(
                sb,
                extension.length,
                "the part on the transition; a tie changes nothing",
            );
            if order(sa, transition_end) != Ordering::Greater {
                let rise = |s: f64| point(s).minus(point(s).times(point(s)).over(point(2.0).times(ell)));
                let fall = |s: f64| point(1.0).minus(point(s).over(ell));
                take(0, d.plus(e.times(rise(sa).union(rise(transition_end)))));
                take(1, e.times(fall(sa).union(fall(transition_end))));
                take(2, e.over(ell));
            }
            if order(sb, extension.length) == Ordering::Greater {
                take(0, d.plus(e.times(ell.over(point(2.0)))));
            }
        }
        let inside = breaks
            .into_iter()
            .any(|b| order(b, u0) == Ordering::Greater && order(b, u1) == Ordering::Less);
        bounds[3] = if inside { UpperBound::INFINITY } else { zero };
        bounds
    }

    /// The parameter u at which the map reaches the parameter `t` of the curve: in closed form for an affine map and on
    /// the rays of the extensions of a cubic one, otherwise the root of φ(u) − t on the piece of the map that reaches
    /// t ([`Roots::find_in`]), which brackets it, the map being monotone.
    ///
    /// # Parameters
    /// - `t`: the parameter of the curve, also ±∞ where the map is regular to infinity.
    ///
    /// # Returns
    /// u with φ(u) = t, within the parameter resolution of t over φ′; exactly 0 at t_start and 1 at t_end.
    ///
    /// # Preconditions
    /// `t` is not NaN and lies in the image of [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// O(1) where the closed form holds; otherwise the steps of the root search, a few evaluations of the cubic.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    ///
    /// let map = SectionMap::Hermite { t_start: 0.0, t_end: 2.0, slope_start: 1.0, slope_end: 3.0 };
    /// let u = map.inverse(0.7);
    /// assert!((map.eval(u) - 0.7).abs() < 1e-12);
    /// ```
    pub fn inverse(&self, t: f64) -> f64 {
        let (t_start, t_end) = (self.t_start(), self.t_end());
        if self.is_affine() {
            return (t - t_start) / (t_end - t_start);
        }
        let sign = if self.is_increasing() { 1.0 } else { -1.0 };
        if !t.is_finite() {
            return t * sign;
        }
        let along = |a: f64, b: f64| {
            compare_exact(
                a * sign,
                b * sign,
                "parameters of the curve in the direction of a monotone map, whose order is the order of u",
            )
        };
        match (along(t, t_start), along(t, t_end)) {
            (Ordering::Equal, _) => 0.0,
            (_, Ordering::Equal) => 1.0,
            (Ordering::Greater, Ordering::Less) => self.root(t, 0.0, 1.0),
            (Ordering::Less, _) => -self.inverse_beyond(0, t),
            (_, Ordering::Greater) => 1.0 + self.inverse_beyond(1, t),
        }
    }

    /// The s ≥ 0 on the extension at `end` (0 the start, 1 the end) at which the map reaches `t`: the root over the
    /// transition, or the closed form on the ray beyond it, φ = B + s · D + (ℓ²/3 + (s − ℓ) · ℓ/2) · E.
    fn inverse_beyond(&self, end: usize, t: f64) -> f64 {
        let e = self.extensions()[end];
        let ell = e.length;
        let at = |s: f64| e.at(s)[0];
        let transition = Self::regular_transition(&e);
        let sign = if (end == 1) == self.is_increasing() { 1.0 } else { -1.0 };
        let within = compare_exact(
            t * sign,
            at(transition) * sign,
            "a parameter of the curve against the end of the transition, in the direction of the extension",
        ) != Ordering::Greater;
        if within {
            let f = |s: f64| {
                let d = e.at(s);
                (d[0] - t, d[1])
            };
            return Roots::find_in(f, 0.0, transition, parameter_resolution_at(t.abs()))
                .expect("a monotone transition brackets its image, and the map is finite");
        }
        assert!(
            !e.reach.is_finite(),
            "the parameter {t} lies beyond the regular range of the map {self:?}"
        );
        ell + (t - at(ell)) / (e.outward + e.bend * (ell / 2.0))
    }

    /// The s at which the regular part of the transition of the extension `e` ends: the end ℓ of the transition, or the
    /// reach where the extension folds within it. The reach of an extension that folds is never longer than its
    /// transition, so beyond this s the extension is regular for every s or not at all.
    fn regular_transition(e: &Extension<f64>) -> f64 {
        smaller_exact(
            e.length,
            e.reach,
            "the end of the transition and the reach of the extension, the nearer of which ends its regular part",
        )
    }

    /// The range of the parameter of the curve over the regular range in u ([`SectionMap::regular_range`]): at an end
    /// that folds the image of its reach on the extension, with the bits at which [`SectionMap::inverse`] ends the
    /// regular part; ±∞ in the direction of the map at an end that never folds.
    ///
    /// # Cost
    /// O(1), a square root per end at most.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    /// use pm_numerics::Range;
    ///
    /// assert_eq!(SectionMap::Affine { t_start: 2.0, t_end: 1.0 }.regular_image(), Range::ALL);
    /// ```
    pub fn regular_image(&self) -> Range {
        let sign = if self.is_increasing() { 1.0 } else { -1.0 };
        let [start, end] = self.extensions();
        let reached = |e: &Extension<f64>, outward: f64| {
            if e.reach.is_finite() {
                e.at(Self::regular_transition(e))[0]
            } else {
                outward * f64::INFINITY
            }
        };
        Range::spanning(reached(&start, -sign), reached(&end, sign))
    }

    /// The root of φ(u) − t on [a, b], where the map brackets t.
    fn root(&self, t: f64, a: f64, b: f64) -> f64 {
        let f = |u: f64| {
            let d = self.derivatives(u);
            (d[0] - t, d[1])
        };
        Roots::find_in(f, a, b, parameter_resolution_at(t.abs()))
            .expect("a monotone map brackets its image, and the map is finite")
    }

    /// The places in u where the map changes its piece: 0 and 1 for a cubic, and the ends of the transitions of its
    /// extensions; none for an affine map, which is one line. Boundaries of the spans of a surface on it.
    fn breaks(&self) -> Option<[f64; 4]> {
        if self.is_affine() {
            return None;
        }
        let [start, end] = self.extensions();
        Some([-start.length, 0.0, 1.0, 1.0 + end.length])
    }

    /// True if the two maps are the same within the parameter resolution of each of their numbers, an affine map the
    /// same as a cubic with both slopes its secant: e.g. the maps of a section and its translate, which a loft between
    /// them takes for an extrusion.
    ///
    /// # Parameters
    /// - `other`: the other map.
    ///
    /// # Returns
    /// True if the ends and the slopes agree within the parameter resolution ([`same_parameter`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionMap;
    ///
    /// let affine = SectionMap::Affine { t_start: 1.0, t_end: 3.0 };
    /// let cubic = SectionMap::Hermite { t_start: 1.0, t_end: 3.0, slope_start: 2.0, slope_end: 2.0 };
    /// assert!(affine.same_as(&cubic));
    /// ```
    pub fn same_as(&self, other: &SectionMap) -> bool {
        let (a, b) = (self.slopes(), other.slopes());
        same_parameter(self.t_start(), other.t_start())
            && same_parameter(self.t_end(), other.t_end())
            && same_parameter(a.0, b.0)
            && same_parameter(a.1, b.1)
    }
}

/// One section of a loft as the surface reads it: a piece of a curve, Pⱼ(u) = Cⱼ(φⱼ(u)) with the map φ from the
/// parameter u of the surface to the parameter of the curve, or a point, Pⱼ(u) = A for every u, a section whose curve
/// has shrunk to one point (the apex of a loft that ends in a point); beyond the ends of a range a piece may run straight
/// on ([`LoftSurface::straight_beyond`]). The surface reads its sections only through the
/// methods of this type.
///
/// Invariant: the map of a piece is valid ([`SectionMap`]); a point is finite. Established by [`LoftSection::new`]
/// and [`LoftSection::of_point`]. The curve of a piece is any curve; it gives the fourth derivative of the piece where
/// it has its own in closed form ([`Curve::has_fourth_derivative`]).
///
/// # Cost
/// The curve (cheap to clone) and the map, about 170 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftSection {
    shape: SectionShape,
}

/// What a section of a loft is ([`LoftSection`]).
#[derive(Clone, Debug, PartialEq)]
enum SectionShape {
    /// A piece of a curve.
    Piece(CurvePiece),
    /// A piece of a curve over a range, straight beyond its ends.
    Straight(StraightPiece),
    /// A point.
    Point(Vec3),
}

/// A piece of a curve as a section of a loft: the curve and the map from u to its parameter.
///
/// Invariant: that of a piece in [`LoftSection`]. Established by [`LoftSection::new`].
#[derive(Clone, Debug, PartialEq)]
struct CurvePiece {
    curve: Curve,
    map: SectionMap,
}

impl LoftSection {
    /// Enclose C″ through C⁽⁴⁾ about the middle of u. The two lower rows stay unbounded until filled
    /// by the caller. Requires u in the section domain. Empty where the section has no derivative bounds.
    fn higher_terms(&self, u: Range) -> Option<SectionTerms> {
        let bounds = self.derivative_bounds_to_fourth(u.lo(), u.hi())?;
        let [_, b2, b3, b4] = bounds;
        let um = u.middle();
        let hu = u.reach_from(um);
        let at = self.derivatives(um, MAX_DERIVATIVE_ORDER);
        Some(SectionTerms {
            bounds,
            rows: [
                [Range::ALL; 3],
                [Range::ALL; 3],
                Range::centred_coordinates(Some(at[2]), b2, b3, hu),
                Range::centred_coordinates(Some(at[3]), b3, b4, hu),
                Range::centred_coordinates(None, b4, UpperBound::INFINITY, hu),
            ],
        })
    }

    /// The piece of `curve` that `map` runs through.
    ///
    /// # Parameters
    /// - `curve`: the curve of the section.
    /// - `map`: the map from u to the parameter of the curve.
    ///
    /// # Returns
    /// The section.
    ///
    /// # Preconditions
    /// Those of the invariant of the type.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let section = LoftSection::new(edge, SectionMap::Affine { t_start: 0.0, t_end: 2.0 });
    /// assert_eq!(section.point(0.5), Vec3::new(1.0, 0.0, 0.0));
    /// ```
    pub fn new(curve: Curve, map: SectionMap) -> LoftSection {
        map.assert_valid();
        LoftSection {
            shape: SectionShape::Piece(CurvePiece { curve, map }),
        }
    }

    /// The section that is the point `point` for every u: where a loft begins or ends in a point.
    ///
    /// # Parameters
    /// - `point`: the point.
    ///
    /// # Returns
    /// The section.
    ///
    /// # Preconditions
    /// `point` is finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::LoftSection;
    /// use pm_numerics::Vec3;
    ///
    /// let apex = LoftSection::of_point(Vec3::new(0.0, 0.0, 3.0));
    /// assert_eq!((apex.point(0.25), apex.derivatives(0.25, 1)[1]), (Vec3::new(0.0, 0.0, 3.0), Vec3::ZERO));
    /// assert!(apex.curve().is_none() && apex.as_point().is_some());
    /// ```
    pub fn of_point(point: Vec3) -> LoftSection {
        assert!(point.is_finite(), "the point of a section is finite, got {point:?}");
        LoftSection {
            shape: SectionShape::Point(point),
        }
    }

    /// The curve of a piece; empty for a point.
    pub fn curve(&self) -> Option<&Curve> {
        match &self.shape {
            SectionShape::Piece(p) => Some(&p.curve),
            SectionShape::Straight(p) => Some(&p.piece.curve),
            SectionShape::Point(_) => None,
        }
    }

    /// The map from u to the parameter of the curve of a piece; empty for a point.
    pub fn map(&self) -> Option<&SectionMap> {
        match &self.shape {
            SectionShape::Piece(p) => Some(&p.map),
            SectionShape::Straight(p) => Some(&p.piece.map),
            SectionShape::Point(_) => None,
        }
    }

    /// The point of a section that is one; empty for a piece of a curve.
    pub fn as_point(&self) -> Option<Vec3> {
        match self.shape {
            SectionShape::Piece(_) | SectionShape::Straight(_) => None,
            SectionShape::Point(a) => Some(a),
        }
    }

    /// The point Pⱼ(u) = C(φ(u)).
    ///
    /// # Parameters
    /// - `u`: the parameter of the surface.
    ///
    /// # Returns
    /// The point of the curve at φ(u).
    ///
    /// # Preconditions
    /// `u` is finite and lies in the domain of the section ([`LoftSection::domain`]).
    ///
    /// # Cost
    /// One evaluation of the map and of the curve.
    pub fn point(&self, u: f64) -> Vec3 {
        match &self.shape {
            SectionShape::Piece(p) => p.point(u),
            SectionShape::Straight(p) => p.point(u),
            SectionShape::Point(a) => *a,
        }
    }

    /// The point Pⱼ(u) and its derivatives by u up to `order`, by the rule of Faà di Bruno with the derivatives f of
    /// the map and c of the curve: P′ = c′ f′, P″ = c″ f′² + c′ f″, P‴ = c‴ f′³ + 3 c″ f′ f″ + c′ f‴.
    ///
    /// # Parameters
    /// - `u`: the parameter of the surface.
    /// - `order`: the highest order wanted; the slots above it are zero.
    ///
    /// # Returns
    /// [P, P′, P″, P‴] at `u`; the point has the bits of [`LoftSection::point`].
    ///
    /// # Preconditions
    /// As for [`LoftSection::point`]; `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// One evaluation of the map and of the derivatives of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// // Along a line under a map from 3 down to 1: P′ is the direction times φ′ = −2.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    /// let p = LoftSection::new(line, SectionMap::Affine { t_start: 3.0, t_end: 1.0 }).derivatives(0.5, 2);
    /// assert_eq!((p[0], p[1], p[2]), (Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, -2.0, 0.0), Vec3::ZERO));
    /// ```
    pub fn derivatives(&self, u: f64, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
        match &self.shape {
            SectionShape::Piece(p) => p.derivatives(u, order),
            SectionShape::Straight(p) => p.derivatives(u, order),
            SectionShape::Point(a) => {
                let mut d = [Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1];
                d[0] = *a;
                d
            }
        }
    }

    /// The fourth derivative Pⱼ⁗(u), one order above [`LoftSection::derivatives`], by the same rule: P⁗ = c⁗ f′⁴ +
    /// 6 c‴ f′² f″ + c″ (3 f″² + 4 f′ f‴), the map being at most cubic piece by piece, f⁗ = 0.
    ///
    /// # Parameters
    /// - `u`: the parameter of the surface.
    ///
    /// # Returns
    /// The fourth derivative, 0 for a point; empty where the curve has no fourth derivative in closed form (a curve on
    /// a surface that has none: [`LoftSection::has_fourth_derivative`]). At a break of a cubic map, where its
    /// third derivative jumps, that of the side [`SectionMap::derivatives`] takes there.
    ///
    /// # Preconditions
    /// As for [`LoftSection::point`].
    ///
    /// # Cost
    /// One evaluation of the map, of the derivatives of the curve and of its fourth one.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// // A unit circle run through at twice its parameter: the radius vector, times 2⁴.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0));
    /// let section = LoftSection::new(circle, SectionMap::Affine { t_start: 0.0, t_end: 2.0 });
    /// assert!(section.fourth_derivative(0.0).expect("a closed form").dist(Vec3::X * 16.0) < 1e-14);
    /// ```
    pub fn fourth_derivative(&self, u: f64) -> Option<Vec3> {
        match &self.shape {
            SectionShape::Piece(p) => p.fourth_derivative(u),
            SectionShape::Straight(p) => p.fourth_derivative(u),
            SectionShape::Point(_) => Some(Vec3::ZERO),
        }
    }

    /// Whether the section has its fourth derivative in closed form ([`LoftSection::fourth_derivative`]): a point
    /// always, a piece where its curve has ([`Curve::has_fourth_derivative`]). A property of the definition, the same
    /// for every u.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// assert!(LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 1.0 }).has_fourth_derivative());
    /// assert!(LoftSection::of_point(Vec3::ZERO).has_fourth_derivative());
    /// ```
    pub fn has_fourth_derivative(&self) -> bool {
        match &self.shape {
            SectionShape::Piece(p) => p.curve.has_fourth_derivative(),
            SectionShape::Straight(p) => p.piece.curve.has_fourth_derivative(),
            SectionShape::Point(_) => true,
        }
    }

    /// The box of the curve over the image of [u0, u1] under the map, which is the range of the parameters between the
    /// images of the ends, the map being monotone.
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// A box that holds Pⱼ(u) for every u in [u0, u1], as conservative as that of the curve.
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in the domain of the section.
    ///
    /// # Cost
    /// Two evaluations of the map and the box of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let section = LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 4.0 });
    /// let b = section.bounding_box(0.25, 0.5);
    /// assert_eq!((b.min, b.max), (Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0)));
    /// ```
    pub fn bounding_box(&self, u0: f64, u1: f64) -> Box3 {
        match &self.shape {
            SectionShape::Piece(p) => p.bounding_box(u0, u1),
            SectionShape::Straight(p) => p.bounding_box(u0, u1),
            SectionShape::Point(a) => Box3::from_point(*a),
        }
    }

    /// A range that surely contains d · Pⱼ(u) over [u0, u1]: the extent of the curve along d over the image of the
    /// range under the map ([`CurveEval::extent_along`]).
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    /// - `d`: the direction to measure along.
    ///
    /// # Returns
    /// The range of d · Pⱼ.
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in the domain of the section.
    ///
    /// # Cost
    /// Two evaluations of the map and the extent of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // The line along x over 4 units, measured along (1, 1, 0): over the second quarter of u from 1 to 2.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let section = LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 4.0 });
    /// assert_eq!(section.extent_along(0.25, 0.5, Vec3::new(1.0, 1.0, 0.0)), Range::new(1.0, 2.0));
    /// ```
    pub fn extent_along(&self, u0: f64, u1: f64, d: Vec3) -> Range {
        match &self.shape {
            SectionShape::Piece(p) => p.extent_along(u0, u1, d),
            SectionShape::Straight(p) => p.extent_along(u0, u1, d),
            SectionShape::Point(a) => Range::point(a.dot(d)),
        }
    }

    /// The ranges of the coordinates of P′ = C′(φ) · φ′ over [u0, u1]: the derivative box of the curve over the image
    /// ([`CurveEval::derivative_box`]) times the range of φ′, by interval arithmetic.
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// The ranges of the coordinates x, y, z of P′.
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in the domain of the section.
    ///
    /// # Cost
    /// The derivative box of the curve and the range of the slope of the map.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A line run backwards over 4 units of its parameter: P′ = −4 · x.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let section = LoftSection::new(line, SectionMap::Affine { t_start: 4.0, t_end: 0.0 });
    /// assert_eq!(section.derivative_ranges(0.0, 1.0)[0], Range::point(-4.0));
    /// ```
    pub fn derivative_ranges(&self, u0: f64, u1: f64) -> [Range; 3] {
        match &self.shape {
            SectionShape::Piece(p) => p.derivative_ranges(u0, u1),
            SectionShape::Straight(p) => p.derivative_ranges(u0, u1),
            SectionShape::Point(_) => [Range::point(0.0); 3],
        }
    }

    /// Bounds of |Pⱼ⁽ᵏ⁾| over [u0, u1] for k = 1 … 4 (entry k − 1) of the piece Pⱼ = C ∘ φ, by the rule of Faà di Bruno
    /// ([`composed_bounds`]) with the bounds of the curve over the image of the range
    /// ([`CurveEval::derivative_bounds_to_fourth`]) and of the map ([`SectionMap::derivative_bounds_to_fourth`]). ∞ in
    /// the fourth where the curve or the map may jump in its third derivative.
    /// Empty where the curve has no bounds.
    ///
    /// The bounds of the higher derivatives of a loft surface ([`SurfaceEval::higher_derivative_bounds`]).
    ///
    /// # Parameters
    /// - `u0`: the start of the range of u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// The four bounds, conservative.
    ///
    /// # Preconditions
    /// u0 ≤ u1, both finite; [u0, u1] lies in the domain of the section.
    ///
    /// # Cost
    /// That of the bounds of the curve and of the map.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::{UpperBound, Vec3};
    ///
    /// // A segment of length 2 at unit speed: |P′| = 2, nothing above.
    /// let section = LoftSection::new(
    ///     Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     SectionMap::Affine { t_start: 0.0, t_end: 2.0 },
    /// );
    /// assert_eq!(section.derivative_bounds_to_fourth(0.0, 1.0), Some([2.0, 0.0, 0.0, 0.0].map(UpperBound::new)));
    /// ```
    pub fn derivative_bounds_to_fourth(&self, u0: f64, u1: f64) -> Option<[UpperBound; 4]> {
        match &self.shape {
            SectionShape::Piece(p) => p.derivative_bounds_to_fourth(u0, u1),
            SectionShape::Straight(p) => p.derivative_bounds_to_fourth(u0, u1),
            SectionShape::Point(_) => Some([UpperBound::ZERO; 4]),
        }
    }

    /// True if the section closes in u with the period 1, Pⱼ(u + 1) = Pⱼ(u): a piece that is a whole period of a closed
    /// curve under an affine map, or a point, which is the same point for every u. The surface closes in u where every
    /// section does. The length of the range of a piece against the period within the parameter resolution: the
    /// creator puts the end a period after the start, which only the rounding of that sum moves.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, LoftSection, SectionMap};
    /// use pm_numerics::Vec3;
    ///
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0));
    /// let whole = SectionMap::Affine { t_start: 0.5, t_end: 0.5 + std::f64::consts::TAU };
    /// assert!(LoftSection::new(circle.clone(), whole).is_ring());
    /// assert!(!LoftSection::new(circle, SectionMap::Affine { t_start: 0.0, t_end: 3.0 }).is_ring());
    /// assert!(LoftSection::of_point(Vec3::Z).is_ring());
    /// ```
    pub fn is_ring(&self) -> bool {
        match &self.shape {
            SectionShape::Piece(p) => p.is_ring(),
            SectionShape::Straight(_) => false,
            SectionShape::Point(_) => true,
        }
    }

    /// The part of [u0, u1] in which the section is defined and regular, with the reason at each end where it ends: the
    /// regular range of the map ([`DomainLimit::Folds`]) and the domain of the curve over the image, mapped back.
    ///
    /// # Parameters
    /// - `u0`: the start of the request in u.
    /// - `u1`: its end.
    ///
    /// # Returns
    /// The domain in u, within the request; empty with its reasons where nothing of the request is regular.
    ///
    /// # Preconditions
    /// u0 ≤ u1, neither is NaN.
    ///
    /// # Cost
    /// The domain of the curve and at most two inverses of the map.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftSection, SectionMap};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A line under an affine map is defined everywhere.
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let d = LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 1.0 }).domain(-5.0, 5.0);
    /// assert_eq!((d.range, d.start, d.end), (Some(Range::new(-5.0, 5.0)), None, None));
    /// ```
    pub fn domain(&self, u0: f64, u1: f64) -> CurveDomain {
        match &self.shape {
            SectionShape::Piece(p) => p.domain(u0, u1),
            SectionShape::Straight(p) => p.domain(u0, u1),
            SectionShape::Point(_) => CurveDomain {
                range: Range::checked(u0, u1),
                start: None,
                end: None,
            },
        }
    }

    /// The same section under the similarity `t`, a reflection allowed: a piece of a curve as the image of its curve
    /// with the map onto its parameter scaled by its factor ([`CurveEval::similar`], [`SectionMap::scaled`]), a point
    /// moved; at the same u.
    ///
    /// # Returns
    /// The section whose points are those of this one under `t`. Empty where the curve has no image.
    ///
    /// # Cost
    /// The image of the curve.
    pub fn similar(&self, t: &Transform) -> Option<LoftSection> {
        Some(LoftSection {
            shape: match &self.shape {
                SectionShape::Piece(p) => SectionShape::Piece(p.similar(t)?),
                SectionShape::Straight(p) => SectionShape::Straight(StraightPiece::new(p.piece.similar(t)?, p.range)),
                SectionShape::Point(a) => SectionShape::Point(t.apply_point(*a)),
            },
        })
    }

    /// The range of u beyond which the section is not evaluated: the ends of the curve beyond which it is not
    /// ([`Curve::held_about`] the image of [0, 1], over which a section is evaluated) mapped back to u, unbounded where
    /// the curve goes on. An end of the curve beyond the image of the regular range of the map is held at the end of
    /// that image, where the domain of the section ends before it. A point is held everywhere.
    ///
    /// # Cost
    /// O(1) where the held range of the curve is.
    pub fn held_range(&self) -> Range {
        match &self.shape {
            SectionShape::Piece(p) => p.held_range(),
            SectionShape::Straight(_) | SectionShape::Point(_) => Range::ALL,
        }
    }

    /// The range of u about `over` over which the section runs once around its curve at most: `over`, continued on both
    /// sides by equal shares of what the parameter of a periodic curve has left of its period, up to where the map is
    /// regular. Beyond it the section comes back to the points it has in it, though u has no period. All of u for a
    /// piece of a curve that does not close, for one that runs straight on and for a point.
    ///
    /// # Parameters
    /// - `over`: the range of u that is kept whole, e.g. that of a face.
    ///
    /// # Returns
    /// The range, which holds `over`; `over` itself where it runs around the curve already.
    ///
    /// # Preconditions
    /// `over` is finite and lies in [`SectionMap::regular_range`].
    ///
    /// # Cost
    /// Two evaluations and two inverses of the map for a piece of a periodic curve, otherwise O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, LoftSection, SectionMap};
    /// use pm_numerics::Range;
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// // A quarter of a circle over [0, 1]: three more quarters are left, 1.5 on each side.
    /// let circle = Curve::Circle(Circle::new(Frame::WORLD, 2.0));
    /// let quarter = LoftSection::new(circle, SectionMap::Affine { t_start: 0.0, t_end: FRAC_PI_2 });
    /// let turn = quarter.one_turn(Range::new(0.0, 1.0));
    /// assert!((turn.lo() + 1.5).abs() < 1e-12 && (turn.hi() - 2.5).abs() < 1e-12);
    /// ```
    pub fn one_turn(&self, over: Range) -> Range {
        let SectionShape::Piece(piece) = &self.shape else {
            return Range::ALL;
        };
        let Some(period) = piece.curve.period() else {
            return Range::ALL;
        };
        let image = piece.map.image(over.lo(), over.hi());
        let share = larger_exact(
            (period - (image.hi() - image.lo())) / 2.0,
            0.0,
            "what is left of a period on each side, nothing where the range covers it",
        );
        let at = |t: f64| piece.map.inverse(piece.held(t));
        Range::spanning(at(image.lo() - share), at(image.hi() + share)).union(over)
    }

    /// The boundaries of the spans of the section strictly inside (u0, u1), in no particular order, appended to `out`
    /// ([`CurvePiece::inner_bounds`]); none for a point, which is one span.
    fn inner_bounds(&self, u0: f64, u1: f64, out: &mut Vec<f64>) {
        match &self.shape {
            SectionShape::Piece(p) => p.inner_bounds(u0, u1, out),
            SectionShape::Straight(p) => p.inner_bounds(u0, u1, out),
            SectionShape::Point(_) => {}
        }
    }

    /// The places in u over [u0, u1] at which a derivative of the section may jump, each with the order of the lowest
    /// such derivative, appended to `out` ([`CurvePiece::joints`], [`StraightPiece::joints`]); none for a point.
    fn joints(&self, u0: f64, u1: f64, out: &mut Vec<(f64, usize)>) {
        match &self.shape {
            SectionShape::Piece(p) => p.joints(u0, u1, out),
            SectionShape::Straight(p) => p.joints(u0, u1, out),
            SectionShape::Point(_) => {}
        }
    }

    /// The span of the section that holds `u` ([`CurvePiece::span_at`]); all of u for a point.
    fn span_at(&self, u: f64) -> (f64, f64) {
        match &self.shape {
            SectionShape::Piece(p) => p.span_at(u),
            SectionShape::Straight(p) => p.span_at(u),
            SectionShape::Point(_) => (f64::NEG_INFINITY, f64::INFINITY),
        }
    }

    /// Whether this section over `own` and `other` over `theirs` are one map ([`LoftSurface::is_one_map_over`]):
    /// equal sections, or the same piece of a curve, which each evaluates over its range: a piece everywhere, a piece
    /// run straight on where the range lies between the ends of its rays.
    fn is_one_map_over(&self, other: &LoftSection, [own, theirs]: [Range; 2]) -> bool {
        if self == other {
            return true;
        }
        match (self.piece_over(own), other.piece_over(theirs)) {
            (Some(a), Some(b)) => a == b,
            _ => false,
        }
    }

    /// The section over `range` in closed form ([`SectionForm`]); none where its curve or its map has none there, and
    /// where the range reaches over the end at which a ray begins.
    ///
    /// # Preconditions
    /// `range` is finite, has a width and lies in the domain of the section.
    pub(crate) fn form_over(&self, range: Range) -> Option<SectionForm> {
        let on_piece = |p: &CurvePiece| SectionForm::of_piece(&p.curve, &p.map, range);
        match &self.shape {
            SectionShape::Piece(p) => on_piece(p),
            SectionShape::Straight(p) => {
                let parts = p.parts(range.lo(), range.hi());
                let on_ray = |end: usize| SectionForm::of_ray(p.end(end), p.rays[end]);
                match (parts.inside, parts.rays) {
                    (Some(_), [None, None]) => on_piece(&p.piece),
                    (None, [Some(_), None]) => Some(on_ray(0)),
                    (None, [None, Some(_)]) => Some(on_ray(1)),
                    _ => None,
                }
            }
            SectionShape::Point(point) => Some(SectionForm::of_point(*point)),
        }
    }

    /// The piece the section evaluates over all of `range`: its piece, also where it runs straight on beyond ends
    /// between which `range` lies; empty for a point and for a range that reaches a ray.
    fn piece_over(&self, range: Range) -> Option<&CurvePiece> {
        match &self.shape {
            SectionShape::Piece(p) => Some(p),
            SectionShape::Straight(p) => {
                (p.ray_at(range.lo()).is_none() && p.ray_at(range.hi()).is_none()).then_some(&p.piece)
            }
            SectionShape::Point(_) => None,
        }
    }
}

/// A piece of a curve over a range of u with, beyond each end of it, the ray along its tangent there.
///
/// Invariant: the piece is defined and regular over `range`, which is finite and has a width; `rays` holds per end of it
/// (0 the start, 1 the end) the point and the tangent of the piece there. Established by [`StraightPiece::new`].
#[derive(Clone, Debug, PartialEq)]
struct StraightPiece {
    piece: CurvePiece,
    range: (f64, f64),
    rays: [[Vec3; 2]; 2],
}

impl StraightPiece {
    /// The piece `piece` over `range` with its rays.
    fn new(piece: CurvePiece, range: (f64, f64)) -> StraightPiece {
        let ray = |end: f64| {
            let d = piece.derivatives(end, 1);
            [d[0], d[1]]
        };
        StraightPiece {
            rays: [ray(range.0), ray(range.1)],
            piece,
            range,
        }
    }

    /// The end of the range.
    fn end(&self, index: usize) -> f64 {
        if index == 0 { self.range.0 } else { self.range.1 }
    }

    /// The end of the range on whose ray `u` lies; none within the range.
    fn ray_at(&self, u: f64) -> Option<usize> {
        let against = |end: f64| {
            compare_exact(
                u,
                end,
                "a parameter against an end of the range, at which the ray joins it",
            )
        };
        if against(self.range.0) == Ordering::Less {
            return Some(0);
        }
        (against(self.range.1) == Ordering::Greater).then_some(1)
    }

    /// The part of [u0, u1] on the piece and those on the rays beyond its ends. A range with a width has only parts with
    /// a width; a single place has one part.
    fn parts(&self, u0: f64, u1: f64) -> Parts {
        let single = compare_exact(u0, u1, "the ends of a range, equal where it is a single place") == Ordering::Equal;
        if single {
            let mut parts = Parts {
                inside: None,
                rays: [None; 2],
            };
            match self.ray_at(u0) {
                None => parts.inside = Some((u0, u1)),
                Some(end) => parts.rays[end] = Some((u0, u1)),
            }
            return parts;
        }
        let part = |lo: f64, hi: f64| {
            let apart = compare_exact(lo, hi, "the ends of a part of a range, apart where there is one");
            (apart == Ordering::Less).then_some((lo, hi))
        };
        let (a, b) = self.range;
        let later = |x: f64, y: f64| larger_exact(x, y, "the start of a part of a range; a tie changes nothing");
        let earlier = |x: f64, y: f64| smaller_exact(x, y, "the end of a part of a range; a tie changes nothing");
        Parts {
            inside: part(later(u0, a), earlier(u1, b)),
            rays: [part(u0, earlier(u1, a)), part(later(u0, b), u1)],
        }
    }

    /// See [`LoftSection::point`].
    fn point(&self, u: f64) -> Vec3 {
        match self.ray_at(u) {
            None => self.piece.point(u),
            Some(end) => {
                let [point, tangent] = self.rays[end];
                point + tangent * (u - self.end(end))
            }
        }
    }

    /// See [`LoftSection::derivatives`].
    fn derivatives(&self, u: f64, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
        let Some(end) = self.ray_at(u) else {
            return self.piece.derivatives(u, order);
        };
        let mut p = [Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1];
        p[0] = self.point(u);
        if order > 0 {
            p[1] = self.rays[end][1];
        }
        p
    }

    /// See [`LoftSection::fourth_derivative`].
    fn fourth_derivative(&self, u: f64) -> Option<Vec3> {
        match self.ray_at(u) {
            None => self.piece.fourth_derivative(u),
            Some(_) => Some(Vec3::ZERO),
        }
    }

    /// The enclosure over [u0, u1] as the join of those over its parts: `piece` that of the piece over a part of its
    /// range, `ray` that of the ray (its point and its tangent at the end) over a part of it, in lengths from the end.
    fn joined<T>(
        &self,
        (u0, u1): (f64, f64),
        piece: impl Fn(f64, f64) -> T,
        ray: impl Fn([Vec3; 2], f64, f64) -> T,
        join: impl Fn(T, T) -> T,
    ) -> T {
        let parts = self.parts(u0, u1);
        let on_piece = parts.inside.map(|(lo, hi)| piece(lo, hi));
        let on_rays =
            parts.rays.into_iter().enumerate().filter_map(|(end, part)| {
                part.map(|(lo, hi)| ray(self.rays[end], lo - self.end(end), hi - self.end(end)))
            });
        on_piece
            .into_iter()
            .chain(on_rays)
            .reduce(join)
            .expect("a range has a part")
    }

    /// See [`LoftSection::bounding_box`].
    fn bounding_box(&self, u0: f64, u1: f64) -> Box3 {
        self.joined(
            (u0, u1),
            |lo, hi| self.piece.bounding_box(lo, hi),
            |[point, tangent], lo, hi| box3(segment(point, tangent, lo, hi)),
            |a, b| a.union(&b),
        )
    }

    /// See [`LoftSection::extent_along`].
    fn extent_along(&self, u0: f64, u1: f64, d: Vec3) -> Range {
        self.joined(
            (u0, u1),
            |lo, hi| self.piece.extent_along(lo, hi, d),
            |[point, tangent], lo, hi| segment([point.dot(d)], [tangent.dot(d)], lo, hi)[0],
            Range::union,
        )
    }

    /// See [`LoftSection::derivative_ranges`].
    fn derivative_ranges(&self, u0: f64, u1: f64) -> [Range; 3] {
        self.joined(
            (u0, u1),
            |lo, hi| self.piece.derivative_ranges(lo, hi),
            |[_, tangent], _, _| std::array::from_fn(|k| Range::point(tangent.component(k))),
            |a, b| std::array::from_fn(|k| a[k].union(b[k])),
        )
    }

    /// See [`LoftSection::derivative_bounds_to_fourth`]: ∞ in the third and the fourth where an end lies within the
    /// range, at which the second derivative jumps to that of the ray. A part within the parameter resolution beside
    /// another is none: a range that ends at an end up to the rounding of its ends lies on one side of it.
    fn derivative_bounds_to_fourth(&self, u0: f64, u1: f64) -> Option<[UpperBound; 4]> {
        let parts = self.parts(u0, u1);
        let alone = usize::from(parts.inside.is_some()) + parts.rays.iter().flatten().count() == 1;
        let counts = |&(lo, hi): &(f64, f64)| alone || compare_parameters(lo, hi) == Comparison::Less;
        let inside = parts.inside.filter(counts);
        let mut bounds = match inside {
            Some((lo, hi)) => self.piece.derivative_bounds_to_fourth(lo, hi)?,
            None => [UpperBound::ZERO; 4],
        };
        for (end, part) in parts.rays.into_iter().enumerate() {
            if part.filter(counts).is_none() {
                continue;
            }
            bounds[0] = bounds[0].larger(UpperBound::length(self.rays[end][1]));
            if inside.is_some() {
                (bounds[2], bounds[3]) = (UpperBound::INFINITY, UpperBound::INFINITY);
            }
        }
        Some(bounds)
    }

    /// See [`LoftSection::domain`]: everything.
    fn domain(&self, u0: f64, u1: f64) -> CurveDomain {
        CurveDomain {
            range: Range::checked(u0, u1),
            start: None,
            end: None,
        }
    }

    /// The boundaries of the spans strictly inside (u0, u1): those of the piece within its range, and the ends of it.
    fn inner_bounds(&self, u0: f64, u1: f64, out: &mut Vec<f64>) {
        if let Some((lo, hi)) = self.parts(u0, u1).inside {
            self.piece.inner_bounds(lo, hi, out);
        }
        out.extend([self.range.0, self.range.1].into_iter().filter(|&end| {
            compare_exact(end, u0, "a boundary against the start of the range") == Ordering::Greater
                && compare_exact(end, u1, "a boundary against the end of the range") == Ordering::Less
        }));
    }

    /// The joints over [u0, u1]: those of the piece within its range, and its ends with [`C1_JOINT_ORDER`], where the
    /// ray along its tangent goes on without its curvature.
    fn joints(&self, u0: f64, u1: f64, out: &mut Vec<(f64, usize)>) {
        if let Some((lo, hi)) = self.parts(u0, u1).inside {
            self.piece.joints(lo, hi, out);
        }
        out.extend([self.range.0, self.range.1].map(|end| (end, C1_JOINT_ORDER)));
    }

    /// The span that holds `u`: that of the piece, cut at the ends of its range; beyond an end the ray.
    fn span_at(&self, u: f64) -> (f64, f64) {
        match self.ray_at(u) {
            Some(0) => return (f64::NEG_INFINITY, self.range.0),
            Some(_) => return (self.range.1, f64::INFINITY),
            None => {}
        }
        let at_end = compare_exact(u, self.range.1, "a parameter against the end at which a ray begins");
        if at_end == Ordering::Equal {
            return (self.range.1, f64::INFINITY);
        }
        let (lo, hi) = self.piece.span_at(u);
        (
            larger_exact(
                lo,
                self.range.0,
                "the starts of two spans, the later of which starts theirs",
            ),
            smaller_exact(
                hi,
                self.range.1,
                "the ends of two spans, the earlier of which ends theirs",
            ),
        )
    }
}

/// The parts of a range of u on a [`StraightPiece`].
struct Parts {
    /// On the piece.
    inside: Option<(f64, f64)>,
    /// On the rays, before the start and beyond the end.
    rays: [Option<(f64, f64)>; 2],
}

impl CurvePiece {
    /// See [`LoftSection::point`].
    fn point(&self, u: f64) -> Vec3 {
        self.curve.eval(self.on_curve(u, self.map.derivatives(u))[0])
    }

    /// The derivatives `map` of the map at u, its value held at the end of the data of the curve where u lies beyond
    /// the end of the section by no more than the parameter resolution ([`Curve::end_within`]).
    fn on_curve(&self, u: f64, map: [f64; MAX_DERIVATIVE_ORDER + 1]) -> [f64; MAX_DERIVATIVE_ORDER + 1] {
        let mut held = map;
        held[0] = self.curve.end_within(map[0], map[1].abs() * parameter_resolution_at(u));
        held
    }

    /// See [`LoftSection::derivatives`].
    fn derivatives(&self, u: f64, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
        self.curve
            .composed_jet(self.on_curve(u, self.map.derivatives(u)), order)
            .expect("every curve has derivatives through the third order")
    }

    /// See [`LoftSection::fourth_derivative`].
    fn fourth_derivative(&self, u: f64) -> Option<Vec3> {
        let [f0, f1, f2, f3] = self.on_curve(u, self.map.derivatives(u));
        let jet = self.curve.composed_jet([f0, f1, f2, f3, 0.0], NEXT_DERIVATIVE_ORDER)?;
        Some(jet[NEXT_DERIVATIVE_ORDER])
    }

    /// See [`LoftSection::bounding_box`].
    fn bounding_box(&self, u0: f64, u1: f64) -> Box3 {
        let t = self.map.image(u0, u1);
        self.curve.bounding_box(t.lo(), t.hi())
    }

    /// See [`LoftSection::extent_along`].
    fn extent_along(&self, u0: f64, u1: f64, d: Vec3) -> Range {
        let t = self.map.image(u0, u1);
        let (lo, hi) = self.curve.extent_along(t.lo(), t.hi(), d);
        Range::new(lo, hi)
    }

    /// See [`LoftSection::derivative_ranges`].
    fn derivative_ranges(&self, u0: f64, u1: f64) -> [Range; 3] {
        let t = self.map.image(u0, u1);
        let d = self.curve.derivative_box(t.lo(), t.hi());
        let slopes = self.map.slope_range(u0, u1);
        std::array::from_fn(|k| Range::new(d.min.component(k), d.max.component(k)).times(slopes))
    }

    /// See [`LoftSection::derivative_bounds_to_fourth`].
    fn derivative_bounds_to_fourth(&self, u0: f64, u1: f64) -> Option<[UpperBound; 4]> {
        let t = self.map.image(u0, u1);
        let curve = self.curve.derivative_bounds_to_fourth(t.lo(), t.hi())?;
        Some(composed_bounds(curve, self.map.derivative_bounds_to_fourth(u0, u1)))
    }

    /// See [`LoftSection::is_ring`].
    fn is_ring(&self) -> bool {
        let Some(period) = self.curve.period() else {
            return false;
        };
        self.map.is_affine() && same_parameter((self.map.t_end() - self.map.t_start()).abs(), period)
    }

    /// See [`LoftSection::domain`].
    fn domain(&self, u0: f64, u1: f64) -> CurveDomain {
        let regular = self.map.regular_range();
        let (mut lo, mut hi) = (u0, u1);
        let (mut start, mut end) = (None, None);
        if compare_exact(
            regular.lo(),
            lo,
            "the end of the regular range against a request, the inner of which bounds the domain",
        ) == Ordering::Greater
        {
            (lo, start) = (regular.lo(), Some(DomainLimit::Folds));
        }
        if compare_exact(
            regular.hi(),
            hi,
            "the end of the regular range against a request, the inner of which bounds the domain",
        ) == Ordering::Less
        {
            (hi, end) = (regular.hi(), Some(DomainLimit::Folds));
        }
        if compare_exact(
            lo,
            hi,
            "the ends of a range as cut, past each other where nothing is left",
        ) == Ordering::Greater
        {
            return CurveDomain {
                range: None,
                start,
                end,
            };
        }
        let image = self.map.image(lo, hi);
        let curve = self.curve.domain(image.lo(), image.hi());
        let increasing = self.map.is_increasing();
        let (low, high) = if increasing {
            (curve.start, curve.end)
        } else {
            (curve.end, curve.start)
        };
        let Some(range) = curve.range else {
            return CurveDomain {
                range: None,
                start: low.or(start),
                end: high.or(end),
            };
        };
        let (t_low, t_high) = if increasing {
            (range.lo(), range.hi())
        } else {
            (range.hi(), range.lo())
        };
        if let Some(limit) = low {
            lo = larger_exact(
                self.map.inverse(t_low),
                lo,
                "an end mapped back, kept within the request against rounding; a tie changes nothing",
            );
            start = Some(limit);
        }
        if let Some(limit) = high {
            hi = smaller_exact(
                self.map.inverse(t_high),
                hi,
                "an end mapped back, kept within the request against rounding; a tie changes nothing",
            );
            end = Some(limit);
        }
        CurveDomain {
            range: Range::checked(lo, hi),
            start,
            end,
        }
    }

    /// `t` held in the image of the regular range of the map ([`SectionMap::regular_image`]), where the inverse is
    /// defined.
    fn held(&self, t: f64) -> f64 {
        let image = self.map.regular_image();
        smaller_exact(
            larger_exact(t, image.lo(), "a parameter held in a range; a tie changes nothing"),
            image.hi(),
            "a parameter held in a range; a tie changes nothing",
        )
    }

    /// The boundaries of the spans of the section strictly inside (u0, u1), in no particular order: those of the curve
    /// over the image mapped back, and the places where a cubic map changes its piece ([`SectionMap::breaks`]).
    fn inner_bounds(&self, u0: f64, u1: f64, out: &mut Vec<f64>) {
        let image = self.map.image(u0, u1);
        let inside = |u: f64| {
            compare_exact(u, u0, "a boundary against the start of the range") == Ordering::Greater
                && compare_exact(u, u1, "a boundary against the end of the range") == Ordering::Less
        };
        let spans = self.curve.spans(image.lo(), image.hi());
        if spans.len() > 2 {
            for &t in &spans[1..spans.len() - 1] {
                let u = self.map.inverse(t);
                if inside(u) {
                    out.push(u);
                }
            }
        }
        for b in self.map.breaks().into_iter().flatten() {
            if inside(b) {
                out.push(b);
            }
        }
    }

    /// The joints over [u0, u1]: those of the curve over the image ([`Curve::joints`]) mapped back, and the places
    /// where a cubic map changes its piece ([`SectionMap::breaks`]) with [`C2_JOINT_ORDER`], where its extension joins
    /// it C2. A line, a circle and an ellipse under an affine map have none.
    fn joints(&self, u0: f64, u1: f64, out: &mut Vec<(f64, usize)>) {
        let image = self.map.image(u0, u1);
        out.extend(
            self.curve
                .joints(image.lo(), image.hi())
                .into_iter()
                .map(|(t, order)| (self.map.inverse(t), order)),
        );
        out.extend(self.map.breaks().into_iter().flatten().map(|b| (b, C2_JOINT_ORDER)));
    }

    /// The span of the section that holds `u`: that of the curve at φ(u) mapped back, cut by the pieces of a cubic
    /// map; on a boundary the one that begins there. The side of a boundary is decided in u: where the span mapped back
    /// does not hold u (under a map that runs against its curve the span of the curve that begins at φ(u) is the span
    /// of the section that ends at u; and φ(u) of a u beside a boundary may round onto it), the neighbouring span of
    /// the curve on the side of u is taken ([`CurvePiece::curve_span_ending_at`] before a boundary).
    ///
    /// At and beyond an end of the regular range of the map ([`SectionMap::regular_range`]), where it folds and the
    /// domain of the section ends ([`DomainLimit::Folds`]), the span begins at that end (before the start it ends
    /// there), cut by the pieces of the map: answered in u alone, since the map is evaluated only in its regular
    /// range. A search may start beyond the end of a domain and ask there.
    ///
    /// # Returns
    /// The span [lo, hi) with lo ≤ u < hi.
    ///
    /// # Preconditions
    /// `u` is not NaN.
    fn span_at(&self, u: f64) -> (f64, f64) {
        let regular = self.map.regular_range();
        let (lo, hi) = if compare_exact(
            u,
            regular.hi(),
            "a parameter against the end of the regular range, at which a span begins",
        ) != Ordering::Less
        {
            (regular.hi(), f64::INFINITY)
        } else if compare_exact(
            u,
            regular.lo(),
            "a parameter against the start of the regular range, at which a span ends",
        ) == Ordering::Less
        {
            (f64::NEG_INFINITY, regular.lo())
        } else {
            self.regular_span_at(u)
        };
        self.cut_at_breaks(u, lo, hi)
    }

    /// The span of the curve at φ(u) mapped back, for a u in the regular range of the map: the part of
    /// [`CurvePiece::span_at`] before the pieces of the map cut it.
    fn regular_span_at(&self, u: f64) -> (f64, f64) {
        let increasing = self.map.is_increasing();
        let (a, b) = self.curve.span_at(self.map.eval(u));
        let ordered = |a: f64, b: f64| {
            let (x, y) = (self.map.inverse(self.held(a)), self.map.inverse(self.held(b)));
            if increasing { (x, y) } else { (y, x) }
        };
        let (lo, hi) = ordered(a, b);
        let (a, b) = if compare_exact(
            u,
            hi,
            "a parameter against the ends of the span of the curve mapped back, which decide on which side of a \
                 boundary it lies",
        ) != Ordering::Less
        {
            // At or beyond the end in u: the span after it, which begins there.
            if increasing {
                self.curve.span_at(b)
            } else {
                self.curve_span_ending_at(a)
            }
        } else if compare_exact(
            u,
            lo,
            "a parameter against the ends of the span of the curve mapped back, which decide on which side of a \
                 boundary it lies",
        ) == Ordering::Less
        {
            // Before the start in u by the rounding of the map: the span before it.
            if increasing {
                self.curve_span_ending_at(a)
            } else {
                self.curve.span_at(b)
            }
        } else {
            (a, b)
        };
        ordered(a, b)
    }

    /// The span [lo, hi] that holds `u` cut where the map changes its piece ([`SectionMap::breaks`]); at a break the
    /// span that begins there.
    fn cut_at_breaks(&self, u: f64, mut lo: f64, mut hi: f64) -> (f64, f64) {
        for x in self.map.breaks().into_iter().flatten() {
            if compare_exact(
                x,
                u,
                "a place of the map against the parameter asked; at a tie the span begins there",
            ) == Ordering::Greater
            {
                hi = smaller_exact(
                    x,
                    hi,
                    "two ends of spans, the nearer of which ends the span; a tie changes nothing",
                );
            } else {
                lo = larger_exact(
                    x,
                    lo,
                    "two starts of spans, the nearer of which starts the span; a tie changes nothing",
                );
            }
        }
        (lo, hi)
    }

    /// The span of the curve that ends at its span boundary `a`: its start is the last boundary of the curve before
    /// `a`, sought over [a − W, a] with W the length of the piece in the parameter of the curve; where none lies
    /// inside, the span that holds a − W reaches from it to `a`.
    fn curve_span_ending_at(&self, a: f64) -> (f64, f64) {
        let reach = (self.map.t_end() - self.map.t_start()).abs();
        let before = self.curve.spans(a - reach, a);
        let start = match before.len() {
            0..=2 => self.curve.span_at(a - reach).0,
            n => before[n - 2],
        };
        (start, a)
    }

    /// See [`LoftSection::similar`]: the image of the curve ([`CurveEval::similar`]) and the map onto its parameter
    /// scaled by its factor ([`SectionMap::scaled`]); empty where the curve has no image.
    fn similar(&self, t: &Transform) -> Option<CurvePiece> {
        Some(CurvePiece {
            curve: self.curve.similar(t)?,
            map: self.map.scaled(self.curve.parameter_factor(t)),
        })
    }

    /// See [`LoftSection::held_range`].
    fn held_range(&self) -> Range {
        let over = Range::spanning(self.map.t_start(), self.map.t_end());
        let held = self.curve.held_about(over.lo(), over.hi());
        let back = |t: f64, beyond: f64| {
            if t.is_finite() {
                self.map.inverse(self.held(t))
            } else {
                beyond
            }
        };
        if self.map.is_increasing() {
            Range::new(back(held.lo(), f64::NEG_INFINITY), back(held.hi(), f64::INFINITY))
        } else {
            Range::new(back(held.hi(), f64::NEG_INFINITY), back(held.lo(), f64::INFINITY))
        }
    }
}

/// The cardinal functions of the interpolation in v of a loft: Lⱼ(vᵢ) = δᵢⱼ at the nodes v₀ < … < vₙ, as B-spline
/// functions ([`Nurbs::function`]) over one shared knot vector. For two sections the lines of degree 1 over one span,
/// L₀ = (v₁ − v) / (v₁ − v₀) and L₁ = (v − v₀) / (v₁ − v₀); for more the cubic interpolation with simple knots at the
/// nodes and natural ends (Lⱼ″ = 0 at v₀ and vₙ), C2 everywhere, whose sum is 1 and whose derivatives sum to 0. Beyond
/// the ends each continues by the rule of the extension, without bend at a natural end: the line of its tangent.
///
/// Invariant: at least two nodes, ascending apart by more than the parameter resolution; one weight per node, over the
/// knots of the nodes as described. Established by [`LoftBlend::new`].
///
/// # Cost
/// The nodes and n + 1 functions of n + 3 coefficients over one shared knot vector: about 100 bytes per section.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftBlend {
    nodes: Vec<f64>,
    weights: Vec<Nurbs<f64>>,
}

impl LoftBlend {
    /// The cardinal functions of the interpolation at `nodes`: for two nodes the lines, for more the system of the
    /// natural cubic interpolation, with the basis of its knots ([`KnotVector::basis`]) in the rows of the nodes and of
    /// the second derivatives at both ends, solved once per node by the QR decomposition of the numerics.
    ///
    /// # Parameters
    /// - `nodes`: the parameters v of the sections, in their order.
    ///
    /// # Returns
    /// The weights.
    ///
    /// # Preconditions
    /// At least two nodes, finite, each beyond the one before by more than the parameter resolution.
    ///
    /// # Cost
    /// For n + 1 ≥ 3 nodes one QR decomposition of an (n + 3) × (n + 3) matrix, O(n³), and n + 1 solutions, O(n²) each;
    /// a few allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::LoftBlend;
    ///
    /// // Three sections: each weight is 1 at its node and 0 at the others.
    /// let blend = LoftBlend::new(&[0.0, 1.0, 3.0]);
    /// let middle = &blend.weights()[1];
    /// assert!((middle.eval(1.0) - 1.0).abs() < 1e-15 && middle.eval(3.0).abs() < 1e-15);
    /// ```
    pub fn new(nodes: &[f64]) -> LoftBlend {
        assert!(
            nodes.len() >= 2
                && nodes.iter().all(|v| v.is_finite())
                && nodes.windows(2).all(|w| {
                    compare_exact(w[0], w[1], "nodes as given, checked as the precondition") == Ordering::Less
                        && !same_parameter(w[0], w[1])
                }),
            "a loft has at least two nodes, ascending apart by more than the parameter resolution, got {nodes:?}"
        );
        const SPACED: &str = "the nodes are apart by more than the parameter resolution, the precondition";
        let n = nodes.len() - 1;
        if n == 1 {
            let knots =
                Arc::new(KnotVector::new(1, vec![nodes[0], nodes[0], nodes[1], nodes[1]], false).expect(SPACED));
            let line = |c: [f64; 2]| Nurbs::function(Arc::clone(&knots), c.to_vec()).expect("two coefficients");
            return LoftBlend {
                nodes: nodes.to_vec(),
                weights: vec![line([1.0, 0.0]), line([0.0, 1.0])],
            };
        }
        let p = INTERPOLATION_DEGREE;
        let mut values = Vec::with_capacity(nodes.len() + 2 * p);
        values.extend([nodes[0]; INTERPOLATION_DEGREE + 1]);
        values.extend_from_slice(&nodes[1..n]);
        values.extend([nodes[n]; INTERPOLATION_DEGREE + 1]);
        let knots = Arc::new(KnotVector::new(p, values, false).expect(SPACED));
        let count = knots.count();
        // Rows 0 … n: the value at each node; rows n + 1 and n + 2: the second derivative at the first and the last.
        let mut a = vec![0.0; count * count];
        let rows = (0..=n)
            .map(|i| (i, nodes[i], 0))
            .chain([(n + 1, nodes[0], 2), (n + 2, nodes[n], 2)]);
        for (row, v, order) in rows {
            let basis = knots.basis(v, order);
            for r in 0..=p {
                let column = usize::try_from(basis.first()).expect("an open basis starts at a control point") + r;
                a[row * count + column] = basis.at(order, r);
            }
        }
        let qr = Matrix::from_rows(count, count, a).qr();
        let weights = (0..=n)
            .map(|j| {
                let mut b = Vector::zeros(count);
                b.values_mut()[j] = 1.0;
                let coefficients = qr.solve(&b).into_values();
                Nurbs::function(Arc::clone(&knots), coefficients).expect("one coefficient per basis function")
            })
            .collect();
        LoftBlend {
            nodes: nodes.to_vec(),
            weights,
        }
    }

    /// The nodes v₀ < … < vₙ.
    pub fn nodes(&self) -> &[f64] {
        &self.nodes
    }

    /// The weights L₀ … Lₙ, one per node, over one shared knot vector.
    pub fn weights(&self) -> &[Nurbs<f64>] {
        &self.weights
    }

    /// `f` of the derivatives of every weight at `v` up to the order N − 1, entry j those of Lⱼ, place k the k-th
    /// ([`Nurbs::derivatives_at`], the same values): for an evaluation that sums several values over the weights at one
    /// v (a guided loft sums its anchors, chords, normals and the points of each guide), which so evaluates each weight
    /// once instead of once per sum.
    ///
    /// # Parameters
    /// - `v`: the parameter across the sections.
    /// - `f`: what is computed from the derivatives of the weights.
    ///
    /// # Returns
    /// What `f` returns.
    ///
    /// # Preconditions
    /// 1 ≤ N ≤ [`NEXT_DERIVATIVE_ORDER`] + 1.
    ///
    /// # Cost
    /// One evaluation per weight; on the stack up to [`INLINE_WEIGHTS`] weights, one allocation beyond.
    pub(crate) fn with_derivatives_at<const N: usize, R>(&self, v: f64, f: impl FnOnce(&[[f64; N]]) -> R) -> R {
        assert!(
            (1..=NEXT_DERIVATIVE_ORDER + 1).contains(&N),
            "derivatives of the weights up to the order {NEXT_DERIVATIVE_ORDER}, asked for {}",
            N - 1
        );
        let jet = |w: &Nurbs<f64>| w.cubic_jet::<N>(v);
        let count = self.weights.len();
        if count <= INLINE_WEIGHTS {
            let mut inline = [[0.0; N]; INLINE_WEIGHTS];
            for (slot, w) in inline.iter_mut().zip(&self.weights) {
                *slot = jet(w);
            }
            f(&inline[..count])
        } else {
            f(&self.weights.iter().map(jet).collect::<Vec<_>>())
        }
    }

    /// The index of the node that is exactly `v`, if one is: there the surface is the piece of that section, bit for
    /// bit, where the weights would give it only within their rounding.
    ///
    /// # Parameters
    /// - `v`: the parameter of the surface across the sections.
    ///
    /// # Returns
    /// The index j with vⱼ = `v` exactly; empty for every other `v`.
    ///
    /// # Cost
    /// O(log n), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::LoftBlend;
    ///
    /// let blend = LoftBlend::new(&[0.0, 1.0, 3.0]);
    /// assert_eq!((blend.node_at(1.0), blend.node_at(1.5)), (Some(1), None));
    /// ```
    pub fn node_at(&self, v: f64) -> Option<usize> {
        self.nodes
            .binary_search_by(|x| {
                compare_exact(
                    *x,
                    v,
                    "a parameter against the nodes, at which the surface is the section itself",
                )
            })
            .ok()
    }

    /// Whether every weight has continuous third derivatives over [v0, v1].
    /// The weights share their degree, knots and continuation. A finite
    /// fourth derivative bound on the first weight establishes the
    /// required order at every join. The two linear weights continue
    /// unchanged through both end nodes.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// The hodographs of one weight over the range.
    pub(crate) fn smooth_over(&self, v0: f64, v1: f64) -> bool {
        let [.., fourth]: [UpperBound; 5] = self.weights[0].hodograph_bounds(v0, v1, magnitude_of);
        fourth.is_finite()
    }

    /// The boundaries of the pieces of the weights in [v0, v1], ascending, with v0 and v1 ([`Nurbs::spans`]): within
    /// one piece every weight is one polynomial. The weights share their knots, so the first tells.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// That of [`Nurbs::spans`], one allocation.
    pub(crate) fn spans(&self, v0: f64, v1: f64) -> Vec<f64> {
        self.weights[0].spans(v0, v1)
    }

    /// Per weight the ranges of its derivatives through order N − 1 over [v0, v1]. The fourth derivative is
    /// unbounded across a possible jump of the third derivative.
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite and 1 ≤ N ≤ 5.
    ///
    /// # Cost
    /// The hulls of the hodographs of each weight over the range and one allocation.
    pub(crate) fn weight_ranges<const N: usize>(&self, v0: f64, v1: f64) -> Vec<[Range; N]> {
        self.weights
            .iter()
            .map(|w| {
                w.derivative_ranges(v0, v1)
                    .expect("the weights of a loft are polynomial on each span")
            })
            .collect()
    }

    /// The v terms of [`LoftSurface::relative_derivative_bounds`] over [v0, v1].
    ///
    /// # Preconditions
    /// v0 ≤ v1, both finite.
    ///
    /// # Cost
    /// Per weight its hodograph bounds over the range and its derivative ranges per span. One allocation for
    /// the bounds, one for the ends of the spans, one for the list of spans and one per span.
    pub(crate) fn weight_terms(&self, v0: f64, v1: f64) -> WeightTerms {
        let bounds = self
            .weights
            .iter()
            .map(|w| w.hodograph_bounds(v0, v1, magnitude_of))
            .collect();
        let ends = self.spans(v0, v1);
        let pieces = match ends.as_slice() {
            [_] | [] => vec![self.weight_ranges(v0, v1)],
            _ => ends.windows(2).map(|w| self.weight_ranges(w[0], w[1])).collect(),
        };
        WeightTerms { bounds, pieces }
    }

    /// The knots shared by the weights.
    fn knots(&self) -> &Arc<KnotVector> {
        self.weights[0].knots()
    }
}

/// The factors in v of the derivatives of a loft about its anchors, through order four.
///
/// Invariant: one absolute bound per weight and order over the whole interval and one signed range per
/// weight and order over each polynomial piece, all in section order. Established by [`LoftBlend::weight_terms`].
///
/// # Cost
/// Per section 40 bytes and 80 bytes per piece.
#[derive(Debug)]
pub(crate) struct WeightTerms {
    bounds: Vec<[UpperBound; 5]>,
    pieces: Vec<Vec<[Range; 5]>>,
}

impl WeightTerms {
    /// Whether the bounds themselves certify affine weights throughout the interval.
    fn affine(&self) -> bool {
        self.bounds.iter().all(|w| {
            w[2..].iter().all(|b| {
                compare_exact(
                    b.value(),
                    0.0,
                    "only a zero upper bound proves a derivative vanishes everywhere",
                ) == Ordering::Equal
            })
        })
    }

    /// Combine the two axes as in [`LoftSurface::relative_derivative_bounds`].
    ///
    /// # Preconditions
    /// One entry of `sections` per weight in the same order, all from the same loft.
    ///
    /// # Cost
    /// O(25 · sections) operations on ranges per piece, without allocation.
    pub(crate) fn relative_bounds(&self, sections: &[SectionTerms]) -> [[UpperBound; 5]; 5] {
        self.bound_rows::<0>(sections)
    }

    /// The rows starting with FIRST derivatives in u. Skipped rows are zero except at the pure fourth
    /// derivative in v across spans. Requires the inputs of [`Self::relative_bounds`] from row FIRST on.
    fn bound_rows<const FIRST: usize>(&self, sections: &[SectionTerms]) -> [[UpperBound; 5]; 5] {
        // Any point serves as the reference; the middle of the box of section 0 keeps the spread small.
        let first = sections[0].rows[0];
        let reference = if FIRST == 0 {
            Vec3::new(first[0].middle(), first[1].middle(), first[2].middle())
        } else {
            Vec3::ZERO
        };
        let mut bounds = [[UpperBound::ZERO; 5]; 5];
        for (section, weight) in sections.iter().zip(&self.bounds) {
            let reach = if FIRST == 0 {
                UpperBound::length_over::<3>(std::array::from_fn(|k| {
                    section.rows[0][k].minus(Range::point(reference.component(k)))
                }))
            } else {
                UpperBound::ZERO
            };
            let [p1, p2, p3, p4] = section.bounds;
            let piece = [reach, p1, p2, p3, p4];
            for (i, row) in bounds.iter_mut().enumerate().skip(FIRST) {
                for (m, slot) in row.iter_mut().enumerate().take(5 - i) {
                    *slot = *slot + weight[m] * piece[i];
                }
            }
        }
        if FIRST == 0 {
            bounds[0][0] = bounds[0][0] + UpperBound::length(reference);
        }
        // The separate polynomials bound the weights through order
        // three across their structural joins. Only a single weight
        // span supplies the pure fourth order term in v.
        if self.pieces.len() > 1 {
            bounds[0][NEXT_DERIVATIVE_ORDER] = UpperBound::INFINITY;
        }
        let mut ranged = [[UpperBound::ZERO; 5]; 5];
        for weights in &self.pieces {
            let x = summed_ranges::<FIRST>(sections, weights);
            for (i, row) in ranged.iter_mut().enumerate().skip(FIRST) {
                for (m, slot) in row.iter_mut().enumerate().take(5 - i) {
                    *slot = slot.larger(UpperBound::length_over(x[i][m]));
                }
            }
        }
        for (i, row) in bounds.iter_mut().enumerate().skip(FIRST) {
            for (m, slot) in row.iter_mut().enumerate().take(5 - i) {
                if i + m < NEXT_DERIVATIVE_ORDER || self.pieces.len() == 1 {
                    *slot = slot.smaller(ranged[i][m]);
                }
            }
        }
        bounds
    }
}

/// What the bounds and the ranges of the derivatives of a loft over a range of u take of one section
/// ([`LoftSurface::section_terms`]).
///
/// Invariant: `bounds[k − 1]` bounds |Cⱼ⁽ᵏ⁾| over the range, `rows[0]` holds Cⱼ − aⱼ and `rows[k]` the coordinates of
/// Cⱼ⁽ᵏ⁾ there, unbounded where the bound of the order is ∞. Established by [`LoftSurface::section_terms`].
///
/// # Cost
/// 4 bounds and 15 ranges, 272 bytes.
#[derive(Debug)]
pub(crate) struct SectionTerms {
    bounds: [UpperBound; 4],
    rows: [[Range; 3]; 5],
}

/// The ranges of ∂uⁱ ∂vᵏ X, X = Σⱼ Lⱼ (Cⱼ − aⱼ), from the terms of the sections and the ranges `weights` of the
/// derivatives of the weights over a range of v ([`LoftSurface::relative_derivative_ranges`]): per order of the sections
/// the sum about a reference point r, the middle of the ranges of section 0, or 0 where they are unbounded (any point
/// serves): r + Σⱼ Lⱼ · (Cⱼ − aⱼ − r) for i = k = 0 and Σⱼ Lⱼ⁽ᵏ⁾ · (Cⱼ⁽ⁱ⁾ − δᵢ₀ aⱼ − r) otherwise, as Σ Lⱼ = 1 and
/// Σ Lⱼ⁽ᵏ⁾ = 0 for k ≥ 1. Every operation on ranges rounded outward; a factor unbounded makes its term unbounded, but
/// for a factor that is exactly 0. Entries with i + k > 4 are unbounded.
///
/// # Preconditions
/// One entry of `weights` per section, in their order.
///
/// # Cost
/// O(25 · sections) operations on ranges; no allocation.
fn summed_ranges<const FIRST: usize>(sections: &[SectionTerms], weights: &[[Range; 5]]) -> [[[Range; 3]; 5]; 5] {
    let bounded = |r: Range| r.lo().is_finite() && r.hi().is_finite();
    std::array::from_fn(|i| {
        if i < FIRST {
            return [[Range::ALL; 3]; 5];
        }
        let reference: [f64; 3] = std::array::from_fn(|c| {
            let r = sections[0].rows[i][c];
            if bounded(r) { r.middle() } else { 0.0 }
        });
        std::array::from_fn(|k| {
            if i + k > NEXT_DERIVATIVE_ORDER {
                return [Range::ALL; 3];
            }
            let mut sum: [Range; 3] = std::array::from_fn(|c| Range::point(if k == 0 { reference[c] } else { 0.0 }));
            for (section, w) in sections.iter().zip(weights) {
                for (c, slot) in sum.iter_mut().enumerate() {
                    *slot = slot.plus(w[k].times(section.rows[i][c].minus(Range::point(reference[c]))));
                }
            }
            sum
        })
    })
}

/// The surface through a stack of curve pieces, one per section (see the module); u runs along the pieces over [0, 1],
/// v from section to section over the nodes of the blend.
///
/// Invariant: at least two sections, one per node of the blend; those of the sections and of the blend. Established by
/// [`LoftSurface::new`]. The surface is regular (S_u × S_v ≠ 0) where it is used, which its creator establishes and
/// checks, as for the sweep surface: a loft whose matched points cross over folds.
///
/// # Cost
/// n + 1 curves, shared, with their maps and the weights, behind the `Arc` of [`Surface::Loft`]. An evaluation costs
/// n + 1 evaluations of curves and maps and n + 1 of the weights, each of degree 1 or 3: an interpolation C2 in v is
/// global, so every section contributes everywhere; for two sections two curves.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftSurface {
    sections: Vec<LoftSection>,
    blend: LoftBlend,
    /// The enclosures and the approximations of the pieces of the range the searches asked for ([`PieceMemo`]).
    pub(crate) memo: PieceMemo,
}

/// The middle of coordinate ranges, where all are finite; otherwise the origin. The reference about which the ranges of
/// a loft are summed (see [`LoftSurface::bounding_box`]).
fn middle_of(r: &[Range; 3]) -> Vec3 {
    let finite = r.iter().all(|x| x.lo().is_finite() && x.hi().is_finite());
    if finite {
        Vec3::new(
            (r[0].lo() + r[0].hi()) / 2.0,
            (r[1].lo() + r[1].hi()) / 2.0,
            (r[2].lo() + r[2].hi()) / 2.0,
        )
    } else {
        Vec3::ZERO
    }
}

/// The ranges of the coordinates of a piece of a section and of its derivative over a range of u
/// ([`LoftSurface::section_ranges`]).
///
/// # Cost
/// 96 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SectionRanges {
    /// Of the piece, its box ([`LoftSection::bounding_box`]).
    pub(crate) value: [Range; 3],
    /// Of its derivative ([`LoftSection::derivative_ranges`]).
    pub(crate) slope: [Range; 3],
}

/// `range` widened to each side by `share` times its width: where the weights of a loft reach below zero by `share`
/// in all, the hull of the pieces so widened holds the surface (see [`LoftSurface::bounding_box`]). The range itself
/// where `share` is 0, also an unbounded one.
fn widened_by_share(range: Range, share: f64) -> Range {
    match compare_exact(share, 0.0, "a share that is 0 exactly where no weight is negative") {
        Ordering::Equal => range,
        Ordering::Less | Ordering::Greater => {
            let grow = share * (range.hi() - range.lo());
            Range::new(range.lo() - grow, range.hi() + grow)
        }
    }
}

/// `sum` plus the ranges of `weight` times (`ranges` − `reference`), per coordinate by interval arithmetic.
fn add_weighted(sum: &mut [Range; 3], weight: Range, ranges: &[Range; 3], reference: Vec3) {
    for (k, s) in sum.iter_mut().enumerate() {
        let c = reference.component(k);
        let about = Range::new(ranges[k].lo() - c, ranges[k].hi() - c);
        *s = s.plus(weight.times(about));
    }
}

impl LoftSurface {
    /// The negative part of the weights over [v0, v1]: the sum over the weights of how far each reaches below zero
    /// there (the lower end of the hull of its Bernstein coefficients, [`Nurbs::value_range`]), conservative. 0 between
    /// the nodes of a loft of two sections, whose weights are the lines 1 − v and v; a rounding where a region reaches
    /// a rounding beyond a node; the depth of the negative lobes of a cubic interpolation.
    ///
    /// # Cost
    /// One range per weight.
    fn negative_weight(&self, v0: f64, v1: f64) -> f64 {
        self.blend
            .weights()
            .iter()
            .map(|w| {
                larger_exact(
                    -w.value_range(v0, v1).lo(),
                    0.0,
                    "how far a bound of a weight reaches below zero, none where it does not",
                )
            })
            .sum()
    }

    /// The loft through `sections` with the weights of `blend`: S(u, vⱼ) is the piece of section j.
    ///
    /// # Parameters
    /// - `sections`: the pieces of the sections, in the order of the nodes.
    /// - `blend`: the weights in v.
    ///
    /// # Returns
    /// The surface.
    ///
    /// # Preconditions
    /// As many sections as nodes, at least two; a section that is a point ([`LoftSection::of_point`]) is the first
    /// or the last, and at least one section is a piece of a curve: the surface has its poles at the ends of its
    /// range in v, where its domain ends, never inside.
    ///
    /// # Cost
    /// The sections and the blend are moved in.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftBlend, LoftSection, LoftSurface, SectionMap, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // Two skew segments: a hyperbolic paraboloid, ruled by the lines between their points at equal u.
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 1.0 };
    /// let bottom = LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map);
    /// let top = LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y)), map);
    /// let s = LoftSurface::new(vec![bottom, top], LoftBlend::new(&[0.0, 1.0]));
    /// assert!(s.eval(1.0, 0.5).dist(Vec3::new(0.5, 0.5, 0.5)) < 1e-15);
    /// ```
    pub fn new(sections: Vec<LoftSection>, blend: LoftBlend) -> LoftSurface {
        assert!(
            sections.len() >= 2 && sections.len() == blend.nodes().len(),
            "a loft has one section per node, at least two, got {} sections and {} nodes",
            sections.len(),
            blend.nodes().len()
        );
        let last = sections.len() - 1;
        assert!(
            sections
                .iter()
                .enumerate()
                .all(|(j, s)| s.as_point().is_none() || j == 0 || j == last)
                && sections.iter().any(|s| s.as_point().is_none()),
            "a point is the first or the last section of a loft, and a loft has a piece of a curve"
        );
        LoftSurface {
            sections,
            blend,
            memo: PieceMemo::default(),
        }
    }

    /// The nodes of the sections that are points, where the surface has its poles: of the first section, then of the
    /// last, each where it is one. At most two.
    ///
    /// # Cost
    /// O(1), no allocation.
    fn pole_nodes(&self) -> impl Iterator<Item = f64> + '_ {
        let nodes = self.blend.nodes();
        let last = self.sections.len() - 1;
        [0, last]
            .into_iter()
            .filter(move |&j| self.sections[j].as_point().is_some())
            .map(move |j| nodes[j])
    }

    /// The cone of the normals over `region` from S_u with the poles `factored` (nodes of points, a subset of the
    /// poles) factored out, S_u = Π_A (v − v_A) · R(u, v): the weights of the pieces vanish at the nodes v_A of the
    /// points, so R = Σⱼ Mⱼ(v) · Pⱼ′(u) over the pieces with the divided weights Mⱼ = Lⱼ / Π_A (v − v_A), and the normal
    /// S_u × S_v points along ±R × S_v (`sv` the ranges of S_v), by the sign of the product over the region. Mⱼ over
    /// the region lies in the meet of two enclosures: the quotient of the ranges of Lⱼ and of the product, finite only
    /// away from the poles, and the mean value Lⱼ⁽ᵐ⁾(ξ)/m! of the m-th derivative over the hull of the region and the m
    /// poles, as a divided difference of a function that vanishes at the poles (narrow near a pole, where the quotient
    /// is not). Where rounding parts the two, their hull holds Mⱼ. No statement where the region reaches across a pole,
    /// which the domain excludes.
    ///
    /// # Preconditions
    /// At most two poles in `factored`; `sections` are the ranges of the sections over the range of u of `region`
    /// ([`LoftSurface::section_ranges`]).
    ///
    /// # Cost
    /// Per weight two ranges, O(sections) interval arithmetic; no allocation.
    fn factored_normal_cone(
        &self,
        region: Box2,
        factored: &[f64],
        sections: &[SectionRanges],
        sv: [Range; 3],
    ) -> NormalCone {
        let (v0, v1) = (region.min.y, region.max.y);
        let span = Range::new(v0, v1);
        let (mut sign, mut product) = (1.0, Range::point(1.0));
        let (mut lo, mut hi) = (v0, v1);
        for &a in factored {
            let above = compare_exact(v0, a, "a region against a node, on one side of which it lies") != Ordering::Less;
            let below =
                compare_exact(v1, a, "a region against a node, on one side of which it lies") != Ordering::Greater;
            match (above, below) {
                (true, _) => {}
                (false, true) => sign = -sign,
                (false, false) => return NormalCone::all(),
            }
            product = product.times(span.minus(Range::point(a)));
            lo = smaller_exact(lo, a, "the ends of a hull; a tie changes nothing");
            hi = larger_exact(hi, a, "the ends of a hull; a tie changes nothing");
        }
        let order = factored.len();
        let factorial: f64 = (1..=order).map(|k| k as f64).product();
        let mut r = [Range::point(0.0); 3];
        for ((section, ranges), weight) in self.sections.iter().zip(sections).zip(self.blend.weights()) {
            if section.as_point().is_some() {
                continue;
            }
            let quotient = weight.value_range(v0, v1).over(product);
            let Some(derivatives) = weight.derivative_ranges::<3>(lo, hi) else {
                return NormalCone::all();
            };
            let mean = derivatives[order].scaled(1.0 / factorial);
            let divided = quotient.meet_exact(mean).unwrap_or_else(|| quotient.union(mean));
            for (k, slot) in r.iter_mut().enumerate() {
                *slot = slot.plus(divided.times(ranges.slope[k]));
            }
        }
        cone_of_ranges(r.map(|x| x.scaled(sign)), sv)
    }

    /// The surface that is this one over the range `over` of u, and over its own, and runs straight on in u beyond: each
    /// section along its tangent at the end. A surface whose definition goes on as it lies over a face and beside the
    /// face as straight as it leaves it; C1 across the two ends. A surface that closes in u has no ends and stays as it
    /// is, and so does one whose sections end straight already.
    ///
    /// # Parameters
    /// - `over`: the range in u of what lies on the surface.
    ///
    /// # Returns
    /// The surface with the same parameters, whose domain in u is everything.
    ///
    /// # Preconditions
    /// `over` is finite and lies in the domain of the surface.
    ///
    /// # Cost
    /// Two evaluations of each section.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, Frame, LoftBlend, LoftSection, LoftSurface, SectionMap, SurfaceEval};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A quarter of a cylinder of radius 2: beyond the quarter, from (0, 2, 0) on, it runs on along −x.
    /// let quarter = |z: f64| {
    ///     let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    ///     let map = SectionMap::Affine { t_start: 0.0, t_end: std::f64::consts::FRAC_PI_2 };
    ///     LoftSection::new(Curve::Circle(Circle::new(frame, 2.0)), map)
    /// };
    /// let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
    /// let straight = loft.straight_beyond(Range::new(0.2, 0.8));
    /// assert!((straight.eval(1.5, 0.3).y - 2.0).abs() < 1e-12);
    /// assert!(loft.eval(1.5, 0.3).y < 1.5);
    /// ```
    pub fn straight_beyond(&self, over: Range) -> LoftSurface {
        if self.periods().0.is_some() {
            return self.clone();
        }
        let own = over.union(Range::new(0.0, 1.0));
        let sections = self
            .sections
            .iter()
            .map(|section| LoftSection {
                shape: match &section.shape {
                    SectionShape::Piece(piece) => SectionShape::Straight(StraightPiece::new(piece.clone(), own.ends())),
                    SectionShape::Straight(_) | SectionShape::Point(_) => section.shape.clone(),
                },
            })
            .collect();
        LoftSurface {
            sections,
            blend: self.blend.clone(),
            memo: PieceMemo::default(),
        }
    }

    /// Whether this loft over the range `own` of u and `other` over the range `theirs` are one map: one blend, and per
    /// section one piece of a curve or one point, which each section evaluates over the range of its side. A section
    /// run straight on beyond the ends of a range ([`LoftSurface::straight_beyond`]) evaluates its piece between them,
    /// so two continuations of one loft from different ends are one map over ranges that lie each between its own
    /// ends, also where one reaches beyond the ends of the other; beyond its ends each runs on along its own rays.
    ///
    /// # Preconditions
    /// `own` and `theirs` are not empty.
    ///
    /// # Cost
    /// A comparison of the blends and per section of the pieces; no allocation.
    pub(crate) fn is_one_map_over(&self, other: &LoftSurface, ranges: [Range; 2]) -> bool {
        self.blend == other.blend
            && self.sections.len() == other.sections.len()
            && self
                .sections
                .iter()
                .zip(&other.sections)
                .all(|(a, b)| a.is_one_map_over(b, ranges))
    }

    /// Returns an evaluator of the point and derivatives through second order. Consecutive calls
    /// at the same u share the section derivatives. The weights and the sums at each v are those
    /// of [`SurfaceEval::derivatives`], including at nodes. The evaluator accepts any sampling order.
    ///
    /// # Preconditions
    /// Each (u, v) lies in the domain of the Loft.
    ///
    /// # Cost
    /// One allocation for four vectors per section. Linear time in the number of sections per call,
    /// evaluating the section Curves only on the first call and when u changes.
    pub fn second_derivatives_by_row(&self) -> impl Fn(f64, f64) -> SurfaceDerivatives + '_ {
        let last = std::cell::Cell::new(None);
        let row = std::cell::RefCell::new(Vec::with_capacity(self.sections.len()));
        move |u, v| {
            let reuse = last.get().is_some_and(|key| {
                compare_exact(key, u, "the key of the cached row must be the same sampling parameter")
                    == Ordering::Equal
            });
            if !reuse {
                let mut values = row.borrow_mut();
                values.clear();
                values.extend(self.sections.iter().map(|section| section.derivatives(u, 2)));
                last.set(Some(u));
            }
            let values = row.borrow();
            self.blend.with_derivatives_at::<3, _>(v, |weights| {
                let rows = self
                    .jet_from(u, v, weights, |j, _| values[j])
                    .expect("all sections have derivatives through second order");
                SurfaceDerivatives::from_fn(2, |i, j| rows[i][j])
            })
        }
    }

    /// The sections, in the order of the nodes.
    pub fn sections(&self) -> &[LoftSection] {
        &self.sections
    }

    /// The weights in v.
    pub fn blend(&self) -> &LoftBlend {
        &self.blend
    }

    /// Bounds of |∂uⁱ ∂vᵐ (L − A)| over `region` for i + m ≤ 4 (entry `[i][m]`, 0 above), with L the surface and A(v) =
    /// Σⱼ Lⱼ(v) · aⱼ the points aⱼ = `about(j)` carried by the weights: ∂uⁱ ∂vᵐ (L − A) = Σⱼ Lⱼ⁽ᵐ⁾(v) · (Pⱼ⁽ⁱ⁾(u) − δᵢ₀
    /// aⱼ). Each entry is the smaller of two bounds, each of which holds:
    ///
    /// - **By magnitudes:** Σⱼ |Lⱼ⁽ᵐ⁾| · |Pⱼ⁽ⁱ⁾ − δᵢ₀ aⱼ| with the bounds of the weights from their hodographs
    ///   ([`Nurbs::hodograph_bounds`]) and of the pieces ([`LoftSection::derivative_bounds_to_fourth`]). For i = 0
    ///   about the middle r of the box of Pⱼ − aⱼ of section 0: the weights sum to 1 and their derivatives to 0, so
    ///   L − A = r + Σⱼ Lⱼ · (Pⱼ − aⱼ − r) and its derivatives in v are Σⱼ Lⱼ⁽ᵐ⁾ · (Pⱼ − aⱼ − r), and only the spread
    ///   of the pieces about r enters. A direction that turns over the region costs nothing here, but what the
    ///   sections share adds up by its length in every section.
    /// - **By ranges:** the length of the box of the ranges ([`LoftSurface::relative_derivative_ranges`]), which are
    ///   summed about section 0 for every order, so that what the sections share cancels; a direction that turns
    ///   costs up to a factor √3 here. Over each piece of the weights in v on its own ([`LoftBlend::spans`]), within
    ///   which the derivatives of all weights are those of one polynomial and their ranges move together; over pieces
    ///   taken together they would not. The largest over the pieces bounds the orders up to the third over the region,
    ///   whose derivatives are bounded on either side of a node. Their third order bounds are Lipschitz
    ///   constants for the second derivatives.
    ///
    /// The pure fourth derivative in v has an infinite bound across spans of the weights. A single expansion
    /// across the spans needs a separate proof of smoothness over the union, as in
    /// [`SurfaceEval::tight_higher_derivative_bounds`]. A Curve or map whose third derivative may jump also
    /// gives an infinite bound for its fourth derivative.
    /// A bound of ∞ stays in the entries it enters. Every bound rounded up
    /// ([`UpperBound`]), the boxes of Pⱼ − aⱼ on ranges rounded outward. Empty where a curve has no bounds.
    ///
    /// The bounds of the higher derivatives of the loft (`about` the origin) and of a guided loft, which
    /// moves L − P with P the point of its anchor ([`crate::GuidedLoftSurface`]).
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane.
    /// - `about`: per section the point aⱼ.
    ///
    /// # Returns
    /// The bounds, conservative.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and not empty; `about` gives a point for every section.
    ///
    /// # Cost
    /// Per section the bounds of its piece, its derivatives at the middle of the range of u and its box, once; per
    /// piece of the weights in v their ranges and O(25 · sections) operations on ranges. O(sections · pieces)
    /// storage for the terms of both axes.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftBlend, LoftSection, LoftSurface, SectionMap};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // Two segments of length 2, 1 apart in z: L_u has the length 2, L_v the length 1, nothing beyond.
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 2.0 };
    /// let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    /// let loft = LoftSurface::new(vec![piece(0.0), piece(1.0)], LoftBlend::new(&[0.0, 1.0]));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// let b = loft.relative_derivative_bounds(region, |_| Vec3::ZERO).expect("bounds").map(|r| r.map(|x| x.value()));
    /// assert!(b[1][0] >= 2.0 && b[0][1] >= 1.0);
    /// assert_eq!((b[2][0], b[0][2], b[3][0]), (0.0, 0.0, 0.0));
    /// // What both sections share cancels: L_uv vanishes, though each section has the speed 2.
    /// assert!(b[1][1] < 1e-12);
    /// ```
    pub fn relative_derivative_bounds(
        &self,
        region: Box2,
        about: impl Fn(usize) -> Vec3,
    ) -> Option<[[UpperBound; 5]; 5]> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let sections = self.section_terms(u0, u1, about)?;
        Some(self.blend.weight_terms(v0, v1).relative_bounds(&sections))
    }

    /// Ranges of the coordinates of ∂uⁱ ∂vᵏ X over `region` for i + k ≤ 4 (entry `[i][k]`), X = Σⱼ Lⱼ(v) (Cⱼ(u) − aⱼ)
    /// the loft about the points `about(j)` (Cⱼ the section j, aⱼ its point, 0 for the loft itself): from the ranges of
    /// the derivatives of the weights over the range of v ([`Nurbs::derivative_ranges`]) and of the sections over the
    /// range of u ([`LoftSurface::section_terms`]), summed about the ranges of section 0 (Σ Lⱼ = 1, Σ Lⱼ⁽ᵏ⁾ = 0 for k ≥
    /// 1), so that a wide range of a weight multiplies only the spread of the sections. As in the Taylor patches, the
    /// error of the evaluations at the middle is not added. Unbounded ([`Range::ALL`]) where a factor is: an order of a
    /// section whose bound over the range of u is ∞ (where its derivative of that order or one below may jump), the
    /// fourth derivatives of the weights across a possible third derivative jump. Empty where a section has no bounds
    /// over the region.
    ///
    /// The bounds of the derivatives of a loft by ranges ([`LoftSurface::relative_derivative_bounds`]), and its
    /// enclosures and those of a guided loft where no third derivative jumps
    /// ([`LoftSurface::smooth_derivative_ranges`]).
    ///
    /// # Preconditions
    /// `region` is bounded and lies in the domain.
    ///
    /// # Cost
    /// Per section its bounds and its derivatives at the middle of the range of u, per weight its ranges, and O(25 ·
    /// sections) operations on ranges; two allocations. About 6 to 7 µs for a loft of three sections.
    pub(crate) fn relative_derivative_ranges(
        &self,
        region: Box2,
        about: impl Fn(usize) -> Vec3,
    ) -> Option<[[[Range; 3]; 5]; 5]> {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let sections = self.section_terms(u0, u1, about)?;
        Some(summed_ranges::<0>(&sections, &self.blend.weight_ranges(v0, v1)))
    }

    /// The ranges of [`LoftSurface::relative_derivative_ranges`] where none of the fourth order is unbounded, so that
    /// no third derivative of the loft jumps within `region` (a node of the weights, a joint of a section in its third
    /// derivative), across which the fourth have no bound; empty otherwise, and where those are. For the enclosures of
    /// the derivatives of a loft and of a guided loft ([`SurfaceEval::derivative_enclosures`]), which are empty there.
    ///
    /// # Preconditions
    /// Those of [`LoftSurface::relative_derivative_ranges`].
    ///
    /// # Cost
    /// That of [`LoftSurface::relative_derivative_ranges`].
    pub(crate) fn smooth_derivative_ranges(
        &self,
        region: Box2,
        about: impl Fn(usize) -> Vec3,
    ) -> Option<[[[Range; 3]; 5]; 5]> {
        let x = self.relative_derivative_ranges(region, about)?;
        let bounded = |r: &Range| r.lo().is_finite() && r.hi().is_finite();
        (0..=NEXT_DERIVATIVE_ORDER)
            .all(|i| x[i][NEXT_DERIVATIVE_ORDER - i].iter().all(bounded))
            .then_some(x)
    }

    /// What the bounds and the ranges of the derivatives over the range [u0, u1] take of each section j
    /// ([`SectionTerms`]), with the point aⱼ = `about(j)`: the bounds of its piece, and the ranges of Cⱼ − aⱼ by its
    /// box, of its first derivative ([`LoftSection::derivative_ranges`]), of the orders 2 and 3 in the centred form
    /// ([`Range::centred_coordinates`]: the values at the middle of the range of u within the bound of the next order
    /// times the reach from it, met with the range symmetric about 0 from their own bound) and of the fourth symmetric
    /// about 0; unbounded where the bound of the order is ∞. Empty where a section has no bounds.
    ///
    /// # Preconditions
    /// u0 ≤ u1, both finite.
    ///
    /// # Cost
    /// Per section its bounds, its derivatives up to the third order at the middle and its box; one allocation.
    pub(crate) fn section_terms(&self, u0: f64, u1: f64, about: impl Fn(usize) -> Vec3) -> Option<Vec<SectionTerms>> {
        let u = Range::new(u0, u1);
        let mut sections = Vec::with_capacity(self.sections.len());
        for (j, section) in self.sections.iter().enumerate() {
            let mut terms = section.higher_terms(u)?;
            let (b, a) = (section.bounding_box(u0, u1), about(j));
            terms.rows[0] = std::array::from_fn(|k| {
                Range::new(b.min.component(k), b.max.component(k)).minus(Range::point(a.component(k)))
            });
            terms.rows[1] = section.derivative_ranges(u0, u1);
            sections.push(terms);
        }
        Some(sections)
    }

    /// The range the definition of the surface gives, without its continuation: [0, 1] along the pieces times
    /// [v₀, vₙ] from the first section to the last. A side face of a loft spans it.
    ///
    /// The nearest point of the surface needs a finite range to search ([`SurfaceEval::domain`] is unbounded
    /// in v), as that of a NURBS surface searches the range of its knots.
    ///
    /// # Returns
    /// The box [0, 1] × [v₀, vₙ].
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftBlend, LoftSection, LoftSurface, SectionMap};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 1.0 };
    /// let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    /// let s = LoftSurface::new(vec![piece(0.0), piece(1.0), piece(3.0)], LoftBlend::new(&[0.0, 1.0, 2.5]));
    /// assert_eq!(s.defined_range(), Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.5)));
    /// ```
    pub fn defined_range(&self) -> Box2 {
        let nodes = self.blend.nodes();
        Box2::new(Vec2::new(0.0, nodes[0]), Vec2::new(1.0, nodes[nodes.len() - 1]))
    }

    /// A range that surely contains d · S_v(u, v) for every (u, v) of `region`, by interval arithmetic from the ranges
    /// of the coordinates of S_v (see [`SurfaceEval::normal_cone`] of this type, which bounds S_v the same way): e.g.
    /// on which side of the plane of a section the surface leaves it, over a piece of the section (a region of no
    /// height at its node).
    ///
    /// The side to which a loft leaves its first and its last section decides how its caps face, and it must
    /// be one side all along a section; only the surface can bound its derivative in v over a region.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane, possibly of no width in u or v.
    /// - `direction`: the direction to measure S_v along, e.g. the normal of a section.
    ///
    /// # Returns
    /// The range of d · S_v over `region`: conservative, deterministic, and shrinking with the region.
    ///
    /// # Preconditions
    /// `region` is not empty and bounded.
    ///
    /// # Cost
    /// Per section a box of its piece and of its derivative, and the ranges of its weight and its slope.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Line, LoftBlend, LoftSection, LoftSurface, SectionMap};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A segment and the same segment 2 above it, over v from 0 to 1: S_v = (0, 0, 2) everywhere.
    /// let map = SectionMap::Affine { t_start: 0.0, t_end: 1.0 };
    /// let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    /// let s = LoftSurface::new(vec![piece(0.0), piece(2.0)], LoftBlend::new(&[0.0, 1.0]));
    /// let along = s.v_slope_range(Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)), Vec3::Z);
    /// assert!(along.lo() <= 2.0 && 2.0 <= along.hi() && along.lo() > 0.0);
    /// ```
    pub fn v_slope_range(&self, region: Box2, direction: Vec3) -> Range {
        let (_, sv) = self.derivative_ranges(region);
        let along = |k: usize| sv[k].times(Range::point(direction.component(k)));
        along(0).plus(along(1)).plus(along(2))
    }

    /// The ranges of the coordinates of S_u and of S_v over `region`, by interval arithmetic about references:
    /// S_u = c′ + Σⱼ Lⱼ · (Pⱼ′ − c′), because the weights sum to 1, and S_v = Σⱼ Lⱼ′ · (Pⱼ − c), because their
    /// derivatives sum to 0, with c and c′ the middles of the boxes of section 0. Summed about a reference, the ranges do
    /// not grow with the distance of the surface from the origin, and a wide range of a weight multiplies only the
    /// spread of the sections about it.
    pub(crate) fn derivative_ranges(&self, region: Box2) -> ([Range; 3], [Range; 3]) {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let weights: Vec<[Range; 2]> = self
            .blend
            .weights()
            .iter()
            .map(|w| [w.value_range(v0, v1), w.slope_range(v0, v1)])
            .collect();
        LoftSurface::derivative_ranges_of(&self.section_ranges(u0, u1), &weights)
    }

    /// Per section the ranges of the coordinates of its piece and of its derivative over [u0, u1]
    /// ([`LoftSection::bounding_box`], [`LoftSection::derivative_ranges`]): what the enclosures of the loft over a
    /// region with that range of u take from its sections, computed once for all of them.
    ///
    /// # Preconditions
    /// u0 ≤ u1; [u0, u1] lies in the domain of every section.
    ///
    /// # Cost
    /// A box and a derivative box per section; one allocation.
    pub(crate) fn section_ranges(&self, u0: f64, u1: f64) -> Vec<SectionRanges> {
        self.sections
            .iter()
            .map(|s| SectionRanges {
                value: ranges3(&s.bounding_box(u0, u1)),
                slope: s.derivative_ranges(u0, u1),
            })
            .collect()
    }

    /// [`LoftSurface::derivative_ranges`] from the ranges of the sections over the range of u (`sections`,
    /// [`LoftSurface::section_ranges`]) and per weight the ranges of its value and its slope over the range of v
    /// (`weights`, [`Nurbs::value_range`] and [`Nurbs::slope_range`]): the same values, for a caller that has them at
    /// hand (a guided loft, which encloses its pieces about its anchors with them as well).
    ///
    /// # Preconditions
    /// One entry per section in each.
    ///
    /// # Cost
    /// O(sections) interval arithmetic, no allocation.
    pub(crate) fn derivative_ranges_of(sections: &[SectionRanges], weights: &[[Range; 2]]) -> ([Range; 3], [Range; 3]) {
        let reference = middle_of(&sections[0].value);
        let slope_reference = middle_of(&sections[0].slope);
        let mut su = <[f64; 3]>::from(slope_reference).map(Range::point);
        let mut sv = [Range::point(0.0); 3];
        for (section, [value, slope]) in sections.iter().zip(weights) {
            add_weighted(&mut su, *value, &section.slope, slope_reference);
            add_weighted(&mut sv, *slope, &section.value, reference);
        }
        (su, sv)
    }

    /// The same loft under the similarity `t`: every section's image ([`LoftSection::similar`]), the weights kept,
    /// so that u and v stay. What [`SurfaceEval::similar`] wraps, and what a guided loft moves its loft with. Empty
    /// where a curve has no image.
    pub(crate) fn moved(&self, t: &Transform) -> Option<LoftSurface> {
        Some(LoftSurface {
            sections: self.sections.iter().map(|s| s.similar(t)).collect::<Option<_>>()?,
            blend: self.blend.clone(),
            memo: PieceMemo::default(),
        })
    }

    /// The curve of the line `line` on this surface, closing with the period of the surface in u where it has one along
    /// the line.
    fn curve_on(&self, line: Line2, closes: Option<f64>) -> Curve {
        let surface = Surface::Loft(Arc::new(self.clone()));
        let pcurve = PCurve::Line2(line);
        Curve::Surface(Arc::new(match closes {
            Some(period) => SurfaceCurve::closing(surface, pcurve, period),
            None => SurfaceCurve::new(surface, pcurve),
        }))
    }

    /// The u line at the node of section `j`, where its map is affine and increasing and its curve a NURBS curve: the
    /// curve with its knots mapped affinely to u, exact. Empty where the knots so mapped come too close or the curve
    /// is no NURBS curve.
    fn reparametrized(&self, j: usize) -> Option<Curve> {
        let SectionShape::Piece(section) = &self.sections[j].shape else {
            return None;
        };
        let (Curve::Nurbs(n), true, true) = (&section.curve, section.map.is_affine(), section.map.is_increasing())
        else {
            return None;
        };
        let (t_start, t_end) = (section.map.t_start(), section.map.t_end());
        let knots = n.knots();
        let mapped = knots
            .knots()
            .iter()
            .map(|&k| (k - t_start) / (t_end - t_start))
            .collect();
        let knots = KnotVector::new(knots.degree(), mapped, knots.is_periodic()).ok()?;
        let curve = NurbsCurve::wound(Arc::new(knots), n.points().to_vec(), n.weights().to_vec(), n.winding()).ok()?;
        Some(Curve::Nurbs(Arc::new(curve)))
    }

    /// Σⱼ Lⱼ(v) · Pⱼ(u) with the values `weights` of the weights at v ([`LoftBlend::with_derivatives_at`]), entry j
    /// that of Lⱼ: [`SurfaceEval::eval`] away from a node, the same, for a caller that has the weights at hand (a
    /// guided loft, which sums its anchors over them as well).
    ///
    /// # Preconditions
    /// One entry per section; `weights` are those at a v that is no node.
    ///
    /// # Cost
    /// One point per section, no allocation.
    pub(crate) fn eval_weighted(&self, u: f64, weights: &[[f64; 1]]) -> Vec3 {
        self.sections
            .iter()
            .zip(weights)
            .fold(Vec3::ZERO, |sum, (section, l)| sum + section.point(u) * l[0])
    }

    /// [`SurfaceEval::derivatives`] up to the order N − 1 at (u, v) with the derivatives `weights` of the weights at v
    /// ([`LoftBlend::with_derivatives_at`]), entry j those of Lⱼ: the same values, for a caller that has the weights at
    /// hand (a guided loft, which sums its anchors over them as well).
    ///
    /// # Preconditions
    /// One entry per section, those at v; 1 ≤ N ≤ [`MAX_DERIVATIVE_ORDER`] + 1.
    ///
    /// # Cost
    /// One evaluation per section, no allocation.
    pub(crate) fn derivatives_weighted<const N: usize>(
        &self,
        u: f64,
        v: f64,
        weights: &[[f64; N]],
    ) -> SurfaceDerivatives {
        let rows = self
            .jet_weighted(u, v, weights)
            .expect("every section has derivatives through the third order");
        SurfaceDerivatives::from_fn(N - 1, |i, j| rows[i][j])
    }

    /// The partial derivatives through order N − 1, row i holding the v jet of the i-th derivative in u.
    /// Empty if a section lacks the requested fourth derivative.
    ///
    /// # Preconditions
    /// One weight per section at v, 1 ≤ N ≤ [`NEXT_DERIVATIVE_ORDER`] + 1. The sections are defined at u.
    pub(crate) fn jet_weighted<const N: usize>(&self, u: f64, v: f64, weights: &[[f64; N]]) -> Option<[[Vec3; N]; N]> {
        self.jet_from(u, v, weights, |_, section| {
            section.derivatives(u, (N - 1).min(MAX_DERIVATIVE_ORDER))
        })
    }

    /// The weighted sum of the section derivatives at u, taking the pure u derivatives directly
    /// from their section at a node. The caller supplies the weights at v and each section at u.
    fn jet_from<const N: usize>(
        &self,
        u: f64,
        v: f64,
        weights: &[[f64; N]],
        derivatives: impl Fn(usize, &LoftSection) -> [Vec3; MAX_DERIVATIVE_ORDER + 1],
    ) -> Option<[[Vec3; N]; N]> {
        let node = self.blend.node_at(v);
        let mut sum = [[Vec3::ZERO; N]; N];
        for (j, (section, l)) in self.sections.iter().zip(weights).enumerate() {
            let p = derivatives(j, section);
            for (i, row) in sum.iter_mut().enumerate() {
                let value = if i == NEXT_DERIVATIVE_ORDER {
                    section.fourth_derivative(u)?
                } else {
                    p[i]
                };
                for m in 0..N - i {
                    match (m, node) {
                        (0, Some(k)) if k == j => row[0] = value,
                        (0, Some(_)) => {}
                        _ => row[m] = row[m] + value * l[m],
                    }
                }
            }
        }
        Some(sum)
    }

    /// The box `b` cut in u at the ends beyond which a section is not evaluated ([`LoftSection::held_range`]), the
    /// ends beyond which the surface is not ([`crate::Surface::held_at_ends`]); in v the weights go on.
    ///
    /// # Cost
    /// O(sections).
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        self.sections.iter().fold(b, |b, section| {
            b.intersection(&ParameterAxis::U.band(section.held_range()))
        })
    }
}

impl LoftSurface {
    /// The range of u about `over` over which every section runs once around its curve at most
    /// ([`LoftSection::one_turn`]).
    ///
    /// # Preconditions
    /// Those of [`LoftSection::one_turn`].
    ///
    /// # Cost
    /// That of [`LoftSection::one_turn`] per section.
    pub(crate) fn one_turn(&self, over: Range) -> Range {
        self.sections.iter().fold(Range::ALL, |all, section| {
            all.meet_exact(section.one_turn(over))
                .expect("the ranges of all sections hold the range they are about")
        })
    }
}

impl SurfaceEval for LoftSurface {
    /// The section itself at a node; otherwise Σⱼ Lⱼ(v) · Pⱼ(u) ([`LoftSurface::eval_weighted`]).
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        if let Some(j) = self.blend.node_at(v) {
            return self.sections[j].point(u);
        }
        self.blend
            .with_derivatives_at::<1, _>(v, |weights| self.eval_weighted(u, weights))
    }

    /// ∂u^i ∂v^m S = Σⱼ Lⱼ^(m)(v) · Pⱼ^(i)(u) ([`LoftSection::derivatives`]); at a node the derivatives along u are
    /// those of the section there. One evaluation per section and weight, no allocation
    /// ([`LoftSurface::derivatives_weighted`]).
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        let with = |u, v| match order {
            0 => self
                .blend
                .with_derivatives_at::<1, _>(v, |w| self.derivatives_weighted(u, v, w)),
            1 => self
                .blend
                .with_derivatives_at::<2, _>(v, |w| self.derivatives_weighted(u, v, w)),
            2 => self
                .blend
                .with_derivatives_at::<3, _>(v, |w| self.derivatives_weighted(u, v, w)),
            _ => self
                .blend
                .with_derivatives_at::<{ MAX_DERIVATIVE_ORDER + 1 }, _>(v, |w| self.derivatives_weighted(u, v, w)),
        };
        with(u, v)
    }

    /// Where every section has its fourth derivative in closed form ([`LoftSection::has_fourth_derivative`]).
    fn has_fourth_derivatives(&self) -> bool {
        self.sections.iter().all(LoftSection::has_fourth_derivative)
    }

    /// ∂uⁱ ∂v⁴⁻ⁱ S = Σⱼ Lⱼ⁽⁴⁻ⁱ⁾(v) · Pⱼ⁽ⁱ⁾(u), as [`LoftSurface::derivatives`] one order higher; ∂v⁴ S = 0, the
    /// weights being at most cubic piece by piece. Empty exactly where a section has no fourth derivative in closed
    /// form ([`LoftSurface::has_fourth_derivatives`]).
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        self.blend.with_derivatives_at::<FOURTH_DERIVATIVES, _>(v, |weights| {
            let rows = self.jet_weighted(u, v, weights)?;
            Some(std::array::from_fn(|i| rows[i][NEXT_DERIVATIVE_ORDER - i]))
        })
    }

    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.normal_off_folds(u, v)
            .expect("a loft surface is regular where it is used, at its poles in the limit")
    }

    /// S_u × S_v normalized; on a pole, the node of a point within the parameter resolution, where S_u vanishes, the
    /// limit along the v line into the pole: S_uv × S_v at the first section, −(S_uv × S_v) at the last. Empty where
    /// sections cross each other, as at the place beyond two rings of different radius where the loft has shrunk to a
    /// point.
    fn normal_off_folds(&self, u: f64, v: f64) -> Option<Vec3> {
        let nodes = self.blend.nodes();
        let pole = self.pole_nodes().find(|&a| same_parameter(v, a));
        let Some(a) = pole else {
            return self.derivatives(u, v, 1).normal();
        };
        let d = self.derivatives(u, a, 2);
        let limit = d.at(1, 1).cross(d.at(0, 1));
        let limit = if compare_exact(a, nodes[0], "a node of a pole against the first node") == Ordering::Equal {
            limit
        } else {
            -limit
        };
        limit.normalized()
    }

    /// (1 where every section closes with the period 1, a whole period of a closed curve or a point,
    /// [`LoftSection::is_ring`]; never in v).
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        let ring = self.sections.iter().all(LoftSection::is_ring);
        (ring.then_some(1.0), None)
    }

    /// [`LoftSurface::defined_range`]: [0, 1] × [v₀, vₙ].
    fn defined_region(&self) -> Option<Box2> {
        Some(self.defined_range())
    }

    /// In u the range in which every section is defined and regular ([`LoftSection::domain`]), each with its reason;
    /// in v everything, the weights continuing without a fold, except at a pole, the node of a first or last section
    /// that is a point, where the surface ends (`Pole`): beyond it the lines through the point would run on through
    /// it. An empty request asks nothing.
    fn domain(&self, within: Box2) -> Domain {
        if within.is_empty() {
            return Domain::unlimited(Box2::empty());
        }
        let (mut lo, mut hi) = (within.min.x, within.max.x);
        let mut limits = [None; 4];
        for section in &self.sections {
            let d = section.domain(lo, hi);
            if d.start.is_some() {
                limits[SurfaceSide::UMin.index()] = d.start;
            }
            if d.end.is_some() {
                limits[SurfaceSide::UMax.index()] = d.end;
            }
            match d.range {
                Some(range) => (lo, hi) = range.ends(),
                None => {
                    return Domain {
                        range: Box2::empty(),
                        limits,
                    };
                }
            }
        }
        let nodes = self.blend.nodes();
        let end = |j: usize, open: f64| {
            if self.sections[j].as_point().is_some() {
                nodes[j]
            } else {
                open
            }
        };
        let across = Box2::new(Vec2::new(lo, within.min.y), Vec2::new(hi, within.max.y));
        let cut = Domain::cut_in_v(
            across,
            end(0, f64::NEG_INFINITY),
            end(nodes.len() - 1, f64::INFINITY),
            DomainLimit::Pole,
        );
        for side in [SurfaceSide::VMin, SurfaceSide::VMax] {
            limits[side.index()] = cut.limit(side);
        }
        Domain {
            range: cut.range,
            limits,
        }
    }

    /// c + Σⱼ range(Lⱼ over [v0, v1]) · (box(Pⱼ over [u0, u1]) − c) per coordinate, with c the middle of the box of
    /// section 0: S = c + Σⱼ Lⱼ · (Pⱼ − c), because the weights sum to 1. The image of a range under a monotone map is
    /// the range of the images of its ends, and the range of a weight the hull of its Bernstein coefficients. The sum
    /// takes the ranges of the weights apart, as if they did not sum to 1; so the box is its meet with the union of the
    /// boxes of the pieces, widened per coordinate by M times its width, M the negative part of the weights over
    /// [v0, v1] ([`LoftSurface::negative_weight`]): S = (1 + M) · A − M · B with A and B convex combinations of the
    /// points of the pieces, the weights split into their positive and negative parts. Between the nodes of a loft of
    /// two sections M is 0 and the box the union. Conservative up to the rounding of the sum of the weights, and every
    /// factor shrinks with the region.
    fn bounding_box(&self, region: Box2) -> Box3 {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let boxes: Vec<[Range; 3]> = self.sections.iter().map(|s| ranges3(&s.bounding_box(u0, u1))).collect();
        let reference = middle_of(&boxes[0]);
        let mut sum = <[f64; 3]>::from(reference).map(Range::point);
        for (ranges, weight) in boxes.iter().zip(self.blend.weights()) {
            add_weighted(&mut sum, weight.value_range(v0, v1), ranges, reference);
        }
        let hull = boxes
            .iter()
            .skip(1)
            .fold(boxes[0], |all, b| std::array::from_fn(|k| all[k].union(b[k])));
        let negative = self.negative_weight(v0, v1);
        let hull = hull.map(|r| widened_by_share(r, negative));
        sum = std::array::from_fn(|k| sum[k].meet_exact(hull[k]).unwrap_or(hull[k]));
        box3(sum)
    }

    /// d · c + Σⱼ range(Lⱼ over [v0, v1]) · (range(d · Pⱼ over [u0, u1]) − d · c), with d · c the middle of the extent
    /// of section 0 along d, as [`SurfaceEval::bounding_box`] of this type sums its boxes about a reference: the extent
    /// of each piece along d ([`LoftSection::extent_along`]) in place of its box, met with the hull of the extents of
    /// the pieces widened as the box is by the negative part of the weights; never wider than the extent of the box
    /// ([`SurfaceEval::bounding_box`]), with which it meets. Conservative up to the rounding of the sum of the weights.
    ///
    /// A loft side by side with another surface parts from it along its normal long before their boxes do,
    /// which the extent of the box does not show along a direction that is no axis: an oblique cylinder and a loft
    /// between two circles that nearly follows it, 0.1 to 1.3 apart, laid out more pairs of pieces than the search
    /// for start points of their intersection allows.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let (u0, u1, v0, v1) = (region.min.x, region.max.x, region.min.y, region.max.y);
        let first = self.sections[0].extent_along(u0, u1, d);
        let reference = if first.lo().is_finite() && first.hi().is_finite() {
            (first.lo() + first.hi()) / 2.0
        } else {
            0.0
        };
        let mut sum = Range::point(reference);
        let mut hull = first;
        for (section, weight) in self.sections.iter().zip(self.blend.weights()) {
            let extent = section.extent_along(u0, u1, d);
            let about = Range::new(extent.lo() - reference, extent.hi() - reference);
            sum = sum.plus(weight.value_range(v0, v1).times(about));
            hull = hull.union(extent);
        }
        let hull = widened_by_share(hull, self.negative_weight(v0, v1));
        sum = sum.meet_exact(hull).unwrap_or(hull);
        let (lo, hi) = self.bounding_box(region).extent_along(d);
        let boxed = Range::new(lo, hi);
        sum.meet_exact(boxed).unwrap_or(boxed).ends()
    }

    /// The cone about the box of S_u × S_v, from the ranges of S_u and S_v (summed about references as the box) by the
    /// interval arithmetic of the cross product ([`cone_of_ranges`]): a box of normals that misses the origin lies in
    /// the cone of its corners. No statement where the box holds the origin or is unbounded. On a surface
    /// with poles, where S_u vanishes, every subset of the poles factored out of S_u gives a cone as well
    /// ([`LoftSurface::factored_normal_cone`]), each holding every normal: the narrowest of them all. Near one pole the
    /// factor of that pole alone keeps the cone narrow, far from it the plain one.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let (su, sv) = self.derivative_ranges(region);
        let plain = cone_of_ranges(su, sv);
        let mut poles = [0.0; 2];
        let mut count = 0;
        for a in self.pole_nodes() {
            poles[count] = a;
            count += 1;
        }
        if count == 0 {
            return plain;
        }
        let sections = self.section_ranges(region.min.x, region.max.x);
        let subsets: &[&[usize]] = if count == 1 { &[&[0]] } else { &[&[0], &[1], &[0, 1]] };
        subsets
            .iter()
            .map(|subset| {
                let mut factored = [0.0; 2];
                for (slot, &k) in factored.iter_mut().zip(subset.iter()) {
                    *slot = poles[k];
                }
                self.factored_normal_cone(region, &factored[..subset.len()], &sections, sv)
            })
            .fold(plain, |narrowest, cone| {
                match compare_exact(
                    cone.half_angle(),
                    narrowest.half_angle(),
                    "the angles of two cones that both hold every normal, the narrower of which is kept; a tie keeps \
                     either",
                ) {
                    Ordering::Less => cone,
                    Ordering::Equal | Ordering::Greater => narrowest,
                }
            })
    }

    /// (the boundaries of the spans of the curve of every section mapped back to u, and the places where a cubic map
    /// changes its piece, merged and without slivers; the spans of the weights: the knot intervals between the nodes,
    /// the transitions and
    /// the rays beyond them).
    ///
    /// # Preconditions
    /// Those of the trait; the region is bounded in u where a section is a circle or an ellipse.
    /// The u line at the node of a first or last section that is a point; none for a loft of pieces of curves alone,
    /// which is regular everywhere by its definition.
    fn poles(&self) -> Vec<Singularity> {
        self.pole_nodes()
            .map(|a| Singularity::new(ParameterAxis::U, a, SingularityKind::Pole))
            .collect()
    }

    /// Across u the joints of the sections, each with its order ([`LoftSection`]: those of their curves mapped back,
    /// the breaks of their maps, the ends of a straight run), the lowest where several sections have one at the same
    /// u; across v the joins of the weights ([`Nurbs::joints`]); the seams of a ring at the whole numbers of u; the
    /// poles at the nodes of points ([`SurfaceEval::poles`]).
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        poles_in(&mut out, &self.poles(), region);
        let span_u = across(region, ParameterAxis::V);
        let mut joints = Vec::new();
        for section in &self.sections {
            section.joints(span_u.0, span_u.1, &mut joints);
        }
        lines_in(
            &mut out,
            ParameterAxis::V,
            span_u,
            joints
                .into_iter()
                .map(|(at, order)| (at, SingularityKind::Joint(order))),
        );
        if let Some(period) = self.periods().0 {
            seams_in(
                &mut out,
                ParameterAxis::V,
                across(region, ParameterAxis::V),
                0.0,
                period,
            );
        }
        let span_v = across(region, ParameterAxis::U);
        lines_in(
            &mut out,
            ParameterAxis::U,
            span_v,
            self.blend.weights()[0]
                .joints(span_v.0, span_v.1)
                .into_iter()
                .map(|(at, order)| (at, SingularityKind::Joint(order))),
        );
        canonical(out)
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let (u0, u1) = (region.min.x, region.max.x);
        let mut inner = Vec::new();
        for section in &self.sections {
            section.inner_bounds(u0, u1, &mut inner);
        }
        inner.sort_by(|a, b| compare_exact(*a, *b, "boundaries of spans in u, sorted"));
        let mut us = vec![u0];
        for x in inner {
            let last = *us.last().expect("the start is there");
            if !is_sliver(last, x) && !is_sliver(x, u1) {
                us.push(x);
            }
        }
        us.push(u1);
        (us, self.blend.weights()[0].spans(region.min.y, region.max.y))
    }

    /// Bounds of |S_u| and |S_v|: the longest vectors of their ranges, summed about references as for the normal cone;
    /// ∞ over a region on which a range is unbounded.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let (su, sv) = self.derivative_ranges(region);
        Some(Vec2::new(
            UpperBound::length_over(su).value(),
            UpperBound::length_over(sv).value(),
        ))
    }

    /// The entries of the third and the fourth order of [`LoftSurface::relative_derivative_bounds`] about the origin:
    /// for i = 0 about the middle of the box of section 0, so that the bound does not grow with the distance from the
    /// origin, and by ranges where what the sections share cancels. The weights are cubic or linear on every span and
    /// their fourth derivative vanishes there. Its bound from the separate spans is infinite across spans.
    /// Empty where a Curve has no bounds.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let u = Range::new(region.min.x, region.max.x);
        let weights = self.blend.weight_terms(region.min.y, region.max.y);
        let b = if let [a, b] = self.sections.as_slice()
            && weights.affine()
        {
            // With affine weights every nonzero term of total order ≥ 3 has at least two derivatives in u.
            // A continuation can carry nonzero bounds on the higher derivatives of the weights.
            let terms = [a.higher_terms(u)?, b.higher_terms(u)?];
            weights.bound_rows::<2>(&terms)
        } else {
            weights.relative_bounds(&self.section_terms(u.lo(), u.hi(), |_| Vec3::ZERO)?)
        };
        Some(HigherDerivativeBounds {
            third: std::array::from_fn(|i| b[i][3 - i]),
            fourth: std::array::from_fn(|i| b[i][4 - i]),
        })
    }

    /// ∂uⁱ ∂vʲ S = Σₘ Lₘ⁽ʲ⁾ Cₘ⁽ⁱ⁾ per coordinate over ranges ([`LoftSurface::smooth_derivative_ranges`] about the
    /// origin), the sum over the sections as ranges, so that sections whose terms cancel are not added by their
    /// lengths. Empty where a third derivative may jump within the region.
    ///
    /// # Cost
    /// That of [`LoftSurface::relative_derivative_ranges`].
    fn derivative_enclosures(&self, region: Box2) -> Option<DerivativeEnclosures> {
        let x = self.smooth_derivative_ranges(region, |_| Vec3::ZERO)?;
        Some(DerivativeEnclosures::from_fn(|i, j| x[i][j]))
    }

    /// The v line at u is Σₖ Nₖ(v) · Qₖ with Qₖ = Σⱼ cⱼₖ · Pⱼ(u) and cⱼₖ the coefficients of the weights: a NURBS curve
    /// over their knots, not rational, exact, with the same extension. The u line at a node vⱼ is the curve of section
    /// j with its knots mapped to u where its map is affine and increasing and it is a NURBS curve, exact. Otherwise,
    /// and where the curve of a v line cannot be proven regular, the curve of the line on this surface. Each with the
    /// parameter of the surface. Empty only for the u line at the node of a point, a pole.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        if axis == ParameterAxis::U && self.pole_nodes().any(|a| same_parameter(at, a)) {
            return None;
        }
        match axis {
            ParameterAxis::V => {
                let knots = self.blend.knots();
                let points: Vec<Vec3> = self.sections.iter().map(|s| s.point(at)).collect();
                let control = (0..knots.count())
                    .map(|k| {
                        points
                            .iter()
                            .zip(self.blend.weights())
                            .fold(Vec3::ZERO, |sum, (&p, w)| sum + p * w.points()[k])
                    })
                    .collect();
                match NurbsCurve::new(Arc::clone(knots), control, Vec::new()) {
                    Ok(curve) => Some(Curve::Nurbs(Arc::new(curve))),
                    Err(_) => Some(self.curve_on(Line2::new(Vec2::new(at, 0.0), Vec2::Y), None)),
                }
            }
            ParameterAxis::U => {
                let exact = self.blend.node_at(at).and_then(|j| self.reparametrized(j));
                Some(exact.unwrap_or_else(|| self.curve_on(Line2::new(Vec2::new(0.0, at), Vec2::X), self.periods().0)))
            }
        }
    }

    /// The span of every section at u (that of its curve mapped back, cut by the pieces of a cubic map; beyond where a
    /// map folds the one that begins there, [`LoftSection::span_at`]), intersected; the span of the weights at v.
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for section in &self.sections {
            let (a, b) = section.span_at(u);
            lo = larger_exact(
                lo,
                a,
                "starts of spans, the latest of which starts the span; a tie changes nothing",
            );
            hi = smaller_exact(
                hi,
                b,
                "ends of spans, the earliest of which ends the span; a tie changes nothing",
            );
        }
        let (v0, v1) = self.blend.weights()[0].span_at(v);
        Vec2::new(hi - lo, v1 - v0)
    }

    /// u runs over [0, 1] along the pieces, v over the nodes: both free.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, false]
    }

    /// Every section's image ([`LoftSurface::moved`]).
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Loft(Arc::new(self.moved(t)?)))
    }
}

/// A short description for developers, e.g. `loft sections=3`.
impl fmt::Display for LoftSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "loft sections={}", self.sections.len())
    }
}

#[cfg(test)]
mod tests;
