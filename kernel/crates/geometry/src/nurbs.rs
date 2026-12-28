//! NURBS curves in space ([`NurbsCurve`]) and in the parameter plane ([`NurbsCurve2`]): rational B-splines up to the
//! degree [`MAX_NURBS_DEGREE`], open or periodic, one generic type [`Nurbs`] over the space of the control points.
//! Not rational is a property with a fast path, not a type of its own.
//!
//! An open curve is continued beyond its range of knots (the extension): C(t_max + s) = B + s · D + φ(s) · E with the
//! data at the end, B = C(t_max), D = C′(t_max), E = C″(t_max), and φ(s) = s²/2 − s³/(6ℓ) over the transition
//! 0 ≤ s ≤ ℓ, φ(s) = ℓ²/3 + (s − ℓ) · ℓ/2 beyond, the ray; ℓ is [`EXTENSION_TRANSITION_SPANS`] widths of the last
//! knot interval. The curvature across the end fades linearly to zero over the transition, then the curve runs
//! straight on. The extension is C2 at the end and at the end of the transition, in the parametrization, and runs on
//! as long as it is regular (see [`Nurbs::domain`]); at the start the same with s = t_min − t and D = −C′(t_min).
//!
//! Whether an open curve is continued is a property of the curve, per end, established by its creator. Every curve its
//! creator knows as a whole (a file, a fit of a profile) is continued, as above. A curve whose data end where its
//! creator stopped computing it ([`Nurbs::bounded`]: a branch of an intersection over the region of its search) ends
//! there with the reason ([`DomainLimit`], [`DomainLimit::EndOfData`] where the object goes on beyond the data): its
//! domain ends there, and evaluating it beyond is a violated precondition.
//!
//! Boxes and cones come from the pieces in Bernstein form ([`Segment`]): the knot intervals extracted, the transition
//! a cubic, the ray a line. A piece lies in the hull of its coefficients, and its derivative in the cone of the
//! coefficients of its derivative.
//!
//! A periodic curve in the parameter plane may wind: control point i + N is control point i plus the winding W, so
//! that c(t + period) = c(t) + W. That is the unrolled image of a closed curve on a periodic surface, e.g. an ellipse
//! on a cylinder, whose u grows by 2π per turn; curves on periodic surfaces are unrolled, never split at the seam. A
//! wound curve has no period, like a wound side of an intersection curve.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, FIT_ACCURACY, InnerProductSpace, LINEAR_RESOLUTION, MODEL_SPACING,
    Placement, Range, Roots, SolveError, TENTH, Transform, UpperBound, Vec2, Vec3, VectorSpace, binomial, classify,
    compare_exact, compare_parameters, compare_with_tolerance, cross_of_ranges, equal_exact, is_sliver, larger_exact,
    largest_exact, parameter_resolution_at, same_parameter, smaller_exact, sqrt, total_order_key,
};

use crate::analytic_box::{box3, ranges3};
use crate::bernstein::{Coordinates, SEGMENT_CAPACITY, Segment, cone_of, derivative_coefficient_ranges, length_of};
use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, PCurveDerivatives};
use crate::domain::{CurveDomain, DomainLimit};
use crate::eval::{CurveEval, PCurveEval, derivative_box_from};
use crate::knots::{KnotVector, NurbsError, with_width};
use crate::normal_cone::NormalCone;
use crate::nurbs_axis::{Axis, End, Kind, Piece, Place};
use crate::pcurve::PCurve;
use crate::periodic::{covers_period, periods_between};
use crate::pieces::{Coefficients, Join, PIECE_DEGREE, PIECE_POINTS, hermite_points};
use crate::squared_distance::SquaredDistance;

/// The length ℓ of the transition of the extension, in widths of the last knot interval. The transition fades the
/// curvature over the same stretch over which the geometry fixes its shape at the end. Shorter would mean fast
/// changing curvature (large third derivative, restless fits across the end), longer more bending (the ray points
/// along D + ℓ/2 · E) and an earlier fold where the end is concave. Depends on the parametrization, not on the size.
pub const EXTENSION_TRANSITION_SPANS: f64 = 1.0;

/// The share of the speed at the end of an open curve down to which its extension counts as regular; where it has
/// become slower the extension folds, and the domain ends before. A tenth, because whatever runs along the extension by
/// its length (a branch of an intersection, a curve in the parameter plane) has the parameter as its function, whose
/// derivatives of the orders 1, 2 and 3 grow by the powers 1, 3 and 5 of the inverse of this share towards the fold: at
/// a tenth the third is 10⁵ times that at the end and keeps ten digits, and the parameter runs at most ten times as
/// fast, which a few pieces follow. The speed falls with the root of the way left to the fold, so the domain ends a
/// hundredth of the length of the extension before it. A smaller share leaves derivatives of rounding alone at the end
/// of the domain, a larger one shortens the extension.
const EXTENSION_LEAST_SPEED: f64 = 0.1;

/// The degree of the polynomial that the extension is over its transition: φ is a cubic there.
pub(crate) const TRANSITION_DEGREE: usize = 3;

/// How often a piece is halved at most to prove its regularity: in the constructor of a NURBS and for the regular
/// range of the extension of a surface. After 10 halvings a piece is a thousandth (2⁻¹⁰) of a span wide: so precisely
/// lies the bound of the regular range, and a NURBS is refused only where it is almost singular on a thousandth of an
/// interval, where normals and tracing would be badly conditioned anyway. Depends only on the parametrization.
pub const REGULARITY_MAX_DEPTH: usize = 10;

/// The least cosine of the angle between a step of the polygon of the hull of a part of a curve and the chord of the
/// part for the part to go one way ([`Nurbs::cut_where_it_turns`]): that of 60°. The tangents of such a part differ by
/// at most 120°, so it holds no place where the curve turns round. A larger one would cut a quarter of a circle, over
/// which a quadrature converges as it is; at 0 a tangent might be all but opposite to another.
const ONE_WAY: f64 = 0.5;

/// The multiplicity of a join of two quintics C2: the degree less the two derivatives that stay continuous beyond the
/// value, which is what a [`KnotVector`] allows at most.
const JOIN_MULTIPLICITY: usize = PIECE_DEGREE - 2;

/// The rule of the layout of quintic Bézier pieces joined C2 that a curve breaks ([`Nurbs::c2_quintic_layout`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NotC2Quintics {
    /// Another degree than [`PIECE_DEGREE`], the one given.
    Degree(usize),
    /// Weights: the curve is rational.
    Rational,
    /// Runs of equal knots other than the degree less 2 inside (on a periodic curve also at the seam): the runs in the
    /// order of the knots.
    Multiplicities(Vec<usize>),
}

/// φ(s) of the extension with its derivatives up to the third: over the transition (s ≤ ℓ) the cubic s²/2 − s³/(6ℓ),
/// beyond it the line ℓ²/3 + (s − ℓ) · ℓ/2. At s = ℓ the transition belongs to the piece nearer the knots.
pub(crate) fn fade(s: f64, ell: f64) -> [f64; 4] {
    if compare_exact(
        s,
        ell,
        "a place against the end of the transition, at which the fade is C2: either piece holds it",
    ) != Ordering::Greater
    {
        [
            s * s / 2.0 - s * s * s / (6.0 * ell),
            s - s * s / (2.0 * ell),
            1.0 - s / ell,
            -1.0 / ell,
        ]
    } else {
        [ell * ell / 3.0 + (s - ell) * ell / 2.0, ell / 2.0, 0.0, 0.0]
    }
}

/// The control points of the B-spline of the degree `degree` over the knots `knots` whose polynomials are `pieces`:
/// control point j is the blossom at the degree knots after the j-th (Ramshaw), taken from the piece whose interval holds
/// the middle of those knots.
///
/// # Preconditions
/// The pieces are consecutive, not rational and of the degree `degree`; `knots` are clamped at the start of the first and
/// at the end of the last, with an inner knot at every break between them, whose multiplicity m leaves it C^(degree − m):
/// at least that smooth the pieces join there.
///
/// # Cost
/// One blossom, O(degree²), per control point, and one allocation.
pub(crate) fn joined_points<P: InnerProductSpace>(pieces: &[Segment<P>], degree: usize, knots: &[f64]) -> Vec<P> {
    (0..knots.len() - degree - 1)
        .map(|j| {
            let args = &knots[j + 1..=j + degree];
            let middle = (args[0] + args[degree - 1]) / 2.0;
            // The last piece that starts before the middle; the first where none does.
            let after = pieces.partition_point(|p| {
                compare_exact(
                    p.range().0,
                    middle,
                    "a break against the middle of knots that are breaks; a piece starting at it holds it",
                ) != Ordering::Greater
            });
            pieces[after.saturating_sub(1)].blossom(args)
        })
        .collect()
}

/// The largest value of d · (C(t) + shift) over `pieces`, the pieces of a curve each with its shift, at most `tol`
/// short of the true one ([`Nurbs::extent_along_tightly`]).
///
/// # Preconditions
/// `pieces` is not empty; `tol` > 0.
///
/// # Cost
/// See [`Nurbs::extent_along_tightly`].
fn largest_along<P: InnerProductSpace>(pieces: &[(Segment<P>, P)], d: P, tol: f64) -> f64 {
    let ends_of = |piece: &Segment<P>, shift: P| {
        let (a, b) = piece.range();
        larger_exact(
            d.dot(piece.value(a) + shift),
            d.dot(piece.value(b) + shift),
            "values of the curve at the ends of a piece, the larger of which the curve reaches; a tie changes nothing",
        )
    };
    let mut reached = largest_exact(
        pieces.iter().map(|(piece, shift)| ends_of(piece, *shift)),
        f64::NEG_INFINITY,
        "values of the curve at the ends of the pieces, the largest of which the curve reaches",
    );
    let mut open = pieces.to_vec();
    while let Some((piece, shift)) = open.pop() {
        let reach = largest_exact(
            piece.hull().map(|p| d.dot(p + shift)),
            f64::NEG_INFINITY,
            "values of the hull of a piece, the largest of which bounds the piece",
        );
        match compare_with_tolerance(reach, reached, tol) {
            Comparison::Less | Comparison::Within => continue,
            Comparison::Greater => {}
        }
        let (a, b) = piece.range();
        if same_parameter(a, b) {
            reached = larger_exact(
                reached,
                reach,
                "the hull of a piece as narrow as the parameter resolution, within which the curve reaches it",
            );
            continue;
        }
        let middle = a + (b - a) / 2.0;
        for half in [piece.subdivided(a, middle), piece.subdivided(middle, b)] {
            reached = larger_exact(
                reached,
                ends_of(&half, shift),
                "values the curve reaches, of which the larger bounds the largest from below",
            );
            open.push((half, shift));
        }
    }
    reached
}

/// The extension at one end of an open direction, with the data at the end and how far it is regular.
///
/// Invariant: `length` > 0; `reach` > 0 (∞ where the extension is regular for every s). Established by
/// [`Extension::new`].
///
/// # Cost
/// Three points and two numbers, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Extension<P> {
    /// B: the point at the end.
    pub(crate) base: P,
    /// D: the derivative at the end, pointing outwards (−C′ at the start).
    pub(crate) outward: P,
    /// E: the second derivative at the end.
    pub(crate) bend: P,
    /// ℓ: the length of the transition in s.
    pub(crate) length: f64,
    /// The s up to which the extension is surely regular, also at this s itself.
    pub(crate) reach: f64,
}

impl<P: InnerProductSpace> Extension<P> {
    /// The extension with the data B, D, E at an end whose last knot interval has the width `width`. Regular while the
    /// part of its derivative D + φ′(s) · E along D is longer than the share m of |D| ([`EXTENSION_LEAST_SPEED`]): with
    /// φ′ growing from 0 to ℓ/2, (D + φ′ · E) · D = |D|² + φ′ · (E · D) stays above m · |D|² for every s if (1 − m) ·
    /// |D|² + ℓ/2 · min(E · D, 0) > 0, and otherwise up to φ′(s) = (1 − m) · |D|² / (−E · D), at s = ℓ · (1 − √(1 −
    /// 2φ′/ℓ)). So the extension has a direction at its reach as well.
    pub(crate) fn new(base: P, outward: P, bend: P, width: f64) -> Extension<P> {
        let length = EXTENSION_TRANSITION_SPANS * width;
        let (dd, ed) = (outward.dot(outward), bend.dot(outward));
        let decrease = smaller_exact(ed, 0.0, "a dot product and 0, the smaller of which bounds the decrease");
        // What the speed along D times |D| may lose before the extension folds.
        let spare = (1.0 - EXTENSION_LEAST_SPEED) * dd;
        // The bound is what is left of it at s = ℓ: relative to |D|² the sine of an angle in length ratios. At 0 the
        // speed is lost from s = ℓ on, and the reach below is ℓ there, continuous with every negative bound; within the
        // angular resolution it is lost as well, and the reach stays ℓ instead of jumping to no end at all for the
        // rounding of a bound just above 0.
        let regular = match classify(spare + length / 2.0 * decrease, ANGULAR_RESOLUTION * dd) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        let reach = if regular {
            f64::INFINITY
        } else {
            let c = spare / -ed;
            let radicand = larger_exact(
                1.0 - 2.0 * c / length,
                0.0,
                "a radicand and 0, below which only rounding puts it; a tie changes nothing",
            );
            length * (1.0 - sqrt(radicand))
        };
        Extension {
            base,
            outward,
            bend,
            length,
            reach,
        }
    }

    /// The extension with the data B, D, E at an end whose last knot interval has the width `width`, regular for every
    /// s: that of a function of one variable ([`Nurbs::function`]), whose graph (t, f(t)) has the derivative (1, f′)
    /// and never folds, whatever f′ does.
    pub(crate) fn unfolding(base: P, outward: P, bend: P, width: f64) -> Extension<P> {
        Extension {
            base,
            outward,
            bend,
            length: EXTENSION_TRANSITION_SPANS * width,
            reach: f64::INFINITY,
        }
    }

    /// The point and its derivatives with respect to s, up to the third, at s ≥ 0.
    pub(crate) fn at(&self, s: f64) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let f = fade(s, self.length);
        [
            self.base + self.outward * s + self.bend * f[0],
            self.outward + self.bend * f[1],
            self.bend * f[2],
            self.bend * f[3],
        ]
    }

    /// The Bernstein coefficients of the transition over s in [0, ℓ]: Q_0 = B, Q_1 = B + ℓ/3 · D, Q_2 = B + 2ℓ/3 · D +
    /// ℓ²/6 · E, Q_3 = B + ℓ · D + ℓ²/3 · E, the coefficients of s and φ(s).
    pub(crate) fn transition(&self) -> [P; 4] {
        let (b, d, e, l) = (self.base, self.outward, self.bend, self.length);
        [
            b,
            b + d * (l / 3.0),
            b + d * (2.0 * l / 3.0) + e * (l * l / 6.0),
            b + d * l + e * (l * l / 3.0),
        ]
    }

    /// The same extension of the curve whose parameter is multiplied by `factor`: D / k, E / k², the transition and
    /// the reach in the parameter times k. The test of regularity scales by 1 / k² throughout, so its outcome stays.
    fn reparametrized(&self, factor: f64) -> Extension<P> {
        Extension {
            base: self.base,
            outward: self.outward * (1.0 / factor),
            bend: self.bend * (1.0 / (factor * factor)),
            length: self.length * factor,
            reach: self.reach * factor,
        }
    }

    /// The same under a linear map of points `point` and of vectors `vector`.
    fn mapped<Q: InnerProductSpace>(&self, point: impl Fn(P) -> Q, vector: impl Fn(P) -> Q) -> Extension<Q> {
        Extension {
            base: point(self.base),
            outward: vector(self.outward),
            bend: vector(self.bend),
            length: self.length,
            reach: self.reach,
        }
    }
}

/// How an open curve behaves beyond one end of its range of knots: continued by its extension, or ending there.
#[derive(Clone, Copy, Debug, PartialEq)]
enum CurveEnd<P> {
    /// The curve runs on beyond the end by its extension (see the module).
    Continued(Extension<P>),
    /// The curve ends here, for the reason given: its domain ends, and nothing is evaluated beyond.
    Bounded(DomainLimit),
}

impl<P: InnerProductSpace> CurveEnd<P> {
    /// The extension of a continued end, empty at a bounded one.
    fn extension(&self) -> Option<&Extension<P>> {
        match self {
            CurveEnd::Continued(e) => Some(e),
            CurveEnd::Bounded(_) => None,
        }
    }

    /// The same end of the curve whose parameter is multiplied by `factor`: a continued end with its extension so, a
    /// bounded one as it is.
    fn reparametrized(&self, factor: f64) -> CurveEnd<P> {
        match self {
            CurveEnd::Continued(e) => CurveEnd::Continued(e.reparametrized(factor)),
            CurveEnd::Bounded(limit) => CurveEnd::Bounded(*limit),
        }
    }

    /// The same end under an affine map: a continued end with its extension mapped, a bounded one as it is.
    fn mapped<Q: InnerProductSpace>(&self, point: impl Fn(P) -> Q, vector: impl Fn(P) -> Q) -> CurveEnd<Q> {
        match self {
            CurveEnd::Continued(e) => CurveEnd::Continued(e.mapped(point, vector)),
            CurveEnd::Bounded(limit) => CurveEnd::Bounded(*limit),
        }
    }
}

/// A rational B-spline curve with control points of type P: [`NurbsCurve`] in space, [`NurbsCurve2`] in the
/// parameter plane.
///
/// Invariants: those of [`KnotVector`]; as many control points as the knots count; no weights or one positive weight
/// per control point; regular (the derivative vanishes nowhere in the range of the knots), except a function of one
/// variable built by [`Nurbs::function`], whose graph is regular whatever its derivative does; a winding only in a
/// periodic direction; an open curve has its behaviour at each end, continued by the extension or bounded with a
/// reason (see the module), a periodic one none. Established by [`Nurbs::new`], [`Nurbs::wound`] and
/// [`Nurbs::function`] (continued) and by [`Nurbs::bounded`]; kept by the rigid motions and shifts, which map every
/// control point affinely.
///
/// # Cost
/// The shared knots, 8 bytes per weight and the control points on the heap, plus the two ends; about 0.7 KB for a fit
/// with 20 control points in space.
#[derive(Clone, Debug, PartialEq)]
pub struct Nurbs<P> {
    knots: Arc<KnotVector>,
    points: Vec<P>,
    weights: Vec<f64>,
    winding: P,
    ends: [Option<CurveEnd<P>>; 2],
    extractions: Arc<Extractions<P>>,
    boxes: Arc<Boxes>,
}

/// The knot intervals of a curve in Bernstein form, each extracted on its first use and kept: every box, extent and
/// bound over a range reads them, and a curve asked over many ranges (the spans of a projection, the leaves of a
/// search) would extract every interval again each time. The store is kept with the curve, shared by its clones, and
/// is no part of its value (== and the hash ignore it); per interval it keeps the p + 1 Bernstein points and, for a
/// rational curve only, their weights, in a slot per knot found by the index of the span.
///
/// Invariant: an interval kept is the extraction of the knots, points and weights of its curve. Established by
/// [`Nurbs::kept`]; every construction that changes them starts with an empty store.
///
/// # Cost
/// Nothing until an interval is asked, then 40 bytes per knot for the slots, and per interval asked its p + 1 points:
/// about 0.2 KB for a quintic in space, as much as its data (D7: 3 control points and one knot of multiplicity 3 per
/// interval, about 0.1 KB in space). Reading a kept interval is one atomic load. Thread-safe: each interval is built
/// at most once ([`Cache`]).
struct Extractions<P>(Cache<Box<[Cache<Kept<P>>]>>);

/// The boxes of a curve over the ranges asked, kept: the box of an edge or of a lane is asked again and again for the
/// same range (at every question about it, over every knot interval of it), and the hulls of the pieces it takes the
/// union of cost the points of every interval. The store is kept with the curve, shared by its clones, and is no part
/// of its value (== and the hash ignore it); a curve in space keeps its boxes in `space`, one in a plane in `plane`,
/// and the spans of a range with the box of each in `space_spans` and `plane_spans`.
///
/// Invariant: a box kept is the box of its curve over the range it is kept for, which depends on the knots, the points,
/// the weights, the winding and the ends of the curve. Established by [`Nurbs::bounding_box`]; every construction that
/// changes any of them, [`Nurbs::set_ends`] included, starts with an empty store.
///
/// # Cost
/// Nothing until a box is asked, then about 100 bytes per range asked. A kept box is a read lock and a search in a
/// tree of the ranges. Thread-safe: a box is built once per range asked at the same time at most ([`KeyedCache`]).
#[derive(Default)]
struct Boxes {
    space: KeyedCache<(i64, i64), Box3>,
    plane: KeyedCache<(i64, i64), Box2>,
    space_spans: KeyedCache<(i64, i64), Arc<SpanList<Box3>>>,
    plane_spans: KeyedCache<(i64, i64), Arc<SpanList<Box2>>>,
}

/// The spans of a range and the box of each, kept by [`Boxes`].
///
/// Invariant: `boxes` holds one box less than `bounds`, box i that of the span between bounds i and i + 1.
/// Established by [`CurveEval::span_boxes`] and [`PCurveEval::span_boxes`] of the curve.
struct SpanList<B> {
    bounds: Vec<f64>,
    boxes: Vec<B>,
}

/// An interval kept by [`Extractions`]: its Bernstein points, and its weights where the curve is rational.
struct Kept<P> {
    points: Box<[P]>,
    weights: Option<Box<[f64]>>,
}

impl<P> Default for Extractions<P> {
    fn default() -> Extractions<P> {
        Extractions(Cache::new())
    }
}

/// A store of derived values is no part of the value.
impl<P> PartialEq for Extractions<P> {
    fn eq(&self, _: &Extractions<P>) -> bool {
        true
    }
}

impl<P> fmt::Debug for Extractions<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Extractions")
    }
}

/// A store of derived values is no part of the value.
impl PartialEq for Boxes {
    fn eq(&self, _: &Boxes) -> bool {
        true
    }
}

impl fmt::Debug for Boxes {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Boxes")
    }
}

/// A NURBS curve in space.
pub type NurbsCurve = Nurbs<Vec3>;

/// A NURBS curve in the parameter plane of a surface.
pub type NurbsCurve2 = Nurbs<Vec2>;

/// Whether the pieces of a curve over a range are bounded, as told by [`Nurbs::pieces`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Reach {
    /// Every piece is bounded.
    Bounded,
    /// A ray reaches to infinity: the box is unbounded.
    Unbounded,
}

impl KnotVector {
    /// The clamped or periodic basis of [`Nurbs::c2_quintic_controls`].
    ///
    /// # Preconditions
    /// The breaks ascend and define at least one piece, at least two for a period.
    ///
    /// # Errors
    /// [`NurbsError::KnotsTooClose`] for unresolved breaks.
    ///
    /// # Cost
    /// O(n) work and one knot array for n pieces.
    pub(crate) fn c2_quintics(breaks: &[f64], closed: bool) -> Result<Self, NurbsError> {
        assert!(
            breaks.len() >= if closed { 3 } else { 2 },
            "one interval or at least two in a period"
        );
        let n = breaks.len() - 1;
        let first = if closed { JOIN_MULTIPLICITY } else { PIECE_POINTS };
        let last = if closed { 1 } else { PIECE_POINTS };
        let mut knots = Vec::with_capacity(first + JOIN_MULTIPLICITY * (n - 1) + last);
        knots.extend(std::iter::repeat_n(breaks[0], first));
        knots.extend(breaks[1..n].iter().flat_map(|&b| [b; JOIN_MULTIPLICITY]));
        knots.extend(std::iter::repeat_n(breaks[n], last));
        Self::new(PIECE_DEGREE, knots, closed)
    }
}

impl<P: InnerProductSpace> Nurbs<P> {
    /// The curve with `knots`, `points` and `weights` (empty: not rational), checked.
    ///
    /// # Errors
    /// [`NurbsError::PointCount`], [`NurbsError::WeightCount`] or [`NurbsError::Weight`] for data that do not fit
    /// the knots; [`NurbsError::Singular`] where the regularity cannot be proven.
    ///
    /// # Cost
    /// One extraction to Bernstein form per knot interval, O(p³), and the cone of the coefficients of its derivative;
    /// halving only where the derivative turns by almost π/2 within an interval.
    pub fn new(knots: Arc<KnotVector>, points: Vec<P>, weights: Vec<f64>) -> Result<Nurbs<P>, NurbsError> {
        Nurbs::wound(knots, points, weights, P::ZERO)
    }

    /// The Bézier curve of `points` over [0, 1]: degree one less than the number of points, without inner knots and
    /// weights, from the first point to the last.
    ///
    /// # Preconditions
    /// At least two points.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the regularity cannot be proven, e.g. a quadratic piece whose control point lies
    /// beyond its ends on the line through them.
    ///
    /// # Cost
    /// As [`Nurbs::new`]; the knot vector is allocated.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// let q = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)]).expect("regular");
    /// assert!(q.eval(0.5).dist(Vec3::new(1.0, 1.0, 0.0)) < 1e-15);
    /// ```
    pub fn bezier(points: Vec<P>) -> Result<Nurbs<P>, NurbsError> {
        assert!(points.len() >= 2, "a Bézier curve has at least two points");
        let degree = points.len() - 1;
        let knots: Vec<f64> = std::iter::repeat_n(0.0, points.len())
            .chain(std::iter::repeat_n(1.0, points.len()))
            .collect();
        let knots = KnotVector::new(degree, knots, false).expect("the clamped knots of a single span");
        Nurbs::new(Arc::new(knots), points, Vec::new())
    }

    /// The arc of a conic over [0, 1] from `start` to `end`, whose tangents there meet in `apex`: the rational
    /// quadratic Bézier curve of the three points with the weights 1, w, 1. At 1/2 it passes its shoulder, the point at
    /// the fraction ρ = w / (1 + w) of the way from the middle of the ends to the apex ([`crate::ConicArc::rho_of`]).
    /// Below w = 1 it is an arc of an ellipse, at 1 of a parabola, above of a hyperbola.
    ///
    /// # Parameters
    /// - `start`, `apex`, `end`: the control points.
    /// - `weight`: the weight w of the apex ([`crate::ConicArc::weight_of`]).
    ///
    /// # Errors
    /// [`NurbsError::Weight`] for a weight that is not positive and finite; [`NurbsError::Singular`] where the
    /// regularity cannot be proven, e.g. an apex beyond the ends on the line through them.
    ///
    /// # Cost
    /// As [`Nurbs::new`]; the knot vector is allocated.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ConicArc, CurveEval, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A flat arc of an ellipse: its shoulder lies at a quarter of the way to the apex.
    /// let [start, apex, end] = [Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
    /// let arc = NurbsCurve::conic(start, apex, end, ConicArc::weight_of(0.25)).expect("regular");
    /// assert!(arc.eval(0.5).dist(Vec3::new(1.0, 0.5, 0.0)) < 1e-15);
    /// ```
    pub fn conic(start: P, apex: P, end: P, weight: f64) -> Result<Nurbs<P>, NurbsError> {
        let points = vec![start, apex, end];
        let knots = KnotVector::clamped_uniform(points.len() - 1, 1).expect("the clamped knots of a single span");
        Nurbs::new(Arc::new(knots), points, vec![1.0, weight, 1.0])
    }

    /// The periodic curve that moves by `winding` per period (see the module), checked like [`Nurbs::new`].
    ///
    /// # Preconditions
    /// The knots are periodic, or `winding` is zero.
    ///
    /// # Errors
    /// As for [`Nurbs::new`].
    pub fn wound(
        knots: Arc<KnotVector>,
        points: Vec<P>,
        weights: Vec<f64>,
        winding: P,
    ) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            knots.is_periodic()
                || compare_exact(
                    winding.dot(winding),
                    0.0,
                    "a winding as given: zero where the curve does not wind"
                ) == Ordering::Equal,
            "only a periodic curve winds"
        );
        if points.len() != knots.count() {
            return Err(NurbsError::PointCount(knots.count(), points.len()));
        }
        knots.check_weights(&weights)?;
        let mut curve = Nurbs {
            knots,
            points,
            weights,
            winding,
            ends: [None, None],
            extractions: Arc::default(),
            boxes: Arc::default(),
        };
        curve.check_regular()?;
        curve.set_ends(curve.extensions().map(|e| e.map(CurveEnd::Continued)));
        Ok(curve)
    }

    /// The same curve ending at both ends of its range of knots, for the reasons `limits` (start, end): its domain ends
    /// there with them, and evaluating it beyond is a violated precondition (see the module). Within the range nothing
    /// changes.
    ///
    /// # Parameters
    /// - `limits`: why the curve ends at the start and at the end of its range, e.g. [`DomainLimit::EndOfData`] where
    ///   the object it describes goes on beyond the data.
    ///
    /// # Returns
    /// The bounded curve.
    ///
    /// # Preconditions
    /// The curve is open.
    ///
    /// # Cost
    /// O(1), the data moved.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{DomainLimit, NurbsCurve2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // A straight quintic over [0, 5], bounded where its data end: the domain of the whole line is its range.
    /// let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 2.0));
    /// let curve = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None)
    ///     .expect("regular")
    ///     .bounded([DomainLimit::EndOfData; 2]);
    /// let domain = PCurveEval::domain(&curve, f64::NEG_INFINITY, f64::INFINITY);
    /// let range = domain.range.expect("the range of the knots");
    /// assert_eq!((range.lo(), range.hi()), (0.0, 5.0));
    /// assert_eq!(domain.end, Some(DomainLimit::EndOfData));
    /// ```
    pub fn bounded(mut self, limits: [DomainLimit; 2]) -> Nurbs<P> {
        assert!(!self.knots.is_periodic(), "only an open curve has ends to bound");
        self.set_ends(limits.map(|limit| Some(CurveEnd::Bounded(limit))));
        self
    }

    /// Puts `ends` on the curve and drops the boxes kept for the ends it had ([`Boxes`]); the intervals kept do not
    /// depend on them.
    fn set_ends(&mut self, ends: [Option<CurveEnd<P>>; 2]) {
        self.ends = ends;
        self.boxes = Arc::default();
    }

    /// The same curve on `knots`, a knot vector with its own knots, shared: several curves over one parameter (a curve
    /// in space and its curves in the parameter planes of the surfaces it lies on) keep one knot vector, and with it
    /// its spans ([`KnotVector::with_parts_per_interval`]).
    ///
    /// # Parameters
    /// - `knots`: the knot vector to share, with the knots of the curve.
    ///
    /// # Returns
    /// The same curve, its knots shared with `knots`.
    ///
    /// # Preconditions
    /// `knots` has the degree, the knots and the periodicity of the knots of the curve.
    ///
    /// # Cost
    /// O(knots) for the check of the precondition; the curve moved.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{NurbsCurve, NurbsCurve2};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A straight quintic in space and its image in a plane, built apart, then on one knot vector.
    /// let space: [Vec3; 6] = std::array::from_fn(|k| Vec3::new(k as f64, 0.0, 1.0));
    /// let plane: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 0.0));
    /// let curve = NurbsCurve::from_c2_quintics(&[0.0, 5.0], &[space], None).expect("regular");
    /// let image = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[plane], None).expect("regular");
    /// let image = image.on_knots(curve.knots());
    /// assert!(Arc::ptr_eq(image.knots(), curve.knots()));
    /// ```
    pub fn on_knots(mut self, knots: &Arc<KnotVector>) -> Nurbs<P> {
        assert!(
            *knots.as_ref() == self.knots.with_parts_per_interval(knots.parts_per_interval()),
            "a curve shares only a knot vector with its own knots"
        );
        self.knots = Arc::clone(knots);
        self
    }

    /// True if `next` starts where this curve ends, on the same parameter line: both open quintics that are not
    /// rational (C2 quintics as [`Nurbs::from_c2_quintics`] builds them), this one bounded at its end and `next` at its
    /// start, the end of the knots of this one the start of those of `next` within the parameter resolution. The
    /// structural half of [`Nurbs::joined`]'s precondition; whether the two have the same 2-jet there is a measurement
    /// in the space of the curve ([`crate::CurveContinuation::continues`]).
    ///
    /// # Cost
    /// O(1).
    pub fn meets(&self, next: &Nurbs<P>) -> bool {
        let quintic = |c: &Nurbs<P>| !c.knots.is_periodic() && c.weights.is_empty() && c.knots.degree() == PIECE_DEGREE;
        let bounded = |c: &Nurbs<P>, end: usize| matches!(c.ends[end], Some(CurveEnd::Bounded(_)));
        let ((_, end), (start, _)) = (self.knots.range(), next.knots.range());
        quintic(self) && quintic(next) && bounded(self, 1) && bounded(next, 0) && same_parameter(end, start)
    }

    /// The Bézier points of the knot interval `span` of a quintic that is not rational.
    fn piece_points(&self, span: usize) -> Coefficients<P> {
        let segment = self.extracted(span);
        let mut points = [P::ZERO; PIECE_POINTS];
        for (slot, point) in points.iter_mut().zip(segment.hull()) {
            *slot = point;
        }
        points
    }

    /// The curve followed by `next`, as one quintic B-spline joined C2 where `next` starts: the Bézier pieces of both
    /// over their knot intervals, in order, through [`Nurbs::from_c2_quintics`], so the same curve as the two parts up
    /// to the rounding of that conversion; with the behaviour of this curve at its start and of `next` at its end, and
    /// the parts per interval of this curve. E.g. the curve of an edge, an intersection, with a continuation of it
    /// beyond its end that starts with its 2-jet, as the geometry of an object that grows along both.
    ///
    /// # Preconditions
    /// Both curves are open, not rational, of degree 5 with knots of multiplicity at most 3 inside (C2 quintics as
    /// [`Nurbs::from_c2_quintics`] builds them); `next` starts where this curve ends, at the same parameter and point,
    /// with the same first and second derivatives up to their rounding.
    ///
    /// # Errors
    /// As for [`Nurbs::from_c2_quintics`].
    ///
    /// # Cost
    /// One extraction per knot interval of both curves and the conversion, O(intervals); the control points anew.
    pub fn joined(&self, next: &Nurbs<P>) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            self.meets(next),
            "a curve joins an open quintic that starts where it ends, at the same parameter"
        );
        let mut breaks: Vec<f64> = Vec::new();
        let mut pieces: Vec<Coefficients<P>> = Vec::new();
        for c in [self, next] {
            for (span, a, b) in c.knots.intervals() {
                if breaks.is_empty() {
                    breaks.push(a);
                }
                breaks.push(b);
                pieces.push(c.piece_points(span));
            }
        }
        let joined = Nurbs::from_c2_quintics(&breaks, &pieces, None)?;
        let knots = Arc::new(joined.knots.with_parts_per_interval(self.knots.parts_per_interval()));
        let mut joined = joined.on_knots(&knots);
        joined.set_ends([self.ends[0], next.ends[1]]);
        Ok(joined)
    }

    /// The same curve run the other way: C′(t) = C(−t) over the mirrored range. An open curve has its ends swapped; a
    /// periodic one winds by the opposite vector.
    ///
    /// # Cost
    /// A copy of the knots and the points.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsCurve2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 2.0));
    /// let curve = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular");
    /// assert_eq!(PCurveEval::eval(&curve.reversed(), -1.0), Vec2::new(1.0, 2.0));
    /// ```
    pub fn reversed(&self) -> Nurbs<P> {
        let degree = self.knots.degree();
        let knots: Vec<f64> = self.knots.knots().iter().rev().map(|&k| 0.0 - k).collect();
        // The basis function i lies over the knots i to i + p + 1 of 0 to N, its mirror image over the mirrored knots
        // N − i − p − 1 to N − i: it is the function N − p − 1 − i of the mirrored knots. Of an open curve that is the
        // last one for i = 0; of a periodic one the index runs on before 0, into the period before.
        let last = knots.len() as isize - 1 - (degree as isize + 1);
        let mirrored = |j: usize| last - j as isize;
        let knots = KnotVector::new(degree, knots, self.knots.is_periodic())
            .expect("the mirrored knots have the order and the multiplicities of the knots")
            .with_parts_per_interval(self.knots.parts_per_interval());
        Nurbs {
            knots: Arc::new(knots),
            points: (0..self.points.len()).map(|j| self.point(mirrored(j))).collect(),
            weights: (0..self.weights.len()).map(|j| self.weight(mirrored(j))).collect(),
            winding: P::ZERO - self.winding,
            ends: [self.ends[1], self.ends[0]],
            extractions: Arc::default(),
            boxes: Arc::default(),
        }
    }

    /// Whether `t` is a break of this curve, its ends included, and the curve an open C2 quintic
    /// ([`Nurbs::c2_quintic_layout`]).
    fn is_quintic_break(&self, t: f64) -> bool {
        let at = |a: f64| compare_exact(a, t, "breaks of one curve") == Ordering::Equal;
        !self.knots.is_periodic()
            && self.c2_quintic_layout() == Ok(())
            && self.knots.intervals().any(|(_, a, b)| at(a) || at(b))
    }

    /// The point and the first two derivatives at `t`.
    fn jet_at(&self, t: f64) -> Join<P> {
        let d = self.derivatives_at(t, 2);
        [d[0], d[1], d[2]]
    }

    /// The breaks and the pieces of this curve up to its break `until`, then a quintic piece to each of `nodes` in
    /// turn, each node with the length of the piece before it in the parameter.
    ///
    /// # Preconditions
    /// `until` is a break of this open C2 quintic, its ends included; every length is positive.
    fn pieces_through(&self, until: f64, nodes: &[(f64, Join<P>)]) -> (Vec<f64>, Vec<Coefficients<P>>) {
        assert!(
            self.is_quintic_break(until),
            "pieces follow an open C2 quintic from a break, got {until}"
        );
        // A curve of which nothing is kept starts at `until`.
        let (mut breaks, mut pieces) = (vec![self.knots.range().0], Vec::new());
        for (span, _, b) in self.knots.intervals() {
            if compare_exact(b, until, "breaks of one curve") != Ordering::Greater {
                breaks.push(b);
                pieces.push(self.piece_points(span));
            }
        }
        let (mut at, mut last) = (until, self.jet_at(until));
        for &(length, node) in nodes {
            at += length;
            breaks.push(at);
            pieces.push(hermite_points(length, last, node));
            last = node;
        }
        (breaks, pieces)
    }

    /// The curve up to its break `until`, then one quintic piece of the length `width` in the parameter to the node
    /// `node`, at which it ends: C2, its breaks up to `until` at their parameters. E.g. a branch of an intersection
    /// whose last points beside its end are not determined by the surfaces.
    ///
    /// # Parameters
    /// - `until`: the break of this curve at which the piece starts; at its start the curve has no part in the result
    ///   but the 2-jet there.
    /// - `width`: the length of the piece.
    /// - `node`: the point and the first two derivatives at the end.
    ///
    /// # Returns
    /// The curve, bounded at both ends like this one.
    ///
    /// # Preconditions
    /// The curve is an open C2 quintic ([`Nurbs::c2_quintic_layout`]) bounded at its end ([`Nurbs::bounded`]); `until`
    /// is a break of it, its ends included; `width` is positive.
    ///
    /// # Errors
    /// As for [`Nurbs::from_c2_quintics`].
    ///
    /// # Cost
    /// The curve built anew.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{DomainLimit, NurbsCurve2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // A line at unit speed, its last three units run again to a point beside it.
    /// let line = |a: f64| std::array::from_fn(|k| Vec2::new(a + k as f64, 2.0));
    /// let curve = NurbsCurve2::from_c2_quintics(&[0.0, 5.0, 10.0], &[line(0.0), line(5.0)], None)
    ///     .expect("regular")
    ///     .bounded([DomainLimit::EndOfData; 2]);
    /// let end = Vec2::new(8.0, 2.5);
    /// let ended = curve.ended_at(5.0, 3.0, [end, Vec2::X, Vec2::ZERO]).expect("regular");
    /// assert_eq!(PCurveEval::eval(&ended, 3.0), Vec2::new(3.0, 2.0));
    /// assert!((PCurveEval::eval(&ended, 8.0) - end).length() < 1e-12);
    /// ```
    pub fn ended_at(&self, until: f64, width: f64, node: Join<P>) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            matches!(self.ends[1], Some(CurveEnd::Bounded(_))),
            "a curve that ends elsewhere has no extension of its former end"
        );
        let (breaks, pieces) = self.pieces_through(until, &[(width, node)]);
        self.rebuilt(&breaks, &pieces, self.ends)
    }

    /// The open C2 quintic of `pieces` over `breaks`, with the parts per interval of this curve and the ends `ends`.
    ///
    /// # Errors
    /// As for [`Nurbs::from_c2_quintics`].
    fn rebuilt(
        &self,
        breaks: &[f64],
        pieces: &[Coefficients<P>],
        ends: [Option<CurveEnd<P>>; 2],
    ) -> Result<Nurbs<P>, NurbsError> {
        let whole = Nurbs::from_c2_quintics(breaks, pieces, None)?;
        let knots = Arc::new(whole.knots.with_parts_per_interval(self.knots.parts_per_interval()));
        let mut whole = whole.on_knots(&knots);
        whole.set_ends(ends);
        Ok(whole)
    }

    /// The curve up to its break `until`, quintic pieces through the nodes `between`, then `next` from its break `from`:
    /// the pieces take the point and the first two derivatives of both curves at these breaks and those of the nodes, so
    /// the whole is C2. The breaks of this curve keep their parameters, those of `next` move to follow. E.g. the two
    /// halves of a branch of an intersection on either side of a place where its tangent is not determined by the
    /// surfaces, as where it crosses another branch, joined between the last points beside that place.
    ///
    /// # Parameters
    /// - `until`: the break of this curve at which the pieces start; at its start the curve has no part in the result
    ///   but the 2-jet there.
    /// - `between`: the nodes between, each with the length of the piece before it in the parameter.
    /// - `width`: the length of the piece after the last of them, up to `next`.
    /// - `next`: the curve that follows.
    /// - `from`: the break of `next` at which the pieces end; as for `until` at its end.
    ///
    /// # Returns
    /// The curve, with the behaviour of this one at its start and that of `next` at its end, and the parts per interval
    /// of this curve.
    ///
    /// # Preconditions
    /// Both curves are open C2 quintics ([`Nurbs::c2_quintic_layout`]); `until` and `from` are breaks of theirs, ends
    /// included; every length is positive.
    ///
    /// # Errors
    /// As for [`Nurbs::from_c2_quintics`].
    ///
    /// # Cost
    /// As for [`Nurbs::joined`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsCurve2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // Two pieces of one line at unit speed, a piece of it missing between them.
    /// let line = |a: f64| std::array::from_fn(|k| Vec2::new(a + k as f64, 2.0));
    /// let first = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[line(0.0)], None).expect("regular");
    /// let second = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[line(8.0)], None).expect("regular");
    /// let whole = first.bridged(5.0, &[], 3.0, &second, 0.0).expect("regular");
    /// for t in [2.0, 6.5, 12.0] {
    ///     assert!((PCurveEval::eval(&whole, t) - Vec2::new(t, 2.0)).length() < 1e-12);
    /// }
    /// ```
    pub fn bridged(
        &self,
        until: f64,
        between: &[(f64, Join<P>)],
        width: f64,
        next: &Nurbs<P>,
        from: f64,
    ) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            next.is_quintic_break(from),
            "a bridge ends at a break of an open C2 quintic, got {from}"
        );
        let order = |a: f64, b: f64| compare_exact(a, b, "breaks of one curve");
        let arriving = (width, next.jet_at(from));
        let nodes: Vec<(f64, Join<P>)> = between.iter().copied().chain([arriving]).collect();
        let (mut breaks, mut pieces) = self.pieces_through(until, &nodes);
        let at = *breaks.last().expect("the breaks of a curve");
        for (span, a, b) in next.knots.intervals() {
            if order(a, from) != Ordering::Less {
                breaks.push(at + (b - from));
                pieces.push(next.piece_points(span));
            }
        }
        self.rebuilt(&breaks, &pieces, [self.ends[0], next.ends[1]])
    }

    /// The ends of `ends` that are bounded, put on this curve of the same range: for a curve rebuilt from the data of
    /// another one, whose bounds it keeps.
    fn bounded_like(mut self, ends: &[Option<CurveEnd<P>>; 2]) -> Nurbs<P> {
        let mut bounded = self.ends;
        for (end, of) in bounded.iter_mut().zip(ends) {
            if let Some(CurveEnd::Bounded(limit)) = of {
                *end = Some(CurveEnd::Bounded(*limit));
            }
        }
        self.set_ends(bounded);
        self
    }

    /// The quintic B-spline of Bézier pieces joined C2, without a fit: the same curve within the rounding of its data,
    /// with knots of multiplicity 3 at the joins, open and clamped, or, with `winding`, periodic over the range of
    /// `breaks`, moving by the winding per period.
    ///
    /// A control point of a B-spline is the blossom of the polynomial over its piece at the degree knots next to it
    /// (Ramshaw). Over a piece [a, b] between the neighbours x before and c after it these are the Bézier points 2 and 3,
    /// the blossoms at (a, a, a, b, b) and (a, a, b, b, b), and a third one at (a, b, b, b, c) on the extension of
    /// the piece, which is the same point as the blossom of the next piece: with s = (c − b) / (b − a), from Bézier
    /// points 3 and 4 of the piece, Q₄ + s · (Q₄ − Q₃). Multiplicity 3 is the highest that the invariant of a
    /// [`KnotVector`] allows, and exactly what a join C2 of two quintics is.
    ///
    /// # Parameters
    /// - `breaks`: the joins of the pieces, ascending, one more than the pieces.
    /// - `pieces`: the Bézier points of each piece, each over [0, 1] of its interval.
    /// - `winding`: for a closed curve what the point moves by per period, the first piece following the last moved by
    ///   it; empty for an open curve.
    ///
    /// # Returns
    /// The curve.
    ///
    /// # Preconditions
    /// The pieces join C2 within the rounding, in a closed curve the last with the first moved by the winding; at
    /// least one piece, for a closed curve at least two.
    ///
    /// # Errors
    /// [`NurbsError::KnotsTooClose`] for breaks within the parameter resolution; [`NurbsError::Singular`] where the
    /// regularity cannot be proven.
    ///
    /// # Cost
    /// O(pieces) to assemble and the check of [`Nurbs::new`]; three allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsCurve2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // One quintic piece along a straight line: its Bézier points are the control points of the curve.
    /// let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 2.0));
    /// let curve = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular");
    /// assert_eq!(PCurveEval::eval(&curve, 2.5), Vec2::new(2.5, 2.0));
    /// ```
    pub fn from_c2_quintics(
        breaks: &[f64],
        pieces: &[Coefficients<P>],
        winding: Option<P>,
    ) -> Result<Nurbs<P>, NurbsError> {
        let (knots, points) = Self::c2_quintic_controls(breaks, pieces, winding)?;
        match winding {
            Some(w) => Nurbs::wound(Arc::new(knots), points, Vec::new(), w),
            None => Nurbs::new(Arc::new(knots), points, Vec::new()),
        }
    }

    /// The knot vector and control points of C2 quintic pieces, including
    /// constant or stationary control trajectories of a tensor product.
    /// The latter acquire their regularity check as part of the full Surface.
    ///
    /// # Parameters
    /// - `breaks` gives the strictly increasing endpoints of all pieces.
    /// - `pieces` gives the six Bernstein controls per span.
    /// - `winding` is the displacement over a period, absent for an open spline.
    ///
    /// # Returns
    /// A basis and its controls in the order used by the spline evaluator.
    ///
    /// # Preconditions
    /// The same breaks, joins and optional winding as [`Nurbs::from_c2_quintics`].
    /// The pieces may have vanishing first derivatives.
    ///
    /// # Errors
    /// [`NurbsError::KnotsTooClose`] if the breaks are not resolved.
    ///
    /// # Cost
    /// O(n) work and storage for n pieces, two allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::Vec3;
    ///
    /// let stationary = [[Vec3::Z; 6]];
    /// let (knots, points) = NurbsCurve::c2_quintic_controls(&[0.0, 2.0], &stationary, None)
    ///     .expect("one resolved span");
    /// // On a single clamped span the Bernstein controls already form the spline controls.
    /// assert_eq!(knots.count(), 6);
    /// assert_eq!(points, stationary[0]);
    /// ```
    pub fn c2_quintic_controls(
        breaks: &[f64],
        pieces: &[Coefficients<P>],
        winding: Option<P>,
    ) -> Result<(KnotVector, Vec<P>), NurbsError> {
        let knots = KnotVector::c2_quintics(breaks, winding.is_some())?;
        let mut points = Vec::with_capacity(knots.count());
        Self::write_c2_quintics(breaks, pieces, winding, |p| points.push(p));
        Ok((knots, points))
    }

    /// Blossom at (a, b, b, b, c) given the fourth and fifth
    /// Bézier controls of the quintic on [a,b]. Both widths are
    /// positive and the following span starts at b with the same jet.
    pub(crate) fn across_join(q3: P, q4: P, width: f64, next_width: f64) -> P {
        q4 + (q4 - q3) * (next_width / width)
    }

    /// The controls of [`Self::c2_quintic_controls`] in knot order.
    ///
    /// # Preconditions
    /// The breaks and winding define a [`KnotVector::c2_quintics`] basis.
    /// One quintic per interval with identical end jets at each join.
    ///
    /// # Cost
    /// O(n) for n pieces, no allocation.
    pub(crate) fn write_c2_quintics(
        breaks: &[f64],
        pieces: &[Coefficients<P>],
        winding: Option<P>,
        mut write: impl FnMut(P),
    ) {
        let n = pieces.len();
        assert_eq!(breaks.len(), n + 1, "one quintic per interval");
        // Blossom at (a, b, b, b, c) at the end b of piece i before the next one.
        let beyond = |i: usize, next_width: f64| {
            let q = &pieces[i];
            Self::across_join(q[3], q[4], breaks[i + 1] - breaks[i], next_width)
        };
        if winding.is_none() {
            write(pieces[0][0]);
            write(pieces[0][1]);
            write(pieces[0][2]);
        }
        for i in 0..n {
            write(pieces[i][3]);
            if i + 1 < n {
                write(beyond(i, breaks[i + 2] - breaks[i + 1]));
                write(pieces[i + 1][2]);
            }
        }
        match winding {
            Some(w) => {
                write(beyond(n - 1, breaks[1] - breaks[0]));
                write(pieces[0][2] + w);
            }
            None => {
                write(pieces[n - 1][4]);
                write(pieces[n - 1][5]);
            }
        }
    }

    /// The open, clamped B-spline of the polynomial pieces `pieces`, consecutive and joined C^(degree − m) at their
    /// breaks, without a fit: the same curve within the rounding of the pieces, with the knots of multiplicity m =
    /// `multiplicity` at the breaks. Control point j is the blossom at the degree knots after the j-th (Ramshaw), taken
    /// from the piece whose interval holds the middle of those knots; pieces that join C^(degree − m) agree in every
    /// blossom with m arguments at their break, so every piece around the control point gives the same. For a quintic
    /// joined C2 that is the curve of [`Nurbs::from_c2_quintics`], which takes the blossom across a break in closed form.
    ///
    /// # Parameters
    /// - `pieces`: the pieces, each over its own interval in Bernstein form ([`Segment::range`]), the end of each the
    ///   start of the next.
    /// - `multiplicity`: the multiplicity of every inner knot, at most the degree less 2 ([`KnotVector::new`]).
    ///
    /// # Preconditions
    /// At least one piece; all of one degree ≥ 1, not rational, consecutive; the pieces join C^(degree − `multiplicity`)
    /// within the rounding.
    ///
    /// # Errors
    /// [`NurbsError::KnotsTooClose`] for breaks within the parameter resolution; [`NurbsError::Singular`] where the
    /// regularity cannot be proven.
    ///
    /// # Cost
    /// One blossom, O(degree²), per control point and the check of [`Nurbs::new`]; three allocations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NurbsCurve2, PCurveEval, Segment};
    /// use pm_numerics::Vec2;
    ///
    /// // Two cubic pieces of the parabola y = x² over [0, 1] and [1, 2], joined C2: one knot of multiplicity 1.
    /// let parabola = |a: f64, b: f64| {
    ///     let at = |s: f64, t: f64| Vec2::new((s + t) / 2.0, s * t);
    ///     Segment::polynomial(a, b, &[at(a, a), at(a, b), at(b, b)]).elevated()
    /// };
    /// let curve = NurbsCurve2::from_joined_pieces(&[parabola(0.0, 1.0), parabola(1.0, 2.0)], 1).expect("regular");
    /// assert!((PCurveEval::eval(&curve, 1.5) - Vec2::new(1.5, 2.25)).length() < 1e-14);
    /// ```
    pub fn from_joined_pieces(pieces: &[Segment<P>], multiplicity: usize) -> Result<Nurbs<P>, NurbsError> {
        let (first, last) = match pieces {
            [first, .., last] | [first @ last] => (first, last),
            [] => panic!("a curve has at least one piece"),
        };
        let degree = first.degree();
        assert!(
            degree >= 1 && pieces.iter().all(|p| p.degree() == degree && !p.is_rational()),
            "the pieces of a curve share one degree of at least 1 and are not rational"
        );
        let mut knots = Vec::with_capacity(2 * (degree + 1) + multiplicity * (pieces.len() - 1));
        knots.extend(std::iter::repeat_n(first.range().0, degree + 1));
        for piece in &pieces[1..] {
            knots.extend(std::iter::repeat_n(piece.range().0, multiplicity));
        }
        knots.extend(std::iter::repeat_n(last.range().1, degree + 1));
        let points = joined_points(pieces, degree, &knots);
        let knots = KnotVector::new(degree, knots, false)?;
        Nurbs::new(Arc::new(knots), points, Vec::new())
    }

    /// Whether this curve has the layout of quintic Bézier pieces joined C2, as [`Nurbs::from_c2_quintics`] builds them
    /// (the data of a traced intersection): degree [`PIECE_DEGREE`], no weights, every knot inside of the multiplicity
    /// of a join C2 (the degree less 2), on a periodic curve the join at the seam as well. The first rule broken
    /// otherwise. Says nothing about where the points lie, only how the curve is built. An open curve is clamped at
    /// both ends by the invariant of its knots ([`KnotVector::new`]), so its ends need no rule here.
    ///
    /// # Errors
    /// The rule the curve breaks ([`NotC2Quintics`]).
    ///
    /// # Cost
    /// O(knots), one allocation where the multiplicities break the rule.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NotC2Quintics, NurbsCurve2};
    /// use pm_numerics::Vec2;
    ///
    /// let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 2.0));
    /// let curve = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular");
    /// assert_eq!(curve.c2_quintic_layout(), Ok(()));
    /// // A cubic over the same line.
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 5.0, 5.0, 5.0, 5.0], false).expect("clamped");
    /// let cubic = NurbsCurve2::new(Arc::new(knots), points[..4].to_vec(), Vec::new()).expect("regular");
    /// assert_eq!(cubic.c2_quintic_layout(), Err(NotC2Quintics::Degree(3)));
    /// ```
    pub fn c2_quintic_layout(&self) -> Result<(), NotC2Quintics> {
        let knots = &self.knots;
        if knots.degree() != PIECE_DEGREE {
            return Err(NotC2Quintics::Degree(knots.degree()));
        }
        if self.is_rational() {
            return Err(NotC2Quintics::Rational);
        }
        // The runs of equal knots. A periodic curve lists one period k_0 … k_N, and k_N is k_0 a period on: the join at
        // k_0 holds both runs, less the one knot k_N that closes the period.
        let mut runs: Vec<usize> = Vec::new();
        let mut last = None;
        for &k in knots.knots() {
            match last {
                Some(l) if equal_exact(&k, &l, "knots of one vector, equal where a join repeats them") => {
                    *runs.last_mut().expect("a run started at the first knot") += 1;
                }
                _ => runs.push(1),
            }
            last = Some(k);
        }
        let inner = if knots.is_periodic() {
            let mut joins = runs[..runs.len() - 1].to_vec();
            joins[0] += runs[runs.len() - 1] - 1;
            joins
        } else {
            // The ends of the degree plus one knots each, by the invariant of the knots.
            runs[1..runs.len() - 1].to_vec()
        };
        if inner.iter().any(|&m| m != JOIN_MULTIPLICITY) {
            return Err(NotC2Quintics::Multiplicities(runs));
        }
        Ok(())
    }

    /// Checks regularity per knot interval: the coefficients of the numerator of the derivative lie in a cone below
    /// π/2, otherwise the piece is halved, down to [`REGULARITY_MAX_DEPTH`]. At the ends of an open curve the
    /// derivative is asked itself, as the extension there goes on along it: of two control points that coincide the cut
    /// into intervals can leave a coefficient of its rounding.
    fn check_regular(&self) -> Result<(), NurbsError> {
        let singular = |t: f64| Err(NurbsError::Singular(Vec2::new(t, 0.0)));
        for (span, _, _) in self.knots.intervals() {
            if let Some(t) = self.extracted(span).unproven_regularity() {
                return singular(t);
            }
        }
        if !self.knots.is_periodic() {
            let (lo, hi) = self.knots.range();
            for t in [lo, hi] {
                let derivative = self.inside(t, 1)[1];
                let vanishes = equal_exact(
                    &derivative.dot(derivative),
                    &0.0,
                    "a squared length as computed: only a derivative of length 0 has no direction",
                );
                if vanishes {
                    return singular(t);
                }
            }
        }
        Ok(())
    }

    /// Whether the derivative vanishes somewhere once the control points are moved by up to about `apart` each
    /// ([`Segment::stands_still_within`]): the curve turns back on itself there with its two sides no further from each
    /// other than that, or all but stands still.
    ///
    /// # Preconditions
    /// The curve has no weights; `apart` > 0.
    ///
    /// # Cost
    /// O(spans) in Bernstein form, and that of [`Segment::stands_still_within`] each.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::Vec3;
    ///
    /// // A hairpin whose sides lie 10⁻⁸ apart.
    /// let points = vec![Vec3::ZERO, Vec3::new(40.0, 0.0, 0.0), Vec3::new(20.0, 1e-8, 0.0)];
    /// let hairpin = NurbsCurve::bezier(points).expect("it has a direction all the way round");
    /// assert!(hairpin.stands_still_within(1e-6));
    /// assert!(!hairpin.stands_still_within(1e-10));
    /// ```
    pub fn stands_still_within(&self, apart: f64) -> bool {
        assert!(
            !self.is_rational(),
            "a curve with weights is not asked how its control points may move"
        );
        let mut spans = self.knots.intervals();
        spans.any(|(span, _, _)| self.extracted(span).stands_still_within(apart))
    }

    /// The extensions at both ends of an open curve, from its derivatives there.
    pub(crate) fn extensions(&self) -> [Option<Extension<P>>; 2] {
        self.extensions_by(Extension::new)
    }

    /// The extensions at both ends of an open curve, from its derivatives there, each built by `extension` from the
    /// data B, D, E and the width of the knot interval at its end.
    fn extensions_by(&self, extension: impl Fn(P, P, P, f64) -> Extension<P>) -> [Option<Extension<P>>; 2] {
        if self.knots.is_periodic() {
            return [None, None];
        }
        let (lo, hi) = self.knots.range();
        let (first, last) = self.knots.end_widths();
        let start = self.inside(lo, 2);
        let end = self.inside(hi, 2);
        [
            Some(extension(start[0], start[1] * -1.0, start[2], first)),
            Some(extension(end[0], end[1], end[2], last)),
        ]
    }

    /// The direction of the parameter with the transitions of the extension: none for a periodic curve.
    fn axis(&self) -> Axis<'_> {
        Axis {
            knots: &self.knots,
            transition: self.ends.map(|e| e.and_then(|e| e.extension().map(|e| e.length))),
        }
    }

    /// The knots, shared.
    pub fn knots(&self) -> &Arc<KnotVector> {
        &self.knots
    }

    /// The control points of one period (periodic) or all (open).
    pub fn points(&self) -> &[P] {
        &self.points
    }

    /// The weights; empty if not rational.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// True if the curve has weights.
    pub fn is_rational(&self) -> bool {
        !self.weights.is_empty()
    }

    /// The winding per period; zero for an open curve and a closed one.
    pub fn winding(&self) -> P {
        self.winding
    }

    /// The control point of index i: periodic the point of i modulo the count, moved by the winding times the number
    /// of periods i lies off.
    pub fn point(&self, i: isize) -> P {
        if self.knots.is_periodic() {
            let n = self.points.len() as isize;
            self.points[i.rem_euclid(n) as usize] + self.winding * i.div_euclid(n) as f64
        } else {
            self.points[i as usize]
        }
    }

    /// The weight of the control point of index i; 1 if not rational.
    pub fn weight(&self, i: isize) -> f64 {
        if self.weights.is_empty() {
            1.0
        } else {
            self.weights[i.rem_euclid(self.weights.len() as isize) as usize]
        }
    }

    /// The point and its derivatives up to `order` at t in the range of the knots (periodic: reduced), by the basis
    /// functions; rational from the homogeneous derivatives A^(k) and w^(k) by the quotient rule
    /// ([`quotient_derivatives`]).
    ///
    /// # Cost
    /// That of [`KnotVector::basis`] and p + 1 control points per derivative, p the degree; no allocation.
    fn inside(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        with_width!(self.knots.degree(), W => self.inside_of::<W>(t, order))
    }

    /// [`Nurbs::inside`] compiled for the degree `W` − 1.
    fn inside_of<const W: usize>(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let basis = self.knots.local_basis::<W>(t, order);
        // The control points the functions weigh: of an open direction the W that follow the first one.
        let points: [P; W] = if self.knots.is_periodic() {
            std::array::from_fn(|r| self.point(basis.first + r as isize))
        } else {
            let first = basis.first as usize;
            self.points[first..first + W]
                .try_into()
                .expect("a slice of W points is an array of W points")
        };
        let mut out = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        if self.weights.is_empty() {
            for (slot, values) in out.iter_mut().zip(&basis.values).take(order + 1) {
                for (&point, &n) in points.iter().zip(values) {
                    *slot = *slot + point * n;
                }
            }
            return out;
        }
        let weights: [f64; W] = std::array::from_fn(|r| self.weight(basis.first + r as isize));
        let mut a = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        let mut w = [0.0; MAX_DERIVATIVE_ORDER + 1];
        for k in 0..=order {
            for r in 0..W {
                let nw = basis.values[k][r] * weights[r];
                a[k] = a[k] + points[r] * nw;
                w[k] += nw;
            }
        }
        quotient_derivatives(&a[..=order], &w[..=order], &mut out[..=order]);
        out
    }

    /// The point and its derivatives up to `order` at any t: periodic reduced and moved by the winding, an open curve
    /// beyond its range by the extension (s runs against t at the start, so odd derivatives change sign). At the end
    /// of the range the piece nearer the knots holds, so that the same place always has the same values.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub fn derivatives_at(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let (end, s) = match self.axis().place(t) {
            Place::Inside(r) => {
                let mut out = self.inside(r, order);
                if let Some(period) = self.knots.period() {
                    out[0] = out[0] + self.winding * periods_between(r, t, period);
                }
                return out;
            }
            Place::Beyond(end, s) => (end, s),
        };
        let d = self.extension(end).at(s);
        let mut out = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        for k in 0..=order {
            out[k] = if k % 2 == 1 { d[k] * end.sign() } else { d[k] };
        }
        out
    }

    /// The point at t.
    pub fn eval(&self, t: f64) -> P {
        self.derivatives_at(t, 0)[0]
    }

    /// The same curve with its parameter multiplied by `factor`: C′(k · t) = C(t), the knots times k, the points, the
    /// weights and the winding (an offset per period, not a derivative) kept, the extensions reparametrized with it.
    /// E.g. the curve of a lane in the parameter plane when its edge's parameter is a length that a scaling multiplies.
    /// Empty where the knots so multiplied fail a check of the knot vector ([`KnotVector::new`]), e.g. come closer
    /// than the resolution.
    ///
    /// # Preconditions
    /// `factor` is positive and finite.
    ///
    /// # Cost
    /// A copy of the knots and the points.
    pub(crate) fn reparametrized(&self, factor: f64) -> Option<Nurbs<P>> {
        assert!(
            factor.is_finite()
                && compare_exact(factor, 0.0, "a factor as given, checked as the precondition") == Ordering::Greater,
            "a parameter is multiplied by a positive factor, got {factor}"
        );
        let knots: Vec<f64> = self.knots.knots().iter().map(|&k| k * factor).collect();
        let knots = KnotVector::new(self.knots.degree(), knots, self.knots.is_periodic()).ok()?;
        Some(Nurbs {
            knots: Arc::new(knots),
            points: self.points.clone(),
            weights: self.weights.clone(),
            winding: self.winding,
            ends: self.ends.map(|e| e.map(|e| e.reparametrized(factor))),
            extractions: Arc::default(),
            boxes: Arc::default(),
        })
    }

    /// The same curve under an affine map: points by `point`, the winding and the derivatives in the extensions by
    /// its linear part `vector`. Rational B-splines are invariant under affine maps, and an invertible affine map keeps
    /// every invariant (a derivative that is not zero stays so), so nothing is checked again and the reach of the
    /// extensions, a parameter, is kept.
    pub(crate) fn moved(&self, point: impl Fn(P) -> P, vector: impl Fn(P) -> P) -> Nurbs<P> {
        Nurbs {
            knots: Arc::clone(&self.knots),
            points: self.points.iter().map(|&p| point(p)).collect(),
            weights: self.weights.clone(),
            winding: vector(self.winding),
            ends: self.ends.map(|e| e.map(|e| e.mapped(&point, &vector))),
            extractions: Arc::default(),
            boxes: Arc::default(),
        }
    }

    /// The image of the curve under an affine map that need not be invertible, e.g. an oblique projection onto a plane:
    /// points by `point`, the winding by the linear part `vector`. Rational B-splines are invariant under affine maps,
    /// but the image of a regular curve is regular only where the map does not take its tangent to zero, so the image
    /// is checked as a new curve is ([`Nurbs::wound`]) and for a fold with the rounding of the coefficients of its
    /// derivative taken into account ([`Segment::unproven_parts`]), and its extensions come from its own derivatives
    /// at its ends (the reach of the extensions of the curve is not that of its image). A bounded end stays bounded,
    /// for the same reason.
    ///
    /// # Parameters
    /// - `point`: the map of a point.
    /// - `vector`: its linear part, the map of a vector.
    ///
    /// # Returns
    /// The image over the same knots; none where its regularity cannot be proven ([`NurbsError::Singular`]): where
    /// the map takes the tangent of the curve to zero or almost to zero, as a curve whose tangent lies along the
    /// direction of a projection does.
    ///
    /// # Preconditions
    /// `point` is `vector` plus a constant.
    ///
    /// # Cost
    /// As [`Nurbs::wound`]: one extraction to Bernstein form per knot interval and the cone of the coefficients of its
    /// derivative; the points, the weights and the knots (shared) are allocated.
    pub(crate) fn projected(&self, point: impl Fn(P) -> P, vector: impl Fn(P) -> P) -> Option<Nurbs<P>> {
        let points = self.points.iter().map(|&p| point(p)).collect();
        let mut image = Nurbs::wound(
            Arc::clone(&self.knots),
            points,
            self.weights.clone(),
            vector(self.winding),
        )
        .ok()?;
        // The proof of a new curve takes the coefficients of the derivative as they are, so that a derivative that
        // vanishes where a halving meets it exactly may pass it as a rounded direction: an image that folds is refused
        // with the rounding of the coefficients taken into account as well.
        let folds = image
            .knots
            .intervals()
            .any(|(span, _, _)| !image.extracted(span).unproven_parts().is_empty());
        if folds {
            return None;
        }
        let ends = std::array::from_fn(|end| match self.ends[end] {
            Some(CurveEnd::Bounded(limit)) => Some(CurveEnd::Bounded(limit)),
            Some(CurveEnd::Continued(_)) | None => image.ends[end],
        });
        image.set_ends(ends);
        Some(image)
    }

    /// The control points of the pieces of the curve over [t0, t1] in Bernstein form, with the weights divided out:
    /// the curve over the range lies in their convex hull.
    ///
    /// # Returns
    /// The points, piece by piece; none where a ray of the extension reaches to infinity over the range. A range
    /// without width holds one piece, all of whose points are the point of the curve there.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(degree) per knot interval of the range, one allocation.
    pub fn hull(&self, t0: f64, t1: f64) -> Option<Vec<P>> {
        let mut points = Vec::new();
        match self.hull_points(t0, t1, |p| points.push(p)) {
            Reach::Bounded => Some(points),
            Reach::Unbounded => None,
        }
    }

    /// The smallest and the largest value of d · C(t) over [t0, t1], each at most `tol` short of the true one. The
    /// hulls of the pieces, which [`CurveEval::extent_along`] takes, bound the extent from outside by what they reach
    /// beyond the curve.
    ///
    /// Branch and bound: a piece whose hull reaches no farther along `d` than a value the curve is known to reach
    /// (the ends of the pieces examined) plus `tol` is dropped, every other piece is halved, down to a piece of the
    /// width of the parameter resolution, whose hull is the value.
    ///
    /// # Parameters
    /// - `d`: the direction; its length scales the result.
    /// - `tol`: how far short of the true value a result may fall, in the unit of d · C.
    ///
    /// # Returns
    /// (smallest, largest); none where a ray of the extension reaches to infinity over the range.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite; `tol` > 0.
    ///
    /// # Cost
    /// O(degree²) per piece examined. A piece whose hull reaches beyond the value known by more than `tol` is halved;
    /// near a maximum of a smooth curve its hull exceeds the curve by the square of its width, so about
    /// log₂(width of an interval / √`tol`) halvings per extreme; the stack of pieces is allocated.
    pub fn extent_along_tightly(&self, t0: f64, t1: f64, d: P, tol: f64) -> Option<(f64, f64)> {
        assert!(
            compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        let mut pieces = Vec::new();
        match self.pieces(t0, t1, |segment, shift| pieces.push((*segment, shift))) {
            Reach::Bounded => {}
            Reach::Unbounded => return None,
        }
        assert!(
            !pieces.is_empty(),
            "a range holds at least one piece: one too short to hold a piece of its own is visited as it is"
        );
        let largest = largest_along(&pieces, d, tol);
        let smallest = -largest_along(&pieces, d * -1.0, tol);
        Some((smallest, largest))
    }

    /// The folds of the image of the curve over [t0, t1] under an affine map that need not be invertible, e.g. an
    /// oblique projection onto a plane: the parameters inside the range where the regularity of the image stays
    /// unproven ([`Segment::unproven_parts`]), where its derivative vanishes or turns by about π within a part of the
    /// width of the last halving. The image runs out along an arc and back there, as the image of a curve whose
    /// tangent lies along the direction of the projection does. A fold is the middle of the parts that touch.
    ///
    /// # Parameters
    /// - `point`: the map of a point.
    /// - `vector`: its linear part, the map of a vector.
    ///
    /// # Returns
    /// The folds ascending; none where the image is regular over the range. A fold whose unproven part reaches an end
    /// of the range is one of the end, not inside: the arc up to it has no fold to cut at.
    ///
    /// # Preconditions
    /// `point` is `vector` plus a constant; t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// As [`Nurbs::wound`] for the regularity of the pieces of the range, and the unproven branches halved down to
    /// [`REGULARITY_MAX_DEPTH`] halvings.
    pub fn image_folds(&self, t0: f64, t1: f64, point: impl Fn(P) -> P, vector: impl Fn(P) -> P) -> Vec<f64> {
        let image = self.moved(point, vector);
        let mut parts: Vec<(f64, f64)> = Vec::new();
        image.moved_pieces(t0, t1, |segment, (a, b), _, shift| {
            for (from, to) in segment.subdivided(a, b).unproven_parts() {
                let (from, to) = (from + shift, to + shift);
                match parts.last_mut() {
                    Some(last) if same_parameter(last.1, from) => last.1 = to,
                    _ => parts.push((from, to)),
                }
            }
        });
        parts
            .into_iter()
            .filter(|&(from, to)| {
                compare_parameters(from, t0) == Comparison::Greater && compare_parameters(to, t1) == Comparison::Less
            })
            .map(|(from, to)| from + (to - from) / 2.0)
            .collect()
    }

    /// The same curve carried into another space by an affine map that keeps lengths: points by `point`, the winding
    /// and the derivatives in the extensions by its linear part `vector`, e.g. a curve of a parameter plane onto a
    /// plane in space through its orthonormal frame. As for [`Nurbs::moved`], rational B-splines are invariant under
    /// affine maps and a map that keeps lengths keeps every invariant, so nothing is checked again and the reach of the
    /// extensions is kept.
    ///
    /// [`Nurbs::wound`] with the mapped points checked the regularity of every knot interval again, a third
    /// of the classifications of points in faces whose lanes are fits in the parameter plane, which carry the lanes
    /// onto a plane to intersect them.
    ///
    /// # Preconditions
    /// `vector` keeps lengths (and so dot products); `point` is `vector` plus a constant.
    ///
    /// # Cost
    /// O(n), one allocation for the points and one for the weights.
    pub fn embedded<Q: InnerProductSpace>(&self, point: impl Fn(P) -> Q, vector: impl Fn(P) -> Q) -> Nurbs<Q> {
        Nurbs {
            knots: Arc::clone(&self.knots),
            points: self.points.iter().map(|&p| point(p)).collect(),
            weights: self.weights.clone(),
            winding: vector(self.winding),
            ends: self.ends.map(|e| e.map(|e| e.mapped(&point, &vector))),
            extractions: Arc::default(),
            boxes: Arc::default(),
        }
    }

    /// The kept Bernstein points (and weights) of the knot interval `span` ([`Extractions`]), extracted on first use.
    ///
    /// # Preconditions
    /// `span` is a knot interval of the range (periodic in [0, N)).
    fn kept(&self, span: usize) -> &Kept<P> {
        let slots = self
            .extractions
            .0
            .get_or_build(|| (0..self.knots.knots().len()).map(|_| Cache::new()).collect());
        slots[span].get_or_build(|| {
            let s = self.extract(span);
            let n = s.degree + 1;
            Kept {
                points: s.points[..n].into(),
                weights: s.rational.then(|| s.weights[..n].into()),
            }
        })
    }

    /// The knot interval `span` (of the range, periodic in [0, N)) in Bernstein form.
    pub(crate) fn extracted(&self, span: usize) -> Segment<P> {
        let kept = self.kept(span);
        let (a, b) = (self.knots.knot(span as isize), self.knots.knot(span as isize + 1));
        let mut segment = Segment::empty(self.knots.degree(), a, b, kept.weights.is_some());
        segment.points[..kept.points.len()].copy_from_slice(&kept.points);
        if let Some(w) = &kept.weights {
            segment.weights[..w.len()].copy_from_slice(w);
        }
        segment
    }

    /// [`Nurbs::extracted`] computed.
    fn extract(&self, span: usize) -> Segment<P> {
        Segment::extracted(
            &self.knots,
            span,
            |i| {
                if self.weights.is_empty() {
                    self.point(i)
                } else {
                    self.point(i) * self.weight(i)
                }
            },
            |i| self.weight(i),
            !self.weights.is_empty(),
        )
    }

    /// The one polynomial that the curve is over `part`, whole (not cut to `part`, so that no subdivision rounds its
    /// points), and what is to be added to a parameter of the polynomial for that of the curve: 0 but over a period
    /// beyond the knots of a closed curve. None over a knot and for a rational curve.
    ///
    /// # Preconditions
    /// `part` is finite and has a width.
    ///
    /// # Cost
    /// One extraction of a knot interval, O(degree²), no allocation.
    pub(crate) fn whole_polynomial(&self, part: Range) -> Option<(Segment<P>, f64)> {
        let mut only = None;
        let mut count = 0;
        self.moved_pieces(part.lo(), part.hi(), |segment, (a, b), turn, shift| {
            if compare_exact(a, b, "the ends of a part of a piece as cut from the range") == Ordering::Less {
                count += 1;
                let mut piece = *segment;
                for point in piece.points.iter_mut().take(segment.degree + 1) {
                    *point = *point + turn;
                }
                only = Some((piece, shift));
            }
        });
        only.filter(|(piece, _)| count == 1 && !piece.is_rational())
    }

    /// The one polynomial or rational piece that the curve is over `part`, in Bernstein form there, homogeneous where
    /// it is rational (over a period beyond the knots with the parameter range of its piece); none over a knot.
    ///
    /// # Preconditions
    /// `part` is finite and has a width.
    ///
    /// # Cost
    /// One extraction of a knot interval and its cut, O(degree²), no allocation.
    pub(crate) fn single_piece(&self, part: Range) -> Option<Segment<P>> {
        let mut only = None;
        let mut count = 0;
        self.pieces(part.lo(), part.hi(), |segment, shift| {
            let (a, b) = segment.range();
            if compare_exact(a, b, "the ends of a piece as cut from the range") == Ordering::Less {
                count += 1;
                let mut piece = *segment;
                let coefficients = piece.points.iter_mut().zip(&segment.weights);
                for (point, &weight) in coefficients.take(segment.degree + 1) {
                    *point = *point + shift * weight;
                }
                only = Some(piece);
            }
        });
        only.filter(|_| count == 1)
    }

    /// Visits the pieces of the curve over [t0, t1] in Bernstein form (see [`Axis::pieces`]), each with the shift by
    /// which a wound curve moves it: the knot intervals extracted, a transition as the cubic of its extension, a ray
    /// as a line. A ray to infinity is visited as its piece of length 1 at its finite end (its direction is all that
    /// is left to read) and makes the result [`Reach::Unbounded`]. A closed curve over a period or more visits one
    /// period, which holds all of it.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub(crate) fn pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(&Segment<P>, P)) -> Reach {
        self.whole_pieces(t0, t1, |s, (a, b), shift| visit(&s.subdivided(a, b), shift))
    }

    /// [`Nurbs::pieces`] with each piece whole and the part (a, b) of it that lies in [t0, t1], for whoever derives a
    /// piece before cutting it ([`Segment::derivative_bounds_over`]).
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub(crate) fn whole_pieces(&self, t0: f64, t1: f64, mut visit: impl FnMut(&Segment<P>, (f64, f64), P)) -> Reach {
        self.moved_pieces(t0, t1, |segment, part, shift, _| visit(segment, part, shift))
    }

    /// [`Nurbs::whole_pieces`] with, for each piece, the shift of the parameter that brings the piece, over the range
    /// of the knots, to the range asked for: the pieces of a periodic curve beyond its range of knots are those of the
    /// periods before and after it, so the parameter of a point of such a piece is its parameter in the piece plus this.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub(crate) fn moved_pieces(
        &self,
        t0: f64,
        t1: f64,
        mut visit: impl FnMut(&Segment<P>, (f64, f64), P, f64),
    ) -> Reach {
        self.visit_parts(t0, t1, |axis, piece| {
            let (segment, part) = self.piece_of(axis, piece);
            match piece.kind {
                Kind::Interval(_) => visit(&segment, part, self.winding * piece.turn, piece.shift),
                Kind::Transition(_) | Kind::Ray(_) => visit(&segment, part, P::ZERO, 0.0),
            }
        })
    }

    /// Visits the parts of the axis over [t0, t1] ([`Axis::pieces`]), of a closed curve over a period or more those of
    /// one period; [`Reach::Unbounded`] where a ray among them has no end.
    fn visit_parts(&self, t0: f64, t1: f64, mut visit: impl FnMut(&Axis<'_>, &Piece)) -> Reach {
        let axis = self.axis();
        let (t0, t1) = match self.period() {
            Some(period) if covers_period(t0, t1, period) => {
                let (k0, _) = self.knots.range();
                (k0, k0 + period)
            }
            _ => (t0, t1),
        };
        let mut reach = Reach::Bounded;
        axis.pieces(t0, t1, |piece| {
            if matches!(piece.kind, Kind::Ray(_)) && !piece.is_bounded() {
                reach = Reach::Unbounded;
            }
            visit(&axis, &piece);
        });
        reach
    }

    /// The curve over a part of its axis in Bernstein form, whole, and the range of the part on it: a knot interval
    /// extracted, a transition as the cubic of its extension, a ray as a line over its representative.
    fn piece_of(&self, axis: &Axis<'_>, piece: &Piece) -> (Segment<P>, (f64, f64)) {
        match piece.kind {
            Kind::Interval(span) => (self.extracted(span), piece.part()),
            Kind::Transition(end) => {
                let e = self.extension(end);
                let q = e.transition();
                let segment = match end {
                    End::Min => Segment::polynomial(axis.end(end) - e.length, axis.end(end), &[q[3], q[2], q[1], q[0]]),
                    End::Max => Segment::polynomial(axis.end(end), axis.end(end) + e.length, &q),
                };
                (segment, piece.part())
            }
            Kind::Ray(_) => {
                let (a, b) = piece.representative().part();
                (Segment::polynomial(a, b, &[self.eval(a), self.eval(b)]), (a, b))
            }
        }
    }

    /// Visits the points of the hulls of the pieces of the curve over [t0, t1] ([`Nurbs::pieces`]), each moved by its
    /// shift: the same points as the hulls of those pieces. Of a whole knot interval of a curve that is not rational
    /// they are its kept Bernstein points themselves ([`Extractions`]), read in place; a piece is built only for an
    /// interval cut by the range, for a rational one, a transition or a ray.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(degree) per knot interval and a lookup in the store; a piece of the stack per cut interval.
    pub(crate) fn hull_points(&self, t0: f64, t1: f64, mut visit: impl FnMut(P)) -> Reach {
        let rational = !self.weights.is_empty();
        self.visit_parts(t0, t1, |axis, piece| {
            let shift = match piece.kind {
                Kind::Interval(span) => {
                    let shift = self.winding * piece.turn;
                    let whole = equal_exact(
                        &piece.part(),
                        &(self.knots.knot(span as isize), self.knots.knot(span as isize + 1)),
                        "a part of an interval against its knots, which a whole interval takes as they are",
                    );
                    if whole && !rational {
                        for &p in self.kept(span).points.iter() {
                            visit(p + shift);
                        }
                        return;
                    }
                    shift
                }
                Kind::Transition(_) | Kind::Ray(_) => P::ZERO,
            };
            let (segment, (a, b)) = self.piece_of(axis, piece);
            for p in segment.subdivided(a, b).hull() {
                visit(p + shift);
            }
        })
    }

    /// The boundaries `spans` of parts of the curve and those that halve the parts until each goes one way: every step
    /// of the polygon of its hull lies within [`ONE_WAY`] of its chord, and with the steps every direction of the
    /// curve, each a sum of them with non-negative weights. A part whose polygon is no longer than [`MODEL_SPACING`]
    /// or that is a sliver ([`is_sliver`]) when halved is not halved: at a cusp no part goes one way.
    ///
    /// # Parameters
    /// - `spans`: ascending boundaries of parts, each within a piece of the curve ([`Nurbs::spans`]).
    /// - `in_space`: per part [a, b] the linear map of the points into the space in which the directions are compared:
    ///   the points themselves for a curve in space.
    ///
    /// # Preconditions
    /// The boundaries are finite.
    ///
    /// # Cost
    /// Two passes over the hull per part, O(degree²) on a part cut from a piece; about two parts per halving of the
    /// range beside a place where the curve turns round.
    pub(crate) fn cut_where_it_turns<M: Fn(P) -> Vec3>(
        &self,
        spans: Vec<f64>,
        in_space: impl Fn(f64, f64) -> M,
    ) -> Vec<f64> {
        let goes_one_way = |a: f64, b: f64| {
            let map = in_space(a, b);
            let (mut first, mut last, mut polygon) = (None, Vec3::ZERO, 0.0);
            self.hull_points(a, b, |p| {
                let p = map(p);
                polygon += first.map_or(0.0, |_| p.dist(last));
                first = first.or(Some(p));
                last = p;
            });
            let chord = last - first.unwrap_or(last);
            let (mut before, mut one_way) = (None, true);
            self.hull_points(a, b, |p| {
                let p = map(p);
                let step = p - before.unwrap_or(p);
                one_way &= compare_exact(
                    step.dot(chord),
                    ONE_WAY * step.length() * chord.length(),
                    "a choice of the parts of a quadrature, which converges over either",
                ) != Ordering::Less;
                before = Some(p);
            });
            let short = compare_exact(
                polygon,
                MODEL_SPACING,
                "a choice of the parts of a quadrature, whose target is no smaller",
            ) != Ordering::Greater;
            one_way || short
        };
        let mut out = Vec::with_capacity(spans.len());
        out.extend(spans.first());
        for w in spans.windows(2) {
            // The parts still to check, the next on top.
            let mut open = vec![(w[0], w[1])];
            while let Some((a, b)) = open.pop() {
                let middle = a + (b - a) / 2.0;
                if is_sliver(a, middle) || goes_one_way(a, b) {
                    out.push(b);
                } else {
                    open.extend([(middle, b), (a, middle)]);
                }
            }
        }
        out
    }

    /// A bound of the speed of the curve over [t0, t1] in the seminorm `norm`: the largest
    /// [`Segment::derivative_bound`] of its pieces. A ray to infinity is visited by a piece of it, which bounds it all,
    /// its derivative being constant. A piece within the parameter resolution ([`is_sliver`], where the knots hold it:
    /// a range from a rounding before the seam of a periodic curve begins with one at the end of the period) is one
    /// point: the derivative there, exact, where a piece that short would carry only the rounding of its coefficients.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], plus O(degree) per piece.
    pub(crate) fn speed_bound(&self, t0: f64, t1: f64, norm: impl Fn(P) -> f64 + Copy) -> f64 {
        let mut bound: f64 = 0.0;
        self.pieces(t0, t1, |s, _| {
            let piece = if is_sliver(s.t0, s.t1) {
                norm(self.derivatives_at((s.t0 + s.t1) / 2.0, 1)[1])
            } else {
                s.derivative_bound(norm)
            };
            bound = larger_exact(
                bound,
                piece,
                "bounds of the pieces of one curve, the largest of which bounds all; a tie changes nothing",
            );
        });
        bound
    }

    /// The axis for derivative jumps. Only the bend C″ at an end
    /// contributes a term beyond the tangent in the extension. When
    /// its order exceeds the polynomial degree, every continued piece
    /// is the same affine function. A rational denominator can produce
    /// derivatives of every order.
    fn joint_axis(&self) -> Axis<'_> {
        let mut axis = self.axis();
        if !self.is_rational() && self.knots.degree() < 2 {
            axis.transition = [None, None];
        }
        axis
    }

    /// Bounds of |C⁽ᵏ⁾| for k = 0 … K − 1 over [t0, t1] in the seminorm `norm` of the ranges of the
    /// coordinates of a vector, which gives the largest over the vectors it gets, rounded up: per piece of the range
    /// ([`Nurbs::whole_pieces`]) its bounds ([`Segment::derivative_bounds_over`]: the coefficients of the hodographs of
    /// the whole piece cut to the range, by the rule of Leibniz for a rational piece). The value is shifted
    /// by the winding of its period and unbounded where a ray reaches infinity. The last entry, k = K − 1,
    /// is unbounded where the derivative below it may jump (for K = 5 the third, see
    /// [`CurveEval::derivative_bounds_to_fourth`]). A range
    /// within the parameter resolution is taken as the span that holds it, whose bounds hold at its point.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; a periodic range is finite; K ≥ 2.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(K · D · degree²) operations on ranges per piece, no allocation.
    pub(crate) fn hodograph_bounds<const D: usize, const K: usize>(
        &self,
        t0: f64,
        t1: f64,
        norm: impl Fn(&[[Range; D]]) -> UpperBound + Copy,
    ) -> [UpperBound; K]
    where
        P: Coordinates<D>,
    {
        let [bounds] = self.hodograph_bounds_each::<D, K, 1>(t0, t1, |c| [norm(c)]);
        bounds
    }

    /// [`Nurbs::hodograph_bounds`] in M seminorms at once (entry i of `norms` and of the result), from one pass over
    /// the pieces ([`Segment::derivative_bounds_over`]): each entry the same as [`Nurbs::hodograph_bounds`] in that
    /// seminorm alone.
    ///
    /// # Preconditions
    /// As for [`Nurbs::hodograph_bounds`]; M ≥ 1.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(K · D · degree²) operations on ranges per piece for all M seminorms, no allocation.
    pub(crate) fn hodograph_bounds_each<const D: usize, const K: usize, const M: usize>(
        &self,
        t0: f64,
        t1: f64,
        norms: impl Fn(&[[Range; D]]) -> [UpperBound; M] + Copy,
    ) -> [[UpperBound; K]; M]
    where
        P: Coordinates<D>,
    {
        assert!(K >= 2, "bounds of the value and of a derivative at least");
        let smooth = self.joint_axis().continuous_below(K - 1, t0, t1);
        let (t0, t1) = if same_parameter(t0, t1) {
            self.span_at((t0 + t1) / 2.0)
        } else {
            (t0, t1)
        };
        let mut bounds = [[UpperBound::ZERO; K]; M];
        let reach = self.whole_pieces(t0, t1, |whole, (a, b), shift| {
            let wide = compare_exact(a, b, "the ends of a piece as cut from the range") == Ordering::Less;
            let piece: [[UpperBound; K]; M] = whole.derivative_bounds_over((a, b), shift, norms);
            for (bounds, piece) in bounds.iter_mut().zip(&piece) {
                bounds[0] = bounds[0].larger(piece[0]);
                if !wide {
                    continue;
                }
                for (bound, &b) in bounds.iter_mut().zip(piece).skip(1) {
                    *bound = bound.larger(b);
                }
            }
        });
        for bounds in &mut bounds {
            if matches!(reach, Reach::Unbounded) {
                bounds[0] = UpperBound::INFINITY;
            }
            if !smooth {
                bounds[K - 1] = UpperBound::INFINITY;
            }
        }
        bounds
    }

    /// The boundaries of the spans in [t0, t1], ascending, with t0 and t1: the knot intervals divided into
    /// [`KnotVector::parts_per_interval`] equal parts (periodic in every period), the transitions and the rays of an
    /// open curve, each a span.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        self.axis().spans(t0, t1)
    }

    /// The structural joins in [t0, t1] (closed) in ascending order, each with the first derivative order the
    /// construction permits to jump. The order is p − m + 1 for a knot of multiplicity m in degree p and
    /// [`crate::C2_JOINT_ORDER`] at the ends of the knot range and the transitions of the extension.
    /// The list retains the divisions into pieces even where the actual map continues smoothly.
    /// A periodic Curve reports the joins in every period.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// O(knots + joins in the range), one allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A cubic with a simple inner knot at 1 is C2 there: its third derivative may jump.
    /// let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("valid knots");
    /// let points: Vec<Vec3> = (0..5).map(|k| Vec3::new(k as f64, 0.0, 0.0)).collect();
    /// let curve = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a curve");
    /// assert_eq!(curve.joints(0.5, 1.5), vec![(1.0, 3)]);
    /// ```
    pub fn joints(&self, t0: f64, t1: f64) -> Vec<(f64, usize)> {
        self.axis().joints(t0, t1)
    }

    /// The span that contains t, as [`Nurbs::spans`] divides the curve; on the boundary of two the one that begins
    /// there; a ray reaches to ±∞.
    pub fn span_at(&self, t: f64) -> (f64, f64) {
        self.axis().span_at(t)
    }

    /// The part of [t0, t1] in which the curve is defined and regular: periodic everything; open per end up to a
    /// bounded end, ending there with its reason, or over the extension as far as it is regular, ending with
    /// [`DomainLimit::Folds`] beyond. A request wholly beyond such an end has an empty range and that limit.
    ///
    /// # Preconditions
    /// t0 ≤ t1, neither is NaN.
    pub fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        if self.knots.is_periodic() {
            return CurveDomain::unlimited(t0, t1);
        }
        let (lo, hi) = self.knots.range();
        // Per end where the domain ends and why: at a bounded end, or where the extension folds; an extension regular
        // for every s ends nowhere.
        let [(from, start), (to, end)] = [(End::Min, lo), (End::Max, hi)].map(|(side, at)| {
            match self.ends[side.index()].expect("an open curve has its behaviour at both ends") {
                CurveEnd::Bounded(limit) => (at, limit),
                CurveEnd::Continued(e) => (at + side.sign() * e.reach, DomainLimit::Folds),
            }
        });
        // An end of the request within the parameter resolution of an end of the domain reaches it, and the end of the
        // domain is that end.
        let ends_before = from.is_finite()
            && match compare_parameters(t0, from) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
        let ends_after = to.is_finite()
            && match compare_parameters(t1, to) {
                Comparison::Within | Comparison::Greater => true,
                Comparison::Less => false,
            };
        CurveDomain {
            range: Range::new(t0, t1).meet_exact(Range::new(from, to)),
            start: ends_before.then_some(start),
            end: ends_after.then_some(end),
        }
    }

    /// The extension at the continued end `end`.
    ///
    /// # Preconditions
    /// The curve is open and continued at `end`: only there does a parameter lie beyond the range ([`Axis::place`]).
    fn extension(&self, end: End) -> &Extension<P> {
        self.ends[end.index()]
            .as_ref()
            .and_then(CurveEnd::extension)
            .expect("a parameter lies beyond an end only where an open curve is continued")
    }

    /// The period of a closed curve: periodic without winding.
    pub fn period(&self) -> Option<f64> {
        self.knots.period().filter(|_| {
            compare_exact(
                self.winding.dot(self.winding),
                0.0,
                "a winding as given: zero where the curve does not wind",
            ) == Ordering::Equal
        })
    }

    /// The range beyond which the curve is not evaluated ([`CurveEval::held_range`]): per end the end of the range of
    /// the knots where the curve is bounded there ([`Nurbs::bounded`]), unbounded where its extension continues it; a
    /// periodic curve everywhere.
    ///
    /// # Cost
    /// O(1).
    pub fn held_range(&self) -> Range {
        let (lo, hi) = self.knots.range();
        let held = |end: End, at: f64, open: f64| match self.ends[end.index()] {
            Some(CurveEnd::Bounded(_)) => at,
            Some(CurveEnd::Continued(_)) | None => open,
        };
        Range::new(held(End::Min, lo, f64::NEG_INFINITY), held(End::Max, hi, f64::INFINITY))
    }

    /// The derivative of the order `order` above [`MAX_DERIVATIVE_ORDER`] at t (see [`Curve::fourth_derivative`],
    /// [`Curve::fifth_derivative`], [`crate::PCurve::fourth_derivative`]), in closed form: in the range of the knots from the knot interval that holds t in
    /// Bernstein form, of a curve that is not rational the derivative of its hodograph of the order `order` − 1, of a
    /// rational one C = A / w the quotient rule ([`quotient_derivatives`]) on the derivatives up to `order` of its
    /// homogeneous numerator A and its weight w, two polynomials, from their hodographs; 0 in the extension, a cubic
    /// and a line. The rational form with every weight 1 is the curve that is not rational, A = C and w = 1.
    ///
    /// # Parameters
    /// - `t`: the parameter.
    /// - `order`: the order of the derivative, the fourth or the fifth.
    ///
    /// # Returns
    /// The derivative by the parameter.
    ///
    /// # Preconditions
    /// t is finite and lies in the domain; [`MAX_DERIVATIVE_ORDER`] < `order` < [`HIGHER_JET`].
    ///
    /// # Cost
    /// The extraction of one knot interval, O(degree²), and `order` hodographs of it, without allocation; for a
    /// rational curve its weights as well, and a value of every hodograph.
    pub(crate) fn higher_derivative_at(&self, t: f64, order: usize) -> P {
        assert!(
            order > MAX_DERIVATIVE_ORDER && order < HIGHER_JET,
            "the derivatives above the order {MAX_DERIVATIVE_ORDER} up to the fifth are those in closed form, asked \
             for {order}"
        );
        let Place::Inside(r) = self.axis().place(t) else {
            return P::ZERO;
        };
        let piece = self.extracted(self.knots.span(r));
        if !piece.rational {
            let mut below = piece;
            for _ in 1..order {
                below = below.hodograph();
            }
            return below.value_and_derivative(r).1;
        }
        let n = piece.degree;
        let mut numerator = Segment::polynomial(piece.t0, piece.t1, &piece.points[..=n]);
        let mut weight = Segment::polynomial(piece.t0, piece.t1, &piece.weights[..=n]);
        let mut a = [P::ZERO; HIGHER_JET];
        let mut w = [0.0; HIGHER_JET];
        (a[0], w[0]) = (numerator.value(r), weight.value(r));
        for k in 1..=order {
            a[k] = numerator.value_and_derivative(r).1;
            w[k] = weight.value_and_derivative(r).1;
            if k < order {
                numerator = numerator.hodograph();
                weight = weight.hodograph();
            }
        }
        let mut c = [P::ZERO; HIGHER_JET];
        quotient_derivatives(&a[..=order], &w[..=order], &mut c[..=order]);
        c[order]
    }
}

impl Nurbs<f64> {
    /// The function and its derivatives through order N − 1 on a polynomial span. The fourth derivative
    /// vanishes on each piece, including the extension.
    ///
    /// # Preconditions
    /// The spline is polynomial of degree at most three. `t` is finite and 1 ≤ N ≤ [`NEXT_DERIVATIVE_ORDER`] + 1.
    pub(crate) fn cubic_jet<const N: usize>(&self, t: f64) -> [f64; N] {
        assert!(
            !self.is_rational() && self.knots.degree() <= MAX_DERIVATIVE_ORDER,
            "a cubic jet needs a polynomial of degree at most three"
        );
        let d = self.derivatives_at(t, (N - 1).min(MAX_DERIVATIVE_ORDER));
        std::array::from_fn(|k| d.get(k).copied().unwrap_or(0.0))
    }

    /// The B-spline function f(t) = Σ N_i(t) · c_i of one variable, not rational, continued beyond its range of knots
    /// by the rule of the extension (see the module): e.g. a cardinal function of an interpolation, which rises and
    /// falls. A function need not be monotone, as a curve on the line of the reals would have to be to be regular; its
    /// graph is regular whatever f′ does, so nothing is proven and the extension is regular for every s
    /// ([`Nurbs::domain`] is unlimited).
    ///
    /// # Parameters
    /// - `knots`: the knots, open or periodic; shared.
    /// - `coefficients`: one coefficient per basis function, as many as the knots count.
    ///
    /// # Returns
    /// The function.
    ///
    /// # Errors
    /// [`NurbsError::PointCount`] if the number of coefficients does not fit the knots.
    ///
    /// # Cost
    /// O(degree²) for the extensions; the coefficients are moved in.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, Nurbs};
    ///
    /// // The hat of a quadratic over [0, 2]: it rises and falls, which no regular curve on the line may.
    /// let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 2.0, 2.0, 2.0], false).expect("valid knots");
    /// let hat = Nurbs::function(Arc::new(knots), vec![0.0, 1.0, 0.0]).expect("three coefficients");
    /// assert_eq!(hat.eval(1.0), 0.5);
    /// assert_eq!(hat.derivatives_at(1.0, 1)[1], 0.0);
    /// ```
    pub fn function(knots: Arc<KnotVector>, coefficients: Vec<f64>) -> Result<Nurbs<f64>, NurbsError> {
        if coefficients.len() != knots.count() {
            return Err(NurbsError::PointCount(knots.count(), coefficients.len()));
        }
        let mut function = Nurbs {
            knots,
            points: coefficients,
            weights: Vec::new(),
            winding: 0.0,
            ends: [None, None],
            extractions: Arc::default(),
            boxes: Arc::default(),
        };
        function.set_ends(
            function
                .extensions_by(Extension::unfolding)
                .map(|e| e.map(CurveEnd::Continued)),
        );
        Ok(function)
    }

    /// The range of the values of the function over [t0, t1]: the hull of the coefficients of its pieces in Bernstein
    /// form cut to the range on ranges rounded outward ([`derivative_coefficient_ranges`]), which holds the function
    /// over each piece; the whole line where a ray reaches to infinity.
    ///
    /// # Parameters
    /// - `t0`: the start of the range of the parameter.
    /// - `t1`: its end, also ±∞.
    ///
    /// # Returns
    /// A range that holds f(t) for every t in [t0, t1] of the pieces as extracted (up to the rounding of the
    /// extraction).
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(degree) per piece, no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, Nurbs};
    /// use pm_numerics::Range;
    ///
    /// // A line with the slope 2 through 1 at t = 0 ranges over [1, 3] on [0, 1].
    /// let knots = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
    /// let f = Nurbs::function(Arc::new(knots), vec![1.0, 3.0]).expect("two coefficients");
    /// assert_eq!(f.value_range(0.0, 1.0), Range::new(1.0, 3.0));
    /// ```
    pub fn value_range(&self, t0: f64, t1: f64) -> Range {
        let ([value], reach) = self.coefficient_hulls::<1>(t0, t1);
        match reach {
            Reach::Bounded => value,
            Reach::Unbounded => Range::ALL,
        }
    }

    /// The hulls of the ranges of the Bernstein coefficients of f and of its derivatives up to the order N − 1 over the
    /// pieces of [t0, t1] (entry k the k-th, the value moved by the winding of its period), each derived whole and cut
    /// to its part ([`derivative_coefficient_ranges`], rounded outward), and whether a ray reaches to infinity.
    /// They hold f⁽ᵏ⁾ over the range.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite; the function is not rational ([`Nurbs::function`]); 1 ≤ N ≤ 6.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(N · degree²) operations on ranges per piece; no allocation.
    fn coefficient_hulls<const N: usize>(&self, t0: f64, t1: f64) -> ([Range; N], Reach) {
        assert!(!self.is_rational(), "a function of one variable is not rational");
        let mut hulls: [Option<Range>; N] = [None; N];
        let reach = self.whole_pieces(t0, t1, |whole, (a, b), shift| {
            let mut points = [[Range::point(0.0)]; SEGMENT_CAPACITY];
            for (slot, &c) in points.iter_mut().zip(&whole.points[..=whole.degree]) {
                *slot = [Range::point(c)];
            }
            let span = (whole.t0, whole.t1);
            derivative_coefficient_ranges::<1, N>(&points[..=whole.degree], span, (a, b), |k, c| {
                let mut hull = c
                    .iter()
                    .map(|r| r[0])
                    .reduce(Range::union)
                    .expect("a piece has a coefficient");
                if k == 0 {
                    hull = hull.plus(Range::point(shift));
                }
                hulls[k] = Some(hulls[k].map_or(hull, |h| h.union(hull)));
            });
        });
        (hulls.map(|h| h.expect("a range has a piece at least")), reach)
    }

    /// Ranges of f and of its derivatives up to the order N − 1 over [t0, t1] (entry k the k-th): the hulls of the
    /// coefficients of the hodographs of the pieces derived whole and cut to the range, rounded outward, as for
    /// [`Nurbs::value_range`] and [`Nurbs::slope_range`]; unbounded in the fourth where the third may jump
    /// inside the range, and in the value where a ray reaches to infinity. For interval arithmetic on jets in the parameter, e.g.
    /// the weights of a loft and the runs of its guides over a range of v.
    ///
    /// # Parameters
    /// - `t0`: the start of the range.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// The ranges, conservative; empty for a rational function.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; 1 ≤ N ≤ 5.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(N · degree²) operations on ranges per piece; no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, Nurbs};
    /// use pm_numerics::Range;
    ///
    /// // The hat of a quadratic over [0, 2]: values in [0, 1], slopes in [−1, 1], f″ = −1 within ±1.
    /// let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 2.0, 2.0, 2.0], false).expect("valid knots");
    /// let hat = Nurbs::function(Arc::new(knots), vec![0.0, 1.0, 0.0]).expect("three coefficients");
    /// let [value, slope, bend] = hat.derivative_ranges::<3>(0.0, 2.0).expect("not rational");
    /// // The hulls of the coefficients, rounded outward by a step or two.
    /// let near = |r: Range, lo: f64, hi: f64| r.lo() <= lo && lo - r.lo() < 1e-15 && hi <= r.hi() && r.hi() - hi < 1e-15;
    /// assert!(near(value, 0.0, 1.0) && near(slope, -1.0, 1.0) && near(bend, -1.0, -1.0));
    /// ```
    pub fn derivative_ranges<const N: usize>(&self, t0: f64, t1: f64) -> Option<[Range; N]> {
        assert!(
            (1..=5).contains(&N),
            "ranges up to the fourth derivative, asked for {}",
            N - 1
        );
        if self.is_rational() {
            return None;
        }
        let (mut ranges, reach) = self.coefficient_hulls::<N>(t0, t1);
        if matches!(reach, Reach::Unbounded) {
            ranges[0] = Range::ALL;
        }
        if N == 5 && !self.joint_axis().continuous_below(N - 1, t0, t1) {
            ranges[4] = Range::ALL;
        }
        Some(ranges)
    }

    /// The range of the derivative f′ over [t0, t1]: the hull of the coefficients of the hodographs of its pieces,
    /// derived whole and cut to the range on ranges rounded outward ([`derivative_coefficient_ranges`]); a ray has a
    /// constant derivative, which its piece of length 1 carries. A range within the parameter resolution is cut as any
    /// other: the hull of the derivative over it.
    ///
    /// # Parameters
    /// - `t0`: the start of the range of the parameter.
    /// - `t1`: its end, also ±∞.
    ///
    /// # Returns
    /// A range that holds f′(t) for every t in [t0, t1] of the pieces as extracted.
    ///
    /// # Preconditions
    /// t0 ≤ t1; a periodic range is finite.
    ///
    /// # Cost
    /// As [`Nurbs::pieces`], O(degree) per piece, no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, Nurbs};
    /// use pm_numerics::Range;
    ///
    /// // The hat of a quadratic over [0, 2] climbs with the slope 1 at 0 and falls with −1 at 2.
    /// let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 2.0, 2.0, 2.0], false).expect("valid knots");
    /// let hat = Nurbs::function(Arc::new(knots), vec![0.0, 1.0, 0.0]).expect("three coefficients");
    /// let slopes = hat.slope_range(0.0, 2.0);
    /// assert!(slopes.lo() <= -1.0 && slopes.lo() > -1.0 - 1e-15 && slopes.hi() >= 1.0 && slopes.hi() < 1.0 + 1e-15);
    /// ```
    pub fn slope_range(&self, t0: f64, t1: f64) -> Range {
        let ([_, slope], ..) = self.coefficient_hulls::<2>(t0, t1);
        slope
    }
}

impl NurbsCurve2 {
    /// The curve with its control points held in `bounds`: in them as a whole, because a curve lies in the hull of its
    /// control points, and the same where they lie in them. A fit that overshoots a side the surface does not continue
    /// by its accuracy moves by that much.
    ///
    /// # Preconditions
    /// `bounds` is not empty.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the held points leave the curve standing still: a curve that runs beside a side
    /// of the box for its whole length collapses onto it.
    ///
    /// # Cost
    /// O(n), one allocation.
    pub fn held_in(self, bounds: Box2) -> Result<NurbsCurve2, NurbsError> {
        let points = self.points.iter().map(|&p| bounds.held(p)).collect();
        Ok(Nurbs::wound(self.knots.clone(), points, self.weights.clone(), self.winding)?.bounded_like(&self.ends))
    }
}

impl NurbsCurve {
    /// Whether the curve comes back to where it starts: a periodic one that does not wind ([`Nurbs::period`]), or an open
    /// one whose first and last control point, its ends, are one point within the linear resolution. How it goes on
    /// across that point is not asked.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::Vec3;
    ///
    /// let drop = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::ZERO]).expect("a curve");
    /// assert!(drop.closes());
    /// assert!(!NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("a curve").closes());
    /// ```
    pub fn closes(&self) -> bool {
        if self.knots().is_periodic() {
            return self.period().is_some();
        }
        let points = self.points();
        points[0].coincides(points[points.len() - 1], LINEAR_RESOLUTION)
    }

    /// The hulls of the pieces over [t0, t1], united in their order; unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// O(degree) per knot interval of the range.
    fn hull_box(&self, t0: f64, t1: f64) -> Box3 {
        let mut b = Box3::empty();
        let reach = self.hull_points(t0, t1, |p| b = b.union(&Box3::from_points([p])));
        match reach {
            Reach::Bounded => b,
            Reach::Unbounded => {
                let inf = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
                Box3::new(inf * -1.0, inf)
            }
        }
    }

    /// The squared distance from the curve over `part` as a polynomial of its parameter ([`SquaredDistance`]), the
    /// fraction s of which is the parameter lo + (hi − lo) · s; none where `part` crosses a knot, over which it is no
    /// single polynomial.
    ///
    /// # Parameters
    /// - `part`: a part of the range of the curve, usually one of its spans ([`Nurbs::spans`]).
    ///
    /// # Preconditions
    /// `part` is finite and has a width.
    ///
    /// # Cost
    /// One extraction of a knot interval and its cut, then O(degree²); one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let line = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X * 4.0]).expect("regular");
    /// let onto = line.squared_distance_over(Range::new(0.0, 0.5)).expect("one piece");
    /// // The point (3, 1, 0) lies √2 from the end of the half and 1 from the line beyond it.
    /// assert_eq!(onto.nearer_than(Vec3::new(3.0, 1.0, 0.0), 1.4, None), None);
    /// assert!(onto.nearer_than(Vec3::new(3.0, 1.0, 0.0), 1.5, None).is_some());
    /// ```
    pub fn squared_distance_over(&self, part: Range) -> Option<SquaredDistance> {
        self.single_piece(part).map(|piece| SquaredDistance::of(&piece))
    }

    /// The derivatives at t as [`CurveDerivatives`].
    fn curve_derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = CurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }

    /// Enclosures per coordinate of C′ and C″ over [t0, t1] in the centred form ([`Range::centred_coordinates`]): the
    /// derivative at the middle of the range within the bound of the next order times the reach from it, met with the
    /// range symmetric about 0 from its own bound; the bounds from the hodographs of the pieces, by the rule of
    /// Leibniz on a rational one ([`CurveEval::derivative_bounds_to_fourth`]). The bound of C‴ is a Lipschitz constant
    /// of C″, which is continuous on every curve, so that both hold across the knots of the range too. They shrink
    /// with the range, linearly. For the derivatives of a rational curve, whose hodographs have no Bernstein form of
    /// its degree.
    ///
    /// # Returns
    /// The enclosures of C′ and of C″, in this order.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// The bounds of the derivatives up to the third over the range ([`Nurbs::hodograph_bounds`]) and two derivatives
    /// at its middle; no allocation.
    fn centred_derivatives(&self, t0: f64, t1: f64) -> [[Range; 3]; 2] {
        let [_, b1, b2, b3, _] = self.hodograph_bounds(t0, t1, length_of);
        let range = Range::new(t0, t1);
        let middle = range.middle();
        let reach = range.reach_from(middle);
        let d = self.derivatives_at(middle, 2);
        [
            Range::centred_coordinates(Some(d[1]), b1, b2, reach),
            Range::centred_coordinates(Some(d[2]), b2, b3, reach),
        ]
    }

    /// A range of the curvature over [t0, t1] from boxes of the first and the second derivative: signed about `normal`
    /// (see [`Curve::signed_curvature_range`]) as (C′ × C″) · n by interval arithmetic, or without a normal its
    /// magnitude |C′ × C″| between the nearest and the farthest point of the box of the cross product from the origin
    /// (see [`Curve::curvature_range`]); either over |C′|³ between the cubes of the nearest and the farthest point of
    /// the box of C′ from the origin. A curve that is not rational takes per piece in Bernstein form the hulls of its
    /// first and second hodograph cut to its part in the range ([`Segment::derivative_boxes_over`]); a rational one,
    /// whose hodographs have no Bernstein form of its degree, its box of C′ ([`CurveEval::derivative_box`]) and the
    /// centred enclosure of C″ ([`NurbsCurve::centred_derivatives`]) over the whole range, which shrink with the range
    /// as well. Empty where the box of C′ holds the origin. A range within the parameter resolution is the curvature
    /// at its middle.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; `normal` is a unit vector.
    ///
    /// # Cost
    /// Not rational: one pass over the pieces of the range ([`Nurbs::pieces`]), O(degree) per piece. Rational: the
    /// bounds of its derivatives up to the third over the range by the rule of Leibniz, two derivatives at its middle
    /// and its tangent cone.
    pub(crate) fn curvature_range_about(&self, t0: f64, t1: f64, normal: Option<Vec3>) -> Option<Range> {
        let farthest = |b: &Box3| {
            largest_exact(
                b.corners().into_iter().map(Vec3::length),
                0.0,
                "distances of the corners of a box, the largest of which bounds its points; a tie changes nothing",
            )
        };
        let curvature = |d1: Box3, d2: Box3| -> Option<Range> {
            let [x, y, z] = cross_of_ranges(ranges3(&d1), ranges3(&d2));
            let turn = match normal {
                Some(n) => x.scaled(n.x).plus(y.scaled(n.y)).plus(z.scaled(n.z)),
                None => {
                    let product = box3([x, y, z]);
                    Range::new(product.distance_to(Vec3::ZERO), farthest(&product))
                }
            };
            let nearest = d1.distance_to(Vec3::ZERO);
            if compare_exact(
                nearest,
                0.0,
                "a distance from a box, exactly 0 where the box holds the origin",
            ) == Ordering::Equal
            {
                return None;
            }
            let cube = |x: f64| x * x * x;
            Some(turn.times(Range::new(1.0 / cube(farthest(&d1)), 1.0 / cube(nearest))))
        };
        if same_parameter(t0, t1) {
            let d = self.derivatives_at((t0 + t1) / 2.0, 2);
            return curvature(Box3::from_point(d[1]), Box3::from_point(d[2]));
        }
        if self.is_rational() {
            let [_, second] = self.centred_derivatives(t0, t1);
            return curvature(self.derivative_box(t0, t1), box3(second));
        }
        let mut range: Option<Option<Range>> = None;
        self.whole_pieces(t0, t1, |s, part, _| {
            let [_, first, second] = s.derivative_boxes_over::<3>(part);
            let piece = curvature(first, second);
            range = Some(match (range, piece) {
                (None, piece) => piece,
                (Some(Some(r)), Some(p)) => Some(r.union(p)),
                (Some(_), _) => None,
            });
        });
        range.flatten()
    }
}

impl CurveEval for NurbsCurve {
    fn eval(&self, t: f64) -> Vec3 {
        Nurbs::eval(self, t)
    }

    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        self.curve_derivatives(t, order)
    }

    /// The period of the knots if periodic.
    fn period(&self) -> Option<f64> {
        Nurbs::period(self)
    }

    /// The period of the knots, also with a winding.
    fn repeat(&self) -> Option<f64> {
        self.knots().period()
    }

    /// The cones of the coefficients of the derivative of every piece, merged in their order: of a polynomial curve those
    /// of the whole piece derived and cut to its part in the range ([`Segment::derivative_cone_over`]), of a rational one
    /// those of the piece cut to its part.
    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        let mut cone: Option<NormalCone> = None;
        let mut merge = |piece: NormalCone| {
            cone = Some(match cone {
                Some(k) => k.merged(&piece),
                None => piece,
            });
        };
        if self.is_rational() {
            self.pieces(t0, t1, |s, _| {
                let (c, n) = s.derivative_coefficients();
                merge(cone_of(c[..n].iter().copied()));
            });
        } else {
            self.whole_pieces(t0, t1, |s, part, _| merge(s.derivative_cone_over(part)));
        }
        cone.unwrap_or_else(NormalCone::all)
    }

    /// The cone ([`cone_of`]) of the differences P_{i+1} − P_i of the control points whose basis functions reach into
    /// [t0, t1]: the hodograph of a polynomial B-spline of degree p has the control points p (P_{i+1} − P_i) /
    /// (k_{i+p+1} − k_{i+1}), each a positive multiple of a difference, and basis functions that are not negative, so
    /// C′ is a sum of the differences with non-negative weights. A difference at a knot of full multiplicity, whose
    /// function vanishes, only widens the cone; the rounding of a difference turns it by a few units of the last place,
    /// far below the growth of the cone by the angular resolution. No statement for a rational curve, whose hodograph
    /// has no such hull, for a periodic one, and over a range that reaches beyond the knots, where the extension
    /// carries on.
    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        let knots = self.knots();
        let (lo, hi) = knots.range();
        let inside = |t: f64| Range::new(lo, hi).holds(t) == Placement::Within;
        if self.is_rational() || knots.is_periodic() || !inside(t0) || !inside(t1) {
            return NormalCone::all();
        }
        // On the knot interval of span k the functions of the points k − p … k do not vanish.
        let points = self.points();
        let (first, last) = (knots.span(t0) - knots.degree(), knots.span(t1));
        cone_of((first..last).map(|i| points[i + 1] - points[i]))
    }

    /// From the hodographs of the pieces ([`Nurbs::hodograph_bounds`]), by the rule of Leibniz on a rational one.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let [_, b1, b2, b3, b4] = self.hodograph_bounds(t0, t1, length_of);
        Some([b1, b2, b3, b4])
    }

    /// The largest bound of the hodographs of its pieces ([`Nurbs::speed_bound`]).
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        Some(Nurbs::speed_bound(self, t0, t1, Vec3::length))
    }

    /// Not rational: the hulls of the hodographs of the whole pieces cut to their parts in the range
    /// ([`Segment::derivative_boxes_over`]), united in their order; a ray to infinity has a constant derivative, which
    /// its piece of length 1 carries. A part of no width or within the rounding of a knot is the derivative there, from
    /// the whole piece. Rational, a hodograph of a rational piece having no Bernstein form of its degree: the box from
    /// the tangent cone and the derivative bound ([`derivative_box_from`]), which holds the origin, met per coordinate
    /// with the centred enclosure of C′ ([`NurbsCurve::centred_derivatives`]) over a finite range, which shrinks with
    /// the range and leaves the origin where the curve does not stand still.
    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        if self.is_rational() {
            let cone = derivative_box_from(self.tangent_cone(t0, t1), self.derivative_bound(t0, t1));
            if !(t0.is_finite() && t1.is_finite()) {
                return cone;
            }
            let [first, _] = self.centred_derivatives(t0, t1);
            return box3(std::array::from_fn(|k| {
                let boxed = Range::new(cone.min.component(k), cone.max.component(k));
                boxed.meet_exact(first[k]).unwrap_or(boxed)
            }));
        }
        let mut b = Box3::empty();
        self.whole_pieces(t0, t1, |s, part, _| {
            let [_, piece] = s.derivative_boxes_over::<2>(part);
            b = b.union(&piece);
        });
        b
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        Nurbs::domain(self, t0, t1)
    }

    /// The hulls of the pieces, united in their order and grown by the linear resolution for the rounding of the
    /// extraction and the subdivision; unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// Kept per range ([`Boxes`]): a lookup for a range asked before; otherwise O(degree) per knot interval of
    /// the range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        self.boxes
            .space
            .get_or_build((total_order_key(t0), total_order_key(t1)), || {
                self.hull_box(t0, t1).expanded(LINEAR_RESOLUTION)
            })
    }

    /// The hulls of the pieces, united in their order and grown by the resolution of their largest coordinate;
    /// unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// O(degree) per knot interval of the range.
    fn tight_box(&self, t0: f64, t1: f64) -> Box3 {
        self.hull_box(t0, t1).grown_by_rounding()
    }

    /// The spans of the range ([`Nurbs::spans`]) and the box of each, as the default gives them, kept per range
    /// ([`Boxes`]).
    ///
    /// # Cost
    /// For a range asked before a lookup and a copy; otherwise the spans and a box each.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box3>) {
        let kept = self
            .boxes
            .space_spans
            .get_or_build((total_order_key(t0), total_order_key(t1)), || {
                let spans = Nurbs::spans(self, t0, t1);
                let boxes = spans
                    .windows(2)
                    .map(|w| CurveEval::bounding_box(self, w[0], w[1]))
                    .collect();
                Arc::new(SpanList { bounds: spans, boxes })
            });
        (kept.bounds.clone(), kept.boxes.clone())
    }

    /// The hulls of the pieces along d, grown like the bounding box by the linear resolution times |d|; unbounded
    /// where a ray reaches to infinity.
    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let reach = self.hull_points(t0, t1, |p| {
            let x = p.dot(d);
            lo = smaller_exact(
                lo,
                x,
                "extents of the hulls, the outermost of which bound them; a tie changes nothing",
            );
            hi = larger_exact(
                hi,
                x,
                "extents of the hulls, the outermost of which bound them; a tie changes nothing",
            );
        });
        match reach {
            Reach::Bounded => {
                let grow = LINEAR_RESOLUTION * d.length();
                (lo - grow, hi + grow)
            }
            Reach::Unbounded => (f64::NEG_INFINITY, f64::INFINITY),
        }
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        Nurbs::spans(self, t0, t1)
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        Nurbs::span_at(self, t)
    }

    /// The quadrature per span.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.quadrature_length(t0, t1)
    }

    /// The spans, cut where the curve turns round ([`Nurbs::cut_where_it_turns`]).
    fn speed_spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        self.cut_where_it_turns(Nurbs::spans(self, t0, t1), |_, _| |p| p)
    }

    /// Free.
    fn parameter_is_length(&self) -> bool {
        false
    }

    /// Every control point moved, knots and weights unchanged: rational B-splines are invariant under affine maps.
    fn similar(&self, t: &Transform) -> Option<Curve> {
        Some(Curve::Nurbs(Arc::new(
            self.moved(|p| t.apply_point(p), |v| t.apply_vector(v)),
        )))
    }

    fn held_range(&self) -> Option<Range> {
        Some(Nurbs::held_range(self))
    }

    /// The held range holding `t`: it is exact.
    fn evaluated_at(&self, t: f64) -> bool {
        Nurbs::held_range(self).holds(t) == Placement::Within
    }
}

impl PCurveEval for NurbsCurve2 {
    fn eval(&self, t: f64) -> Vec2 {
        Nurbs::eval(self, t)
    }

    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = PCurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }

    /// The period of the knots if periodic and not wound.
    fn period(&self) -> Option<f64> {
        Nurbs::period(self)
    }

    /// The period of the knots, also with a winding.
    fn repeat(&self) -> Option<f64> {
        self.knots().period()
    }

    /// The winding of a periodic curve, zero if it is closed.
    fn repeat_shift(&self) -> Option<Vec2> {
        self.knots().period().map(|_| Nurbs::winding(self))
    }

    /// From the hodographs of the pieces per coordinate, both in one pass ([`Nurbs::hodograph_bounds_each`]), by the
    /// rule of Leibniz on a rational one.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[Vec2; 4]> {
        let coordinates = |vectors: &[[Range; 2]]| {
            vectors.iter().fold([UpperBound::ZERO; 2], |[u, v], [x, y]| {
                [
                    u.larger(UpperBound::new(x.largest_magnitude())),
                    v.larger(UpperBound::new(y.largest_magnitude())),
                ]
            })
        };
        let [[_, u1, u2, u3, u4], [_, v1, v2, v3, v4]] = self.hodograph_bounds_each(t0, t1, coordinates);
        Some([
            Vec2::new(u1.value(), v1.value()),
            Vec2::new(u2.value(), v2.value()),
            Vec2::new(u3.value(), v3.value()),
            Vec2::new(u4.value(), v4.value()),
        ])
    }

    /// The largest bounds of the hodographs of its pieces per coordinate ([`Nurbs::speed_bound`]), one pass over
    /// the pieces each.
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<Vec2> {
        Some(Vec2::new(
            Nurbs::speed_bound(self, t0, t1, |p: Vec2| p.x.abs()),
            Nurbs::speed_bound(self, t0, t1, |p: Vec2| p.y.abs()),
        ))
    }

    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        Nurbs::domain(self, t0, t1)
    }

    /// The hulls of the pieces moved by their windings ([`PCurveEval::reached_box`]), grown by the parameter
    /// resolution at the largest coordinate; unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// Kept per range ([`Boxes`]): a lookup for a range asked before; otherwise O(degree) per knot interval of
    /// the range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        self.boxes
            .plane
            .get_or_build((total_order_key(t0), total_order_key(t1)), || {
                let b = self.reached_box(t0, t1);
                if !b.is_finite() {
                    return b;
                }
                let size = largest_exact(
                    [b.min.y.abs(), b.max.x.abs(), b.max.y.abs()],
                    b.min.x.abs(),
                    "coordinates of one box, the largest of which scales it; a tie changes nothing",
                );
                b.expanded(parameter_resolution_at(size))
            })
    }

    /// The hulls of the pieces moved by their windings, united, without the growth of
    /// [`PCurveEval::bounding_box`]; unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// O(degree) per knot interval of the range.
    fn reached_box(&self, t0: f64, t1: f64) -> Box2 {
        let mut b = Box2::empty();
        match self.hull_points(t0, t1, |p| b = b.union(&Box2::from_points([p]))) {
            Reach::Bounded => b,
            Reach::Unbounded => Box2::unbounded(),
        }
    }

    /// The spans of the range ([`Nurbs::spans`]) and the box of each, as the default gives them, kept per range
    /// ([`Boxes`]).
    ///
    /// # Cost
    /// For a range asked before a lookup and a copy; otherwise the spans and a box each.
    fn span_boxes(&self, t0: f64, t1: f64) -> (Vec<f64>, Vec<Box2>) {
        let kept = self
            .boxes
            .plane_spans
            .get_or_build((total_order_key(t0), total_order_key(t1)), || {
                let spans = Nurbs::spans(self, t0, t1);
                let boxes = spans
                    .windows(2)
                    .map(|w| PCurveEval::bounding_box(self, w[0], w[1]))
                    .collect();
                Arc::new(SpanList { bounds: spans, boxes })
            });
        (kept.bounds.clone(), kept.boxes.clone())
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        Nurbs::spans(self, t0, t1)
    }

    fn span_at(&self, t: f64) -> (f64, f64) {
        Nurbs::span_at(self, t)
    }

    /// `d` added to every control point.
    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Nurbs2(Arc::new(self.moved(|p| p + d, |v| v)))
    }

    fn held_range(&self) -> Range {
        Nurbs::held_range(self)
    }
}

/// How far the arc length of a point of an arc of an image may be off, in mm: a tenth of [`FIT_ACCURACY`], so that the
/// position of the point stays within the accuracy of the fit it is measured by.
const ARC_LENGTH_ACCURACY: f64 = FIT_ACCURACY / TENTH;

impl Nurbs<Vec3> {
    /// The image of the curve over [a, b] under an affine map that need not be invertible, as a regular curve of its
    /// own: its parameter is the arc length of the image from `a`, so that a stretch where the image stands still (a
    /// fold at an end of [a, b], where the derivative of the curve vanishes) has no say. A cubic B-spline fitted to the
    /// image within [`FIT_ACCURACY`], with the parameter 0 at the image of `a` and the length of the arc at the image
    /// of `b`.
    ///
    /// # Parameters
    /// - `a`, `b`: the ends of the part of the curve, a < b, inside its range of knots or its extension.
    /// - `point`: the map of a point.
    /// - `vector`: its linear part, the map of a vector.
    ///
    /// # Returns
    /// The fitted curve.
    ///
    /// # Preconditions
    /// `point` is `vector` plus a constant; a < b, both finite; the image of [a, b] has no fold inside (see
    /// [`Nurbs::image_folds`]): its arc length is monotone in the parameter, so that the arc length determines the
    /// parameter.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] for an image no longer than the parameter resolution, or if a quadrature or a fit
    /// does not converge ([`Nurbs::fit`]).
    ///
    /// # Cost
    /// The arc length per span of [a, b] by quadrature, and per place the fit asks for (about 2 ·
    /// [`FIT_SAMPLES_PER_SPAN`] per span and round) a root of the arc length within one span.
    pub fn image_arc(
        &self,
        a: f64,
        b: f64,
        point: impl Fn(Vec3) -> Vec3,
        vector: impl Fn(Vec3) -> Vec3,
    ) -> Result<NurbsCurve, SolveError> {
        let image = self.moved(point, vector);
        let spans = CurveEval::spans(&image, a, b);
        let lengths = spans
            .windows(2)
            .map(|w| CurveEval::length(&image, w[0], w[1]))
            .collect::<Result<Vec<f64>, _>>()?;
        let mut at = vec![0.0];
        for length in &lengths {
            at.push(at[at.len() - 1] + length);
        }
        let length = at[at.len() - 1];
        let mut breaks: Vec<f64> = vec![0.0];
        for &s in &at[1..] {
            if !same_parameter(breaks[breaks.len() - 1], s) {
                breaks.push(s);
            }
        }
        if breaks.len() < 2 {
            return Err(SolveError::NotConverged);
        }
        let exact = |s: f64| -> Result<Vec3, SolveError> {
            let s = smaller_exact(
                larger_exact(s, 0.0, "an arc length and its start, below which only rounding puts it"),
                length,
                "an arc length and the length of the arc, above which only rounding puts it",
            );
            let span = at
                .partition_point(|&x| {
                    compare_exact(x, s, "arc lengths of the ends of the spans against one place, in order")
                        == Ordering::Less
                })
                .clamp(1, spans.len() - 1)
                - 1;
            let (lo, hi) = (spans[span], spans[span + 1]);
            let along = s - at[span];
            // Within the accuracy of an end of the span the place is that end; between them the length from the start
            // of the span has a root, which its sign change at the ends brackets.
            let t = match (
                compare_with_tolerance(along, 0.0, ARC_LENGTH_ACCURACY),
                compare_with_tolerance(along, lengths[span], ARC_LENGTH_ACCURACY),
            ) {
                (Comparison::Less | Comparison::Within, _) => lo,
                (Comparison::Greater, Comparison::Greater | Comparison::Within) => hi,
                (Comparison::Greater, Comparison::Less) => Roots::find_in(
                    |t| {
                        let ahead = CurveEval::length(&image, lo, t).unwrap_or(f64::NAN);
                        (ahead - along, CurveEval::derivative(&image, t).length())
                    },
                    lo,
                    hi,
                    ARC_LENGTH_ACCURACY,
                )?,
            };
            Ok(image.eval(t))
        };
        let (curve, _) = Nurbs::fit(breaks, exact, |_, fitted: Vec3, exact: Vec3| fitted.dist(exact))?;
        Ok(curve)
    }
}

/// The length of the derivatives of a curve from its value up to the fifth, the highest order a curve gives in closed
/// form ([`Curve::fifth_derivative`]): two above [`NEXT_DERIVATIVE_ORDER`]. Follows from it.
pub(crate) const HIGHER_JET: usize = NEXT_DERIVATIVE_ORDER + 2;

/// The derivatives C⁽ᵏ⁾ for k = 0 … n − 1 of a rational curve C = A / w at one parameter, from the derivatives of its
/// homogeneous numerator A and of its weight w there, by the rule of Leibniz on A = w · C: C⁽ᵏ⁾ = (A⁽ᵏ⁾ − Σᵢ₌₁ᵏ
/// C(k, i) · w⁽ⁱ⁾ · C⁽ᵏ⁻ⁱ⁾) / w (Piegl–Tiller A4.2), summed in a fixed order. Exact up to the rounding of the sums;
/// with w = 1 and its derivatives 0 the derivatives of A.
///
/// # Parameters
/// - `numerator`: A⁽ᵏ⁾ for k = 0 … n − 1.
/// - `weight`: w⁽ᵏ⁾ for k = 0 … n − 1.
/// - `out`: receives C⁽ᵏ⁾ for k = 0 … n − 1.
///
/// # Preconditions
/// The three slices have the same length n; the weight w = `weight[0]` is positive.
///
/// # Cost
/// O(n²) operations, no allocation.
fn quotient_derivatives<P: VectorSpace>(numerator: &[P], weight: &[f64], out: &mut [P]) {
    assert!(
        numerator.len() == weight.len() && weight.len() == out.len(),
        "the derivatives of a numerator, of its weight and of their quotient up to one order, got {}, {} and {}",
        numerator.len(),
        weight.len(),
        out.len()
    );
    for k in 0..out.len() {
        let mut v = numerator[k];
        for i in 1..=k {
            v = v - out[k - i] * (binomial(k, i) * weight[i]);
        }
        out[k] = v * (1.0 / weight[0]);
    }
}

impl<P> fmt::Display for Nurbs<P> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "nurbs degree {} with {} points{}{}",
            self.knots.degree(),
            self.points.len(),
            if self.knots.is_periodic() { ", periodic" } else { "" },
            if self.weights.is_empty() { "" } else { ", rational" }
        )
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, TAU};

    use pm_numerics::{SplitMix64, cos, sin, sin_cos};

    use super::*;
    use crate::pieces::{Pieces, SplineEnds};

    #[test]
    fn a_curve_closes_where_its_ends_are_one_point_or_its_knots_repeat() {
        let square = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y];
        let knots = KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots");
        let ring = NurbsCurve::new(knots.into(), square.to_vec(), Vec::new()).expect("a curve");
        assert!(ring.closes());
        let drop = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::ZERO]).expect("a curve");
        assert!(drop.closes());
        assert!(!NurbsCurve::bezier(square.to_vec()).expect("a curve").closes());
    }

    #[test]
    fn a_curve_stands_still_where_one_of_its_spans_does() {
        // A cubic of two spans: the first straight on, the second out and back with its sides a tenth apart.
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("ascending");
        let points = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (40.0, 0.0), (10.0, 0.1)];
        let points = points.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        let folded = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a direction everywhere");
        assert!(folded.stands_still_within(1.0));
        assert!(!folded.stands_still_within(1e-3));
    }

    #[test]
    #[should_panic(expected = "a curve with weights")]
    fn a_curve_with_weights_is_not_asked_where_it_stands_still() {
        let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)];
        let conic = NurbsCurve::conic(corners[0], corners[1], corners[2], 0.5).expect("a triangle");
        let _ = conic.stands_still_within(1e-6);
    }

    #[test]
    fn joined_pieces_are_the_curve_of_their_pieces_and_quintics_joined_c2_are_those_of_the_closed_form() {
        // Three pieces of one septic polynomial, cut at 1 and 2.5: joined C6, any multiplicity up to the degree less 2
        // gives the same curve.
        let whole = Segment::hermite(
            0.0,
            4.0,
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 0.5),
                Vec2::new(0.0, 1.0),
                Vec2::new(0.5, 0.0),
            ],
            &[
                Vec2::new(4.0, 1.0),
                Vec2::new(1.0, -0.5),
                Vec2::new(-1.0, 0.0),
                Vec2::new(0.0, 2.0),
            ],
        );
        let cut = [
            whole.subdivided(0.0, 1.0),
            whole.subdivided(1.0, 2.5),
            whole.subdivided(2.5, 4.0),
        ];
        for multiplicity in [1, 4, 5] {
            let curve = NurbsCurve2::from_joined_pieces(&cut, multiplicity).expect("regular");
            assert_eq!(curve.knots.degree(), 7);
            for t in [0.0, 0.7, 1.0, 2.0, 3.3, 4.0] {
                assert!(
                    (curve.eval(t) - whole.value(t)).length() < 1e-12,
                    "multiplicity {multiplicity} at {t}"
                );
            }
        }
        // Two quintic pieces joined C2 (by the Hermite interpolation of shared jets at the break): the closed form of
        // the quintics gives the same control points.
        let jets = [
            [Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)],
            [Vec2::new(2.0, 1.0), Vec2::new(0.5, 1.0), Vec2::new(-1.0, 0.0)],
            [Vec2::new(3.0, 3.0), Vec2::new(0.0, 1.0), Vec2::new(0.5, 0.5)],
        ];
        let breaks = [0.0, 1.5, 4.0];
        let quintics: Vec<Segment<Vec2>> = (0..2)
            .map(|i| Segment::hermite(breaks[i], breaks[i + 1], &jets[i], &jets[i + 1]))
            .collect();
        let general = NurbsCurve2::from_joined_pieces(&quintics, 3).expect("regular");
        let points: Vec<Coefficients<Vec2>> = (0..2)
            .map(|i| hermite_points(breaks[i + 1] - breaks[i], jets[i], jets[i + 1]))
            .collect();
        let closed = NurbsCurve2::from_c2_quintics(&breaks, &points, None).expect("regular");
        assert_eq!(general.knots, closed.knots);
        for (a, b) in general.points.iter().zip(&closed.points) {
            assert!((*a - *b).length() < 1e-13);
        }
    }

    #[test]
    fn a_bezier_curve_is_the_single_span_of_its_points() {
        let points = vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0), Vec2::new(3.0, 0.0)];
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let general = NurbsCurve2::new(knots, points.clone(), Vec::new()).expect("regular");
        let bezier = NurbsCurve2::bezier(points).expect("regular");
        for t in [0.0, 0.3, 0.5, 1.0] {
            assert!((bezier.eval(t) - general.eval(t)).length() < 1e-15);
        }
        assert_eq!(bezier.knots.degree(), 2);
        let line = NurbsCurve2::bezier(vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)]).expect("regular");
        assert!((line.eval(0.25) - Vec2::new(0.25, 0.0)).length() < 1e-15);
        // A control point beyond the end on the line through the ends turns the curve back: not regular.
        assert!(NurbsCurve2::bezier(vec![Vec2::new(0.0, 0.0), Vec2::new(3.0, 0.0), Vec2::new(1.0, 0.0)]).is_err());
    }

    #[test]
    fn a_curve_whose_last_two_control_points_coincide_is_singular_however_the_cut_into_spans_rounds() {
        // The span at the end is cut out by inserting knots, which parts the two points by their rounding.
        let mut random = SplitMix64::new(1);
        for case in 0..500 {
            let inner = [0.2, 0.4, 0.6, 0.8].map(|t| t + random.between(-0.08, 0.08));
            let knots = KnotVector::clamped(3, &[&[0.0], &inner[..], &[1.0]].concat()).expect("valid knots");
            let knots = Arc::new(knots);
            let mut points: Vec<Vec3> = (0..8)
                .map(|i| {
                    let [x, y, z] = [0; 3].map(|_| random.between(-10.0, 10.0));
                    Vec3::new(20.0 * i as f64 + x, y, z)
                })
                .collect();
            assert!(NurbsCurve::new(Arc::clone(&knots), points.clone(), Vec::new()).is_ok());
            points[6] = points[7];
            let singular = NurbsCurve::new(Arc::clone(&knots), points, Vec::new());
            assert!(matches!(singular, Err(NurbsError::Singular(_))), "case {case}");
        }
    }

    #[test]
    fn a_conic_is_tangent_to_its_legs_and_passes_its_shoulder() {
        let [s, a, e] = [(1.0, 2.0), (4.0, 9.0), (12.0, 3.0)].map(|(x, y)| Vec2::new(x, y));
        for weight in [0.02, 0.5, 1.0, 3.0, 49.0] {
            let conic = NurbsCurve2::conic(s, a, e, weight).expect("regular");
            assert_eq!((conic.eval(0.0), conic.eval(1.0)), (s, e));
            let (at_start, at_end) = (conic.derivatives_at(0.0, 1)[1], conic.derivatives_at(1.0, 1)[1]);
            assert!((at_start - (a - s) * (2.0 * weight)).length() < 1e-9 * (1.0 + weight));
            assert!((at_end - (e - a) * (2.0 * weight)).length() < 1e-9 * (1.0 + weight));
            let middle = (s + e) * 0.5;
            let shoulder = middle + (a - middle) * crate::ConicArc::rho_of(weight);
            assert!((conic.eval(0.5) - shoulder).length() < 1e-12);
        }
        assert_eq!(NurbsCurve2::conic(s, a, e, 0.0), Err(NurbsError::Weight(1)));
    }

    #[test]
    fn a_curve_held_in_a_box_lies_in_it_and_keeps_what_lies_in_it() {
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0 + 1e-8), Vec2::new(2.0, 0.0)];
        let curve = NurbsCurve2::new(knots, points, Vec::new()).expect("regular");
        let held = curve
            .clone()
            .held_in(Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0)))
            .expect("still regular");
        assert_eq!(held.points()[1], Vec2::new(1.0, 1.0));
        assert_eq!(held.points()[0], curve.points()[0]);
        assert_eq!(held.eval(0.5).x, curve.eval(0.5).x);
    }

    #[test]
    fn a_curve_embedded_by_a_map_that_keeps_lengths_is_the_checked_curve_of_the_mapped_points() {
        // The special case without a check against the general one, which checks the mapped points again: the same
        // points, also on the extensions beyond the knots and over the winding of a wound curve.
        let frame =
            crate::Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.3, -0.4, 1.0), Vec3::X).expect("not parallel");
        let point = |p: Vec2| frame.global(Vec3::new(p.x, p.y, 0.0));
        let vector = |v: Vec2| frame.in_plane(v);
        let open = NurbsCurve2::new(
            knots(),
            [
                (0.0, 0.0),
                (1.0, 2.0),
                (3.0, 2.5),
                (4.0, 0.0),
                (6.0, -1.0),
                (7.0, 1.0),
                (8.0, 0.0),
            ]
            .map(|(x, y)| Vec2::new(x, y))
            .to_vec(),
            vec![1.0, 0.8, 1.2, 1.0, 0.9, 1.1, 1.0],
        )
        .expect("a regular curve");
        let periodic = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("valid knots"));
        let wound = NurbsCurve2::wound(
            periodic,
            [(0.0, 0.0), (1.0, 0.5), (2.0, -0.5), (3.0, 0.3), (4.0, 0.0)]
                .map(|(x, y)| Vec2::new(x, y))
                .to_vec(),
            Vec::new(),
            Vec2::new(5.0, 0.0),
        )
        .expect("a regular wound curve");
        for (curve, t0, t1) in [(&open, -2.0, 6.0), (&wound, -3.0, 12.0)] {
            let embedded = curve.embedded(point, vector);
            let checked = NurbsCurve::wound(
                Arc::clone(curve.knots()),
                curve.points().iter().map(|&p| point(p)).collect(),
                curve.weights().to_vec(),
                vector(curve.winding()),
            )
            .expect("the image of a regular curve is regular");
            for i in 0..=64 {
                let t = t0 + (t1 - t0) * i as f64 / 64.0;
                assert!(embedded.eval(t).dist(checked.eval(t)) < 1e-12, "at {t}");
                assert!(embedded.eval(t).dist(point(curve.eval(t))) < 1e-12, "at {t}");
            }
        }
    }

    use crate::test_support::{
        check_curve_bounds, check_curve_derivative_bound, check_curve_derivative_box, check_curve_derivatives,
        check_curve_transform, check_pcurve_derivative_bound, motion,
    };

    /// A cubic with the inner knots 1, 2.5 and 3 over [0, 4].
    fn knots() -> Arc<KnotVector> {
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 4.0, 4.0, 4.0, 4.0];
        Arc::new(KnotVector::new(3, k, false).expect("valid knots"))
    }

    fn curve() -> NurbsCurve {
        let points = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (3.0, 2.5, -1.0),
            (4.0, 0.0, 0.0),
            (6.0, -1.0, 2.0),
            (7.0, 1.0, 1.0),
            (8.0, 0.0, 0.0),
        ]
        .map(|(x, y, z)| Vec3::new(x, y, z));
        NurbsCurve::new(knots(), points.to_vec(), Vec::new()).expect("a regular curve")
    }

    /// A quarter of the unit circle about z as a rational quadratic with one span.
    fn quarter() -> NurbsCurve {
        let k = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        NurbsCurve::new(k, points, vec![1.0, FRAC_1_SQRT_2, 1.0]).expect("a regular arc")
    }

    /// A closed periodic cubic through the corners of a square-ish loop.
    fn closed() -> NurbsCurve {
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("valid knots"));
        let points =
            [(0.0, 0.0), (2.0, -1.0), (4.0, 0.0), (5.0, 2.0), (2.0, 4.0)].map(|(x, y)| Vec3::new(x, y, 0.5 * x));
        NurbsCurve::new(k, points.to_vec(), Vec::new()).expect("a regular loop")
    }

    #[test]
    fn the_box_over_a_range_asked_again_is_the_one_of_the_first_ask_and_of_a_fresh_curve() {
        let c = curve();
        let fresh = |t0: f64, t1: f64| NurbsCurve::clone(&c).moved(|p| p, |v| v).bounding_box(t0, t1);
        for (t0, t1) in [(0.0, 4.0), (0.3, 3.7), (1.0, 2.5), (2.2, 2.2)] {
            let first = c.bounding_box(t0, t1);
            assert_eq!(first, fresh(t0, t1), "[{t0}, {t1}]");
            assert_eq!(c.bounding_box(t0, t1), first, "[{t0}, {t1}] asked again");
        }
        // The ranges are told apart exactly, and a clone shares what is kept and answers the same.
        assert_ne!(c.bounding_box(0.0, 4.0), c.bounding_box(0.0, 1.0));
        assert_eq!(c.clone().bounding_box(0.3, 3.7), c.bounding_box(0.3, 3.7));
        // A curve made from it keeps nothing of it: the box of the curve moved by 10 along x is moved by 10.
        let moved = c.moved(|p| p + Vec3::new(10.0, 0.0, 0.0), |v| v);
        let (b, m) = (c.bounding_box(0.0, 4.0), moved.bounding_box(0.0, 4.0));
        assert!(
            (m.min.x - b.min.x - 10.0).abs() < 1e-12 && (m.max.x - b.max.x - 10.0).abs() < 1e-12,
            "{b:?} {m:?}"
        );
        // The spans of a range and the box of each, kept as well: the box of a span is the box over it.
        let (spans, boxes) = c.span_boxes(0.3, 3.7);
        assert_eq!((spans.len(), boxes.len()), (boxes.len() + 1, spans.len() - 1));
        for (w, b) in spans.windows(2).zip(&boxes) {
            assert_eq!(*b, c.bounding_box(w[0], w[1]));
        }
        assert_eq!(c.span_boxes(0.3, 3.7), (spans, boxes));
        // The ends are part of what a box depends on: the curve bounded after it was asked is not served the box of its
        // continuation beyond the knots.
        let continued = c.bounding_box(3.0, 5.0);
        let bounded = c.clone().bounded([DomainLimit::EndOfData; 2]);
        assert_eq!(
            bounded.bounding_box(3.0, 4.0),
            curve().bounded([DomainLimit::EndOfData; 2]).bounding_box(3.0, 4.0)
        );
        assert_ne!(continued, bounded.bounding_box(3.0, 4.0));
        // The curve in a plane keeps its boxes as well.
        let flat =
            NurbsCurve2::bezier(vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0), Vec2::new(3.0, 0.0)]).expect("ok");
        let (once, again) = (flat.bounding_box(0.0, 0.5), flat.bounding_box(0.0, 0.5));
        assert_eq!(once, again);
        let (spans, boxes) = PCurveEval::span_boxes(&flat, 0.0, 1.0);
        assert_eq!(boxes, [PCurveEval::bounding_box(&flat, spans[0], spans[1])]);
        assert_eq!(PCurveEval::span_boxes(&flat, 0.0, 1.0), (spans, boxes));
        assert_ne!(flat.bounding_box(0.0, 1.0), once);
    }

    #[test]
    fn a_curve_a_tenth_of_a_micrometre_long_far_from_the_origin_has_its_length() {
        // A cubic with evenly spaced collinear control points is the segment with the parameter along it, here 10⁻⁴
        // long about (480, −310, 205), over one span of 10⁻⁴: its derivative comes from differences of control
        // points hundreds of millimetres from the origin and scatters by about 10⁻¹⁰ of its size between
        // evaluations, below the target of the parameter resolution times the chord.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1e-4, 1e-4, 1e-4, 1e-4], false).expect("valid"));
        let start = Vec3::new(480.123, -310.456, 205.789);
        let d = Vec3::new(0.6, -0.48, 0.64);
        let points: Vec<Vec3> = (0..4).map(|i| start + d * (1e-4 * f64::from(i) / 3.0)).collect();
        let c = NurbsCurve::new(k, points, Vec::new()).expect("a regular segment");
        let length = CurveEval::length(&c, 0.0, 1e-4).expect("the length converges");
        assert!((length - 1e-4 * d.length()).abs() < 1e-12, "{length}");
    }

    /// The length of the Bézier curve of degree 2 with these control points in closed form: its derivative runs along a
    /// straight line, which passes the origin at the distance `past`.
    fn length_of_parabola([a, b, c]: [Vec3; 3]) -> f64 {
        let (from, change) = ((b - a) * 2.0, (c - b) * 2.0 - (b - a) * 2.0);
        let along = change.normalized().expect("a parabola");
        let past = (from - along * from.dot(along)).length();
        pm_numerics::hypotenuse_integral(from.dot(along), change.length(), past, 0.0, 1.0)
    }

    #[test]
    fn a_closed_curve_of_one_span_has_its_length_and_its_centroid() {
        // A drop: a cubic that ends where it begins, at a corner, symmetric about the x axis.
        let corner = Vec3::X * 10.0;
        let points = vec![corner, Vec3::new(20.0, -8.0, 0.0), Vec3::new(20.0, 8.0, 0.0), corner];
        let drop = NurbsCurve::bezier(points).expect("regular");
        let (length, moment) = drop.length_moment(0.0, 1.0).expect("converges");
        assert!((drop.length(0.0, 1.0).expect("converges") - length).abs() < 1e-10);
        // The same curve in two spans, neither of which closes.
        let halves = [(0.0, 0.5), (0.5, 1.0)].map(|(a, b)| drop.length_moment(a, b).expect("converges"));
        assert!((length - halves[0].0 - halves[1].0).abs() < 1e-10, "{length}");
        assert!((moment - halves[0].1 - halves[1].1).length() < 1e-9, "{moment:?}");
        assert!((halves[0].0 - halves[1].0).abs() < 1e-10);
        // Longer than twice the way to its farthest point, at x = 17.5, and shorter than its control polygon.
        let polygon = 2.0 * sqrt(10.0 * 10.0 + 8.0 * 8.0) + 16.0;
        assert!(length > 15.0 && length < polygon, "{length}");
        assert!(moment.y.abs() < 1e-9 && moment.x > corner.x * length);
    }

    #[test]
    fn a_curve_that_turns_round_on_a_short_way_has_its_length_and_its_centroid() {
        // Out to nearly (100, 0, 0) and back, the turn at the parameter 100 / (200 − x): beside the middle of the span,
        // by less than the distance of the outermost node of a rule from the end of a half, and elsewhere.
        for x in [0.1, 1.0, 2.2, 5.0, 30.0, -0.1, -2.2] {
            for width in [1e-3, 1e-2, 1.0] {
                let points = [Vec3::ZERO, Vec3::new(100.0, width, 0.5 * width), Vec3::new(x, 0.0, 0.0)];
                let c = NurbsCurve::bezier(points.to_vec()).expect("a regular curve");
                let exact = length_of_parabola(points);
                let length = CurveEval::length(&c, 0.0, 1.0).expect("converges");
                assert!(
                    (length - exact).abs() < 1e-9,
                    "x = {x}, {width} wide: {length}, not {exact}"
                );
                // The moment as the sum of those of parts that end at the turn.
                let turn = 100.0 / (200.0 - x);
                let (whole, moment) = c.length_moment(0.0, 1.0).expect("converges");
                let parts = [(0.0, turn), (turn, 1.0)].map(|(a, b)| c.length_moment(a, b).expect("converges").1);
                assert!((whole - exact).abs() < 1e-9);
                assert!(moment.dist(parts[0] + parts[1]) < 1e-7, "x = {x}, {width} wide");
            }
        }
    }

    #[test]
    fn a_curve_that_turns_round_twice_within_a_span_has_its_length() {
        // Along x by control values that go 5 out, `back` back and 40 out again, and evenly aside: the curve turns
        // where x′ = 0, for the smallest way back twice within the gap between two nodes of a rule.
        for back in [14.3, 15.0, 20.0, 40.0] {
            let xs = [0.0, 5.0, 5.0 - back, 45.0 - back];
            let points = (0..4).map(|i| Vec3::new(xs[i], 0.01 * i as f64, 0.0)).collect();
            let c = NurbsCurve::bezier(points).expect("a regular curve");
            // x′ / 3 has the Bernstein coefficients a, b and e: (a − 2b + e) t² + 2 (b − a) t + a.
            let [a, b, e] = [5.0, -back, 40.0];
            let (q, p) = (a - 2.0 * b + e, b - a);
            let root = sqrt(p * p - q * a);
            // Between the turns nothing lies hidden from a quadrature: the sum of the three parts.
            let bounds = [0.0, (-p - root) / q, (-p + root) / q, 1.0];
            let parts = bounds
                .windows(2)
                .map(|w| CurveEval::length(&c, w[0], w[1]).expect("converges"));
            let (length, sum) = (CurveEval::length(&c, 0.0, 1.0).expect("converges"), parts.sum::<f64>());
            assert!((length - sum).abs() < 1e-9, "{back} back: {length}, not {sum}");
        }
    }

    #[test]
    fn the_parts_of_a_length_are_the_spans_but_where_the_curve_turns_round() {
        let c = curve();
        assert_eq!(c.speed_spans(0.3, 3.6), Nurbs::spans(&c, 0.3, 3.6));
        let quarter = quarter();
        assert_eq!(quarter.speed_spans(0.0, 1.0), [0.0, 1.0]);
        // Turned round at 100 / 170: the parts beside it halve towards it, each going one way.
        let points = vec![Vec3::ZERO, Vec3::new(100.0, 1e-3, 0.0), Vec3::new(30.0, 0.0, 0.0)];
        let turned = NurbsCurve::bezier(points).expect("a regular curve");
        let parts = turned.speed_spans(0.0, 1.0);
        assert!(parts.is_sorted() && (10..60).contains(&parts.len()), "{parts:?}");
        assert_eq!((parts[0], parts[parts.len() - 1]), (0.0, 1.0));
        for w in parts.windows(2) {
            let tangents = [w[0], w[1]].map(|t| turned.derivative(t).normalized().expect("regular"));
            assert!(tangents[0].dot(tangents[1]) >= -0.5 - 1e-9, "[{}, {}]", w[0], w[1]);
        }
    }

    #[test]
    fn the_ends_are_the_end_points_and_the_derivatives_match_differences() {
        let c = curve();
        assert_eq!(Nurbs::eval(&c, 0.0), Vec3::ZERO);
        assert_eq!(Nurbs::eval(&c, 4.0), Vec3::new(8.0, 0.0, 0.0));
        for t in [0.3, 1.2, 1.7, 2.7, 2.9, 3.6] {
            check_curve_derivatives(&c, t);
        }
    }

    #[test]
    fn a_rational_quadratic_is_a_circle() {
        // The rational case against the circle: the same points and derivatives.
        let q = quarter();
        for i in 1..10 {
            let t = i as f64 / 10.0;
            let d = q.curve_derivatives(t, 3);
            assert!((d.at(0).length() - 1.0).abs() < 1e-14, "on the circle at {t}");
            assert!(d.at(0).dot(d.at(1)).abs() < 1e-13, "tangent at {t}");
            check_curve_derivatives(&q, t);
        }
        let mid = Nurbs::eval(&q, 0.5);
        assert!((mid - Vec3::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0)).length() < 1e-15);
    }

    /// The cubic function over the knots of [`curve`] with alternating coefficients: it rises and falls.
    fn wavy() -> Nurbs<f64> {
        Nurbs::function(knots(), vec![0.0, 1.0, -0.5, 2.0, 0.0, 1.5, -1.0]).expect("seven coefficients")
    }

    #[test]
    fn a_function_rises_and_falls_and_continues_without_a_fold() {
        let f = wavy();
        // Its derivative changes sign, which no regular curve on the line may.
        let slopes: Vec<f64> = (0..=40).map(|k| f.derivatives_at(f64::from(k) / 10.0, 1)[1]).collect();
        assert!(slopes.iter().any(|&d| d > 0.0) && slopes.iter().any(|&d| d < 0.0));
        assert!(matches!(
            Nurbs::new(knots(), f.points().to_vec(), Vec::new()),
            Err(NurbsError::Singular(_))
        ));
        assert_eq!(f.domain(-1e9, 1e9), CurveDomain::unlimited(-1e9, 1e9));
        // The extension is the rule of the curves: the same as that of the graph (t, f(t)) as a curve in the plane.
        let graph = NurbsCurve2::new(
            knots(),
            // The Greville abscissae of the knots: the graph runs along t.
            vec![0.0, 1.0 / 3.0, 3.5 / 3.0, 6.5 / 3.0, 9.5 / 3.0, 11.0 / 3.0, 4.0]
                .into_iter()
                .zip(f.points().iter())
                .map(|(t, &c)| Vec2::new(t, c))
                .collect(),
            Vec::new(),
        )
        .expect("a graph is regular");
        for t in [-2.0, -0.5, 0.0, 1.7, 4.0, 4.6, 7.0] {
            let (a, b) = (f.derivatives_at(t, 3), graph.derivatives_at(t, 3));
            assert!((b[0].x - t).abs() < 1e-12, "the graph runs along t");
            for (k, (x, y)) in a.iter().zip(b).enumerate() {
                assert!((x - y.y).abs() < 1e-12, "order {k} at {t}");
            }
        }
        assert_eq!(
            Nurbs::function(knots(), vec![1.0; 3]).map(|_| ()),
            Err(NurbsError::PointCount(7, 3))
        );
    }

    #[test]
    fn bounds_in_several_seminorms_at_once_are_those_of_each_alone() {
        // Per coordinate and as a length, on a cubic and on a rational quadratic, over whole spans, parts and a range
        // across knots: one pass gives in each seminorm exactly what a pass in that seminorm alone gives.
        let per_coordinate = |k: usize| {
            move |vectors: &[[Range; 3]]| {
                vectors.iter().fold(UpperBound::ZERO, |largest, r| {
                    largest.larger(UpperBound::new(r[k].largest_magnitude()))
                })
            }
        };
        let all = |r: &[[Range; 3]]| {
            [
                per_coordinate(0)(r),
                per_coordinate(1)(r),
                per_coordinate(2)(r),
                length_of(r),
            ]
        };
        for (c, ranges) in [
            (curve(), [(0.0, 4.0), (1.2, 2.8), (0.3, 0.4)]),
            (quarter(), [(0.0, 1.0), (0.2, 0.7), (0.5, 0.5)]),
        ] {
            for (a, b) in ranges {
                let together: [[UpperBound; 5]; 4] = c.hodograph_bounds_each(a, b, all);
                let alone: [[UpperBound; 5]; 4] = [
                    c.hodograph_bounds(a, b, per_coordinate(0)),
                    c.hodograph_bounds(a, b, per_coordinate(1)),
                    c.hodograph_bounds(a, b, per_coordinate(2)),
                    c.hodograph_bounds(a, b, length_of),
                ];
                assert_eq!(together, alone, "[{a}, {b}]");
            }
        }
    }

    #[test]
    fn derivative_bounds_follow_the_first_possible_jump() {
        use crate::bernstein::magnitude_of;
        let check = |f: &Nurbs<f64>, a, b, smooth| {
            let fourth = f.derivative_ranges::<5>(a, b).unwrap()[4];
            let bounds: [UpperBound; 5] = f.hodograph_bounds(a, b, magnitude_of);
            assert_eq!(fourth.lo().is_finite() && fourth.hi().is_finite(), smooth);
            assert_eq!(bounds[4].is_finite(), smooth);
        };
        // One simple interior knot. Degree four permits a jump in
        // the fourth derivative itself, degree three in its predecessor.
        for degree in [3, 4, 5] {
            let knots = Arc::new(KnotVector::clamped_uniform(degree, 2).unwrap());
            let mut points = vec![0.0; knots.count()];
            points[0] = 1.0;
            let f = Nurbs::function(knots, points).unwrap();
            assert_eq!(f.joints(0.25, 0.75), vec![(0.5, degree)]);
            check(&f, 0.25, 0.5, true);
            check(&f, 0.5, 0.75, true);
            check(&f, 0.25, 0.75, degree >= 4);
            check(&f, 0.5_f64.next_down(), 0.5_f64.next_up(), degree >= 4);
            let bounds: [UpperBound; 6] = f.hodograph_bounds(0.25, 0.75, magnitude_of);
            assert_eq!(bounds[5].is_finite(), degree >= 5);
            check(&f, -0.25, 0.25, false);
        }
        let knots = Arc::new(KnotVector::clamped_uniform(1, 1).unwrap());
        let f = Nurbs::function(knots.clone(), vec![2.0, -3.0]).unwrap();
        // Crossing a structural join and losing smoothness are independent.
        assert_eq!(f.joints(-0.25, 0.25), vec![(0.0, 3)]);
        check(&f, -2.0, 3.0, true);
        let [value, slope, ..] = f.derivative_ranges::<5>(-2.0, 3.0).unwrap();
        for t in [-2.0, -1.0, 0.0, 0.5, 1.0, 2.0, 3.0] {
            let [p, d, ..] = f.derivatives_at(t, 3);
            assert!(value.lo() <= p && p <= value.hi());
            assert!(slope.lo() <= d && d <= slope.hi());
        }
        // A straight image can still have a non-affine parameter.
        let rational = NurbsCurve::new(knots, vec![Vec3::ZERO, Vec3::X], vec![1.0, 2.0]).unwrap();
        assert_eq!(rational.joints(-0.25, 0.25), vec![(0.0, 3)]);
        assert!(!rational.derivative_bounds_to_fourth(-0.25, 0.25).unwrap()[3].is_finite());
    }

    #[test]
    fn the_ranges_of_a_function_hold_its_values_and_slopes() {
        let f = wavy();
        for (t0, t1) in [(0.0, 4.0), (0.3, 1.7), (2.6, 2.9), (-1.0, 0.5), (3.5, 9.0)] {
            let (values, slopes) = (f.value_range(t0, t1), f.slope_range(t0, t1));
            for k in 0..=50 {
                let t = t0 + (t1 - t0) * k as f64 / 50.0;
                let d = f.derivatives_at(t, 1);
                assert!(values.lo() - 1e-12 <= d[0] && d[0] <= values.hi() + 1e-12, "{t}");
                assert!(slopes.lo() - 1e-12 <= d[1] && d[1] <= slopes.hi() + 1e-12, "{t}");
            }
        }
        assert_eq!(f.value_range(5.0, f64::INFINITY), Range::ALL);
        let ray = f.slope_range(6.0, f64::INFINITY);
        assert!((ray.lo() - f.derivatives_at(7.0, 1)[1]).abs() < 1e-12 && ray.hi() - ray.lo() < 1e-12);
        // A range of one point at each end of a piece of the extension, the junction of its transition and its ray
        // included: the value there.
        let (lo, hi) = f.knots().range();
        let [before, after] = f
            .axis()
            .transition
            .map(|l| l.expect("a function is continued at both ends"));
        for t in [lo - before, lo, hi, hi + after] {
            let (value, at) = (f.value_range(t, t), f.derivatives_at(t, 0)[0]);
            assert!(value.lo() - 1e-12 <= at && at <= value.hi() + 1e-12, "{t}: {value:?}");
        }
        // A range of one point: the derivative there, within the rounding outward of the cut.
        let point = f.slope_range(1.7, 1.7);
        let slope = f.derivatives_at(1.7, 1)[1];
        assert!(
            point.lo() <= slope && slope <= point.hi() && point.hi() - point.lo() < 1e-13,
            "{point:?}"
        );
    }

    #[test]
    fn the_extension_continues_the_curve_c2_and_runs_straight_on() {
        let c = curve();
        let h = 1e-7;
        for end in [0.0, 4.0] {
            let (inner, outer) = (
                c.curve_derivatives(end, 2),
                c.curve_derivatives(end + if end == 0.0 { -h } else { h }, 2),
            );
            for k in 0..=2 {
                assert!(
                    (inner.at(k) - outer.at(k)).length() < 1e-4 * (1.0 + inner.at(k).length()),
                    "order {k} at the end {end}"
                );
            }
        }
        // Beyond the transition (ℓ = 1, the width of the last interval) the extension is a line.
        let ray = |t: f64| c.curve_derivatives(t, 2);
        assert!(ray(5.5).at(2).length() == 0.0);
        assert!((ray(5.5).at(1) - ray(9.0).at(1)).length() < 1e-14);
        for t in [-3.0, -0.4, 4.2, 4.99, 5.01, 7.0] {
            check_curve_derivatives(&c, t);
        }
        assert_eq!(
            c.domain(-10.0, 20.0),
            CurveDomain::unlimited(-10.0, 20.0),
            "straight enough to never fold"
        );
    }

    #[test]
    fn a_curve_bending_back_at_its_end_folds_in_its_extension() {
        // A cubic whose end turns hard: the second derivative points against the first.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span"));
        // D = 3 (P3 − P2) = (0.3, 0, 0) and E = 6 (P3 − 2 P2 + P1) = (−5.4, 0, 0): it brakes hard at its end.
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.1, 0.0, 0.0),
        ];
        let c = NurbsCurve::new(k, points, Vec::new()).expect("regular in its range");
        let d = c.domain(0.0, 10.0);
        assert_eq!(d.end, Some(DomainLimit::Folds));
        let fold = d.range.expect("the curve lies in the request").hi();
        // |D|² = 0.09 = φ′ · 1.62 at φ′ = 1/18, where the speed is 0, so all but the least share of it is lost at s = 1
        // − √(1 − (1 − m)/9).
        let s = 1.0 - sqrt(1.0 - (1.0 - EXTENSION_LEAST_SPEED) / 9.0);
        assert!((fold - 1.0 - s).abs() < 1e-14, "within the transition, got {fold}");
        // The curve still has its direction at the end of the domain, at that share of the speed 0.3.
        let tangent = c.curve_derivatives(fold, 1).at(1);
        assert!(
            tangent.dist(Vec3::X * (0.3 * EXTENSION_LEAST_SPEED)) < 1e-14,
            "{tangent:?}"
        );
        // A request that ends a rounding before the fold reaches it; one that ends farther before does not.
        let near = c.domain(0.0, fold - 0.5 * parameter_resolution_at(fold));
        assert_eq!(near.end, Some(DomainLimit::Folds));
        assert_eq!(
            near.range.map(Range::hi),
            Some(fold - 0.5 * parameter_resolution_at(fold))
        );
        assert_eq!(c.domain(0.0, fold - 1e-6).end, None);
    }

    #[test]
    fn a_request_beyond_the_fold_holds_nothing_of_the_curve() {
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span"));
        let points = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.1, 0.0, 0.0),
        ];
        let c = NurbsCurve::new(k, points, Vec::new()).expect("regular in its range");
        // Past the fold at the end: nothing, with the reason; a request that starts at the fold keeps a point of it.
        let d = c.domain(5.0, 6.0);
        assert_eq!((d.range, d.start, d.end), (None, None, Some(DomainLimit::Folds)));
        let fold = c.domain(0.0, 10.0).range.expect("the curve").hi();
        assert_eq!(c.domain(fold, 6.0).range, Some(Range::point(fold)));
        assert_eq!(CurveEval::principal_range(&c, 5.0, 6.0), None);
        // Before an end that does not fold the curve goes on without limit.
        assert_eq!(c.domain(-6.0, -5.0).range, Some(Range::new(-6.0, -5.0)));
    }

    #[test]
    fn a_nurbs_curve_that_continues_behaves_as_before() {
        // A curve its creator knows as a whole, as from a file, runs on beyond its knots by the extension B + s · D +
        // φ(s) · E with the data at the end: the same points as that rule within the accuracy of a measurement, and its
        // domain beyond names no limit.
        let c = curve();
        let (lo, hi) = c.knots().range();
        let (first, last) = c.knots().end_widths();
        for (end, sign, width) in [(lo, -1.0, first), (hi, 1.0, last)] {
            let d = c.derivatives_at(end, 2);
            let (base, outward, bend) = (d[0], d[1] * sign, d[2]);
            for step in [1e-9, 0.25, 0.999, 1.0, 1.5, 40.0] {
                // s as the curve reads it from the parameter, rounded.
                let t = end + sign * step;
                let s = (t - end) * sign;
                let phi = fade(s, EXTENSION_TRANSITION_SPANS * width)[0];
                let (got, rule) = (Nurbs::eval(&c, t), base + outward * s + bend * phi);
                assert!(
                    crate::test_support::same_vector(got, rule),
                    "at s = {s} beyond {end}: {got:?} against {rule:?}"
                );
            }
        }
        assert_eq!(c.domain(-1e6, 1e6), CurveDomain::unlimited(-1e6, 1e6));
    }

    #[test]
    fn the_intervals_kept_change_nothing_of_the_curve() {
        // A curve whose intervals were extracted and kept, against the same curve built anew (the general case): the
        // same boxes and points within the accuracy of a measurement, and equal definitions.
        let make = || {
            NurbsCurve::from_c2_quintics(
                &[0.0, 1.0, 3.0],
                &[parabola_piece(0.0, 1.0), parabola_piece(1.0, 3.0)],
                None,
            )
            .expect("regular")
        };
        let (used, fresh) = (make(), make());
        let boxes = |c: &NurbsCurve| {
            (
                CurveEval::bounding_box(c, 0.2, 2.7),
                CurveEval::bounding_box(c, 0.0, 3.0),
            )
        };
        use crate::test_support::{check_same_curve_derivatives, same_box3};
        let same = |a: (Box3, Box3), b: (Box3, Box3)| same_box3(&a.0, &b.0) && same_box3(&a.1, &b.1);
        let first = boxes(&used);
        assert!(same(boxes(&used), first), "the second time from the kept intervals");
        assert!(same(boxes(&fresh), first), "built anew");
        check_same_curve_derivatives(&used.derivatives_at(1.7, 2), &fresh.derivatives_at(1.7, 2), "at 1.7");
        assert_eq!(used, fresh);
    }

    #[test]
    fn the_hull_of_kept_intervals_is_that_of_the_pieces() {
        // The box from the kept points of whole intervals (the special case) against the hulls of the pieces built and
        // cut to the range (the general case), over ranges of whole intervals, of cut ones and of a mix, within the
        // accuracy of a measurement; and the same again after other questions of the curve.
        use crate::test_support::same_box3;
        let curve = NurbsCurve::from_c2_quintics(
            &[0.0, 1.0, 3.0, 3.5],
            &[
                parabola_piece(0.0, 1.0),
                parabola_piece(1.0, 3.0),
                parabola_piece(3.0, 3.5),
            ],
            None,
        )
        .expect("regular");
        let by_pieces = |t0: f64, t1: f64| {
            let mut b = Box3::empty();
            curve.pieces(t0, t1, |s, shift| {
                b = b.union(&Box3::from_points(s.hull().map(|p| p + shift)))
            });
            b.expanded(LINEAR_RESOLUTION)
        };
        let ranges = [(0.0, 3.5), (1.0, 3.0), (0.2, 2.7), (0.5, 0.9), (3.0, 3.5)];
        let first: Vec<Box3> = ranges
            .iter()
            .map(|&(a, b)| CurveEval::bounding_box(&curve, a, b))
            .collect();
        for (&(a, b), got) in ranges.iter().zip(&first) {
            let general = by_pieces(a, b);
            assert!(same_box3(got, &general), "[{a}, {b}]: {got:?} against {general:?}");
        }
        curve.derivatives_at(2.2, 3);
        for (&(a, b), before) in ranges.iter().zip(&first) {
            let again = CurveEval::bounding_box(&curve, a, b);
            assert!(
                same_box3(&again, before),
                "[{a}, {b}] again: {again:?} against {before:?}"
            );
        }
    }

    /// The Bézier points over [a, b] of the parabola (t, t², 0) raised to degree 5: the blossoms at a taken 5 − k
    /// times and b taken k times, the mean of the arguments for t and the mean of their pairwise products for t².
    fn parabola_piece(a: f64, b: f64) -> [Vec3; 6] {
        std::array::from_fn(|k| {
            let (n, m) = ((5 - k) as f64, k as f64);
            let sum = n * a + m * b;
            let squares = n * a * a + m * b * b;
            Vec3::new(sum / 5.0, (sum * sum - squares) / 20.0, 0.0)
        })
    }

    #[test]
    fn a_curve_joined_with_one_that_starts_with_its_two_jet_is_both_up_to_rounding() {
        // The parabola as one curve over [0, 3] (the general case), and as two curves over [0, 1] and [1, 3] with
        // their own ends, joined.
        let whole = NurbsCurve::from_c2_quintics(
            &[0.0, 1.0, 3.0],
            &[parabola_piece(0.0, 1.0), parabola_piece(1.0, 3.0)],
            None,
        )
        .expect("regular");
        let first = NurbsCurve::from_c2_quintics(&[0.0, 1.0], &[parabola_piece(0.0, 1.0)], None)
            .expect("regular")
            .bounded([DomainLimit::Pole, DomainLimit::EndOfData]);
        let second = NurbsCurve::from_c2_quintics(&[1.0, 3.0], &[parabola_piece(1.0, 3.0)], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData, DomainLimit::Singular]);
        let joined = first.joined(&second).expect("regular");
        assert_eq!(joined.knots().knots(), whole.knots().knots());
        for k in 0..=30 {
            let t = 3.0 * f64::from(k) / 30.0;
            let (a, b) = (joined.derivatives_at(t, 2), whole.derivatives_at(t, 2));
            for d in 0..=2 {
                assert!(
                    a[d].coincides(b[d], 1e-12),
                    "at {t}, derivative {d}: {:?} {:?}",
                    a[d],
                    b[d]
                );
            }
        }
        let d = CurveEval::domain(&joined, f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (d.range, d.start, d.end),
            (
                Some(Range::new(0.0, 3.0)),
                Some(DomainLimit::Pole),
                Some(DomainLimit::Singular)
            )
        );
    }

    #[test]
    fn a_reversed_curve_is_the_curve_run_the_other_way_with_its_ends_swapped() {
        let c = NurbsCurve::from_c2_quintics(
            &[0.5, 1.0, 3.0],
            &[parabola_piece(0.5, 1.0), parabola_piece(1.0, 3.0)],
            None,
        )
        .expect("regular")
        .bounded([DomainLimit::Pole, DomainLimit::EndOfData]);
        let r = c.reversed();
        for k in 0..=20 {
            let t = 0.5 + 2.5 * f64::from(k) / 20.0;
            let (a, b) = (c.derivatives_at(t, 2), r.derivatives_at(-t, 2));
            assert!(a[0].coincides(b[0], 1e-13) && a[1].coincides(b[1] * -1.0, 1e-12) && a[2].coincides(b[2], 1e-11));
        }
        let d = CurveEval::domain(&r, f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(d.range, Some(Range::new(-3.0, -0.5)));
        assert_eq!(
            (d.start, d.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::Pole))
        );
        assert_eq!(r.reversed(), c);
        // A curve that goes on beyond its ends goes on the same way.
        let open = curve();
        let (turned, (lo, hi)) = (open.reversed(), open.knots().range());
        for t in [lo - 0.3, lo + 0.4, hi + 0.2] {
            assert!(
                Nurbs::eval(&open, t).coincides(Nurbs::eval(&turned, -t), 1e-12),
                "at {t}"
            );
        }
    }

    #[test]
    fn a_reversed_periodic_curve_goes_around_the_other_way() {
        // A closed cubic, the same with weights, and quintics that wind by a turn per period.
        let cubic = closed();
        let weighted = NurbsCurve::new(
            cubic.knots().clone(),
            cubic.points().to_vec(),
            vec![1.0, 1.2, 0.9, 1.1, 1.0],
        )
        .expect("a regular loop");
        for c in [cubic, weighted] {
            let r = c.reversed();
            assert_eq!(CurveEval::repeat(&r), CurveEval::repeat(&c));
            assert_eq!(r.knots().range(), (-5.0, 0.0));
            for k in -10..=30 {
                let t = 0.25 * f64::from(k);
                let (a, b) = (c.derivatives_at(t, 2), r.derivatives_at(-t, 2));
                assert!(a[0].coincides(b[0], 1e-13), "at {t}: {:?} {:?}", a[0], b[0]);
                assert!(
                    a[1].coincides(b[1] * -1.0, 1e-12) && a[2].coincides(b[2], 1e-11),
                    "at {t}"
                );
            }
            assert_eq!(r.reversed(), c);
        }
        let winding = Vec2::new(TAU, 0.0);
        let wave = |t: f64| (Vec2::new(t, 1.0 + sin(t) / 2.0), Vec2::new(1.0, cos(t) / 2.0));
        let ts = [0.0, 1.5, 2.5, 4.0, 5.0, TAU];
        let p = quintic_pieces(SplineEnds::Periodic(winding), &ts, wave);
        let c = NurbsCurve2::from_c2_quintics(&ts, &bezier_pieces(&p), Some(winding)).expect("regular");
        let r = c.reversed();
        assert_eq!(r.repeat_shift(), Some(-winding));
        assert_eq!(r.c2_quintic_layout(), Ok(()));
        for k in -16..=80 {
            let t = TAU * f64::from(k) / 64.0;
            assert!(
                (PCurveEval::eval(&c, t) - PCurveEval::eval(&r, -t)).length() < 1e-12,
                "at {t}"
            );
            assert!(
                (PCurveEval::derivative(&c, t) + PCurveEval::derivative(&r, -t)).length() < 1e-11,
                "at {t}"
            );
        }
    }

    #[test]
    fn a_bridge_between_two_parts_of_one_quintic_is_the_part_between_them() {
        let piece = |a: f64, b: f64| parabola_piece(a, b);
        let first = NurbsCurve::from_c2_quintics(&[0.0, 1.0, 1.4], &[piece(0.0, 1.0), piece(1.0, 1.4)], None)
            .expect("regular")
            .bounded([DomainLimit::Pole, DomainLimit::EndOfData]);
        // The second part has a parameter of its own, 10 further on.
        let second = NurbsCurve::from_c2_quintics(&[11.5, 12.0, 13.0], &[piece(1.5, 2.0), piece(2.0, 3.0)], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData, DomainLimit::Singular]);
        for (until, from) in [(1.0, 12.0), (1.4, 11.5), (0.0, 13.0), (1.0, 13.0)] {
            let whole = first
                .bridged(until, &[], (from - 10.0) - until, &second, from)
                .expect("regular");
            assert_eq!(whole.knots().range().0, 0.0);
            assert!(same_parameter(whole.knots().range().1, 3.0));
            for k in 0..=30 {
                let t = 3.0 * f64::from(k) / 30.0;
                let d = whole.derivatives_at(t, 2);
                assert!(
                    d[0].coincides(Vec3::new(t, t * t, 0.0), 1e-12),
                    "at {t} over {until} to {from}"
                );
                assert!(
                    d[2].coincides(Vec3::new(0.0, 2.0, 0.0), 1e-9),
                    "at {t} over {until} to {from}"
                );
            }
            let d = CurveEval::domain(&whole, f64::NEG_INFINITY, f64::INFINITY);
            assert_eq!((d.start, d.end), (Some(DomainLimit::Pole), Some(DomainLimit::Singular)));
        }
    }

    #[test]
    fn a_bridge_runs_through_the_nodes_between_with_their_two_jets() {
        let piece = |a: f64, b: f64| parabola_piece(a, b);
        let first = NurbsCurve::from_c2_quintics(&[0.0, 1.0], &[piece(0.0, 1.0)], None).expect("regular");
        let second = NurbsCurve::from_c2_quintics(&[2.0, 3.0], &[piece(2.0, 3.0)], None).expect("regular");
        // A node off the parabola, and one on it.
        let off = [
            Vec3::new(1.4, 2.0, 0.1),
            Vec3::new(1.0, 2.5, 0.0),
            Vec3::new(0.0, 1.0, 0.5),
        ];
        let on = [
            Vec3::new(1.6, 2.56, 0.0),
            Vec3::new(1.0, 3.2, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let whole = first
            .bridged(1.0, &[(0.4, off), (0.2, on)], 0.4, &second, 2.0)
            .expect("regular");
        for (t, node) in [(1.4, off), (1.6, on)] {
            let d = whole.derivatives_at(t, 2);
            for k in 0..3 {
                assert!(d[k].coincides(node[k], 1e-11), "derivative {k} at {t}: {:?}", d[k]);
            }
        }
        // Between two nodes on one quintic it is that quintic.
        assert!(Nurbs::eval(&whole, 1.8).coincides(Vec3::new(1.8, 3.24, 0.0), 1e-12));
        assert_eq!(whole.c2_quintic_layout(), Ok(()));
    }

    #[test]
    #[should_panic(expected = "pieces follow an open C2 quintic from a break")]
    fn a_bridge_from_within_a_piece_is_refused() {
        let c = NurbsCurve::from_c2_quintics(&[0.0, 1.0], &[parabola_piece(0.0, 1.0)], None).expect("regular");
        let _ = c.bridged(0.5, &[], 1.0, &c, 0.0);
    }

    #[test]
    #[should_panic(expected = "a bridge ends at a break of an open C2 quintic")]
    fn a_bridge_into_a_piece_is_refused() {
        let c = NurbsCurve::from_c2_quintics(&[0.0, 1.0], &[parabola_piece(0.0, 1.0)], None).expect("regular");
        let _ = c.bridged(1.0, &[], 1.0, &c, 0.5);
    }

    /// Two pieces of a cubic over [0, 1] and [1, 2], which run on beyond both ends.
    fn two_pieces() -> Nurbs<Vec3> {
        let jet = |t: f64| {
            [
                Vec3::new(t, t * t * t, 0.0),
                Vec3::new(1.0, 3.0 * t * t, 0.0),
                Vec3::new(0.0, 6.0 * t, 0.0),
            ]
        };
        let pieces = [
            hermite_points(1.0, jet(0.0), jet(1.0)),
            hermite_points(1.0, jet(1.0), jet(2.0)),
        ];
        Nurbs::from_c2_quintics(&[0.0, 1.0, 2.0], &pieces, None).expect("regular")
    }

    #[test]
    fn a_curve_ended_at_a_node_keeps_its_data_before_it_and_takes_the_node() {
        let c = two_pieces().bounded([DomainLimit::Singular, DomainLimit::EndOfData]);
        let node = [Vec3::new(1.4, 1.1, 0.2), Vec3::X, Vec3::Z];
        for until in [0.0, 1.0, 2.0] {
            let ended = c.ended_at(until, 0.5, node).expect("regular");
            assert_eq!(ended.knots().range(), (0.0, until + 0.5));
            for k in 0..=10 {
                let t = until * f64::from(k) / 10.0;
                assert!(ended.eval(t).dist(c.eval(t)) < 1e-14, "at {t} before {until}");
            }
            // C2 at the break, and the node at the end.
            let (before, at) = (c.derivatives_at(until, 2), ended.derivatives_at(until, 2));
            let last = ended.derivatives_at(until + 0.5, 2);
            for order in 0..=2 {
                assert!(before[order].dist(at[order]) < 1e-11, "order {order} at {until}");
                assert!(last[order].dist(node[order]) < 1e-11, "order {order} at the end");
            }
            // It ends for the reasons the curve ended.
            let domain = ended.domain(f64::NEG_INFINITY, f64::INFINITY);
            assert_eq!(
                (domain.start, domain.end),
                (Some(DomainLimit::Singular), Some(DomainLimit::EndOfData))
            );
        }
    }

    #[test]
    #[should_panic(expected = "pieces follow an open C2 quintic from a break")]
    fn ending_a_curve_from_a_place_that_is_no_break_is_a_bug() {
        let _ = two_pieces()
            .bounded([DomainLimit::EndOfData; 2])
            .ended_at(0.5, 1.0, [Vec3::X, Vec3::X, Vec3::ZERO]);
    }

    #[test]
    #[should_panic(expected = "a curve that ends elsewhere has no extension of its former end")]
    fn ending_a_curve_that_runs_on_beyond_its_end_is_a_bug() {
        let _ = two_pieces().ended_at(1.0, 1.0, [Vec3::X, Vec3::X, Vec3::ZERO]);
    }

    #[test]
    fn a_bounded_curve_is_the_same_curve_over_its_range_and_ends_at_it() {
        let c = curve();
        let bounded = c.clone().bounded([DomainLimit::Pole, DomainLimit::EndOfData]);
        for k in 0..=40 {
            let t = 4.0 * f64::from(k) / 40.0;
            assert_eq!(bounded.derivatives_at(t, 3), c.derivatives_at(t, 3), "at {t}");
        }
        // The domain ends at the knots with the reasons, also for a request beyond them; within it nothing ends.
        let whole = bounded.domain(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (whole.range, whole.start, whole.end),
            (
                Some(Range::new(0.0, 4.0)),
                Some(DomainLimit::Pole),
                Some(DomainLimit::EndOfData)
            )
        );
        assert_eq!(bounded.domain(1.0, 3.0), CurveDomain::unlimited(1.0, 3.0));
        let beyond = bounded.domain(5.0, 6.0);
        assert_eq!(
            (beyond.range, beyond.start, beyond.end),
            (None, None, Some(DomainLimit::EndOfData))
        );
        // A parameter a rounding beyond an end is that end: within the parameter resolution parameters are one.
        let rounded = 4.0 + 0.5 * parameter_resolution_at(4.0);
        assert_eq!(Nurbs::eval(&bounded, rounded), Nurbs::eval(&c, 4.0));
        // The bounds of a moved curve stay.
        let moved = CurveEval::transformed(&bounded, &Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)));
        assert_eq!(moved.domain(-1.0, 5.0).range, Some(Range::new(0.0, 4.0)));
        // The bounds are a part of the definition: of its equality.
        assert_ne!(bounded, c);
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_a_bounded_curve_beyond_its_end_is_a_violated_precondition() {
        let bounded = curve().bounded([DomainLimit::EndOfData; 2]);
        Nurbs::eval(&bounded, 4.0 + 1e-6);
    }

    #[test]
    fn a_curve_held_in_a_box_keeps_its_bounds() {
        let k = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0 + 1e-8), Vec2::new(2.0, 0.0)];
        let curve = NurbsCurve2::new(k, points, Vec::new())
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        let held = curve
            .held_in(Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0)))
            .expect("still regular");
        assert_eq!(PCurveEval::domain(&held, -5.0, 5.0).end, Some(DomainLimit::EndOfData));
    }

    /// The Bézier points of a C3 quintic spline through a smooth curve, with its breaks.
    fn quintic_pieces(ends: SplineEnds<Vec2>, ts: &[f64], at: impl Fn(f64) -> (Vec2, Vec2)) -> Pieces<Vec2> {
        let n = if matches!(ends, SplineEnds::Periodic(_)) {
            ts.len() - 1
        } else {
            ts.len()
        };
        let (values, rates): (Vec<Vec2>, Vec<Vec2>) = ts[..n].iter().map(|&t| at(t)).unzip();
        Pieces::interpolating(ts, &values, &rates, ends).expect("well spaced").0
    }

    fn bezier_pieces(p: &Pieces<Vec2>) -> Vec<Coefficients<Vec2>> {
        (0..p.breaks().len() - 1).map(|i| p.bezier(i)).collect()
    }

    #[test]
    fn a_stationary_column_and_a_regular_column_use_the_same_quintic_basis() {
        let ts = [0.0, 0.3, 1.0];
        let constant = [[Vec2::Y; PIECE_POINTS]; 2];
        for winding in [None, Some(Vec2::ZERO)] {
            let (knots, points) = NurbsCurve2::c2_quintic_controls(&ts, &constant, winding).unwrap();
            let moving = quintic_pieces(
                winding.map_or(SplineEnds::Open([None, None]), SplineEnds::Periodic),
                &ts,
                |t| {
                    (
                        Vec2::new(cos(TAU * t), sin(TAU * t)),
                        Vec2::new(-sin(TAU * t), cos(TAU * t)) * TAU,
                    )
                },
            );
            let curve = NurbsCurve2::from_c2_quintics(&ts, &bezier_pieces(&moving), winding).unwrap();
            assert_eq!(knots, **curve.knots());
            assert_eq!(points, vec![Vec2::Y; curve.points().len()]);
        }
    }

    #[test]
    fn quintics_joined_c2_are_the_same_curve_as_a_b_spline() {
        let wave = |t: f64| (Vec2::new(t, sin(t)), Vec2::new(1.0, cos(t)));
        let ts = [0.0, 0.7, 1.1, 2.0, 3.3];
        let p = quintic_pieces(SplineEnds::Open([None, None]), &ts, wave);
        let c = NurbsCurve2::from_c2_quintics(&ts, &bezier_pieces(&p), None).expect("regular");
        assert_eq!(c.knots().degree(), PIECE_DEGREE);
        assert_eq!(c.points().len(), 3 * (ts.len() - 1) + 3);
        for k in 0..=64 {
            let t = 3.3 * f64::from(k) / 64.0;
            assert!((PCurveEval::eval(&c, t) - p.eval(t)).length() < 1e-13, "at {t}");
            let (d, want) = (PCurveEval::derivative(&c, t), p.derivatives_at(t, 1)[1]);
            assert!(
                (d - want).length() < 1e-11,
                "the derivative at {t}: {d:?} against {want:?}"
            );
        }
    }

    #[test]
    fn quintics_around_a_period_wind_as_their_pieces() {
        let winding = Vec2::new(TAU, 0.0);
        let wave = |t: f64| (Vec2::new(t, 1.0 + sin(t) / 2.0), Vec2::new(1.0, cos(t) / 2.0));
        let ts = [0.0, 1.5, 2.5, 4.0, 5.0, TAU];
        let p = quintic_pieces(SplineEnds::Periodic(winding), &ts, wave);
        let c = NurbsCurve2::from_c2_quintics(&ts, &bezier_pieces(&p), Some(winding)).expect("regular");
        assert_eq!(c.repeat_shift(), Some(winding));
        assert_eq!(PCurveEval::repeat(&c), Some(TAU));
        for k in 0..=64 {
            let t = TAU * f64::from(k) / 64.0;
            assert!((PCurveEval::eval(&c, t) - p.eval(t)).length() < 1e-13, "at {t}");
            assert!(
                (PCurveEval::eval(&c, t + TAU) - p.eval(t) - winding).length() < 1e-12,
                "a turn on from {t}"
            );
        }
    }

    #[test]
    fn quintics_built_as_pieces_have_their_layout_open_and_periodic() {
        let points: [Vec2; PIECE_POINTS] = std::array::from_fn(|k| Vec2::new(k as f64, (k * k) as f64));
        let open = NurbsCurve2::from_c2_quintics(&[0.0, 1.0, 2.0], &[points, points.map(|p| p + Vec2::X * 5.0)], None)
            .expect("regular");
        assert_eq!(open.c2_quintic_layout(), Ok(()));
        let winding = Vec2::new(TAU, 0.0);
        let wave = |t: f64| (Vec2::new(t, 1.0 + sin(t) / 2.0), Vec2::new(1.0, cos(t) / 2.0));
        let ts = [0.0, 1.5, 2.5, 4.0, 5.0, TAU];
        let p = quintic_pieces(SplineEnds::Periodic(winding), &ts, wave);
        let periodic = NurbsCurve2::from_c2_quintics(&ts, &bezier_pieces(&p), Some(winding)).expect("regular");
        assert_eq!(periodic.c2_quintic_layout(), Ok(()));
    }

    #[test]
    fn a_join_of_another_multiplicity_breaks_the_layout() {
        // Clamped, with a knot of multiplicity 1 inside: C4 there, no join of two pieces C2.
        let mut knots = vec![0.0; PIECE_POINTS];
        knots.push(1.0);
        knots.extend([2.0; PIECE_POINTS]);
        let knots = KnotVector::new(PIECE_DEGREE, knots, false).expect("valid knots");
        let points: Vec<Vec2> = (0..7).map(|k| Vec2::new(f64::from(k), f64::from(k % 2))).collect();
        let curve = NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular");
        assert_eq!(
            curve.c2_quintic_layout(),
            Err(NotC2Quintics::Multiplicities(vec![6, 1, 6]))
        );
    }

    #[test]
    fn a_periodic_quintic_with_simple_joins_breaks_the_layout() {
        // One period of eight simple knots around a regular octagon of control points.
        let knots = KnotVector::new(PIECE_DEGREE, (0..9).map(f64::from).collect(), true).expect("valid knots");
        let points: Vec<Vec2> = (0..8)
            .map(|k| {
                let angle = TAU * f64::from(k) / 8.0;
                Vec2::new(cos(angle), sin(angle))
            })
            .collect();
        let curve = NurbsCurve2::wound(Arc::new(knots), points, Vec::new(), Vec2::ZERO).expect("regular");
        assert_eq!(
            curve.c2_quintic_layout(),
            Err(NotC2Quintics::Multiplicities(vec![1; 9]))
        );
    }

    #[test]
    fn a_single_quintic_has_its_bezier_points_as_control_points() {
        let points: [Vec2; PIECE_POINTS] = std::array::from_fn(|k| Vec2::new(k as f64, (k * k) as f64));
        let c = NurbsCurve2::from_c2_quintics(&[1.0, 2.0], &[points], None).expect("regular");
        assert_eq!(c.points(), &points);
    }

    #[test]
    fn breaks_too_close_make_no_quintics() {
        let points: [Vec2; PIECE_POINTS] = std::array::from_fn(|k| Vec2::new(k as f64, 0.0));
        let c = NurbsCurve2::from_c2_quintics(&[0.0, 1.0, 1.0 + 1e-15, 2.0], &[points; 3], None);
        assert!(matches!(c, Err(NurbsError::KnotsTooClose(_))), "{c:?}");
    }

    #[test]
    fn a_periodic_curve_repeats_and_is_c2_at_its_seam() {
        let c = closed();
        assert_eq!(CurveEval::period(&c), Some(5.0));
        for t in [0.1, 0.3, 2.2, 4.9] {
            assert!((Nurbs::eval(&c, t) - Nurbs::eval(&c, t + 5.0)).length() < 1e-12);
            check_curve_derivatives(&c, t);
        }
        let (a, b) = (c.curve_derivatives(5.0 - 1e-9, 2), c.curve_derivatives(5.0, 2));
        for k in 0..=2 {
            assert!((a.at(k) - b.at(k)).length() < 1e-6, "order {k} at the seam");
        }
    }

    #[test]
    fn a_shifted_curve_keeps_its_winding_and_where_it_ends() {
        // The unrolled image of a closed curve on a cylinder, moved in the parameter plane: it still grows by 2π per
        // turn, and every point moves by the shift.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots"));
        let points = [(0.5, 0.0), (2.0, 1.0), (3.5, 0.0), (5.0, -1.0)].map(|(u, v)| Vec2::new(u, v));
        let wound = NurbsCurve2::wound(k, points.to_vec(), Vec::new(), Vec2::new(TAU, 0.0)).expect("regular");
        let shift = Vec2::new(-5.0, 0.25);
        let PCurve::Nurbs2(moved) = PCurveEval::shifted(&wound, shift) else {
            panic!("a shifted NURBS is a NURBS");
        };
        assert_eq!(moved.repeat_shift(), Some(Vec2::new(TAU, 0.0)));
        for t in [0.2, 1.7, 3.9, 6.5] {
            assert!((Nurbs::eval(&moved, t) - Nurbs::eval(&wound, t) - shift).length() < 1e-12);
        }
        // A curve that ends where its data end still ends there.
        let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 2.0));
        let bounded = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[points], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        let PCurve::Nurbs2(moved) = PCurveEval::shifted(&bounded, shift) else {
            panic!("a shifted NURBS is a NURBS");
        };
        let domain = PCurveEval::domain(&*moved, f64::NEG_INFINITY, f64::INFINITY);
        let range = domain.range.expect("the range of the knots");
        assert_eq!((range.lo(), range.hi()), (0.0, 5.0));
        assert_eq!(domain.end, Some(DomainLimit::EndOfData));
    }

    #[test]
    fn a_wound_curve_moves_by_its_winding_per_period() {
        // The unrolled image of a closed curve on a cylinder: u grows by 2π per turn.
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots"));
        let points = [(0.5, 0.0), (2.0, 1.0), (3.5, 0.0), (5.0, -1.0)].map(|(u, v)| Vec2::new(u, v));
        let c = NurbsCurve2::wound(k, points.to_vec(), Vec::new(), Vec2::new(TAU, 0.0)).expect("regular");
        assert_eq!(PCurveEval::period(&c), None);
        assert_eq!(PCurveEval::repeat(&c), Some(4.0));
        assert_eq!(c.repeat_shift(), Some(Vec2::new(TAU, 0.0)));
        let k = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0], true).expect("valid knots"));
        let ring = NurbsCurve2::new(k, points.to_vec(), Vec::new()).expect("regular");
        assert_eq!(ring.repeat_shift(), Some(Vec2::ZERO), "a closed curve repeats in place");
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let open = NurbsCurve2::new(k, points.to_vec(), Vec::new()).expect("regular");
        assert_eq!(open.repeat_shift(), None, "an open curve does not repeat");
        for t in [0.2, 1.7, 3.9] {
            let shift = Nurbs::eval(&c, t + 4.0) - Nurbs::eval(&c, t);
            assert!((shift - Vec2::new(TAU, 0.0)).length() < 1e-12);
            let d = PCurveEval::derivatives(&c, t, 1).at(1);
            assert!((d - PCurveEval::derivatives(&c, t + 4.0, 1).at(1)).length() < 1e-12);
        }
        let b = PCurveEval::bounding_box(&c, 0.0, 8.0);
        for i in 0..=80 {
            assert!(b.contains(Nurbs::eval(&c, i as f64 * 0.1)));
        }
    }

    #[test]
    fn the_reached_box_is_the_hull_and_the_bounding_box_grows_it_for_rounding() {
        // A cubic along u = t over [0, 3] with knots 1 and 2: the middle span reaches from u = 1 to u = 2, its box is
        // grown beyond by the parameter resolution at its largest coordinate.
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        let greville = [0.0, 1.0 / 3.0, 1.0, 2.0, 8.0 / 3.0, 3.0];
        let points = greville.iter().map(|&u| Vec2::new(u, 0.5)).collect();
        let k = Arc::new(KnotVector::new(3, knots, false).expect("valid knots"));
        let line = NurbsCurve2::new(k, points, Vec::new()).expect("regular");
        let reached = PCurveEval::reached_box(&line, 1.0, 2.0);
        let held = PCurveEval::bounding_box(&line, 1.0, 2.0);
        assert!(
            (reached.min.x - 1.0).abs() < 1e-15 && (reached.max.x - 2.0).abs() < 1e-15,
            "{reached:?}"
        );
        assert_eq!(held, reached.expanded(parameter_resolution_at(2.0)));
        for i in 0..=10 {
            let t = 1.0 + i as f64 * 0.1;
            assert!(held.contains(Nurbs::eval(&line, t)));
            assert!(reached.expanded(1e-14).contains(Nurbs::eval(&line, t)));
        }
        // A ray to infinity reaches no finite box.
        assert!(!PCurveEval::reached_box(&line, 0.0, f64::INFINITY).is_finite());
    }

    #[test]
    fn boxes_hold_the_curve_also_in_its_extension_and_across_periods() {
        check_curve_bounds(&curve(), -2.0, 6.5);
        check_curve_bounds(&curve(), 1.2, 2.8);
        check_curve_bounds(&quarter(), -0.5, 1.5);
        check_curve_bounds(&closed(), -1.0, 12.0);
        check_curve_bounds(&closed(), 3.5, 4.2);
        let unbounded = CurveEval::bounding_box(&curve(), 0.0, f64::INFINITY);
        assert!(!unbounded.is_finite());
    }

    #[test]
    fn the_tangent_cone_holds_every_tangent() {
        let c = curve();
        for (t0, t1) in [(0.0, 4.0), (1.1, 1.4), (-1.0, 0.5), (3.9, 7.0)] {
            let cone = c.tangent_cone(t0, t1);
            for i in 0..=20 {
                let t = t0 + (t1 - t0) * i as f64 / 20.0;
                let tangent = c.derivative(t).normalized().expect("regular");
                assert!(cone.is_all() || cone.contains(tangent), "at {t} in [{t0}, {t1}]");
            }
        }
        let arc = quarter().tangent_cone(0.0, 1.0);
        assert!(!arc.is_all() && arc.half_angle() < FRAC_PI_2);
    }

    #[test]
    fn the_hull_tangent_cone_holds_every_tangent_of_the_range_from_the_points_that_reach_into_it() {
        // A cubic that runs along x over its first two knot intervals and turns back over its last.
        let points = [
            (0.0, 0.0),
            (1.0, 0.1),
            (2.0, 0.0),
            (3.0, 0.2),
            (4.0, 0.0),
            (4.5, 1.0),
            (3.0, 2.0),
        ]
        .map(|(x, y)| Vec3::new(x, y, 0.0));
        let c = NurbsCurve::new(knots(), points.to_vec(), Vec::new()).expect("a regular curve");
        for (t0, t1) in [(0.0, 1.0), (0.0, 2.5), (0.4, 0.6), (2.5, 4.0), (0.0, 4.0)] {
            let hull = c.hull_tangent_cone(t0, t1);
            for i in 0..=40 {
                let t = t0 + (t1 - t0) * i as f64 / 40.0;
                let tangent = c.derivative(t).normalized().expect("regular");
                assert!(hull.contains(tangent), "at {t} in [{t0}, {t1}]");
            }
            // No narrower than the cone of the pieces.
            let pieces = c.tangent_cone(t0, t1);
            assert!(hull.half_angle() + 1e-12 >= pieces.half_angle(), "[{t0}, {t1}]");
        }
        // The first interval reaches the points 0 … 3: the differences along x, a narrow cone. The whole curve turns
        // back: no statement.
        let first = c.hull_tangent_cone(0.0, 1.0);
        assert!(first.axis().dot(Vec3::X) > 0.99 && first.half_angle() < 0.2);
        assert!(c.hull_tangent_cone(0.0, 4.0).is_all());
        // A rational curve, a periodic one and a range beyond the knots: no statement, where the cone of the pieces
        // has one.
        assert!(quarter().hull_tangent_cone(0.0, 1.0).is_all());
        assert!(closed().hull_tangent_cone(3.5, 4.2).is_all());
        assert!(c.hull_tangent_cone(-0.5, 0.5).is_all());
        assert!(!c.tangent_cone(-0.5, 0.5).is_all());
    }

    #[test]
    fn spans_are_the_knot_intervals_and_the_pieces_of_the_extension() {
        let c = curve();
        assert_eq!(Nurbs::spans(&c, 0.5, 3.5), vec![0.5, 1.0, 2.5, 3.0, 3.5]);
        assert_eq!(
            Nurbs::spans(&c, -2.0, 6.0),
            vec![-2.0, -1.0, 0.0, 1.0, 2.5, 3.0, 4.0, 5.0, 6.0]
        );
        assert_eq!(Nurbs::span_at(&c, 1.0), (1.0, 2.5));
        assert_eq!(Nurbs::span_at(&c, 4.0), (4.0, 5.0));
        assert_eq!(Nurbs::span_at(&c, 7.0), (5.0, f64::INFINITY));
        assert_eq!(Nurbs::span_at(&closed(), 6.5), (6.0, 7.0));
        assert_eq!(Nurbs::spans(&closed(), 4.5, 6.5), vec![4.5, 5.0, 6.0, 6.5]);
        // A knot interval of degree 11 is five spans.
        let k = (0..12).map(|_| 0.0).chain((0..12).map(|_| 1.0)).collect();
        let k = Arc::new(KnotVector::new(11, k, false).expect("one span"));
        let points = (0..12)
            .map(|i| Vec3::new(i as f64, (i * i) as f64 * 0.1, 0.0))
            .collect();
        let high = NurbsCurve::new(k, points, Vec::new()).expect("regular");
        assert_eq!(Nurbs::spans(&high, 0.0, 1.0).len(), 6);
    }

    #[test]
    fn a_cusp_is_refused_and_bad_data_named() {
        let k = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("one span"));
        let cusp = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        ];
        assert!(matches!(
            NurbsCurve::new(Arc::clone(&k), cusp, Vec::new()),
            Err(NurbsError::Singular(_))
        ));
        assert_eq!(
            NurbsCurve2::new(Arc::clone(&k), vec![Vec2::ZERO; 3], Vec::new()),
            Err(NurbsError::PointCount(4, 3))
        );
        let line = vec![Vec3::ZERO, Vec3::X, Vec3::X * 2.0, Vec3::X * 3.0];
        assert_eq!(
            NurbsCurve::new(Arc::clone(&k), line.clone(), vec![1.0; 2]),
            Err(NurbsError::WeightCount(4, 2))
        );
        assert_eq!(
            NurbsCurve::new(k, line, vec![1.0, -1.0, 1.0, 1.0]),
            Err(NurbsError::Weight(1))
        );
    }

    #[test]
    fn a_curve_that_turns_back_on_a_line_is_refused_however_it_lies_and_wherever_it_turns() {
        // Control values along the line: out and back with the turn at a half, where a halving of the span meets it, at
        // a third and at a quarter; and out alone, once with the last steps a hundred thousand times shorter.
        let turned = [
            vec![0.0, 7.0, 6.0, 5.0, 4.0],
            vec![0.0, 1.0, 0.0],
            vec![0.0, 1.0, -1.0],
            vec![0.0, 1.0, -2.0],
        ];
        let onwards = [vec![0.0, 1.0, 2.0, 3.0, 4.0], vec![0.0, 1.0, 1.00001, 1.00002]];
        for k in 0..200 {
            let (sin, cos) = sin_cos(TAU * f64::from(k) / 200.0);
            let along = Vec3::new(cos, sin, 0.3 * sin).normalized().expect("not zero");
            let from = Vec3::new(37.0 * sin, -52.0, 11.0 * cos);
            let on = |values: &[f64]| NurbsCurve::bezier(values.iter().map(|&s| from + along * (11.67 * s)).collect());
            for values in &turned {
                assert!(
                    matches!(on(values), Err(NurbsError::Singular(_))),
                    "{values:?} along {along:?}"
                );
            }
            for values in &onwards {
                assert!(on(values).is_ok(), "{values:?} along {along:?}");
            }
        }
    }

    #[test]
    fn a_moved_curve_is_the_image_and_a_curve_in_the_plane_the_image_of_one_in_space() {
        check_curve_transform(&curve(), &motion(), 2.2);
        check_curve_transform(&quarter(), &motion(), -0.3);
        // The general case (a curve in space) against its image (the curve of the images of its points): a linear
        // map of the control points maps the curve.
        let c = curve();
        let points = c.points().iter().map(|p| p.xy()).collect();
        let flat = NurbsCurve2::new(Arc::clone(c.knots()), points, Vec::new()).expect("a regular image");
        for t in [0.0, 0.7, 2.5, 3.9, 4.0] {
            let (d3, d2) = (c.curve_derivatives(t, 2), PCurveEval::derivatives(&flat, t, 2));
            for k in 0..=2 {
                assert!((d3.at(k).xy() - d2.at(k)).length() < 1e-12, "order {k} at {t}");
            }
        }
        assert!(Arc::ptr_eq(flat.knots(), c.knots()), "the knots are shared");
        let moved = PCurveEval::shifted(&flat, Vec2::new(1.0, -2.0));
        assert!((moved.eval(5.0) - Nurbs::eval(&flat, 5.0) - Vec2::new(1.0, -2.0)).length() < 1e-14);
    }

    /// The quality of the bound of a smooth NURBS against its sampled speed: the hull of the hodograph of a knot
    /// interval overestimates the speed by the bulge of the control polygon of the derivative, a fraction of its
    /// change over the interval; rational pieces pay the variation of their weights. Measured at most 1.35 on the
    /// coarse intervals of the tests; twice leaves a margin.
    const PIECE_QUALITY: f64 = 2.0;

    #[test]
    fn the_derivative_bound_holds_the_speed_over_knots_extension_and_periods() {
        let c = curve();
        for (t0, t1) in [(0.0, 4.0), (0.3, 1.7), (2.6, 2.9), (-1.0, 0.5), (3.5, 9.0)] {
            check_curve_derivative_bound(&c, t0, t1, PIECE_QUALITY);
        }
        // A ray to infinity has the constant derivative of its piece.
        let ray = c.derivative_bound(5.0, f64::INFINITY).expect("a bound");
        assert!((ray - c.derivative(6.0).length()).abs() < 1e-12 * ray, "{ray}");
        let loop_ = closed();
        check_curve_derivative_bound(&loop_, 0.0, 5.0, PIECE_QUALITY);
        assert_eq!(loop_.derivative_bound(-7.0, 13.0), loop_.derivative_bound(0.0, 5.0));
    }

    #[test]
    fn the_derivative_box_holds_the_derivatives_over_knots_extension_and_periods() {
        let c = curve();
        for (t0, t1) in [(0.0, 4.0), (0.3, 1.7), (2.6, 2.9), (-1.0, 0.5), (3.5, 9.0), (1.7, 1.7)] {
            check_curve_derivative_box(&c, t0, t1);
        }
        check_curve_derivative_box(&closed(), -2.0, 7.0);
        // A ray to infinity has the constant derivative of its piece.
        let ray = c.derivative_box(6.0, f64::INFINITY);
        assert!(
            ray.diagonal() < 1e-9 && ray.center().dist(c.derivative(7.0)) < 1e-9,
            "{ray:?}"
        );
        // Over a point the derivative there, rounded outward.
        let point = c.derivative_box(1.7, 1.7);
        assert!(
            point.contains(c.derivative(1.7)) && point.diagonal() < 1e-12,
            "{point:?}"
        );
        // Over a sliver beside a knot or the end of the knots the box is as narrow as the sliver, not its rounding over
        // its width: the whole piece is derived before it is cut.
        for (t0, t1) in [(1.0 - 1e-12, 1.0 + 1e-12), (4.0 - 1e-12, 4.0 + 1e-12)] {
            let sliver = c.derivative_box(t0, t1);
            let middle = c.derivative((t0 + t1) / 2.0);
            assert!(
                sliver.diagonal() < 1e-9 && sliver.expanded(1e-9).contains(middle),
                "[{t0}, {t1}]: {sliver:?}"
            );
            let cone = c.tangent_cone(t0, t1).half_angle();
            assert!(cone < 1e-6, "[{t0}, {t1}]: {cone}");
            let curvature = c.curvature_range_about(t0, t1, Some(Vec3::Z)).expect("a range");
            assert!(curvature.hi() - curvature.lo() < 1e-6, "[{t0}, {t1}]: {curvature:?}");
        }
        // A rational arc takes the default from its cone and bound, which holds its derivatives too.
        check_curve_derivative_box(&quarter(), 0.0, 1.0);
    }

    #[test]
    fn the_derivative_bound_of_a_rational_arc_holds_its_speed() {
        let q = quarter();
        check_curve_derivative_bound(&q, 0.0, 1.0, PIECE_QUALITY);
        check_curve_derivative_bound(&q, 0.4, 0.5, PIECE_QUALITY);
        // The same polynomial curve with unit weights has the same bound: no weight changes.
        let c = curve();
        let unit = NurbsCurve::new(knots(), c.points().to_vec(), vec![1.0; c.points().len()]).expect("regular");
        for (t0, t1) in [(0.0, 4.0), (1.1, 2.2)] {
            assert_eq!(unit.derivative_bound(t0, t1), c.derivative_bound(t0, t1));
        }
    }

    #[test]
    fn the_derivative_bound_over_a_point_is_the_speed_there() {
        // The special case against the general one: over a range within the parameter resolution the speed at its
        // middle, over a range a millionth wide around it the hull of the hodograph of that sliver.
        let c = curve();
        let t = 1.7;
        let point = c.derivative_bound(t, t).expect("a bound");
        assert_eq!(point, c.derivative(t).length());
        let sliver = c.derivative_bound(t - 1e-6, t + 1e-6).expect("a bound");
        assert!(
            sliver >= point && sliver - point < 1e-5 * point,
            "{sliver} against {point}"
        );
    }

    #[test]
    fn the_derivative_bounds_from_a_rounding_before_the_seam_are_those_from_the_seam() {
        // Moved by its period the range begins a rounding of the period before its end: a piece of 4e−12 near 0 that is
        // a sliver near 5.
        let c = closed();
        let (before, beside) = (-4e-12, 0.8);
        for (from, to) in [(before, beside), (before, 0.0)] {
            let bound = c.derivative_bound(from, to).expect("a bound");
            let expected = c.derivative_bound(0.0, to).expect("a bound");
            assert!((bound - expected).abs() < 1e-9 * expected, "{bound} against {expected}");
            let (found, expected) = (c.derivative_box(from, to), c.derivative_box(0.0, to));
            assert!(found.min.dist(expected.min) < 1e-9 && found.max.dist(expected.max) < 1e-9);
        }
    }

    #[test]
    fn the_derivative_bound_of_a_curve_in_the_plane_holds_each_coordinate() {
        let c = curve();
        let flat: Vec<Vec2> = c.points().iter().map(|p| Vec2::new(p.x, p.y)).collect();
        let plane = NurbsCurve2::new(knots(), flat, Vec::new()).expect("a regular curve");
        for (t0, t1) in [(0.0, 4.0), (0.5, 1.5), (3.8, 6.0)] {
            check_pcurve_derivative_bound(&plane, t0, t1, PIECE_QUALITY);
        }
        let point = plane.derivative_bound(2.0, 2.0).expect("a bound");
        let d = PCurveEval::derivative(&plane, 2.0);
        assert_eq!(point, Vec2::new(d.x.abs(), d.y.abs()));
    }
    /// A quadratic in the plane y = 0 that runs out and back in x, (0, 0, 0) to (2, 0, 1) to (0, 0, 2): its tangent
    /// (4 (1 − 2t), 0, 2) points along z at t = 1/2.
    fn upright() -> NurbsCurve {
        let k = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::new(2.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 2.0)];
        NurbsCurve::new(k, points, Vec::new()).expect("a regular curve")
    }

    #[test]
    fn the_projection_of_a_curve_is_the_checked_curve_of_the_projected_points() {
        // The projection along z onto z = 0 of the rational arc, of the cubic with weights and of a wound curve, each
        // with an image regular: the curve of the mapped points, the same points over the extension beyond the knots.
        let point = |p: Vec3| Vec3::new(p.x, p.y, 0.0);
        let vector = point;
        for curve in [quarter(), curve(), closed()] {
            let image = curve.projected(point, vector).expect("a regular image");
            let (lo, hi) = curve.knots().range();
            for k in 0..=8 {
                let t = lo + (hi - lo) * f64::from(k) / 8.0;
                assert!(image.eval(t).dist(point(curve.eval(t))) < 1e-14, "at {t}");
            }
            if !curve.knots().is_periodic() {
                let beyond = hi + BEYOND_THE_KNOTS;
                assert!(
                    image.eval(beyond).dist(point(curve.eval(beyond))) < 1e-9,
                    "beyond the end"
                );
            }
        }
        // A bounded end stays bounded.
        let bounded = quarter().bounded([DomainLimit::EndOfData, DomainLimit::Folds]);
        let image = bounded.projected(point, vector).expect("a regular image");
        assert_eq!(image.held_range(), bounded.held_range());
        // The image of the curve that runs out and back along the direction of the projection folds.
        assert!(upright().projected(point, vector).is_none());
    }

    #[test]
    fn the_hull_of_a_range_is_the_control_points_of_its_pieces() {
        let arc = quarter();
        // The whole of a single span: its control points with the weights divided out.
        let whole = arc.hull(0.0, 1.0).expect("a bounded range");
        assert_eq!(whole.len(), 3);
        assert_eq!(whole[1], Vec3::new(1.0, 1.0, 0.0));
        // A part of it: a piece from the point at the start of the part to the point at its end, holding the curve.
        let part = arc.hull(0.25, 0.75).expect("a bounded range");
        assert!(part[0].dist(arc.eval(0.25)) < 1e-15 && part[part.len() - 1].dist(arc.eval(0.75)) < 1e-15);
        for k in 0..=10 {
            let p = arc.eval(0.25 + 0.5 * f64::from(k) / 10.0);
            let (lo, hi) = part.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| {
                (lo.min(q.x + q.y), hi.max(q.x + q.y))
            });
            assert!(p.x + p.y >= lo - 1e-15 && p.x + p.y <= hi + 1e-15);
        }
        // A range without width holds one piece whose points are the point there; a range to infinity holds a ray.
        let point = arc.eval(0.5);
        assert!(
            arc.hull(0.5, 0.5)
                .expect("a bounded range")
                .iter()
                .all(|q| q.dist(point) < 1e-15)
        );
        assert_eq!(arc.hull(0.0, f64::INFINITY), None);
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_curve_and_not_that_of_its_hull() {
        let tol = 1e-9;
        // The arc of the unit circle from 0° to 90° along the diagonal reaches 1 at 45°, where its hull reaches √2.
        let arc = quarter();
        let diagonal = Vec3::new(FRAC_1_SQRT_2, FRAC_1_SQRT_2, 0.0);
        let (lo, hi) = arc
            .extent_along_tightly(0.0, 1.0, diagonal, tol)
            .expect("a bounded range");
        assert!(
            (hi - 1.0).abs() <= tol && (lo - FRAC_1_SQRT_2).abs() <= tol,
            "{lo} {hi}"
        );
        let (_, hull_hi) = CurveEval::extent_along(&arc, 0.0, 1.0, diagonal);
        assert!(hull_hi > 1.1, "the hull reaches farther: {hull_hi}");
        // The quadratic of y = 4 t (1 − t) over [0, 1] along y reaches 1 at t = 1/2, and along −y reaches 0 at both
        // ends; scaled by the length of the direction.
        let bump =
            NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)]).expect("regular");
        let (lo, hi) = bump
            .extent_along_tightly(0.0, 1.0, Vec3::Y * 2.0, tol)
            .expect("a bounded range");
        assert!((hi - 2.0).abs() <= 2.0 * tol && lo.abs() <= tol, "{lo} {hi}");
        // A part that does not hold the maximum: its end.
        let (lo, hi) = bump
            .extent_along_tightly(0.0, 0.25, Vec3::Y, tol)
            .expect("a bounded range");
        assert!(lo.abs() <= tol && (hi - 0.75).abs() <= tol, "{lo} {hi}");
        // Over several knot intervals and the extension beyond the end of a continued curve, against sampling.
        let c = curve();
        let d = Vec3::new(0.3, -0.8, 0.5);
        let (lo, hi) = c
            .extent_along_tightly(0.2, 4.0 + BEYOND_THE_KNOTS, d, tol)
            .expect("a bounded range");
        let samples = (0..=4000).map(|k| d.dot(c.eval(0.2 + (3.8 + BEYOND_THE_KNOTS) * f64::from(k) / 4000.0)));
        let (sampled_lo, sampled_hi) =
            samples.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)));
        assert!(
            hi >= sampled_hi - 1e-12 && hi <= sampled_hi + 1e-5,
            "{hi} against {sampled_hi}"
        );
        assert!(
            lo <= sampled_lo + 1e-12 && lo >= sampled_lo - 1e-5,
            "{lo} against {sampled_lo}"
        );
        // A wound curve over more than one period: the periods shifted by the winding.
        assert!(arc.extent_along_tightly(0.0, f64::INFINITY, diagonal, tol).is_none());
    }

    /// The map of the projection along z onto the plane z = 0, as the point and as the vector.
    fn flat(p: Vec3) -> Vec3 {
        Vec3::new(p.x, p.y, 0.0)
    }

    /// The Bézier curve of degree 5 over [−1, 1] of the polynomial (t², t⁴ / 10, t): seen along z it runs out along
    /// the parabola y = x² / 10 from the origin to (1, 0.1) and back, and stands still at t = 0, where the curve
    /// itself is regular.
    fn parabola_that_turns() -> NurbsCurve {
        // The coefficients in u = (t + 1) / 2 on [0, 1]: x = (2u − 1)², y = (2u − 1)⁴ / 10, z = 2u − 1.
        let power: [[f64; 6]; 3] = [
            [1.0, -4.0, 4.0, 0.0, 0.0, 0.0],
            [0.1, -0.8, 2.4, -3.2, 1.6, 0.0],
            [-1.0, 2.0, 0.0, 0.0, 0.0, 0.0],
        ];
        // The Bernstein coefficient i of degree 5: the sum over j ≤ i of C(i, j) / C(5, j) times the power
        // coefficient j.
        let bernstein = |a: &[f64; 6], i: usize| (0..=i).map(|j| binomial(i, j) / binomial(5, j) * a[j]).sum::<f64>();
        let points = (0..6)
            .map(|i| {
                Vec3::new(
                    bernstein(&power[0], i),
                    bernstein(&power[1], i),
                    bernstein(&power[2], i),
                )
            })
            .collect();
        let knots = Arc::new(KnotVector::new(5, [[-1.0; 6], [1.0; 6]].concat(), false).expect("valid knots"));
        NurbsCurve::new(knots, points, Vec::new()).expect("a regular curve")
    }

    #[test]
    fn the_folds_of_an_image_are_where_it_turns_back_whatever_the_knots() {
        // At t = 1/2 of a quadratic, inside its one span.
        let folds = upright().image_folds(0.0, 1.0, flat, flat);
        assert_eq!(folds.len(), 1, "{folds:?}");
        assert!((folds[0] - 0.5).abs() < 1e-3, "{folds:?}");
        // At the knot t = 1 of a cubic whose points are symmetric about it: the parts on both sides join into one fold.
        let knots = Arc::new(
            KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("valid knots"),
        );
        let points = [(0.0, 0.0), (1.0, 1.0), (1.5, 2.0), (1.0, 3.0), (0.0, 4.0)].map(|(x, z)| Vec3::new(x, 0.0, z));
        let at_a_knot = NurbsCurve::new(knots, points.to_vec(), Vec::new()).expect("a regular curve");
        let folds = at_a_knot.image_folds(0.0, 2.0, flat, flat);
        assert_eq!(folds.len(), 1, "{folds:?}");
        assert!((folds[0] - 1.0).abs() < 1e-3, "{folds:?}");
        // A part of the range that does not hold it, and one that ends at it, have none.
        assert!(upright().image_folds(0.0, 0.25, flat, flat).is_empty());
        assert!(upright().image_folds(0.5, 1.0, flat, flat).is_empty());
        // A curve whose image is regular, also where it is curved, has none.
        assert!(curve().image_folds(0.0, 4.0, flat, flat).is_empty());
        assert!(closed().image_folds(0.0, 5.0, flat, flat).is_empty());
        // The same on the pieces of a rational curve, projected along a direction that leaves its plane.
        assert!(quarter().image_folds(0.0, 1.0, flat, flat).is_empty());
    }

    #[test]
    fn an_arc_of_an_image_is_fitted_by_its_arc_length_up_to_the_fold() {
        let curve = parabola_that_turns();
        let folds = curve.image_folds(-1.0, 1.0, flat, flat);
        assert_eq!(folds.len(), 1, "{folds:?}");
        assert!(folds[0].abs() < 1e-3, "{folds:?}");
        // The half from the turn on, y = x² / 10 from the origin to (1, 0.1): its length is the integral of
        // √(4 t² + 0.16 t⁶) over [0, 1], 1.0 + 0.0050… by the series of the root.
        let arc = curve.image_arc(0.0, 1.0, flat, flat).expect("a fit");
        let (start, end) = (arc.knots().range().0, arc.knots().range().1);
        assert_eq!(start, 0.0);
        assert!(arc.eval(start).dist(Vec3::ZERO) < 2.0 * FIT_ACCURACY);
        assert!(arc.eval(end).dist(Vec3::new(1.0, 0.1, 0.0)) < 2.0 * FIT_ACCURACY);
        for k in 0..=20 {
            let p = arc.eval(start + (end - start) * f64::from(k) / 20.0);
            assert!((p.y - 0.1 * p.x * p.x).abs() < 2.0 * FIT_ACCURACY, "{p:?}");
            assert!(p.z.abs() < 2.0 * FIT_ACCURACY);
        }
        // The parameter is the arc length: the speed is one, within the accuracy of a fit.
        for k in 1..20 {
            let speed = CurveEval::derivative(&arc, start + (end - start) * f64::from(k) / 20.0).length();
            assert!((speed - 1.0).abs() < 1e-3, "{speed}");
        }
        // The length of the arc against the quadrature of the speed of the image, the general case.
        let image = curve.moved(flat, flat);
        let exact = CurveEval::length(&image, 0.0, 1.0).expect("converges");
        assert!((end - exact).abs() < 1e-6, "{end} against {exact}");
        // A part that is no longer than the parameter resolution is no arc.
        assert!(curve.image_arc(0.5, 0.5 + 1e-15, flat, flat).is_err());
    }

    /// How far beyond an end of the knots the tests of the held range evaluate a curve: far beyond the parameter
    /// resolution, within the transition of the extension.
    const BEYOND_THE_KNOTS: f64 = 1e-6;

    #[test]
    fn the_held_range_is_unbounded_where_the_extension_continues_and_the_knots_where_the_curve_is_bounded() {
        // Continued at both ends by its extension: evaluated everywhere, though its domain ends where it would fold.
        let continued = curve();
        let unbounded = Range::new(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(continued.held_range(), unbounded);
        let (lo, hi) = continued.knots().range();
        let _ = (
            Nurbs::eval(&continued, lo - BEYOND_THE_KNOTS),
            Nurbs::eval(&continued, hi + BEYOND_THE_KNOTS),
        );
        // Bounded at both ends: the range of the knots, whatever the reason; evaluated up to its ends.
        let bounded = curve().bounded([DomainLimit::EndOfData, DomainLimit::Folds]);
        assert_eq!(bounded.held_range(), Range::new(lo, hi));
        let _ = (Nurbs::eval(&bounded, lo), Nurbs::eval(&bounded, hi));
        // One end bounded, the other continued: held at the bounded one only.
        let mut mixed = curve();
        mixed.ends[End::Max.index()] = Some(CurveEnd::Bounded(DomainLimit::EndOfData));
        assert_eq!(mixed.held_range(), Range::new(f64::NEG_INFINITY, hi));
        let _ = Nurbs::eval(&mixed, lo - BEYOND_THE_KNOTS);
        // A periodic curve repeats itself everywhere, as the curve in the parameter plane through its trait.
        assert_eq!(closed().held_range(), unbounded);
        assert_eq!(CurveEval::held_range(&bounded), Some(Range::new(lo, hi)));
    }

    #[test]
    #[should_panic(expected = "beyond an end it is not continued at")]
    fn evaluating_beyond_the_held_end_of_a_curve_bounded_at_one_end_is_a_violated_precondition() {
        let mut mixed = curve();
        mixed.ends[End::Max.index()] = Some(CurveEnd::Bounded(DomainLimit::EndOfData));
        let (_, hi) = mixed.knots().range();
        Nurbs::eval(&mixed, hi + BEYOND_THE_KNOTS);
    }
}
