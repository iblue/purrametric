//! The NURBS surface: a rational tensor-product B-spline up to the degree [`MAX_NURBS_DEGREE`] per direction, each
//! direction open or periodic.
//!
//! **Extension.** An open direction is continued beyond its range of knots like a NURBS curve: for the side UMax with
//! s = u − u_max ≥ 0 and the data at the side, B(v) = S(u_max, v), D(v) = S_u(u_max, v), E(v) = S_uu(u_max, v),
//! S(u_max + s, v) = B(v) + s · D(v) + φ(s) · E(v), with the transition over s ≤ ℓ and the ray beyond (see
//! [`crate::nurbs`]); the other sides likewise, with D pointing outwards. At a corner both extensions apply, first in
//! u, then in v; they commute, being linear in different variables. Rational surfaces are continued in space, with the
//! derivatives of the rational function, so that no weight can become zero. A side with a pole and a periodic direction
//! are not continued.
//!
//! **Pieces.** Boxes, normal cones and the checks of regularity work on pieces in Bernstein form ([`Patch`]): the
//! products of the pieces of both directions (ray, transition, knot intervals, transition, ray). A pair of knot
//! intervals is extracted; a piece of the extension along a knot interval of the other direction is built from the
//! data of the side as curves along it, for a rational surface over the common denominator w³ (degree 3q along the
//! side); a corner of two extensions is a polynomial in (s, σ) with the derivatives at the corner as fixed vectors.
//!
//! **Regular range.** How far each continued side of the extension is surely regular, computed once and cached. Per
//! side the transition and the ray of each piece along it are proven, with the normal m of the surface at the side in
//! the middle of the piece. A piece is regular where m · c > 0 for every coefficient c of the numerator of its normal
//! (then the normal lies within π/2 of m and does not vanish); otherwise it is halved in both directions down to
//! [`REGULARITY_MAX_DEPTH`], and the side ends at the start of the first piece left unproven. The numerator of the
//! normal of a ray is linear in its parameter σ, A + σ · C; with the coefficients of A and C, m · (A + σ · C) > 0 for
//! every σ ≥ 0 if m · A > 0 and m · C does not fall, and otherwise up to σ = min(m · A) / max(−m · C).
//!
//! The domain is one box, so the reaches of the four sides are proven together: the box that reaches r_i beyond the
//! range of the knots at side i is regular if the sides of one direction are regular along the range of the other
//! direction as the box continues it, corners included, in either order of the two directions (it is proven where
//! one of the two proofs holds, so that the result does not depend on which direction is called u). The reaches are
//! chosen by one rule, not by the order of a proof: no side is given up for a place of the other direction that no
//! operation near the surface reaches. The reach of a side is
//!
//! r_i = min(L_i, ρ · w_i)
//!
//! with L_i the reach of the side alone (proven along the range of the knots of the other direction, the cross of the
//! extension), w_i the width of the range of the knots of its direction, and ρ, in widths, the largest for which the
//! box of all r_i is regular. ρ is found by halving: from the widest reach a side has alone (from one width where no
//! side ends) doubled while the box is regular, then halved between the largest regular and the smallest unproven ρ
//! to a thousandth of ρ, as precisely as the proof places the end of a side ([`PROOF_PRECISION`]); the result is the
//! largest ρ proven. A side that reaches its own end is proven up to it and not at it, so the box counts as regular
//! where it is regular a thousandth inside that end. The cases:
//!
//! | The side | Its reach |
//! |---|---|
//! | in a periodic direction, or a pole | none: it is not continued |
//! | every continued side alone, as far as it reaches, makes a regular box | L_i, which is unlimited for a ray that does not fold |
//! | one side folds alone, at L_i | at most L_i: a side keeps its fold where the box allows it |
//! | the box of the sides alone is not regular (a corner folds, or a ray of the other direction does) | ρ · w_i, ρ the largest widths of a regular box, or L_i where that is less |
//! | not even a box of the least reach is regular | none |
//!
//! A reach of 1 / [`PARAMETER_RESOLUTION`] widths and more is where the width of the range of the knots is below the
//! resolution of a parameter: the doubling ends there with the box proven.
//!
//! The sign of every such product is three-valued, against the angular resolution times the size of the numerator
//! over the piece ([`side_of`]), so that the proof is the same for a surface and for its copy moved by a rigid motion,
//! up to the rounding of the arithmetic: a coefficient within that resolution of the plane perpendicular to m proves
//! nothing and leaves its piece unproven, and a coefficient of a ray that falls along m by no more than it per unit of
//! σ is constant along it ([`falls_along`]), as of rays that run parallel (a plane, a cylinder), whatever sign the
//! rounding of the points gives its slope. The rounding of a coefficient is taken to stay below that resolution, which
//! holds while the points of a piece lie no farther from the origin than about a thousand times its width.
//!
//! At a corner where both adjacent sides are unbounded, a piece unbounded along the side (a ray of the other direction
//! reaching to infinity) is checked by the coefficients of its numerator, which is linear along the ray too: its base
//! must be positive and its slope not fall against m; otherwise the side across reaches 0 along that piece, no box
//! that reaches infinitely far in that direction is regular, and the search for ρ goes on with finite reaches. The ray
//! itself is checked by the same linear test. Both are conservative and need no halving to infinity. Where the
//! reach of a side ends at an apex, where the numerator vanishes along the whole line, that line is the end of the
//! range along which the sides across are proven, and they end at the side.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_cache::Cache;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, Range, Transform, UpperBound,
    Vec2, Vec3, bernstein_product, binomial, classify, compare_exact, compare_parameters, compare_with_tolerance,
    equal_exact, gauss_legendre, larger_exact, part_bound, same_parameter, smaller_exact, smallest_exact,
    total_order_key,
};

use crate::approximation::HigherDerivativeBounds;
use crate::bernstein::{NormalBuffer, PATCH_POINTS, Patch, Segment, cone_of};
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, DomainLimit, ParameterAxis, SurfaceSide};
use crate::eval::{SurfaceEval, derivatives_point_by_point};
use crate::knots::{Basis, KnotVector, MAX_NURBS_DEGREE, NurbsError, check_weights};
use crate::normal_cone::NormalCone;
use crate::nurbs::{EXTENSION_TRANSITION_SPANS, NurbsCurve, REGULARITY_MAX_DEPTH, fade};
use crate::nurbs_axis::{Axis, End, Kind, Piece, Place};
use crate::nurbs_piece::clamped_polygons;
use crate::pcurve::PCurve;
use crate::piece_memo::PieceMemo;
use crate::singularity::{Singularity, SingularityKind, across, canonical, lines_in, poles_in, seams_in};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// The places of a table of derivatives ∂u^i ∂v^j for i, j ≤ [`MAX_DERIVATIVE_ORDER`].
const TABLE: usize = MAX_DERIVATIVE_ORDER + 1;

/// The reach, in widths of the range of the knots, beyond which the box of the regular range is no longer searched for
/// ([`NurbsSurface::regular_range`]): the reciprocal of the parameter resolution. At that distance the parameter
/// resolution, relative to the parameter, is as wide as the range of the knots, so that the range holds nothing a
/// parameter can place; the box proven up to it is taken as it is.
const MOST_WIDTHS: f64 = 1.0 / PARAMETER_RESOLUTION;

/// How precisely the proof places an end, as a share of the reach: a piece is halved [`REGULARITY_MAX_DEPTH`] times at
/// most, so the end of a side that stops at a piece is known to a thousandth of it, and nothing in the box is asked
/// closer than that. ρ is found to this share of itself; and a side that reaches its own end is asked for in the proof
/// of a box this share inside it. The end of a side is where its proof stops (a fold, or the first piece left
/// unproven), the corner next to it has numerators of the normal that tend to zero there, and a closer proof would be
/// decided by the rounding of the arithmetic, which tells a surface from its moved copies.
const PROOF_PRECISION: f64 = 1.0 / (1u64 << REGULARITY_MAX_DEPTH) as f64;

/// What the proofs of one regular range keep: the reach of a side along a piece, by the side, its end and the piece.
type ProofMemo = std::collections::BTreeMap<(usize, usize, (u8, usize), [i64; 4]), f64>;

/// The places of a polynomial along a side over the common denominator w³: degree 3q, the degree of the transition
/// along the side, so [`PATCH_POINTS`].
const SIDE_CAPACITY: usize = PATCH_POINTS;

/// A table of partial derivatives, `[i][j]` = ∂u^i ∂v^j S.
pub(crate) type Table = [[Vec3; TABLE]; TABLE];

/// A row of control points weighed by the basis functions in v ([`NurbsSurface::weigh`]): at place l the sum of the
/// points (homogeneous if rational) and of their weights by the l-th derivatives.
pub(crate) type Weighed = [(Vec3, f64); TABLE];

/// The derivatives of the orders up to `order` of a table.
///
/// # Preconditions
/// `order` ≤ [`MAX_DERIVATIVE_ORDER`]; the table holds every entry of those orders.
#[inline]
pub(crate) fn derivatives_of(table: &Table, order: usize) -> SurfaceDerivatives {
    SurfaceDerivatives::from_fn(order, |i, j| table[i][j])
}

/// The index `i` of a direction with `count` control points, taken modulo the count (a periodic direction continues its
/// control points, an open one never asks beyond them).
///
/// # Cost
/// A comparison for an index in the range, which is every index of an open direction and most of a periodic one; a
/// division only beyond it.
fn wrapped(i: isize, count: usize) -> usize {
    let count = count as isize;
    if (0..count).contains(&i) {
        i as usize
    } else {
        i.rem_euclid(count) as usize
    }
}

/// The data of a NURBS surface: its knots in u and in v, its control points row by row (u the outer index) and its
/// weights (empty: not rational).
type SurfaceData = (Arc<KnotVector>, Arc<KnotVector>, Vec<Vec3>, Vec<f64>);

/// The data of a surface (knots, control points row by row, weights or none) restricted to [lo, hi] of the direction
/// `axis`, clamped there: every line of control points along `axis` cut to the range by knot insertion
/// ([`clamped_polygons`]), the other direction kept as it is.
///
/// # Preconditions
/// Those of [`NurbsSurface::restricted`].
///
/// # Errors
/// [`NurbsError`] where the restricted knots are no knot vector.
///
/// # Cost
/// The restriction of every line of control points along `axis`.
fn restricted_data(
    u_knots: &Arc<KnotVector>,
    v_knots: &Arc<KnotVector>,
    points: &[Vec3],
    weights: &[f64],
    axis: ParameterAxis,
    (lo, hi): (f64, f64),
) -> Result<SurfaceData, NurbsError> {
    let (nu, nv) = (u_knots.count(), v_knots.count());
    let weight = |i: isize, j: isize| {
        if weights.is_empty() {
            1.0
        } else {
            weights[wrapped(i, nu) * nv + wrapped(j, nv)]
        }
    };
    let homogeneous = |i: isize, j: isize| points[wrapped(i, nu) * nv + wrapped(j, nv)] * weight(i, j);
    let (along, across) = match axis {
        ParameterAxis::U => (u_knots, v_knots),
        ParameterAxis::V => (v_knots, u_knots),
    };
    let lines = across.count();
    let clamped = clamped_polygons(along, (lo, hi), lines, |line, i| {
        let (pi, pj) = match axis {
            ParameterAxis::U => (i, line as isize),
            ParameterAxis::V => (line as isize, i),
        };
        (homogeneous(pi, pj), weight(pi, pj))
    });
    let restricted = Arc::new(KnotVector::new(along.degree(), clamped.knots, false)?);
    let along_count = clamped.lines[0].len();
    // The control points row by row, u the outer index.
    let at = |i: usize, j: usize| match axis {
        ParameterAxis::U => clamped.lines[j][i],
        ParameterAxis::V => clamped.lines[i][j],
    };
    let (rows, columns) = match axis {
        ParameterAxis::U => (along_count, lines),
        ParameterAxis::V => (lines, along_count),
    };
    let cells = (0..rows).flat_map(|i| (0..columns).map(move |j| (i, j)));
    let restricted_points = cells.clone().map(|(i, j)| at(i, j).0 * (1.0 / at(i, j).1)).collect();
    let restricted_weights = if weights.is_empty() {
        Vec::new()
    } else {
        cells.map(|(i, j)| at(i, j).1).collect()
    };
    Ok(match axis {
        ParameterAxis::U => (restricted, Arc::clone(v_knots), restricted_points, restricted_weights),
        ParameterAxis::V => (Arc::clone(u_knots), restricted, restricted_points, restricted_weights),
    })
}

/// The basis functions of one direction at one parameter, and the places in the array of control points of the
/// control points they weigh: the first of them in a row of the net (u) or a column (v), the others at the indices
/// that follow, taken modulo the count of a periodic direction.
///
/// Invariant: `places[k]` for k up to the degree is the place of the control point `first + k` of the direction, as a
/// multiple of the count of the other direction for u and as itself for v; the places above the degree are 0.
/// Established by [`NurbsSurface::sample`].
///
/// # Cost
/// 500 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct AxisSample {
    pub(crate) basis: Basis,
    pub(crate) places: [usize; MAX_NURBS_DEGREE + 1],
}

impl AxisSample {
    /// The sample of no function, which [`NurbsSurface::sample_into`] fills.
    pub(crate) const EMPTY: AxisSample = AxisSample {
        basis: Basis::EMPTY,
        places: [0; MAX_NURBS_DEGREE + 1],
    };
}

/// The orders of the derivatives a table holds: ∂u^i ∂v^j S for i ≤ `u`, j ≤ `v` and i + j ≤ `total`.
///
/// Invariant: each at most [`MAX_DERIVATIVE_ORDER`]. Established by its creators.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Orders {
    pub(crate) u: usize,
    pub(crate) v: usize,
    pub(crate) total: usize,
}

impl Orders {
    /// All derivatives of the orders up to `order`.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    pub(crate) fn up_to(order: usize) -> Orders {
        Orders {
            u: order,
            v: order,
            total: order,
        }
    }
}

/// How far each side of the extension of a surface is surely regular.
///
/// Invariant: per side in the order of [`SurfaceSide`] a length in s from the range of the knots, ∞ for a ray without
/// bound, 0 at a pole and in a periodic direction. Established by the surface that computes it.
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegularRange {
    /// The length per side.
    pub length: [f64; 4],
}

/// A NURBS surface.
///
/// Invariants: those of [`KnotVector`] in both directions; u_knots.count · v_knots.count control points, row by row
/// (P(i, j) = points[i · v_count + j], i in u); no weights or one positive weight per control point; regular (S_u ×
/// S_v vanishes nowhere in the range of the knots except at a pole). The core is the knot rectangle
/// with limits at its poles ([`NurbsSurface::new`]), or the rectangle of supplied data with limits
/// on its open sides ([`NurbsSurface::limited_to_data`]). Only sides without a limit may continue.
///
/// `transitions` holds per direction and end the length ℓ of the transition of the extension, empty where the
/// direction is not continued (periodic, pole or data limit). [`NurbsSurface::new`] sets the length
/// to [`EXTENSION_TRANSITION_SPANS`] widths of the knot interval at that end.
///
/// # Cost
/// 24 bytes per control point, 8 per weight, both knot vectors, 40 bytes for the core, 64 bytes of transitions
/// and the cache of the regular range. About 2.8 KB for a bicubic Surface with 10 × 10 control points,
/// 3.6 KB rational. Once a bound over a region is asked, a table of 288 bytes per pair of knots
/// for the values kept per pair of knot intervals ([`KeptSpan`], 56 KB
/// for that surface), and per pair of knot intervals a bound has met its points in Bernstein form, 32 bytes per point
/// (512 for bicubic), and 56 bytes per span part where the spans divide it; once a bound reaches into the extension,
/// per side a table of 168 bytes per knot along it, and per knot interval met the data of the side ([`KeptSide`], 320
/// bytes for bicubic). Behind the `Arc` of [`Surface::Nurbs`].
#[derive(Clone, Debug)]
pub struct NurbsSurface {
    u_knots: Arc<KnotVector>,
    v_knots: Arc<KnotVector>,
    points: Vec<Vec3>,
    weights: Vec<f64>,
    core: Domain,
    /// Sides where the first two control rows each reduce to a point, with weights of the same ratios. The normal
    /// numerator has a second factor of the distance from that side, verified at construction.
    second_order_poles: [bool; 4],
    /// Whether the surface is rational with the same weights in every row of its control points, to the bit: they change
    /// only along v. Established at construction, and handed to its patches ([`Patch`]).
    weights_only_across: bool,
    transitions: [[Option<f64>; 2]; 2],
    regular: Cache<RegularRange>,
    /// Per pair of knot intervals what the bounds over a region take from it, its piece in Bernstein form, the values
    /// of the bounds of the whole piece and the boxes of its span parts, kept from one region to the next
    /// ([`KeptSpan`]): the table on first use, an entry when it is first asked for. Index su · (knots of v) + sv for the
    /// intervals that start at the knots su and sv.
    spans: Cache<Box<[KeptSpan]>>,
    /// Per side of the range of the knots (in the order of [`SurfaceSide`]) and knot interval along it, the data of the
    /// side the extension across it is made of ([`NurbsSurface::side_data`]): the table of a side on first use, an
    /// entry when it is first asked for. Index the knot the interval starts at.
    sides: [Cache<Box<[Cache<KeptSide>]>>; 4],
    /// The enclosures and the approximations of the pieces of the range the searches asked for ([`PieceMemo`]).
    pub(crate) memo: PieceMemo,
}

/// What the bounds of a NURBS surface over a region take from one pair of knot intervals: the piece in Bernstein form,
/// which every bound over a region that meets the piece starts from, and the values of the bounds of the whole piece.
/// Each is a function of the control points of that piece alone, so the same for every region. A region of a search
/// holds hundreds of pieces whole and cuts those at its border, and the searches of many questions about one surface
/// meet the same pieces; without these values every question extracted every piece anew.
///
/// Invariant: a value present is the one its bound computes for the piece; `bernstein` holds the (p + 1)(q + 1)
/// points and weights of the piece over its knot intervals as [`NurbsSurface::interval_patch`] lays them out.
/// Established by the bounds and the extraction, which build them on first use.
///
/// # Cost
/// 288 bytes: seven values with a word of state each; once the piece is extracted, 32 bytes per point of it, and once
/// a part is asked, 56 bytes per part.
#[derive(Clone, Debug, Default)]
struct KeptSpan {
    /// The points and weights of the piece in Bernstein form, row by row as in a [`Patch`].
    bernstein: Cache<Box<[(Vec3, f64)]>>,
    /// The box of the Bézier points of the piece ([`SurfaceEval::bounding_box`]).
    hull: Cache<Box3>,
    /// The same for each of the parts the spans divide the intervals into, where they divide them
    /// ([`KnotVector::parts_per_interval`]): part (i, j) at i · (parts in v) + j. The areas of those parts are the span
    /// areas, whose boxes every general projection onto the surface asks for ([`SurfaceEval::span_boxes`]).
    parts: Cache<Box<[Cache<Box3>]>>,
    /// The cone of the coefficients of the numerator of its normal ([`SurfaceEval::normal_cone`]).
    cone: Cache<NormalCone>,
    /// The bounds of its first derivatives ([`SurfaceEval::derivative_bounds`]).
    rates: Cache<Vec2>,
    /// The bounds of its mixed derivatives of the third and of the fourth order
    /// ([`NurbsSurface::whole_higher_bounds`]), which a region that cuts the piece takes too.
    higher: KeptHigher,
}

/// The bounds of the mixed derivatives of the third and the fourth order of one piece
/// ([`Patch::higher_derivative_bounds`]), each kept from the first time it is asked. The third have a cell of their
/// own for regions where the third derivatives may jump.
///
/// Invariant: a value present is the one the piece gives; `third` and `both` agree in the third order. Established by
/// [`KeptHigher::get_or_build`].
///
/// # Cost
/// 120 bytes: two values with a word of state each.
#[derive(Clone, Debug, Default)]
struct KeptHigher {
    third: Cache<[UpperBound; 4]>,
    both: Cache<HigherDerivativeBounds>,
}

impl KeptHigher {
    /// The bounds of the third order, and of the fourth where `fourth` asks them (∞ where not): what is kept, else what
    /// `of` gives, which computes them for the piece as [`Patch::higher_derivative_bounds`] does for its argument.
    ///
    /// # Cost
    /// O(1) where kept; otherwise one call of `of`.
    fn get_or_build(&self, fourth: bool, of: impl Fn(bool) -> HigherDerivativeBounds) -> HigherDerivativeBounds {
        if fourth {
            return *self.both.get_or_build(|| of(true));
        }
        let third = match self.both.get() {
            Some(both) => both.third,
            None => *self.third.get_or_build(|| of(false).third),
        };
        HigherDerivativeBounds {
            third,
            fourth: [UpperBound::INFINITY; FOURTH_DERIVATIVES],
        }
    }
}

/// The data of one side of the range of the knots along one knot interval of the other direction in Bernstein form, as
/// [`NurbsSurface::side_data`] gives them: per coefficient the three polynomials B, D, E the extension across the side
/// is made of and their common weight, and the degree. A function of the control points near that side alone, so the
/// same for every piece of the extension along the interval.
///
/// Invariant: `data` and `weights` have degree + 1 entries; a value of `transition` present is that of the transition
/// made of them. Established by [`NurbsSurface::kept_side`] and [`NurbsSurface::whole_higher_bounds`].
///
/// # Cost
/// 160 bytes, and on the heap 80 bytes per coefficient: q + 1 coefficients, 3q + 1 for a rational surface.
#[derive(Clone, Debug)]
struct KeptSide {
    data: Box<[[Vec3; 3]]>,
    weights: Box<[f64]>,
    degree: usize,
    /// The bounds of the higher derivatives of the whole transition across the side along the interval
    /// ([`NurbsSurface::whole_higher_bounds`]).
    transition: KeptHigher,
}

impl PartialEq for NurbsSurface {
    fn eq(&self, o: &NurbsSurface) -> bool {
        self.u_knots == o.u_knots
            && self.v_knots == o.v_knots
            && equal_exact(&self.core, &o.core, "identical data limits are part of the definition")
            && equal_exact(
                &self.points,
                &o.points,
                "the control points and weights of a definition, compared as given",
            )
            && equal_exact(
                &self.weights,
                &o.weights,
                "the control points and weights of a definition, compared as given",
            )
    }
}

/// The coefficients of the rows of a piece of the extension in the data (B, D, E) of its side: a transition has four
/// rows, the Bernstein coefficients of 1, s and φ(s) over [0, ℓ]; a ray over [s_a, s_b] two, the values [1, s, φ(s)] at
/// its ends. In the order of the parameter of the surface, so reversed at the end Min.
fn extension_rows(kind: Kind, piece: &Piece, axis: &Axis) -> ([[f64; 3]; 4], usize) {
    let mut rows = [[0.0; 3]; 4];
    let count = match kind {
        Kind::Transition(end) => {
            let l = axis.ell(end);
            let q = [
                [1.0, 0.0, 0.0],
                [1.0, l / 3.0, 0.0],
                [1.0, 2.0 * l / 3.0, l * l / 6.0],
                [1.0, l, l * l / 3.0],
            ];
            for k in 0..4 {
                rows[k] = if end == End::Max { q[k] } else { q[3 - k] };
            }
            4
        }
        Kind::Ray(end) => {
            let l = axis.ell(end);
            let (a, b) = piece.part();
            let e = axis.end(end);
            for (k, t) in [a, b].into_iter().enumerate() {
                let s = (t - e) * end.sign();
                rows[k] = [1.0, s, fade(s, l)[0]];
            }
            2
        }
        Kind::Interval(_) => unreachable!("the rows of the extension belong to its pieces"),
    };
    (rows, count)
}

impl NurbsSurface {
    /// The surface with the knots `u_knots` and `v_knots`, the control points row by row and the weights (empty: not
    /// rational), checked: numbers, weights, poles and regularity.
    ///
    /// # Errors
    /// [`NurbsError::PointCount`], [`NurbsError::WeightCount`] or [`NurbsError::Weight`] for data that do not fit the
    /// knots; [`NurbsError::Singular`] at the middle of the first piece whose regularity cannot be proven.
    ///
    /// # Cost
    /// One extraction to Bernstein form and the coefficients of the normal per pair of knot intervals: for a bicubic
    /// surface 36 coefficients from about 144 cross products each, halving only where the normal turns by almost π/2
    /// within an interval.
    pub fn new(
        u_knots: Arc<KnotVector>,
        v_knots: Arc<KnotVector>,
        points: Vec<Vec3>,
        weights: Vec<f64>,
    ) -> Result<NurbsSurface, NurbsError> {
        NurbsSurface::checked(u_knots, v_knots, points, weights, None)
    }

    /// The surface of [`NurbsSurface::new`] for control points that differ from those of `previous` in some places
    /// only: the regularity of a pair of knot intervals is proven again only where its control points, or the knots
    /// or weights about them, are not those `previous` was proven regular with. The result and the errors are those
    /// of [`NurbsSurface::new`] for the same arguments.
    ///
    /// # Parameters
    /// - `previous`: a surface, regular by its invariant, to take proofs from; it need not resemble the new surface,
    ///   but is of use where it does: the same knots, the same poles, the same control points over a pair of knot
    ///   intervals.
    /// - `u_knots`, `v_knots`, `points`, `weights`: as for [`NurbsSurface::new`].
    ///
    /// # Returns
    /// The surface [`NurbsSurface::new`] returns for the same knots, points and weights.
    ///
    /// # Errors
    /// As [`NurbsSurface::new`].
    ///
    /// # Cost
    /// As [`NurbsSurface::new`] for the pairs of knot intervals that changed, and the comparison of the (p + 1)(q + 1)
    /// control points of every other pair, which is a small share of the proof of a pair.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A bicubic patch of one knot interval, one control point of which is moved.
    /// let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    /// let net: Vec<Vec3> = (0..16).map(|k| Vec3::new((k / 4) as f64, (k % 4) as f64, 0.0)).collect();
    /// let before = NurbsSurface::new(Arc::clone(&knots), Arc::clone(&knots), net.clone(), Vec::new()).expect("a patch");
    /// let mut moved = net;
    /// moved[5].z = 0.25;
    /// let after = NurbsSurface::new_from(&before, Arc::clone(&knots), knots, moved, Vec::new()).expect("a patch");
    /// assert_eq!(after.points()[5].z, 0.25);
    /// ```
    pub fn new_from(
        previous: &NurbsSurface,
        u_knots: Arc<KnotVector>,
        v_knots: Arc<KnotVector>,
        points: Vec<Vec3>,
        weights: Vec<f64>,
    ) -> Result<NurbsSurface, NurbsError> {
        NurbsSurface::checked(u_knots, v_knots, points, weights, Some(previous))
    }

    /// [`NurbsSurface::new`], taking the proofs of regularity of the pairs of knot intervals that are as in `previous`
    /// from it, if there is one.
    fn checked(
        u_knots: Arc<KnotVector>,
        v_knots: Arc<KnotVector>,
        points: Vec<Vec3>,
        weights: Vec<f64>,
        previous: Option<&NurbsSurface>,
    ) -> Result<NurbsSurface, NurbsError> {
        let (nu, nv) = (u_knots.count(), v_knots.count());
        if points.len() != nu * nv {
            return Err(NurbsError::PointCount(nu * nv, points.len()));
        }
        check_weights(&weights, nu * nv)?;
        let mut poles = [false; 4];
        if !u_knots.is_periodic() {
            poles[SurfaceSide::UMin.index()] = one_point(&points, 0..nv);
            poles[SurfaceSide::UMax.index()] = one_point(&points, (nu - 1) * nv..nu * nv);
        }
        if !v_knots.is_periodic() {
            poles[SurfaceSide::VMin.index()] = one_point(&points, (0..nu).map(|i| i * nv));
            poles[SurfaceSide::VMax.index()] = one_point(&points, (0..nu).map(|i| i * nv + nv - 1));
        }
        // A constant inner row makes the transverse derivative constant along a collapsed side. With weights the
        // quotient still varies along that side, unless they have the same ratios in both rows.
        let mut second_order_poles = [false; 4];
        let row = |i: usize| (0..nv).map(move |j| i * nv + j);
        let column = |j: usize| (0..nu).map(move |i| i * nv + j);
        if u_knots.degree() >= 2 {
            for (side, [outer, inner]) in [(0, [0, 1]), (1, [nu - 1, nu - 2])] {
                second_order_poles[side] =
                    poles[side] && one_point(&points, row(inner)) && same_shares(&weights, row(outer), row(inner));
            }
        }
        if v_knots.degree() >= 2 {
            for (side, [outer, inner]) in [(2, [0, 1]), (3, [nv - 1, nv - 2])] {
                second_order_poles[side] = poles[side]
                    && one_point(&points, column(inner))
                    && same_shares(&weights, column(outer), column(inner));
            }
        }
        let transitions = [
            transitions(&u_knots, [poles[0], poles[1]]),
            transitions(&v_knots, [poles[2], poles[3]]),
        ];
        let core = Domain {
            range: Self::knot_box(&u_knots, &v_knots),
            limits: poles.map(|pole| pole.then_some(DomainLimit::Pole)),
        };
        let weights_only_across = !weights.is_empty()
            && weights.chunks_exact(nv).all(|row| {
                equal_exact(
                    row,
                    &weights[..nv],
                    "weights as given: the denominator is a function of v alone where all rows have the same",
                )
            });
        let surface = NurbsSurface {
            u_knots,
            v_knots,
            points,
            weights,
            core,
            second_order_poles,
            weights_only_across,
            transitions,
            regular: Cache::new(),
            spans: Cache::new(),
            sides: Default::default(),
            memo: PieceMemo::default(),
        };
        surface.check_regular(previous)?;
        Ok(surface)
    }

    /// The same surface over the knots `u_knots` and `v_knots`: in each direction of the same or a higher degree, with
    /// every knot of this surface at least as often plus the rise of the degree, the same range and periodicity
    /// ([`KnotVector::with_knot`] and [`KnotVector::elevated`] give such vectors). Knot insertion and degree elevation
    /// per direction, the tensor product of [`crate::Nurbs::refined`] ([`crate::refined_net`]). Over its range the same
    /// surface with the same parameters, up to the rounding of the blossoms.
    ///
    /// # Parameters
    /// - `u_knots`, `v_knots`: the knots of the larger space in u and in v.
    ///
    /// # Returns
    /// The surface in the larger space, checked as [`NurbsSurface::new`] checks it.
    ///
    /// # Preconditions
    /// The surface is not rational; each vector is a space of this surface in its direction as said.
    ///
    /// # Errors
    /// As [`NurbsSurface::new`]: [`NurbsError::Singular`] where the refined surface cannot be proven regular.
    ///
    /// # Cost
    /// [`crate::refined_points`] once per row and once per new column, and the proof of regularity of the result.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A bicubic patch of one knot interval with a knot inserted in u and the degree in v raised: the same surface.
    /// let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    /// let net: Vec<Vec3> = (0..16).map(|k| Vec3::new((k / 4) as f64, (k % 4) as f64, ((k * 7) % 5) as f64 * 0.1)).collect();
    /// let patch = NurbsSurface::new(Arc::clone(&knots), Arc::clone(&knots), net, Vec::new()).expect("a patch");
    /// let u = Arc::new(knots.with_knot(0.4).expect("simple"));
    /// let v = Arc::new(knots.elevated().expect("below the highest degree"));
    /// let same = patch.refined(u, v).expect("regular");
    /// assert_eq!(same.points().len(), 5 * 5);
    /// assert!(same.eval(0.3, 0.7).dist(patch.eval(0.3, 0.7)) < 1e-13);
    /// ```
    pub fn refined(&self, u_knots: Arc<KnotVector>, v_knots: Arc<KnotVector>) -> Result<NurbsSurface, NurbsError> {
        assert!(
            !self.is_rational(),
            "a rational surface is refined in its homogeneous form"
        );
        let points = crate::nurbs_refine::refined_net(&self.u_knots, &self.v_knots, &self.points, &u_knots, &v_knots);
        self.carry_data_limits(NurbsSurface::new(u_knots, v_knots, points, Vec::new())?)
    }

    /// The knots in u.
    pub fn u_knots(&self) -> &Arc<KnotVector> {
        &self.u_knots
    }

    /// The knots in v.
    pub fn v_knots(&self) -> &Arc<KnotVector> {
        &self.v_knots
    }

    /// The control points, row by row.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// The weights; empty if not rational.
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// True if the surface has weights.
    pub fn is_rational(&self) -> bool {
        !self.weights.is_empty()
    }

    /// Whether the surface comes back to itself along `axis`: a periodic direction, or an open one whose first and last
    /// row of control points are the same points within the linear resolution, with the same weights within the
    /// parameter resolution, so that both ends are one curve. How it goes on across that curve is not asked.
    ///
    /// # Cost
    /// O(control points of a row), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{KnotVector, NurbsSurface, ParameterAxis};
    /// use pm_numerics::Vec3;
    ///
    /// // A band 1 high along a closed cubic.
    /// let around = KnotVector::clamped_uniform(3, 1).expect("valid");
    /// let up = KnotVector::clamped_uniform(1, 1).expect("valid");
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::ZERO];
    /// let points = corners.iter().flat_map(|&p| [p, p + Vec3::Z]).collect();
    /// let band = NurbsSurface::new(around.into(), up.into(), points, Vec::new()).expect("a surface");
    /// assert!(band.closes(ParameterAxis::U));
    /// assert!(!band.closes(ParameterAxis::V));
    /// ```
    pub fn closes(&self, axis: ParameterAxis) -> bool {
        let (count_u, count_v) = (self.u_knots.count(), self.v_knots.count());
        let same = |a: usize, b: usize| {
            self.points[a].coincides(self.points[b], LINEAR_RESOLUTION)
                && (self.weights.is_empty() || same_parameter(self.weights[a], self.weights[b]))
        };
        match axis {
            ParameterAxis::U => {
                self.u_knots.is_periodic() || (0..count_v).all(|j| same(j, (count_u - 1) * count_v + j))
            }
            ParameterAxis::V => {
                self.v_knots.is_periodic() || (0..count_u).all(|i| same(i * count_v, i * count_v + count_v - 1))
            }
        }
    }

    /// The surface over [lo, hi] of the direction `axis` and the whole range of the other as a surface of its own,
    /// clamped at lo and hi: the same points at the same parameters ([`crate::Nurbs::piece`] of every line of control
    /// points along `axis`), e.g. the half of a band on one side of a line that is a piece of a face of its own. The
    /// other direction is kept as it is, periodic where it is.
    ///
    /// # Parameters
    /// - `axis`: the direction restricted.
    /// - `lo`: the start of the range.
    /// - `hi`: the end of the range.
    ///
    /// # Returns
    /// The restriction, open in `axis`.
    ///
    /// # Preconditions
    /// lo < hi, both finite, further apart than the parameter resolution; for an open direction the range lies in the
    /// range of its knots within the parameter resolution, for a periodic one it spans at most one period.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the restriction cannot be proven regular (as [`NurbsSurface::new`] checks it).
    /// [`NurbsError::EmptyRange`] if the cut leaves no resolved part of the supplied data.
    ///
    /// # Cost
    /// The restriction of every line of control points along `axis` ([`crate::Nurbs::piece`]) and the check of the
    /// regularity of the new surface.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, ParameterAxis, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 2]²: the half of it over u in [0.5, 1.5] is the same surface there.
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 2.0, 2.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 2.0), corner(2.0, 0.0), corner(2.0, 2.0)];
    /// let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    /// let half = patch.restricted(ParameterAxis::U, 0.5, 1.5).expect("regular");
    /// assert!(half.eval(0.7, 1.3).dist(patch.eval(0.7, 1.3)) < 1e-12);
    /// let (u0, u1) = half.u_knots().range();
    /// assert!((u0 - 0.5).abs() < 1e-12 && (u1 - 1.5).abs() < 1e-12);
    /// let (v0, v1) = half.v_knots().range();
    /// assert!(v0.abs() < 1e-12 && (v1 - 2.0).abs() < 1e-12);
    /// ```
    pub fn restricted(&self, axis: ParameterAxis, lo: f64, hi: f64) -> Result<NurbsSurface, NurbsError> {
        let (u_knots, v_knots, points, weights) = restricted_data(
            &self.u_knots,
            &self.v_knots,
            &self.points,
            &self.weights,
            axis,
            (lo, hi),
        )?;
        self.carry_data_limits(NurbsSurface::new(u_knots, v_knots, points, weights)?)
    }

    /// The surface of the data of [`NurbsSurface::new`] over the part `region` of their knot range alone, clamped at
    /// its sides: the same points at the same parameters there ([`NurbsSurface::restricted`] along u and then along
    /// v), checked as [`NurbsSurface::new`] checks, over `region` only. For data whose surface is of use over a part of
    /// their range, e.g. a fill solved over a rectangle larger than its boundary, which beyond the boundary may fold.
    ///
    /// # Preconditions
    /// The sides of `region` lie in the knot range of an open direction within the parameter resolution and further
    /// apart than it; a periodic direction is not restricted, and `region` spans its period.
    ///
    /// # Errors
    /// As [`NurbsSurface::new`] for the restricted data.
    ///
    /// # Cost
    /// The restriction of every line of control points along each open direction and the check of the regularity of
    /// the restricted surface.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 2]², kept over [0.5, 1.5] × [0, 1].
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 2.0, 2.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 2.0), corner(2.0, 0.0), corner(2.0, 2.0)];
    /// let region = Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.5, 1.0));
    /// let part = NurbsSurface::new_over(Arc::clone(&knots), knots, points, Vec::new(), region).expect("regular");
    /// assert!(part.eval(0.7, 0.3).dist(corner(0.7, 0.3)) < 1e-12);
    /// let (v0, v1) = part.v_knots().range();
    /// assert!(v0.abs() < 1e-12 && (v1 - 1.0).abs() < 1e-12);
    /// ```
    pub fn new_over(
        u_knots: Arc<KnotVector>,
        v_knots: Arc<KnotVector>,
        points: Vec<Vec3>,
        weights: Vec<f64>,
        region: Box2,
    ) -> Result<NurbsSurface, NurbsError> {
        let (mut u_knots, mut v_knots, mut points, mut weights) = (u_knots, v_knots, points, weights);
        for (axis, range) in [
            (ParameterAxis::U, (region.min.x, region.max.x)),
            (ParameterAxis::V, (region.min.y, region.max.y)),
        ] {
            let periodic = match axis {
                ParameterAxis::U => u_knots.is_periodic(),
                ParameterAxis::V => v_knots.is_periodic(),
            };
            if !periodic {
                (u_knots, v_knots, points, weights) =
                    restricted_data(&u_knots, &v_knots, &points, &weights, axis, range)?;
            }
        }
        NurbsSurface::new(u_knots, v_knots, points, weights)
    }

    /// The translational surface S(u, v) = C(u) + P(v) − P(`at`) of the curves `profile` (C) and `path` (P) over the
    /// part `region` of their ranges, exact: over the knots of the profile in u and those of the path in v, with the
    /// control points Cᵢ + Pⱼ − P(`at`) and the weights aᵢ · bⱼ, none where neither curve is rational. For then the sum
    /// Σ aᵢ·bⱼ·(Cᵢ + Pⱼ)·Nᵢ·Nⱼ over Σ aᵢ·bⱼ·Nᵢ·Nⱼ parts into the two curves. So its control points are as few as those
    /// of its curves, and its curves of u and of v are the two curves moved.
    ///
    /// # Parameters
    /// - `profile`: the curve C along u.
    /// - `path`: the curve P along v.
    /// - `at`: the parameter of the path where the profile lies as given.
    /// - `region`: the part of the parameter plane the surface is of use over.
    ///
    /// # Returns
    /// The surface; none where a curve winds, i.e. repeats moved, or where the surface is not proven regular over the
    /// region: a tangent of the profile is parallel to one of the path there, or nearly.
    ///
    /// # Preconditions
    /// Those of [`NurbsSurface::new_over`] on `region`; `at` lies in the domain of the path.
    ///
    /// # Cost
    /// One control point per pair of control points of the curves, and that of [`NurbsSurface::new_over`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, NurbsCurve, NurbsSurface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // Two parabolas, one in y = 0 and one in x = 0: nine control points.
    /// let profile = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X, Vec3::new(2.0, 0.0, 1.0)]).expect("regular");
    /// let path = NurbsCurve::bezier(vec![Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.0, 2.0,
    /// 1.0)]).expect("regular"); let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0)); let s =
    /// NurbsSurface::translational(&profile, &path, 0.0, region).expect("the tangents cross");
    /// assert_eq!(s.points().len(), 9); let moved = profile.eval(0.3) + path.eval(0.8) - path.eval(0.0);
    /// assert!(s.eval(0.3, 0.8).dist(moved) < 1e-14);
    /// ```
    pub fn translational(profile: &NurbsCurve, path: &NurbsCurve, at: f64, region: Box2) -> Option<NurbsSurface> {
        let winds = |curve: &NurbsCurve| {
            compare_exact(
                curve.winding().length(),
                0.0,
                "the winding of a curve as stored: zero where it does not wind",
            ) != Ordering::Equal
        };
        if winds(profile) || winds(path) {
            return None;
        }
        let start = path.eval(at);
        let (rows, columns) = (profile.points().len() as isize, path.points().len() as isize);
        let cells = (0..rows).flat_map(|i| (0..columns).map(move |j| (i, j)));
        let points = cells
            .clone()
            .map(|(i, j)| profile.point(i) + (path.point(j) - start))
            .collect();
        let weights = if profile.is_rational() || path.is_rational() {
            cells.map(|(i, j)| profile.weight(i) * path.weight(j)).collect()
        } else {
            Vec::new()
        };
        NurbsSurface::new_over(
            Arc::clone(profile.knots()),
            Arc::clone(path.knots()),
            points,
            weights,
            region,
        )
        .ok()
    }

    /// The range of the knots in u and in v: the part of the surface its control points define, without the
    /// extension; one period in a periodic direction. Finite, e.g. for searching the whole surface as a file defines
    /// it.
    pub fn knot_range(&self) -> Box2 {
        Self::knot_box(&self.u_knots, &self.v_knots)
    }

    /// ∫ |∇h|² dA over the whole range of the knots, in 1/mm²: how much the curvature of the surface changes over its own
    /// area ([`SurfaceDerivatives::squared_curvature_change`]), whatever its parameters. It is 0 for planes, spheres and
    /// cylinders of revolution, and a surface twice as large has a quarter of it.
    ///
    /// # Parameters
    /// - `nodes`: the nodes of Gauss per knot interval and direction. The integrand is no polynomial: the more a surface
    ///   turns within an interval, the more it takes.
    ///
    /// # Returns
    /// None where a place has no curvature.
    ///
    /// # Preconditions
    /// `nodes` ≥ 1.
    ///
    /// # Cost
    /// `nodes`² evaluations of the third derivatives per pair of knot intervals.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface};
    /// use pm_numerics::Vec3;
    ///
    /// let span = Arc::new(KnotVector::clamped_uniform(1, 1).expect("one span"));
    /// let corners = [(0.0, 0.0), (0.0, 5.0), (9.0, 0.0), (9.0, 5.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// let plane = NurbsSurface::new(span.clone(), span, corners.to_vec(), Vec::new()).expect("a patch");
    /// assert!(plane.curvature_variation(4).expect("regular") < 1e-20);
    /// ```
    pub fn curvature_variation(&self, nodes: usize) -> Option<f64> {
        let (us, vs) = self.spans(self.knot_range());
        let (x, w) = gauss_legendre(nodes);
        let places = |breaks: &[f64]| -> Vec<(f64, f64)> {
            let within = |ends: &[f64]| {
                let (middle, half) = ((ends[0] + ends[1]) / 2.0, (ends[1] - ends[0]) / 2.0);
                x.iter()
                    .zip(&w)
                    .map(|(x, w)| (middle + half * x, half * w))
                    .collect::<Vec<_>>()
            };
            breaks.windows(2).flat_map(within).collect()
        };
        let (us, vs) = (places(&us), places(&vs));
        let mut sum = 0.0;
        for &(u, along_u) in &us {
            for &(v, along_v) in &vs {
                let d = self.derivatives(u, v, MAX_DERIVATIVE_ORDER);
                let area = d.at(1, 0).cross(d.at(0, 1)).length();
                sum += d.squared_curvature_change()? * area * along_u * along_v;
            }
        }
        Some(sum)
    }

    fn knot_box(u: &KnotVector, v: &KnotVector) -> Box2 {
        let ((u0, u1), (v0, v1)) = (u.range(), v.range());
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    /// Keep a verified rectangle of data without recomputing the control
    /// points. Its open sides are [`DomainLimit::EndOfData`], a pole aside. Periodic
    /// directions repeat over their full original period.
    ///
    /// # Parameters
    /// - `region` is the available data in the knot rectangle.
    ///
    /// # Returns
    /// The same polynomial or rational pieces with searches and the
    /// regular domain confined to the supplied data. The knot vectors
    /// still describe the full polynomials for extraction.
    ///
    /// # Preconditions
    /// The finite rectangle has resolved widths, lies within the
    /// defined region, reaches every pole of the Surface and spans the
    /// original knot interval in every periodic direction. A side that
    /// is a pole stays one: the Surface ends there in a point.
    ///
    /// # Cost
    /// Constant time and storage. No knot insertion.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{DomainLimit, KnotVector, NurbsSurface, SurfaceEval, SurfaceSide};
    /// use pm_numerics::{Box2,Vec2,Vec3};
    ///
    /// let basis = KnotVector::clamped_uniform(1,1).unwrap();
    /// let net = NurbsSurface::new(basis.clone().into(),basis.into(),
    ///     vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X+Vec3::Y],vec![]).unwrap();
    /// let part = Box2::new(Vec2::ZERO,Vec2::new(1.0,0.75));
    /// let data = net.limited_to_data(part);
    /// let domain = data.domain(Box2::unbounded());
    /// assert_eq!(domain.range, part);
    /// assert_eq!(domain.limit(SurfaceSide::VMax),Some(DomainLimit::EndOfData));
    /// ```
    pub fn limited_to_data(mut self, region: Box2) -> Self {
        assert!(
            region.is_finite()
                && !region.is_empty()
                && self.core.range.contains(region.min)
                && self.core.range.contains(region.max),
            "data must stay within the available rectangle"
        );
        let mut core = Domain::unlimited(region);
        for (i, knots) in [&self.u_knots, &self.v_knots].into_iter().enumerate() {
            let ends = (region.min.component(i), region.max.component(i));
            assert!(
                !pm_numerics::is_sliver(ends.0, ends.1),
                "a data interval must have a resolved interior"
            );
            if knots.is_periodic() {
                assert!(
                    equal_exact(
                        &ends,
                        &knots.range(),
                        "a periodic direction retains its defining interval"
                    ),
                    "data on a periodic Surface must cover the whole period"
                );
            } else {
                for (side, (end, knot)) in [(ends.0, knots.range().0), (ends.1, knots.range().1)]
                    .into_iter()
                    .enumerate()
                {
                    let side = 2 * i + side;
                    let limit = if self.pole(side) {
                        assert!(
                            equal_exact(&end, &knot, "a side that is one point is the end of the knots itself"),
                            "data of a Surface with a pole reach it"
                        );
                        DomainLimit::Pole
                    } else {
                        DomainLimit::EndOfData
                    };
                    core.limits[side] = Some(limit);
                }
            }
        }
        self.core = core;
        self.transitions = [[None; 2]; 2];
        self.regular = Cache::with_value(RegularRange { length: [0.0; 4] });
        self
    }

    /// Keep the data restriction across a change of basis or a cut.
    /// A cut across a period supplies the new open interval.
    fn carry_data_limits(&self, result: Self) -> Result<Self, NurbsError> {
        if !self.core.limits.contains(&Some(DomainLimit::EndOfData)) {
            return Ok(result);
        }
        let range = self.core.bounds().intersection(&result.knot_range());
        if range.is_empty() || (0..2).any(|i| pm_numerics::is_sliver(range.min.component(i), range.max.component(i))) {
            return Err(NurbsError::EmptyRange);
        }
        Ok(result.limited_to_data(range))
    }

    /// Cut a search to the sides at which no evaluation is available.
    pub(crate) fn held_at_ends(&self, b: Box2) -> Box2 {
        b.intersection(&self.core.bounds())
    }

    /// Whether the side of the index `side` ([`SurfaceSide::index`]) is one point.
    pub(crate) fn pole(&self, side: usize) -> bool {
        self.core.limits[side] == Some(DomainLimit::Pole)
    }

    /// The piece of the surface over `region` in Bernstein form where `region` lies within one piece in each direction
    /// (a knot interval, a transition or a ray of the extension): that piece cut to `region`, exact up to the rounding of
    /// the extraction and the subdivision; empty where `region` holds more than one piece in a direction, over which
    /// the surface is no single polynomial.
    ///
    /// The exact case of the approximation of a surface ([`Surface::approximate`]), with which the
    /// intersection treats every surface that is not analytic alike.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane.
    ///
    /// # Returns
    /// The patch over `region`, rational where the surface is, or nothing.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and has a width in both directions.
    ///
    /// # Cost
    /// One extraction of the piece and a subdivision, O((p + 1)(q + 1)(p + q)); no allocation beyond two short lists.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    /// let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 1.0)];
    /// let s = NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("a bilinear patch");
    /// let patch = s.exact_patch(Box2::new(Vec2::new(0.25, 0.25), Vec2::new(0.5, 0.75))).expect("one piece");
    /// let (point, ..) = patch.derivatives_at(0.3, 0.6);
    /// assert!(point.dist(s.eval(0.3, 0.6)) < 1e-15);
    /// ```
    pub fn exact_patch(&self, region: Box2) -> Option<Patch> {
        let (pu, pv) = self.single_piece(region)?;
        let mut patch = self.patch(&pu, &pv);
        // The part of a periodic direction lies in the range of the knots; the polynomial is the same over the region.
        patch.region = region;
        Some(patch)
    }

    /// Extract the complete row of Bernstein patches at the given u.
    ///
    /// # Parameters
    /// `u` selects a longitudinal knot interval as in [`KnotVector::span`].
    ///
    /// # Returns
    /// The full patches in order of increasing v, in the knot domain.
    /// At a repeated knot use the interval to its right. At the end of
    /// an open range use the last interval. A periodic u wraps to the
    /// first period with the seam at its beginning.
    ///
    /// # Preconditions
    /// `u` is finite and lies in the knot domain in an open direction.
    ///
    /// # Cost
    /// One span search and one cached control net per transverse span.
    /// The first visit extracts the patch and stores its homogeneous
    /// controls. Iteration over cached patches allocates nothing.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{KnotVector, NurbsSurface};
    /// use pm_numerics::Vec3;
    ///
    /// let basis = KnotVector::clamped_uniform(1, 1).unwrap();
    /// let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::X + Vec3::Y];
    /// let sheet = NurbsSurface::new(basis.clone().into(), basis.into(), points, vec![]).unwrap();
    /// let patch = sheet.patch_row(0.5).next().unwrap();
    /// assert_eq!(patch.region(), sheet.knot_range());
    /// ```
    pub fn patch_row(&self, u: f64) -> impl DoubleEndedIterator<Item = Patch> + '_ {
        let su = self.u_knots.span(self.u_knots.reduce(u));
        self.v_knots
            .intervals()
            .map(move |(sv, _, _)| self.interval_patch(su, sv))
    }

    /// The pieces in u and in v of positive width that `region` meets, where it meets one in each direction and both
    /// are bounded: the one piece of the surface `region` lies in; empty otherwise.
    ///
    /// # Cost
    /// The pieces of both axes over `region`; two short lists.
    fn single_piece(&self, region: Box2) -> Option<(Piece, Piece)> {
        let [au, av] = self.axes();
        let wide = |p: &Piece| {
            let (a, b) = p.part();
            compare_exact(a, b, "the ends of a piece as cut from the range") == Ordering::Less
        };
        let mut along_u = Vec::with_capacity(1);
        au.pieces(region.min.x, region.max.x, |p| {
            if wide(&p) {
                along_u.push(p);
            }
        });
        let mut along_v = Vec::with_capacity(1);
        av.pieces(region.min.y, region.max.y, |p| {
            if wide(&p) {
                along_v.push(p);
            }
        });
        let ([pu], [pv]) = (along_u.as_slice(), along_v.as_slice()) else {
            return None;
        };
        (pu.is_bounded() && pv.is_bounded()).then_some((*pu, *pv))
    }

    /// The control point (i, j), indices of periodic directions taken modulo the count.
    fn point(&self, i: isize, j: isize) -> Vec3 {
        self.points[self.index(i, j)]
    }

    fn weight(&self, i: isize, j: isize) -> f64 {
        if self.weights.is_empty() {
            1.0
        } else {
            self.weights[self.index(i, j)]
        }
    }

    /// Contract the net across a parameter line. The returned function gives the
    /// control at index i along the line, differentiated k times across it, as
    /// a homogeneous numerator and weight. Periodic indices wrap on both axes.
    ///
    /// # Preconditions
    /// `at` is in the knot domain or on a periodic axis. Use k up to `order`,
    /// within the derivative order supported by the transverse basis.
    ///
    /// # Cost
    /// One basis evaluation and O(q) work per requested control of transverse degree q.
    pub(crate) fn line_controls(
        &self,
        axis: ParameterAxis,
        at: f64,
        order: usize,
    ) -> impl Fn(isize, usize) -> (Vec3, f64) + '_ {
        let across = match axis {
            ParameterAxis::U => &self.v_knots,
            ParameterAxis::V => &self.u_knots,
        };
        let basis = across.basis(across.reduce(at), order);
        move |i, k| {
            let mut h = Vec3::ZERO;
            let mut w = 0.0;
            for c in 0..=across.degree() {
                let j = basis.first() + c as isize;
                let (pi, pj) = match axis {
                    ParameterAxis::U => (i, j),
                    ParameterAxis::V => (j, i),
                };
                h = h + self.homogeneous(pi, pj) * basis.at(k, c);
                w += self.weight(pi, pj) * basis.at(k, c);
            }
            (h, w)
        }
    }

    /// The homogeneous control point w · P (P itself if not rational).
    fn homogeneous(&self, i: isize, j: isize) -> Vec3 {
        if self.weights.is_empty() {
            self.point(i, j)
        } else {
            self.point(i, j) * self.weight(i, j)
        }
    }

    fn index(&self, i: isize, j: isize) -> usize {
        let (nu, nv) = (self.u_knots.count(), self.v_knots.count());
        wrapped(i, nu) * nv + wrapped(j, nv)
    }

    /// The control points and weights that make the pieces over the knot interval `su` in u, across the whole of v:
    /// those of index su − p to su in u (p the degree in u), each with every index in v, in that order; the weight 1
    /// where the surface is not rational.
    ///
    /// # Preconditions
    /// `su` is the index of a knot interval in u ([`KnotVector::span`]).
    ///
    /// # Cost
    /// O(1) per control point, no allocation.
    pub(crate) fn row_controls(&self, su: usize) -> impl Iterator<Item = (Vec3, f64)> + '_ {
        let p = self.u_knots.degree() as isize;
        let count = self.v_knots.count() as isize;
        (su as isize - p..=su as isize).flat_map(move |i| {
            (0..count).map(move |j| {
                let at = self.index(i, j);
                (self.points[at], self.weights.get(at).copied().unwrap_or(1.0))
            })
        })
    }

    /// The two directions with the transitions of the extension, without allocation.
    pub(crate) fn axes(&self) -> [Axis<'_>; 2] {
        [
            Axis {
                knots: &self.u_knots,
                transition: self.transitions[0],
            },
            Axis {
                knots: &self.v_knots,
                transition: self.transitions[1],
            },
        ]
    }

    /// ∂u^i ∂v^j S for i ≤ `iu`, j ≤ `jv` with i + j ≤ `total` at (u, v) in the range of the knots (periodic: reduced),
    /// the other entries 0, by the basis functions: not rational S^(k,l) = Σ_r N_r^(k)(u) · (Σ_c N_c^(l)(v) · P_rc),
    /// inner over c, outer over r, each inner sum once for every k; rational first the homogeneous A^(k,l) and w^(k,l),
    /// then S^(k,l) = (A^(k,l) − Σ_{i=1..k} binom(k, i) w^(i,0) S^(k−i,l) − Σ_{j=1..l} binom(l, j) w^(0,j) S^(k,l−j) −
    /// Σ_{i=1..k} binom(k, i) Σ_{j=1..l} binom(l, j) w^(i,j) S^(k−i,l−j)) / w^(0,0) (Piegl–Tiller A4.4), in a fixed
    /// order. Every entry takes only entries of no higher order in u and in v, so the entries asked are those of the
    /// whole table.
    ///
    /// # Preconditions
    /// `iu`, `jv` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// For the degrees p and q: the two bases, (p + 1)(q + 1) control points weighed once per order in v, and p + 1
    /// terms per entry; no allocation.
    fn inside(&self, u: f64, v: f64, iu: usize, jv: usize, total: usize) -> Table {
        let (mut bu, mut bv) = (AxisSample::EMPTY, AxisSample::EMPTY);
        self.sample_into(ParameterAxis::U, u, iu, &mut bu);
        self.sample_into(ParameterAxis::V, v, jv, &mut bv);
        self.combine(&bu, &bv, Orders { u: iu, v: jv, total })
    }

    /// The basis functions of one direction at the parameter `t` of its range (periodic: reduced), with their
    /// derivatives up to `order`, and the places of the control points they weigh.
    ///
    /// # Preconditions
    /// As [`KnotVector::basis`]; `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// One basis, no allocation.
    pub(crate) fn sample(&self, axis: ParameterAxis, t: f64, order: usize) -> AxisSample {
        let mut sample = AxisSample::EMPTY;
        self.sample_into(axis, t, order, &mut sample);
        sample
    }

    /// [`NurbsSurface::sample`] written into `sample`, which a caller keeps in a place of its own instead of moving
    /// the result there.
    ///
    /// # Preconditions
    /// As for [`NurbsSurface::sample`].
    ///
    /// # Cost
    /// As for [`NurbsSurface::sample`], without the copy of the result.
    pub(crate) fn sample_into(&self, axis: ParameterAxis, t: f64, order: usize, sample: &mut AxisSample) {
        let (knots, count) = match axis {
            ParameterAxis::U => (&self.u_knots, self.u_knots.count()),
            ParameterAxis::V => (&self.v_knots, self.v_knots.count()),
        };
        knots.basis_into(t, order, &mut sample.basis);
        let other = match axis {
            ParameterAxis::U => self.v_knots.count(),
            ParameterAxis::V => self.u_knots.count(),
        };
        let (degree, first) = (knots.degree(), sample.basis.first());
        // A place in u is the offset of a row of the array of control points, in v that of a column in a row: the control
        // point of a row and a column is at the sum of the two places.
        for (k, place) in sample.places.iter_mut().enumerate() {
            *place = if k > degree {
                0
            } else {
                let at = wrapped(first + k as isize, count);
                match axis {
                    ParameterAxis::U => at * other,
                    ParameterAxis::V => at,
                }
            };
        }
    }

    /// The table of the derivatives of the orders `orders` at the point whose basis functions in u and v are `bu` and
    /// `bv`; see [`NurbsSurface::inside`].
    ///
    /// # Cost
    /// As [`NurbsSurface::inside`] without the two bases.
    #[inline]
    pub(crate) fn combine(&self, bu: &AxisSample, bv: &AxisSample, orders: Orders) -> Table {
        let mut a = [[Vec3::ZERO; TABLE]; TABLE];
        let mut w = [[0.0; TABLE]; TABLE];
        let highest = orders.v.min(orders.total);
        self.accumulate(bu, orders, |r| self.weigh(bu.places[r], bv, highest), &mut a, &mut w);
        self.finish(&mut a, &w, orders);
        a
    }

    /// The control points of the row at `row` (a place in the array of control points, [`AxisSample::places`] of u)
    /// weighed by the l-th derivatives of the basis functions in v `bv`, at place l for every l up to `highest`:
    /// Σ_c N_c^(l)(v) · P_row,c, the homogeneous point w · P and the weight Σ_c N_c^(l)(v) · w_row,c for a rational
    /// surface (the weight 0 for another); the places above `highest` are 0. Each sum runs over c in ascending order;
    /// a control point is read once for all of them.
    ///
    /// # Preconditions
    /// `highest` ≤ the order of `bv`.
    ///
    /// # Cost
    /// q + 1 control points, each weighed once per order; no allocation.
    #[inline]
    pub(crate) fn weigh(&self, row: usize, bv: &AxisSample, highest: usize) -> Weighed {
        let q = self.v_knots.degree();
        let rational = !self.weights.is_empty();
        let mut weighed = [(Vec3::ZERO, 0.0); TABLE];
        for (c, &column) in bv.places.iter().enumerate().take(q + 1) {
            let at = row + column;
            if rational {
                // The homogeneous control point w · P and its weight.
                let (weight, homogeneous) = (self.weights[at], self.points[at] * self.weights[at]);
                for (l, (inner, inner_w)) in weighed.iter_mut().enumerate().take(highest + 1) {
                    let n = bv.basis.at(l, c);
                    *inner = *inner + homogeneous * n;
                    *inner_w += weight * n;
                }
            } else {
                let point = self.points[at];
                for (l, (inner, _)) in weighed.iter_mut().enumerate().take(highest + 1) {
                    *inner = *inner + point * bv.basis.at(l, c);
                }
            }
        }
        weighed
    }

    /// Adds to the table `a` of the derivatives of the numerator A and to the table `w` of those of the weight w
    /// (rational surfaces only) A^(k,l) = Σ_r N_r^(k)(u) · inner_l(r) and w^(k,l) likewise, for the orders `orders`,
    /// each sum over r in ascending order. `inner(r)` gives the weighed row r for every order l in v at place l
    /// ([`NurbsSurface::weigh`]); it is asked once per r, in ascending order.
    ///
    /// # Preconditions
    /// `a` and `w` are zero, or hold what is to be added to; `inner` gives the orders up to the least of `orders.v` and
    /// `orders.total`.
    ///
    /// # Cost
    /// p + 1 calls of `inner` and p + 1 weighed products per entry.
    #[inline]
    pub(crate) fn accumulate(
        &self,
        bu: &AxisSample,
        orders: Orders,
        inner: impl Fn(usize) -> Weighed,
        a: &mut Table,
        w: &mut [[f64; TABLE]; TABLE],
    ) {
        let Orders { u: iu, v: jv, total } = orders;
        let p = self.u_knots.degree();
        let rational = !self.weights.is_empty();
        let mut rows = [[(Vec3::ZERO, 0.0); TABLE]; MAX_NURBS_DEGREE + 1];
        for (r, row) in rows.iter_mut().enumerate().take(p + 1) {
            *row = inner(r);
        }
        for l in 0..=jv.min(total) {
            // Each entry summed over r in a local, without a store between two of its terms.
            for k in 0..=iu.min(total - l) {
                let (mut sum, mut sum_w) = (a[k][l], w[k][l]);
                for (r, row) in rows.iter().enumerate().take(p + 1) {
                    let (inner, inner_w) = row[l];
                    let n = bu.basis.at(k, r);
                    sum = sum + inner * n;
                    if rational {
                        sum_w += inner_w * n;
                    }
                }
                (a[k][l], w[k][l]) = (sum, sum_w);
            }
        }
    }

    /// Turns the table `a` of the derivatives of the numerator, with the table `w` of those of the weight
    /// ([`NurbsSurface::accumulate`]), into that of the surface: it stays as it is for a surface that is not rational,
    /// otherwise S^(k,l) = (A^(k,l) − Σ_{i=1..k} binom(k, i) w^(i,0) S^(k−i,l) − Σ_{j=1..l} binom(l, j) w^(0,j)
    /// S^(k,l−j) − Σ_{i=1..k} binom(k, i) Σ_{j=1..l} binom(l, j) w^(i,j) S^(k−i,l−j)) / w^(0,0) (Piegl–Tiller A4.4), in
    /// a fixed order. In place: the entries are turned in ascending order of k, then l, and each takes only its own
    /// entry of A and entries of S of no higher order in u and in v, all of them turned before it.
    #[inline]
    pub(crate) fn finish(&self, a: &mut Table, w: &[[f64; TABLE]; TABLE], orders: Orders) {
        if self.weights.is_empty() {
            return;
        }
        let Orders { u: iu, v: jv, total } = orders;
        for k in 0..=iu.min(total) {
            for l in 0..=jv.min(total - k) {
                let mut x = a[k][l];
                for i in 1..=k {
                    x = x - a[k - i][l] * (binomial(k, i) * w[i][0]);
                }
                for j in 1..=l {
                    x = x - a[k][l - j] * (binomial(l, j) * w[0][j]);
                }
                for i in 1..=k {
                    for j in 1..=l {
                        x = x - a[k - i][l - j] * (binomial(k, i) * binomial(l, j) * w[i][j]);
                    }
                }
                a[k][l] = x * (1.0 / w[0][0]);
            }
        }
    }

    /// The derivatives ∂u^i ∂v^j S with i + j ≤ `order` at any (u, v) of the domain: in the range from the basis
    /// functions, beyond it by the extension in u, then in v. With σ the sign of s against the parameter and T the
    /// table at the end: S = T_0 + σ s T_1 + φ T_2, ∂ = T_1 + σ φ′ T_2, ∂² = φ″ T_2, ∂³ = σ φ‴ T_2. At the end of the
    /// range the piece nearer the knots holds. The entries with i + j > `order` have no meaning.
    fn table(&self, u: f64, v: f64, order: usize) -> Table {
        let [au, av] = self.axes();
        let (pu, pv) = (au.place(u), av.place(v));
        let (cu, iu) = match pu {
            Place::Inside(r) => (r, order),
            Place::Beyond(end, _) => (au.end(end), 2),
        };
        let (cv, jv) = match pv {
            Place::Inside(r) => (r, order),
            Place::Beyond(end, _) => (av.end(end), 2),
        };
        let (iu, jv_inside) = (iu.min(MAX_DERIVATIVE_ORDER), jv.min(MAX_DERIVATIVE_ORDER));
        // In the range only the derivatives asked; the extension across a side takes those up to the second order
        // across it with every order along it.
        let total = match (pu, pv) {
            (Place::Inside(_), Place::Inside(_)) => order.min(MAX_DERIVATIVE_ORDER),
            _ => iu + jv_inside,
        };
        let mut t = self.inside(cu, cv, iu, jv_inside, total);
        if let Place::Beyond(end, s) = pu {
            let f = fade(s, au.ell(end));
            let sigma = end.sign();
            let old = t;
            for j in 0..=jv {
                t[0][j] = old[0][j] + old[1][j] * (sigma * s) + old[2][j] * f[0];
                t[1][j] = old[1][j] + old[2][j] * (sigma * f[1]);
                t[2][j] = old[2][j] * f[2];
                t[3][j] = old[2][j] * (sigma * f[3]);
            }
        }
        if let Place::Beyond(end, s) = pv {
            let f = fade(s, av.ell(end));
            let sigma = end.sign();
            let old = t;
            for row in t.iter_mut().zip(old.iter()).take(order + 1) {
                let (new, old) = row;
                new[0] = old[0] + old[1] * (sigma * s) + old[2] * f[0];
                new[1] = old[1] + old[2] * (sigma * f[1]);
                new[2] = old[2] * f[2];
                new[3] = old[2] * (sigma * f[3]);
            }
        }
        t
    }

    /// The piece of the knot intervals `su` × `sv` in Bernstein form, homogeneous if rational: extracted on first use
    /// ([`NurbsSurface::extracted_patch`]) and kept ([`KeptSpan`]), so that every later bound that meets the piece
    /// copies it.
    ///
    /// # Cost
    /// The first time the extraction and an allocation of 32 bytes per point; afterwards a copy of the points.
    fn interval_patch(&self, su: usize, sv: usize) -> Patch {
        let (p, q) = (self.u_knots.degree(), self.v_knots.degree());
        let rational = self.is_rational();
        let region = Box2::new(
            Vec2::new(self.u_knots.knot(su as isize), self.v_knots.knot(sv as isize)),
            Vec2::new(self.u_knots.knot(su as isize + 1), self.v_knots.knot(sv as isize + 1)),
        );
        let kept = self.kept_interval(su, sv).bernstein.get_or_build(|| {
            let extracted = self.extracted_patch(su, sv, region);
            let count = (p + 1) * (q + 1);
            (0..count)
                .map(|at| (extracted.points[at], extracted.weights[at]))
                .collect()
        });
        let mut patch = Patch::new(p, q, region, rational);
        patch.weights_only_across = self.weights_only_across;
        for (at, &(point, weight)) in kept.iter().enumerate() {
            patch.points[at] = point;
            patch.weights[at] = weight;
        }
        patch
    }

    /// The piece of the knot intervals `su` × `sv` over `region` (their rectangle) in Bernstein form, extracted from the
    /// control points: first in v for each of the p + 1 rows of control points, then in u for each of the q + 1
    /// results; homogeneous if rational.
    ///
    /// # Cost
    /// p + 1 extractions of degree q and q + 1 of degree p, on the stack.
    fn extracted_patch(&self, su: usize, sv: usize, region: Box2) -> Patch {
        let (p, q) = (self.u_knots.degree(), self.v_knots.degree());
        let mut patch = Patch::new(p, q, region, self.is_rational());
        self.extract_into(su, sv, &mut patch);
        patch
    }

    /// The coefficients of [`NurbsSurface::extracted_patch`] written into `patch`, which keeps its region: the same
    /// patch, without the building of a patch of its own per piece.
    ///
    /// # Preconditions
    /// `patch` has the degrees and the rationality of the surface, and the region of the knot intervals `su` × `sv`
    /// (or the region it is to be given by the caller).
    ///
    /// # Cost
    /// As [`NurbsSurface::extracted_patch`], without the allocation of the patch (4.6 KB for the largest).
    fn extract_into(&self, su: usize, sv: usize, patch: &mut Patch) {
        let (p, q) = (self.u_knots.degree(), self.v_knots.degree());
        let rational = self.is_rational();
        patch.weights_only_across = self.weights_only_across;
        let first = su as isize - p as isize;
        // The p + 1 rows of control points the piece reads, each extracted along v; the others are not built.
        let mut rows: [Option<Segment<Vec3>>; MAX_NURBS_DEGREE + 1] = [const { None }; MAX_NURBS_DEGREE + 1];
        for (r, row) in rows.iter_mut().enumerate().take(p + 1) {
            let i = first + r as isize;
            *row = Some(Segment::extracted(
                &self.v_knots,
                sv,
                |j| self.homogeneous(i, j),
                |j| self.weight(i, j),
                rational,
            ));
        }
        let row = |i: isize| {
            rows[(i - first) as usize]
                .as_ref()
                .expect("the rows of the piece are extracted")
        };
        for l in 0..=q {
            let column = Segment::extracted(&self.u_knots, su, |i| row(i).points[l], |i| row(i).weights[l], rational);
            for k in 0..=p {
                let at = patch.index(k, l);
                patch.points[at] = column.points[k];
                patch.weights[at] = column.weights[k];
            }
        }
    }

    /// The data of the side at `end` across the direction `across` (0: the side is in u) along the knot interval `span`
    /// of the other direction ([`NurbsSurface::side_data`]), computed on first use and kept ([`KeptSide`]), so that
    /// every later piece of the extension along that interval takes them.
    ///
    /// # Preconditions
    /// The direction is not periodic; `span` is a knot interval of the other direction.
    ///
    /// # Cost
    /// The first time that of [`NurbsSurface::side_data`] and an allocation of 80 bytes per coefficient; afterwards
    /// O(1).
    fn kept_side(&self, across: usize, end: End, span: usize) -> &KeptSide {
        let side = 2 * across + end.index();
        let along = if across == 0 { &self.v_knots } else { &self.u_knots };
        let table = self.sides[side].get_or_build(|| (0..along.knots().len()).map(|_| Cache::new()).collect());
        table[span].get_or_build(|| {
            let (data, weight, degree) = self.side_data(across, end, span);
            KeptSide {
                data: (0..=degree).map(|l| [data[0][l], data[1][l], data[2][l]]).collect(),
                weights: weight[..=degree].into(),
                degree,
                transition: KeptHigher::default(),
            }
        })
    }

    /// The data of a side (B, D, E) as polynomials along a knot interval `span` of the other direction, in Bernstein
    /// form, with their common weight: not rational B = H, D = σ H_u, E = H_uu of degree q with weight 1; rational the
    /// numerators over w³, B w³ = H w², D w³ = σ (w H_u − w_u H) w, E w³ = w² H_uu − w w_uu H − 2 w w_u H_u + 2 w_u² H,
    /// of degree 3q, with the weight w³. H, H_u, H_uu and w, w_u, w_uu are the homogeneous point and its derivatives
    /// across the side (`across` 0: the side is in u) at the side, as B-splines along it.
    fn side_data(
        &self,
        across: usize,
        end: End,
        span: usize,
    ) -> ([[Vec3; SIDE_CAPACITY]; 3], [f64; SIDE_CAPACITY], usize) {
        let (cross_knots, along_knots) = if across == 0 {
            (&self.u_knots, &self.v_knots)
        } else {
            (&self.v_knots, &self.u_knots)
        };
        let (lo, hi) = cross_knots.range();
        let at = if end == End::Max { hi } else { lo };
        let basis = cross_knots.basis(at, 2);
        let p = cross_knots.degree();
        let rational = self.is_rational();
        let sigma = end.sign();
        let flip = |r: isize, c: isize| if across == 0 { (r, c) } else { (c, r) };
        let combine = |k: usize, c: isize| {
            let mut h = Vec3::ZERO;
            for r in 0..=p {
                let (i, j) = flip(basis.first() + r as isize, c);
                h = h + self.homogeneous(i, j) * basis.at(k, r);
            }
            h
        };
        let combine_w = |k: usize, c: isize| {
            let mut w = 0.0;
            for r in 0..=p {
                let (i, j) = flip(basis.first() + r as isize, c);
                w += self.weight(i, j) * basis.at(k, r);
            }
            w
        };
        let h: [Segment<Vec3>; 3] =
            std::array::from_fn(|k| Segment::extracted(along_knots, span, |c| combine(k, c), |_| 1.0, false));
        let q = along_knots.degree();
        let mut out = [[Vec3::ZERO; SIDE_CAPACITY]; 3];
        let mut weight = [1.0; SIDE_CAPACITY];
        if !rational {
            out[0][..=q].copy_from_slice(&h[0].points[..=q]);
            out[2][..=q].copy_from_slice(&h[2].points[..=q]);
            for (slot, &p) in out[1].iter_mut().zip(&h[1].points[..=q]) {
                *slot = p * sigma;
            }
            return (out, weight, q);
        }
        let w: [Segment<f64>; 3] =
            std::array::from_fn(|k| Segment::extracted(along_knots, span, |c| combine_w(k, c), |_| 1.0, false));
        let n = q + 1;
        let (h0, h1, h2) = (&h[0].points[..n], &h[1].points[..n], &h[2].points[..n]);
        let (w0, w1, w2) = (&w[0].points[..n], &w[1].points[..n], &w[2].points[..n]);
        // Products of two factors of degree q (2q), then with the third (3q).
        let mut ww = [0.0; SIDE_CAPACITY];
        bernstein_product(w0, w0, &mut ww);
        let mut w0w1 = [0.0; SIDE_CAPACITY];
        bernstein_product(w0, w1, &mut w0w1);
        let mut w0w2 = [0.0; SIDE_CAPACITY];
        bernstein_product(w0, w2, &mut w0w2);
        let mut w1w1 = [0.0; SIDE_CAPACITY];
        bernstein_product(w1, w1, &mut w1w1);
        let m = 2 * q + 1;
        bernstein_product(&ww[..m], w0, &mut weight);
        let mut term = [Vec3::ZERO; SIDE_CAPACITY];
        // B w³ = H w².
        bernstein_product(&ww[..m], h0, &mut out[0]);
        // D w³ = σ (w H_u − w_u H) w = σ (w² H_u − w w_u H).
        bernstein_product(&ww[..m], h1, &mut out[1]);
        bernstein_product(&w0w1[..m], h0, &mut term);
        for l in 0..=3 * q {
            out[1][l] = (out[1][l] - term[l]) * sigma;
        }
        // E w³ = w² H_uu − w w_uu H − 2 w w_u H_u + 2 w_u² H.
        bernstein_product(&ww[..m], h2, &mut out[2]);
        bernstein_product(&w0w2[..m], h0, &mut term);
        for l in 0..=3 * q {
            out[2][l] = out[2][l] - term[l];
        }
        bernstein_product(&w0w1[..m], h1, &mut term);
        for l in 0..=3 * q {
            out[2][l] = out[2][l] - term[l] * 2.0;
        }
        bernstein_product(&w1w1[..m], h0, &mut term);
        for l in 0..=3 * q {
            out[2][l] = out[2][l] + term[l] * 2.0;
        }
        (out, weight, 3 * q)
    }

    /// A piece of the extension across one direction (`across` 0: in u) along the knot interval `span` of the other:
    /// the rows of the extension applied to the data of the side.
    fn edge_patch(&self, across: usize, piece: &Piece, span: usize) -> Patch {
        let axes = self.axes();
        let axis = &axes[across];
        let end = match piece.kind {
            Kind::Transition(e) | Kind::Ray(e) => e,
            Kind::Interval(_) => unreachable!("an edge piece lies in the extension"),
        };
        let (rows, count) = extension_rows(piece.kind, piece, axis);
        let side = self.kept_side(across, end, span);
        let degree = side.degree;
        let along_knots = if across == 0 { &self.v_knots } else { &self.u_knots };
        let (a0, a1) = (along_knots.knot(span as isize), along_knots.knot(span as isize + 1));
        let (c0, c1) = whole_span(axis, piece);
        let rational = self.is_rational();
        let (du, dv, region) = if across == 0 {
            (count - 1, degree, Box2::new(Vec2::new(c0, a0), Vec2::new(c1, a1)))
        } else {
            (degree, count - 1, Box2::new(Vec2::new(a0, c0), Vec2::new(a1, c1)))
        };
        let mut patch = Patch::new(du, dv, region, rational);
        for (k, row) in rows.iter().enumerate().take(count) {
            for (l, (data, &weight)) in side.data.iter().zip(side.weights.iter()).enumerate() {
                let value = data[0] * row[0] + data[1] * row[1] + data[2] * row[2];
                let at = if across == 0 {
                    patch.index(k, l)
                } else {
                    patch.index(l, k)
                };
                patch.points[at] = value;
                patch.weights[at] = weight;
            }
        }
        patch
    }

    /// A corner of two extensions: a polynomial in both parameters with the derivatives T_ij (i, j ≤ 2) at the corner
    /// as fixed vectors, the rows of each extension applied to (T_0j, σ T_1j, T_2j) and (T_i0, σ T_i1, T_i2). Not
    /// rational, even for a rational surface.
    fn corner_patch(&self, pu: &Piece, pv: &Piece) -> Patch {
        let [au, av] = self.axes();
        let (eu, ev) = match (pu.kind, pv.kind) {
            (Kind::Transition(a) | Kind::Ray(a), Kind::Transition(b) | Kind::Ray(b)) => (a, b),
            _ => unreachable!("a corner lies in both extensions"),
        };
        let t = self.inside(au.end(eu), av.end(ev), 2, 2, 4);
        let (ru, nu) = extension_rows(pu.kind, pu, &au);
        let (rv, nv) = extension_rows(pv.kind, pv, &av);
        let mut patch = Patch::new(nu - 1, nv - 1, self.whole_region(pu, pv), false);
        let (su, sv) = (eu.sign(), ev.sign());
        let signed = |row: &[f64; 3], sign: f64| [row[0], row[1] * sign, row[2]];
        for (k, row_u) in ru.iter().enumerate().take(nu) {
            let fu = signed(row_u, su);
            for (l, row_v) in rv.iter().enumerate().take(nv) {
                let fv = signed(row_v, sv);
                let mut x = Vec3::ZERO;
                for (i, t_i) in t.iter().enumerate().take(3) {
                    for (j, &t_ij) in t_i.iter().enumerate().take(3) {
                        x = x + t_ij * (fu[i] * fv[j]);
                    }
                }
                let at = patch.index(k, l);
                patch.points[at] = x;
            }
        }
        patch
    }

    /// The values kept for the pair of knot intervals the pieces `pu` × `pv` are ([`KeptSpan`]), where each is a whole
    /// knot interval; nothing for a piece the region cuts, a transition or a ray, whose values are computed as they
    /// are asked.
    ///
    /// # Cost
    /// O(1); the first call allocates the table, 288 bytes per pair of knots.
    fn kept(&self, pu: &Piece, pv: &Piece) -> Option<&KeptSpan> {
        let [au, av] = self.axes();
        let whole = |axis: &Axis, piece: &Piece| match piece.kind {
            Kind::Interval(s) => {
                let (lo, hi) = piece.part();
                let (from, to) = whole_span(axis, piece);
                equal_exact(
                    &[lo, hi],
                    &[from, to],
                    "the part of a piece against its knot interval: only the same values are the whole interval",
                )
                .then_some(s)
            }
            Kind::Transition(_) | Kind::Ray(_) => None,
        };
        let (su, sv) = (whole(&au, pu)?, whole(&av, pv)?);
        Some(self.kept_interval(su, sv))
    }

    /// The hulls of the pieces over `region`, united; unbounded where a ray reaches to infinity.
    ///
    /// # Cost
    /// The points of the patches of the pieces, for whole pieces only at the first ask ([`NurbsSurface::kept_hull`]).
    fn hull_box(&self, region: Box2) -> Box3 {
        let [au, av] = self.axes();
        let mut b = Box3::empty();
        let mut unbounded = false;
        au.pieces(region.min.x, region.max.x, |pu| {
            av.pieces(region.min.y, region.max.y, |pv| {
                if !pu.is_bounded() || !pv.is_bounded() {
                    unbounded = true;
                    return;
                }
                let hull = || Box3::from_points(self.patch(&pu, &pv).hull());
                b = b.union(&match self.kept_hull(&pu, &pv) {
                    Some(kept) => *kept.get_or_build(hull),
                    None => hull(),
                });
            });
        });
        if unbounded {
            let inf = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            return Box3::new(inf * -1.0, inf);
        }
        b
    }

    /// Where the box of the Bézier points of the pieces `pu` × `pv` is kept: for a pair of whole knot intervals with
    /// its values ([`KeptSpan::hull`]), for a pair of the parts the spans divide the intervals into likewise
    /// ([`KeptSpan::parts`]); nowhere for any other piece, one the region cuts elsewhere, a transition or a ray.
    ///
    /// # Cost
    /// O(parts per interval); the first call for a pair of intervals allocates its table of parts.
    fn kept_hull(&self, pu: &Piece, pv: &Piece) -> Option<&Cache<Box3>> {
        if let Some(kept) = self.kept(pu, pv) {
            return Some(&kept.hull);
        }
        let [au, av] = self.axes();
        let ((su, i), (sv, j)) = (part_of_interval(&au, pu)?, part_of_interval(&av, pv)?);
        let (mu, mv) = (au.knots.parts_per_interval(), av.knots.parts_per_interval());
        let parts = self
            .kept_interval(su, sv)
            .parts
            .get_or_build(|| (0..mu * mv).map(|_| Cache::new()).collect());
        Some(&parts[i * mv + j])
    }

    /// The region over which [`NurbsSurface::whole_patch`] lays the pieces `pu` × `pv` ([`whole_span`] per direction).
    fn whole_region(&self, pu: &Piece, pv: &Piece) -> Box2 {
        let [au, av] = self.axes();
        let ((u0, u1), (v0, v1)) = (whole_span(&au, pu), whole_span(&av, pv));
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    /// The bounds of the higher derivatives of the whole pieces `pu` × `pv` ([`Patch::higher_derivative_bounds`]), of
    /// the fourth order only where `fourth` asks them. Where the whole piece does not depend on the region, they are
    /// kept with the data it is made of: for a pair of knot intervals in [`KeptSpan`], for a transition along a knot
    /// interval in [`KeptSide`]. Those of a corner and of a ray, whose patch lies over its part, are computed as asked.
    ///
    /// # Preconditions
    /// Both pieces are bounded.
    ///
    /// # Cost
    /// O(1) where kept; otherwise that of the patch and its bounds.
    fn whole_higher_bounds(&self, pu: &Piece, pv: &Piece, fourth: bool) -> HigherDerivativeBounds {
        let of = |fourth: bool| self.whole_patch(pu, pv).higher_derivative_bounds(fourth);
        let kept = match (pu.kind, pv.kind) {
            (Kind::Interval(su), Kind::Interval(sv)) => Some(&self.kept_interval(su, sv).higher),
            (Kind::Interval(su), Kind::Transition(end)) => Some(&self.kept_side(1, end, su).transition),
            (Kind::Transition(end), Kind::Interval(sv)) => Some(&self.kept_side(0, end, sv).transition),
            (Kind::Ray(_), _) | (_, Kind::Ray(_)) | (Kind::Transition(_), Kind::Transition(_)) => None,
        };
        match kept {
            Some(kept) => kept.get_or_build(fourth, of),
            None => of(fourth),
        }
    }

    /// The values kept for the pair of knot intervals that start at the knots `su` and `sv` ([`KeptSpan`]).
    ///
    /// # Preconditions
    /// `su` and `sv` are knot intervals of the surface.
    ///
    /// # Cost
    /// O(1); the first call allocates the table, 288 bytes per pair of knots.
    fn kept_interval(&self, su: usize, sv: usize) -> &KeptSpan {
        let across = self.v_knots.knots().len();
        let table = self.spans.get_or_build(|| {
            (0..self.u_knots.knots().len() * across)
                .map(|_| KeptSpan::default())
                .collect()
        });
        &table[su * across + sv]
    }

    /// The piece of the surface over the pieces `pu` × `pv` in Bernstein form, cut to their parts.
    ///
    /// # Preconditions
    /// Both pieces are bounded.
    fn patch(&self, pu: &Piece, pv: &Piece) -> Patch {
        self.whole_patch(pu, pv).subdivided(part_of(pu, pv))
    }

    /// The piece of the surface over the pieces `pu` × `pv` in Bernstein form, whole: over the knot intervals (or the
    /// parts of the extension) that hold their parts.
    ///
    /// # Preconditions
    /// Both pieces are bounded.
    fn whole_patch(&self, pu: &Piece, pv: &Piece) -> Patch {
        assert!(
            pu.is_bounded() && pv.is_bounded(),
            "a patch of bounded pieces, got {pu:?} × {pv:?}"
        );
        match (pu.kind, pv.kind) {
            (Kind::Interval(su), Kind::Interval(sv)) => self.interval_patch(su, sv),
            (Kind::Interval(su), _) => self.edge_patch(1, pv, su),
            (_, Kind::Interval(sv)) => self.edge_patch(0, pu, sv),
            _ => self.corner_patch(pu, pv),
        }
    }

    /// The sides with a pole that the patch touches, for dividing out the factor of the pole.
    fn touched_poles(&self, patch: &Patch) -> [bool; 4] {
        let (ulo, uhi) = self.u_knots.range();
        let (vlo, vhi) = self.v_knots.range();
        let r = patch.region;
        // A patch touches a pole where its side is the end of the knots, taken from it: the factor of the pole is
        // divided out only where it vanishes there.
        let at = |side: f64, end: f64| {
            compare_exact(side, end, "a side of a patch cut at the end of the knots is that end") == Ordering::Equal
        };
        [
            self.pole(0) && at(r.min.x, ulo),
            self.pole(1) && at(r.max.x, uhi),
            self.pole(2) && at(r.min.y, vlo),
            self.pole(3) && at(r.max.y, vhi),
        ]
    }

    /// The coefficients of the numerator of the normal over the pieces.
    fn normals(&self, patch: &Patch) -> NormalBuffer {
        let poles = self.touched_poles(patch);
        let mut normals = patch.normal_coefficients(poles);
        for side in SurfaceSide::ALL {
            if poles[side.index()] && self.second_order_poles[side.index()] {
                normals.divide_pole(side);
            }
        }
        normals
    }

    /// The coefficients of the numerator of the normal over the parts of the pieces `pu` × `pv`: those over the whole
    /// pieces ([`NurbsSurface::whole_patch`]) cut to the parts ([`NormalBuffer::cut`]). A part of no width in one
    /// direction, the line along which an edge of a face runs, so has the normals along it.
    ///
    /// # Parameters
    /// - `pu`: the piece in u.
    /// - `pv`: the piece in v.
    ///
    /// # Preconditions
    /// Both pieces are bounded.
    ///
    /// # Cost
    /// The numerator of the whole pieces and a cut of it, O(degree³) after the numerator.
    fn part_normals(&self, pu: &Piece, pv: &Piece) -> NormalBuffer {
        let whole = self.whole_patch(pu, pv);
        self.normals(&whole).cut(whole.region, part_of(pu, pv))
    }

    /// Checks the regularity of every pair of knot intervals, halving where unproven. Extracts each piece without
    /// keeping it: a surface is checked once when it is made, and only the pieces later bounds meet are kept.
    ///
    /// A pair of knot intervals is not proven where `previous` has the same knots, the same poles and the same control
    /// points and weights over the pair: its piece is the same polynomial, so `previous`, regular by its invariant, has
    /// the proof.
    ///
    /// The differences of control points can prove an interval pair directly ([`Self::net_proves_regular`]).
    /// The remaining proofs run side by side on the threads of the pool ([`pm_trace::map_slots_until`]), up
    /// to the first that fails in their order, whose failure is that of the pieces one after the other.
    fn check_regular(&self, previous: Option<&NurbsSurface>) -> Result<(), NurbsError> {
        let known = previous.filter(|known| {
            self.u_knots == known.u_knots
                && self.v_knots == known.v_knots
                && (0..4).all(|side| self.pole(side) == known.pole(side))
                && self.second_order_poles == known.second_order_poles
                && self.weights.is_empty() == known.weights.is_empty()
        });
        let pieces: Vec<(usize, usize, Box2)> = self
            .u_knots
            .intervals()
            .flat_map(|(su, u0, u1)| {
                self.v_knots
                    .intervals()
                    .map(move |(sv, v0, v1)| (su, sv, Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))))
            })
            .filter(|&(su, sv, _)| !known.is_some_and(|known| self.same_over(known, su, sv)))
            .filter(|&(su, sv, _)| !self.net_proves_regular(su, sv))
            .collect();
        let proven = pm_trace::map_slots_until(
            pm_trace::Module::Geometry,
            &pieces,
            |&(su, sv, region)| self.prove_interval_pair(su, sv, region),
            Result::is_err,
        );
        proven.into_iter().collect()
    }

    /// Prove regularity by the normal coefficients of the full patch over two knot intervals.
    ///
    /// # Preconditions
    /// `region` spans the nonempty knot intervals `su` and `sv`.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where subdivision cannot certify a regular normal.
    fn prove_interval_pair(&self, su: usize, sv: usize, region: Box2) -> Result<(), NurbsError> {
        let mut patch = Patch::new(self.u_knots.degree(), self.v_knots.degree(), region, self.is_rational());
        self.extract_into(su, sv, &mut patch);
        self.prove_regular(&patch, 0)
    }

    /// Whether one component of the normal keeps a strict sign over the knot intervals
    /// `su` × `sv` by the control net alone. On a polynomial Surface each partial derivative is
    /// a nonnegative combination of forward differences in its direction with at least one
    /// positive coefficient. A cross product of their two interval hulls that excludes zero proves
    /// regularity. A rational Surface, a collapsed boundary or an inconclusive hull needs the
    /// proof over the extracted patch.
    ///
    /// # Preconditions
    /// Both indices denote nonempty knot intervals.
    ///
    /// # Cost
    /// O(pq) differences for degrees p and q. No allocation.
    fn net_proves_regular(&self, su: usize, sv: usize) -> bool {
        if self.is_rational() {
            return false;
        }
        let (p, q) = (self.u_knots.degree(), self.v_knots.degree());
        let hull = |di: usize, dj: usize| {
            let steps = Box3::from_points((0..=p - di).flat_map(|i| {
                (0..=q - dj).map(move |j| {
                    let row = su as isize - p as isize + i as isize;
                    let col = sv as isize - q as isize + j as isize;
                    self.point(row + di as isize, col + dj as isize) - self.point(row, col)
                })
            }));
            // Each coordinate is rounded once by subtraction. Enclose the extreme differences
            // by the adjacent floats before multiplying the intervals.
            std::array::from_fn(|k| Range::new(steps.min.component(k).next_down(), steps.max.component(k).next_up()))
        };
        pm_numerics::cross_of_ranges(hull(1, 0), hull(0, 1)).iter().any(|axis| {
            compare_exact(
                axis.lo(),
                0.0,
                "an outward lower bound strictly above zero proves a positive component",
            ) == Ordering::Greater
                || compare_exact(
                    axis.hi(),
                    0.0,
                    "an outward upper bound strictly below zero proves a negative component",
                ) == Ordering::Less
        })
    }

    /// Whether the control points and weights that make the piece over the knot intervals `su` × `sv` (those of index
    /// su − p to su in u and sv − q to sv in v) are the same, to the bit, in `other`.
    ///
    /// # Preconditions
    /// `other` has the knots, and so the count of control points, of this surface, and weights where this one has.
    fn same_over(&self, other: &NurbsSurface, su: usize, sv: usize) -> bool {
        let (p, q) = (self.u_knots.degree() as isize, self.v_knots.degree() as isize);
        let rational = self.is_rational();
        (0..=p).all(|r| {
            (0..=q).all(|c| {
                let at = self.index(su as isize - p + r, sv as isize - q + c);
                equal_exact(
                    &self.points[at],
                    &other.points[at],
                    "control points as given: the same bits make the same piece, which keeps its proof",
                ) && (!rational
                    || equal_exact(
                        &self.weights[at],
                        &other.weights[at],
                        "weights as given: the same bits make the same piece, which keeps its proof",
                    ))
            })
        })
    }

    /// Proves a patch regular: the coefficients of the numerator of its normal are non-zero and lie in a cone below
    /// π/2, or its four quarters are regular, down to [`REGULARITY_MAX_DEPTH`].
    fn prove_regular(&self, patch: &Patch, depth: usize) -> Result<(), NurbsError> {
        let normals = self.normals(patch);
        let present = normals.coefficients().all(|c| {
            compare_exact(
                c.dot(c),
                0.0,
                "a squared length as computed: only a coefficient of length 0 is missing",
            ) == Ordering::Greater
        });
        if present && !normals.cone().is_all() {
            return Ok(());
        }
        let middle = patch.region.center();
        if depth == REGULARITY_MAX_DEPTH {
            return Err(NurbsError::Singular(middle));
        }
        for quarter in patch.region.quarters() {
            self.prove_regular(&patch.subdivided(quarter), depth + 1)?;
        }
        Ok(())
    }

    /// The regular range, computed once (see the module).
    pub fn regular_range(&self) -> RegularRange {
        *self.regular.get_or_build(|| self.compute_regular_range())
    }

    /// The regular range by the rule of the module: per continued side the smaller of its reach alone and ρ widths of
    /// its direction, ρ the largest for which the box of all of them is regular.
    ///
    /// # Cost
    /// The proofs of the four sides alone (at most four calls of [`NurbsSurface::side_length`]); where the box of those
    /// is regular nothing more, otherwise the proof of a box per ρ tried, a few doublings and ten halvings, each proof
    /// asking only the pieces it has not proven for this surface before.
    fn compute_regular_range(&self) -> RegularRange {
        let axes = self.axes();
        let mut memo = ProofMemo::new();
        let widths = [0, 1].map(|d| {
            let (lo, hi) = axes[d].range();
            hi - lo
        });
        let mut alone = [0.0; 4];
        for across in 0..2 {
            let (lo, hi) = axes[1 - across].range();
            let mut along = Vec::new();
            axes[1 - across].intervals(lo, hi, 0.0, 0.0, &mut |p| along.push(p));
            for end in [End::Min, End::Max] {
                let side = 2 * across + end.index();
                if axes[across].transition[end.index()].is_some() {
                    alone[side] = self.side_length(across, end, &along, &mut memo);
                }
            }
        }
        if self.box_is_regular(&alone, &alone, &mut memo) {
            return RegularRange { length: alone };
        }
        let reach_at = |rho: f64| {
            std::array::from_fn(|side| {
                smaller_exact(
                    alone[side],
                    rho * widths[side / 2],
                    "the reach of a side alone against ρ widths of its direction, the smaller of which it keeps; a tie is either",
                )
            })
        };
        // The empty box is regular. ρ is searched from the widest reach a side has alone, or from one width where none
        // ends: doubled while the box is regular, up to where the range of the knots is below the resolution of a
        // parameter, then halved between the largest regular and the smallest unproven ρ as often as a piece is halved
        // in a proof, to a thousandth of ρ.
        let none = |r: f64| compare_parameters(r, 0.0) == Comparison::Within;
        let mut unproven = (0..4)
            .filter(|&side| alone[side].is_finite() && !none(alone[side]))
            .map(|side| alone[side] / widths[side / 2])
            .reduce(|a, b| {
                larger_exact(
                    a,
                    b,
                    "the reaches of the sides alone in widths, the largest of which the search starts from; a tie is either",
                )
            })
            .unwrap_or(1.0);
        let mut regular = 0.0;
        while self.box_is_regular(&reach_at(unproven), &alone, &mut memo) {
            regular = unproven;
            unproven *= 2.0;
            if compare_parameters(unproven, MOST_WIDTHS) == Comparison::Greater {
                return RegularRange {
                    length: reach_at(regular),
                };
            }
        }
        while !same_parameter(regular, unproven)
            && compare_with_tolerance(unproven, regular, regular * PROOF_PRECISION) == Comparison::Greater
        {
            let middle = (regular + unproven) / 2.0;
            if self.box_is_regular(&reach_at(middle), &alone, &mut memo) {
                regular = middle;
            } else {
                unproven = middle;
            }
        }
        RegularRange {
            length: reach_at(regular),
        }
    }

    /// Whether the box that reaches `reach[i]` beyond the range of the knots at side i (in the order of
    /// [`SurfaceSide`]) is proven regular: the sides of one direction along the range of the other as the box
    /// continues it, corners included, in either order of the directions. `alone` holds the reaches of the sides
    /// alone. A side that reaches its own end is proven up to that end and not at it (there the numerator of the
    /// normal ends unproven, or vanishes in a fold), so the box is proven where it is proven a hair inside that end
    /// ([`PROOF_PRECISION`]): the end is the supremum of what is proven.
    ///
    /// # Cost
    /// One proof per continued side of the second direction, again for the other order where the first does not hold.
    fn box_is_regular(&self, reach: &[f64; 4], alone: &[f64; 4], memo: &mut ProofMemo) -> bool {
        let none = |r: f64| compare_parameters(r, 0.0) == Comparison::Within;
        let proved: [f64; 4] = std::array::from_fn(|i| {
            let at_its_end = alone[i].is_finite() && compare_parameters(reach[i], alone[i]) != Comparison::Less;
            if at_its_end {
                reach[i] * (1.0 - PROOF_PRECISION)
            } else {
                reach[i]
            }
        });
        (0..2).any(|first| {
            let axes = self.axes();
            let (lo, hi) = axes[first].range();
            let (from, to) = if axes[first].knots.is_periodic() {
                (lo, hi)
            } else {
                (lo - proved[2 * first], hi + proved[2 * first + 1])
            };
            let mut along = Vec::new();
            axes[first].pieces(from, to, |p| along.push(p));
            [End::Min, End::Max].into_iter().all(|end| {
                let asked = proved[2 * (1 - first) + end.index()];
                // A side that is not continued, or reaches nothing, has nothing to prove.
                none(asked)
                    || compare_parameters(self.side_length(1 - first, end, &along, memo), asked) != Comparison::Less
            })
        })
    }

    /// How far the extension across one direction (`across` 0: in u) at `end` is regular along the pieces `along` of
    /// the other direction, in s from the end of the range: the least of the reaches along each piece, which depend on
    /// the piece alone and are kept in `memo` for the next proof of the same surface.
    fn side_length(&self, across: usize, end: End, along: &[Piece], memo: &mut ProofMemo) -> f64 {
        let mut length = f64::INFINITY;
        for piece in along {
            let key = (
                across,
                end.index(),
                match piece.kind {
                    Kind::Interval(span) => (0, span),
                    Kind::Transition(at) => (1, at.index()),
                    Kind::Ray(at) => (2, at.index()),
                },
                [piece.lo, piece.hi, piece.turn, piece.shift].map(total_order_key),
            );
            let reach = *memo.entry(key).or_insert_with(|| self.piece_reach(across, end, piece));
            length = smaller_exact(
                length,
                reach,
                "reaches along the pieces of one side, the shortest of which bounds it; a tie changes nothing",
            );
        }
        length
    }

    /// How far the extension across one direction at `end` is regular along one piece of the other direction, in s
    /// from the end of the range; unlimited where the piece is proven everywhere.
    fn piece_reach(&self, across: usize, end: End, piece: &Piece) -> f64 {
        let axes = self.axes();
        let axis = &axes[across];
        let e = axis.end(end);
        let l = axis.ell(end);
        let sigma = end.sign();
        let bounded = piece.is_bounded();
        let rep = piece.representative();
        // The normal at the side, in the middle of the piece (at its finite end if it is unbounded).
        let middle = if bounded {
            (piece.lo + piece.hi) / 2.0
        } else if piece.lo.is_finite() {
            piece.lo
        } else {
            piece.hi
        };
        let at = |s: f64| {
            if across == 0 {
                (e + sigma * s, middle)
            } else {
                (middle, e + sigma * s)
            }
        };
        let (mu, mv) = at(0.0);
        let m = self.normal(mu, mv);
        let transition = Piece {
            kind: Kind::Transition(end),
            lo: smaller_exact(
                e,
                e + sigma * l,
                "ends of a transition in either order, ordered; a tie changes nothing",
            ),
            hi: larger_exact(
                e,
                e + sigma * l,
                "ends of a transition in either order, ordered; a tie changes nothing",
            ),
            turn: 0.0,
            shift: 0.0,
        };
        let pair = |across_piece: &Piece| {
            if across == 0 {
                (*across_piece, rep)
            } else {
                (rep, *across_piece)
            }
        };
        let (pu, pv) = pair(&transition);
        let patch = self.patch(&pu, &pv);
        let start = |region: Box2| {
            let (a, b) = if across == 0 {
                (region.min.x, region.max.x)
            } else {
                (region.min.y, region.max.y)
            };
            if end == End::Max { a - e } else { e - b }
        };
        if bounded {
            if let Some(s) = self.unproven(&patch, m, ParameterAxis::ALL[across], &start) {
                return s;
            }
        } else if !self.linear_positive(&patch, m, 1 - across, piece) {
            return 0.0;
        }
        // The ray, over one unit of s after the transition: linear in s.
        let ray = Piece {
            kind: Kind::Ray(end),
            lo: smaller_exact(
                e + sigma * l,
                e + sigma * (l + 1.0),
                "ends of a ray in either order, ordered; a tie changes nothing",
            ),
            hi: larger_exact(
                e + sigma * l,
                e + sigma * (l + 1.0),
                "ends of a ray in either order, ordered; a tie changes nothing",
            ),
            turn: 0.0,
            shift: 0.0,
        };
        let (pu, pv) = pair(&ray);
        let patch = self.patch(&pu, &pv);
        if !bounded && !self.linear_positive(&patch, m, 1 - across, piece) {
            return 0.0;
        }
        let normals = self.normals(&patch);
        let size = normals.size();
        let ends = linear_ends(&normals, across, end);
        if !ends.iter().all(|&(near, _)| proves_positive(near, m, size)) {
            return l;
        }
        let lowest = smallest_exact(
            ends.iter().map(|&(near, _)| near.dot(m)),
            f64::INFINITY,
            "coefficients of one ray, the lowest of which bounds it; a tie changes nothing",
        );
        let steepest = ends
            .iter()
            .filter_map(|&(near, far)| falls_along(near, far, m, size))
            .reduce(|a, b| {
                larger_exact(
                    a,
                    b,
                    "falls of the coefficients of one ray, the steepest of which bounds it; a tie changes nothing",
                )
            });
        // Only a falling ray folds, at a reach continuous in its fall.
        steepest.map_or(f64::INFINITY, |steepest| l + lowest / steepest)
    }

    /// The start in s of the first piece of `patch` whose normal is not proven against m, halving down to
    /// [`REGULARITY_MAX_DEPTH`] in the direction s runs in; empty if all of it is proven. Pieces are visited in the
    /// order of their start in s, and a piece that starts no earlier than the earliest unproven one found so far is not
    /// looked at: only the line along which the extension begins to fold is halved to the bottom.
    ///
    /// A piece is halved in the direction in which its normals change more against m ([`halved_direction`]). Along the
    /// side only as far as the place of the fold depends on it: where the extension folds in one line of s all along
    /// the side, as a surface of revolution does, there is one piece per halving and not twice as many.
    ///
    /// A coefficient counts as lying on a side of m only beyond [`ANGULAR_RESOLUTION`] times the size of the numerator
    /// over the whole of `patch` ([`side_of`]), at every depth: a part has the numerator of the whole, restricted to it
    /// ([`NormalBuffer::cut`]), and with it the rounding of its coefficients.
    ///
    /// `across` is the direction s runs in, and `start` gives the start in s of a piece from its region in the
    /// parameter plane.
    ///
    /// # Cost
    /// The numerator of the normal over the patch, and a cut of it for every piece looked at: up to two per halving
    /// where the fold runs along the side, and up to 2^[`REGULARITY_MAX_DEPTH`] times as many where it runs across it.
    /// A piece is cut from its parent only when it is looked at.
    fn unproven(&self, patch: &Patch, m: Vec3, across: ParameterAxis, start: &impl Fn(Box2) -> f64) -> Option<f64> {
        let normals = self.normals(patch);
        let mut search = FoldSearch {
            m,
            size: normals.size(),
            across,
            start,
            earliest: f64::INFINITY,
        };
        if !search.is_proven(&normals) {
            search.look_into(&normals, patch.region, [0, 0]);
        }
        search.earliest.is_finite().then_some(search.earliest)
    }

    /// For a patch over the representative part of a ray of the other direction (`along` 0: the ray runs in u): the
    /// numerator of the normal is linear along it, and it stays positive against m along the whole ray if its base
    /// (the coefficients at the finite end) is positive and its slope not negative.
    fn linear_positive(&self, patch: &Patch, m: Vec3, along: usize, piece: &Piece) -> bool {
        let end = if piece.lo.is_finite() { End::Max } else { End::Min };
        let normals = self.normals(patch);
        let size = normals.size();
        linear_ends(&normals, along, end)
            .iter()
            .all(|&(near, far)| proves_positive(near, m, size) && falls_along(near, far, m, size).is_none())
    }
}

/// The search for where the extension of a surface begins to fold ([`NurbsSurface::unproven`]).
struct FoldSearch<'s, F: Fn(Box2) -> f64> {
    /// The direction the normals are proven against.
    m: Vec3,
    /// The size of the numerator of the normal over the whole patch ([`NormalBuffer::size`]).
    size: f64,
    /// The direction of the parameter plane that s runs in.
    across: ParameterAxis,
    /// The start in s of a region of the parameter plane.
    start: &'s F,
    /// The start of the earliest piece found that is not proven at the greatest depth.
    earliest: f64,
}

impl<F: Fn(Box2) -> f64> FoldSearch<'_, F> {
    /// True if every normal of the piece with the numerator `normals` lies on the side of m.
    fn is_proven(&self, normals: &NormalBuffer) -> bool {
        normals.coefficients().all(|c| proves_positive(c, self.m, self.size))
    }

    /// Looks into a piece that is not proven and starts before the earliest unproven one, and lowers that to the start
    /// of every unproven piece at the greatest depth it finds.
    ///
    /// # Parameters
    /// - `normals`: the numerator of the normal over the piece.
    /// - `region`: the piece in the parameter plane.
    /// - `halvings`: how often it was halved in u and in v.
    fn look_into(&mut self, normals: &NormalBuffer, region: Box2, halvings: [usize; 2]) {
        let Some(direction) = halved_direction(normals, self.m, self.across, halvings) else {
            self.earliest = (self.start)(region);
            return;
        };
        let axis = direction.index();
        let (lower, upper) = region.split(axis, region.center().component(axis));
        let mut halves = [lower, upper];
        halves.sort_by(|&a, &b| {
            compare_exact(
                (self.start)(a),
                (self.start)(b),
                "starts in s of the halves of one patch sorted exactly; a tie keeps the order of the halves",
            )
        });
        let mut below = halvings;
        below[axis] += 1;
        for half in halves {
            // The halves come in the order of their starts, and the earliest only falls: once one starts no earlier
            // than it, so does the one after it.
            if compare_exact(
                (self.start)(half),
                self.earliest,
                "starts in s of pieces of one side: one no earlier than the earliest unproven adds nothing",
            ) != Ordering::Less
            {
                break;
            }
            let part = normals.cut(region, half);
            if !self.is_proven(&part) {
                self.look_into(&part, half, below);
            }
        }
    }
}

/// The direction in which a piece that is not proven is halved: the one in which its normals change more against `m`,
/// so that a piece at the greatest depth is no longer along the side than what its normals change by over its width.
///
/// # Parameters
/// - `normals`: the numerator of the normal over the piece.
/// - `m`: the direction it is proven against.
/// - `across`: the direction whose resolution counts, that in which the place of the fold is asked.
/// - `halvings`: how often the piece was halved in u and in v.
///
/// # Returns
/// None after [`REGULARITY_MAX_DEPTH`] halvings in the direction `across`: the piece is as narrow as the place of the
/// fold is asked for. Along the side it is halved as often at most.
fn halved_direction(
    normals: &NormalBuffer,
    m: Vec3,
    across: ParameterAxis,
    halvings: [usize; 2],
) -> Option<ParameterAxis> {
    let along = across.other();
    if halvings[across.index()] == REGULARITY_MAX_DEPTH {
        return None;
    }
    if halvings[along.index()] == REGULARITY_MAX_DEPTH {
        return Some(across);
    }
    match compare_exact(
        normals.change(m, along),
        normals.change(m, across),
        "changes of one numerator in its two directions: either halving is right, and a tie narrows the place",
    ) {
        Ordering::Greater => Some(along),
        Ordering::Less | Ordering::Equal => Some(across),
    }
}

/// The side of the plane perpendicular to the direction `m` on which the coefficient `c` of the numerator of a normal
/// lies: the sign of c · m, `Within` where it is no more than [`ANGULAR_RESOLUTION`] times `size`, the size of the
/// numerator over the piece ([`NormalBuffer::size`]). The rounding of a coefficient follows the size of the terms it
/// is summed from, not its own: below that a coefficient has no direction to tell, and beyond it the angle by which it
/// misses the plane is the rule of the tolerance model for directions.
///
/// # Parameters
/// - `c`: the coefficient.
/// - `m`: the direction the numerator is proven positive against.
/// - `size`: the size of the numerator over the piece the coefficient belongs to.
///
/// # Preconditions
/// `m` has length 1; `size` ≥ 0.
fn side_of(c: Vec3, m: Vec3, size: f64) -> Comparison {
    classify(c.dot(m), ANGULAR_RESOLUTION * size)
}

/// True if the coefficient `c` of the numerator of a normal proves the normal positive against the direction `m`: it
/// lies on the side of `m` ([`side_of`]; the hull of the Bernstein coefficients is a sufficient condition). A
/// coefficient on the plane within the resolution proves nothing and leaves the piece unproven, to be halved, which
/// is the answer of the proof where it cannot decide.
///
/// # Parameters
/// As [`side_of`].
///
/// # Preconditions
/// `m` has length 1; `size` ≥ 0.
fn proves_positive(c: Vec3, m: Vec3, size: f64) -> bool {
    match side_of(c, m, size) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    }
}

/// How far a coefficient of the numerator of a normal falls against the direction `m` over one unit of its linear
/// parameter, from the value `near` at its start to `far` at its end: the drop of c · m, none unless it falls by more
/// than the angular resolution times `size`. Where it falls by no more, the coefficient is constant along the ray to
/// that resolution, which is the case of a ray whose direction does not turn along the side (a cylinder, a plane): the
/// rays run parallel and never meet, and what the rounding of the arithmetic leaves there as a slope of either sign
/// says nothing.
///
/// # Parameters
/// - `near`: the coefficient at the start of the unit of its parameter, nearer the range of the knots.
/// - `far`: the coefficient at the end of it.
/// - `m`: the direction the numerator is proven positive against.
/// - `size`: the size of the numerator over the piece the coefficient belongs to.
///
/// # Returns
/// The drop of c · m from `near` to `far`; none where it falls by no more than the resolution.
///
/// # Preconditions
/// `m` has length 1; `size` ≥ 0.
fn falls_along(near: Vec3, far: Vec3, m: Vec3, size: f64) -> Option<f64> {
    let (at_near, at_far) = (near.dot(m), far.dot(m));
    match compare_with_tolerance(at_far, at_near, ANGULAR_RESOLUTION * size) {
        Comparison::Less => Some(at_near - at_far),
        Comparison::Within | Comparison::Greater => None,
    }
}

/// The lengths of the transitions at both ends of the direction with `knots` (see [`NurbsSurface`]): continued at an
/// end unless the direction is periodic or `poles` says the end is a pole.
fn transitions(knots: &KnotVector, poles: [bool; 2]) -> [Option<f64>; 2] {
    let open = !knots.is_periodic();
    let (first, last) = knots.end_widths();
    let ell = |pole: bool, width: f64| (open && !pole).then_some(EXTENSION_TRANSITION_SPANS * width);
    [ell(poles[0], first), ell(poles[1], last)]
}

/// True if the control points at `indices` are one point: equal coordinates as given, 0 and −0 the same.
fn one_point(points: &[Vec3], mut indices: impl Iterator<Item = usize>) -> bool {
    let first = points[indices.next().expect("a row has control points")];
    indices.all(|i| {
        equal_exact(
            &points[i],
            &first,
            "control points as given: a side is a pole only where they are one point exactly",
        )
    })
}

/// True if the weights of two neighbouring control rows have the same ratios to one another, as those of a surface that
/// is not rational (`weights` empty) do: the shares of the controls at a place along the rows are then the same in both.
fn same_shares(weights: &[f64], outer: impl Iterator<Item = usize>, inner: impl Iterator<Item = usize>) -> bool {
    if weights.is_empty() {
        return true;
    }
    let mut pairs = outer.zip(inner).map(|(o, i)| (weights[o], weights[i]));
    let (first_outer, first_inner) = pairs.next().expect("a row has control points");
    pairs.all(|(o, i)| {
        equal_exact(
            &(o * first_inner),
            &(i * first_outer),
            "weights as given: the derivative across a pole is constant along it only where their ratios are the same",
        )
    })
}

/// The base and slope coefficients of a numerator of the normal along a ray to infinity (`along` 0: in u): for σ ≥ 0
/// the numerator A + σ · C lies in the cone of the coefficients of A and C.
fn linear_directions(normals: &NormalBuffer, along: usize, piece: &Piece) -> Vec<Vec3> {
    let end = if piece.lo.is_finite() { End::Max } else { End::Min };
    let ends = linear_ends(normals, along, end);
    let bases = ends.iter().map(|&(near, _)| near);
    let slopes = ends.iter().map(|&(near, far)| far - near);
    bases.chain(slopes).collect()
}

/// The coefficients of a numerator of the normal that is linear in one direction (`along` 0: u) over a part of unit
/// length, for each index of the other direction: the value at the end nearer the range (the start for `End::Max`) and
/// at the other end. The coefficients of a linear function in Bernstein form are its values at evenly spaced places,
/// so these are its first and its last coefficient; their difference is the slope per unit.
fn linear_ends(normals: &NormalBuffer, along: usize, end: End) -> Vec<(Vec3, Vec3)> {
    let (du, dv) = normals.degrees();
    let (n_along, n_other) = if along == 0 { (du, dv) } else { (dv, du) };
    let at = |a: usize, o: usize| if along == 0 { normals.at(a, o) } else { normals.at(o, a) };
    let (near, far) = if end == End::Max { (0, n_along) } else { (n_along, 0) };
    (0..=n_other).map(|o| (at(near, o), at(far, o))).collect()
}

/// The piece of the direction `axis` that holds the parameter t, with a part of positive width for the form of its
/// patch: on a knot the piece that starts there (the last of the two that meet), and of a ray, whose patch lies over
/// its part, a part of unit length from t along the ray, on which the ray is the same line.
///
/// # Cost
/// The pieces of the axis at t: O(log knots).
fn piece_at(axis: &Axis, t: f64) -> Piece {
    let mut found: Option<Piece> = None;
    axis.pieces(t, t, |piece| found = Some(piece));
    let piece = found.expect("every parameter lies in a piece of the range or of its extension");
    match piece.kind {
        Kind::Interval(_) | Kind::Transition(_) => piece,
        Kind::Ray(End::Max) => Piece {
            hi: piece.lo + 1.0,
            ..piece
        },
        Kind::Ray(End::Min) => Piece {
            lo: piece.hi - 1.0,
            ..piece
        },
    }
}

/// The range over which a patch lays the whole of the piece `piece` of the direction `axis`: its knot interval, its
/// transition, or for a ray, which has no end, its part.
///
/// # Preconditions
/// `piece` is a piece of `axis`, bounded.
fn whole_span(axis: &Axis, piece: &Piece) -> (f64, f64) {
    match piece.kind {
        Kind::Interval(s) => (axis.knots.knot(s as isize), axis.knots.knot(s as isize + 1)),
        Kind::Transition(end) => {
            let x = axis.end(end);
            Range::spanning(x, x + end.sign() * axis.ell(end)).ends()
        }
        Kind::Ray(_) => piece.part(),
    }
}

/// The knot interval of the piece `piece` of the direction `axis` and the number of the part of it that the piece is,
/// of the equal parts the spans divide an interval into ([`KnotVector::parts_per_interval`]); empty for a piece that is
/// none of them, cut elsewhere, or of the extension.
///
/// # Cost
/// O(parts per interval).
fn part_of_interval(axis: &Axis, piece: &Piece) -> Option<(usize, usize)> {
    let Kind::Interval(span) = piece.kind else {
        return None;
    };
    let (a, b) = whole_span(axis, piece);
    let m = axis.knots.parts_per_interval();
    let (lo, hi) = piece.part();
    (0..m)
        .find(|&k| {
            equal_exact(
                &[lo, hi],
                &[part_bound(a, b, m, k), part_bound(a, b, m, k + 1)],
                "the part of a piece against the boundaries of a span, computed alike: only the same values are it",
            )
        })
        .map(|k| (span, k))
}

/// The parts of the pieces `pu` × `pv` in the range of the knots, as a region.
fn part_of(pu: &Piece, pv: &Piece) -> Box2 {
    let (u0, u1) = pu.part();
    let (v0, v1) = pv.part();
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

impl SurfaceEval for NurbsSurface {
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        self.table(u, v, 0)[0][0]
    }

    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        derivatives_of(&self.table(u, v, order), order)
    }

    /// Where every parameter lies in the range of the knots, on a grid ([`NurbsSurface::grid`]): the bases once per
    /// parameter, the rows of control points weighed once per run of parameters in u in one knot interval. Where one
    /// lies in the extension, one evaluation per pair.
    fn derivatives_on_grid(
        &self,
        us: &[f64],
        vs: &[f64],
        order: usize,
        visit: impl FnMut(usize, usize, SurfaceDerivatives),
    ) {
        let [au, av] = self.axes();
        let inside = |axis: &Axis, ts: &[f64]| ts.iter().all(|&t| matches!(axis.place(t), Place::Inside(_)));
        if inside(&au, us) && inside(&av, vs) {
            self.grid(us, vs, order).for_each(visit);
        } else {
            derivatives_point_by_point(self, us, vs, order, visit);
        }
    }

    /// S_u × S_v normalized; on a side with a pole, where it vanishes (up to the rounding of the sum of the basis
    /// functions, so decided by the parameter, not by the length), the limit along the parameter line into the pole:
    /// VMin S_uv × S_v, VMax −(S_uv × S_v), UMin S_u × S_uv, UMax −(S_u × S_uv). Where the first
    /// two rows collapse, S_uv vanishes too. The squared distance has the same sign at either end,
    /// giving S_uvv × S_v on a v side and S_u × S_uuv on a u side.
    fn normal(&self, u: f64, v: f64) -> Vec3 {
        let (ulo, uhi) = self.u_knots.range();
        let (vlo, vhi) = self.v_knots.range();
        let pole = |side: SurfaceSide, at: bool| self.pole(side.index()) && at;
        // A parameter within the parameter resolution of the side of a pole lies on the pole.
        let at_start = |t: f64, lo: f64| match compare_parameters(t, lo) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        let at_end = |t: f64, hi: f64| match compare_parameters(t, hi) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        };
        let on_pole = [
            pole(SurfaceSide::UMin, at_start(u, ulo)),
            pole(SurfaceSide::UMax, at_end(u, uhi)),
            pole(SurfaceSide::VMin, at_start(v, vlo)),
            pole(SurfaceSide::VMax, at_end(v, vhi)),
        ];
        if !on_pole.contains(&true) {
            return self
                .derivatives(u, v, 1)
                .normal()
                .expect("a NURBS surface is regular off its poles");
        }
        let second_order = (0..4).find(|&side| on_pole[side] && self.second_order_poles[side]);
        let d = self.derivatives(u, v, if second_order.is_some() { 3 } else { 2 });
        let limit = if let Some(side) = second_order {
            if side == SurfaceSide::VMin.index() || side == SurfaceSide::VMax.index() {
                d.at(1, 2).cross(d.at(0, 1))
            } else {
                d.at(1, 0).cross(d.at(2, 1))
            }
        } else if on_pole[2] {
            d.at(1, 1).cross(d.at(0, 1))
        } else if on_pole[3] {
            d.at(0, 1).cross(d.at(1, 1))
        } else if on_pole[0] {
            d.at(1, 0).cross(d.at(1, 1))
        } else {
            d.at(1, 1).cross(d.at(1, 0))
        };
        limit
            .normalized()
            .expect("a NURBS surface is regular at its poles in the limit")
    }

    fn periods(&self) -> (Option<f64>, Option<f64>) {
        (self.u_knots.period(), self.v_knots.period())
    }

    /// The core over one turn, without any extension.
    fn defined_region(&self) -> Option<Box2> {
        Some(self.core.range)
    }

    fn domain(&self, within: Box2) -> Domain {
        let RegularRange { length } = self.regular_range();
        let mut range = within;
        let mut limits = [None; 4];
        for (axis, knots) in [(0, &self.u_knots), (1, &self.v_knots)] {
            if knots.is_periodic() {
                continue;
            }
            let lo = self.core.range.min.component(axis);
            let hi = self.core.range.max.component(axis);
            let (min_side, max_side) = (2 * axis, 2 * axis + 1);
            let (from, to) = (lo - length[min_side], hi + length[max_side]);
            let reason = |side: usize| self.core.limits[side].unwrap_or(DomainLimit::Folds);
            // A side of the request within the parameter resolution of the end of the domain reaches it, and the end
            // of the domain is the end; an extension regular for every s ends nowhere.
            let reaches_from = from.is_finite()
                && match compare_parameters(within.min.component(axis), from) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
            let reaches_to = to.is_finite()
                && match compare_parameters(within.max.component(axis), to) {
                    Comparison::Within | Comparison::Greater => true,
                    Comparison::Less => false,
                };
            if reaches_from {
                range.min = range.min.with_component(axis, from);
                limits[min_side] = Some(reason(min_side));
            }
            if reaches_to {
                range.max = range.max.with_component(axis, to);
                limits[max_side] = Some(reason(max_side));
            }
        }
        let past = |lo: f64, hi: f64| {
            compare_exact(
                lo,
                hi,
                "the ends of a range as cut: past each other it is empty, at a tie a line",
            ) == Ordering::Greater
        };
        if past(range.min.x, range.max.x) || past(range.min.y, range.max.y) {
            range = Box2::empty();
        }
        Domain { range, limits }
    }

    /// The hulls of the pieces over `region`, united and grown by the linear resolution for the rounding of the
    /// extraction; unbounded where a ray reaches to infinity.
    fn bounding_box(&self, region: Box2) -> Box3 {
        self.hull_box(region).expanded(LINEAR_RESOLUTION)
    }

    /// The hulls of the pieces over `region`, united and grown by the resolution of their largest coordinate.
    fn tight_box(&self, region: Box2) -> Box3 {
        self.hull_box(region).grown_by_rounding()
    }

    /// The range of the hulls of the pieces over `region` along d, grown like the bounding box; unbounded where a ray
    /// reaches to infinity.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        self.extents_along(region, &[d])[0]
    }

    /// The ranges of the hulls of the pieces over `region` along each of `ds`, from one pass over the pieces.
    fn extents_along(&self, region: Box2, ds: &[Vec3]) -> Vec<(f64, f64)> {
        let [au, av] = self.axes();
        let mut out = vec![(f64::INFINITY, f64::NEG_INFINITY); ds.len()];
        let mut unbounded = false;
        au.pieces(region.min.x, region.max.x, |pu| {
            av.pieces(region.min.y, region.max.y, |pv| {
                if !pu.is_bounded() || !pv.is_bounded() {
                    unbounded = true;
                    return;
                }
                for q in self.patch(&pu, &pv).hull() {
                    for (&d, (lo, hi)) in ds.iter().zip(out.iter_mut()) {
                        *lo = smaller_exact(
                            *lo,
                            q.dot(d),
                            "extents of one hull, the outermost of which bound it; a tie changes nothing",
                        );
                        *hi = larger_exact(
                            *hi,
                            q.dot(d),
                            "extents of one hull, the outermost of which bound it; a tie changes nothing",
                        );
                    }
                }
            });
        });
        if unbounded {
            return vec![(f64::NEG_INFINITY, f64::INFINITY); ds.len()];
        }
        ds.iter()
            .zip(out)
            .map(|(&d, (lo, hi))| {
                let grow = LINEAR_RESOLUTION * d.length();
                (lo - grow, hi + grow)
            })
            .collect()
    }

    /// The cones of the coefficients of the numerator of the normal of every piece, merged in their order; a ray to
    /// infinity by the coefficients of its base and slope, between which its normals lie.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        let [au, av] = self.axes();
        let mut cone: Option<NormalCone> = None;
        au.pieces(region.min.x, region.max.x, |pu| {
            av.pieces(region.min.y, region.max.y, |pv| {
                let normals = || self.part_normals(&pu.representative(), &pv.representative());
                let piece = match (pu.is_bounded(), pv.is_bounded()) {
                    (true, true) => match self.kept(&pu, &pv) {
                        Some(kept) => *kept.cone.get_or_build(|| normals().cone()),
                        None => normals().cone(),
                    },
                    (false, true) => cone_of(linear_directions(&normals(), 0, &pu).into_iter()),
                    (true, false) => cone_of(linear_directions(&normals(), 1, &pv).into_iter()),
                    (false, false) => {
                        let normals = normals();
                        let (du, dv) = normals.degrees();
                        let near = |p: &Piece, n: usize| if p.lo.is_finite() { 0 } else { n };
                        let far = |p: &Piece, n: usize| if p.lo.is_finite() { n } else { 0 };
                        let base = normals.at(near(&pu, du), near(&pv, dv));
                        let directions = [
                            base,
                            normals.at(far(&pu, du), near(&pv, dv)) - base,
                            normals.at(near(&pu, du), far(&pv, dv)) - base,
                        ];
                        cone_of(directions.into_iter())
                    }
                };
                cone = Some(match cone {
                    Some(c) => c.merged(&piece),
                    None => piece,
                });
            });
        });
        cone.unwrap_or_else(NormalCone::all)
    }

    /// The largest bounds of the patches over `region` ([`Patch::derivative_bounds`]), walked like the normal cone.
    /// In each direction where a restriction is within parameter resolution, retain the native span for the
    /// derivative estimate. Its bound holds on the restriction even when control differences on the restricted
    /// patch would have to be divided by zero.
    /// A ray to infinity in one direction is linear along it: S = A + s · B with A, B of the other parameter, so its
    /// derivative along the ray, B, is bounded by a piece of it, and that across it, A′ + s · B′, grows without bound
    /// (∞). A corner of two such rays is unbounded in both directions.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let [au, av] = self.axes();
        let mut bound = Vec2::ZERO;
        au.pieces(region.min.x, region.max.x, |pu| {
            av.pieces(region.min.y, region.max.y, |pv| {
                let rates = || {
                    let (u, v) = (pu.representative(), pv.representative());
                    let resolved = |axis: &Axis, p: &Piece| {
                        let (lo, hi) = p.part();
                        if same_parameter(lo, hi) {
                            whole_span(axis, p)
                        } else {
                            (lo, hi)
                        }
                    };
                    let (u0, u1) = resolved(&au, &u);
                    let (v0, v1) = resolved(&av, &v);
                    let part = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
                    self.whole_patch(&u, &v).subdivided(part).derivative_bounds()
                };
                let piece = match self.kept(&pu, &pv) {
                    Some(kept) => *kept.rates.get_or_build(rates),
                    None => rates(),
                };
                let along_u = if pv.is_bounded() { piece.x } else { f64::INFINITY };
                let along_v = if pu.is_bounded() { piece.y } else { f64::INFINITY };
                bound = Vec2::new(
                    larger_exact(
                        bound.x,
                        along_u,
                        "bounds of the patches of one surface, the largest of which bounds all; a tie changes nothing",
                    ),
                    larger_exact(
                        bound.y,
                        along_v,
                        "bounds of the patches of one surface, the largest of which bounds all; a tie changes nothing",
                    ),
                );
            });
        });
        Some(bound)
    }

    /// True: every piece of the surface is a polynomial or a quotient of two, in the range of the knots and in its
    /// extension.
    fn has_fourth_derivatives(&self) -> bool {
        true
    }

    /// The fourth derivatives of the piece that holds (u, v) ([`Patch::fourth_derivatives_at`]): a knot interval in
    /// Bernstein form, a transition or a ray of the extension. On a knot those of the piece that starts there, a
    /// period on those of the same piece. Never empty.
    fn fourth_derivatives(&self, u: f64, v: f64) -> Option<[Vec3; FOURTH_DERIVATIVES]> {
        let [au, av] = self.axes();
        let (pu, pv) = (piece_at(&au, u), piece_at(&av, v));
        Some(
            self.whole_patch(&pu, &pv)
                .fourth_derivatives_at(u - pu.shift, v - pv.shift),
        )
    }

    /// The piece of the surface that holds `region`, whole over its knot intervals, as extracted from the control
    /// points; the surface is that piece over it, so the bound of the distance is 0. Empty where `region` meets more
    /// than one piece in a direction or a ray, and where it lies a period beyond the range of the knots, where the
    /// rectangle of the piece moved by the period would round.
    fn exact_piece(&self, region: Box2) -> Option<(Patch, UpperBound)> {
        let (pu, pv) = self.single_piece(region)?;
        let unmoved = |shift: f64| compare_exact(shift, 0.0, "a shift by whole periods, 0 or not") == Ordering::Equal;
        (unmoved(pu.shift) && unmoved(pv.shift)).then(|| (self.whole_patch(&pu, &pv), UpperBound::ZERO))
    }

    /// The largest bounds of the mixed derivatives of the pieces over `region` ([`Patch::higher_derivative_bounds`]:
    /// the coefficients of their derivatives, by the rule of Leibniz on the weights of a rational one), of each piece the
    /// smaller of those of its part in `region`, which follow the surface there, and those of the whole piece: over a
    /// part that is a narrow strip beside a knot the differences of its coefficients are the rounding of the cut, over
    /// the third power of its width, and those of the whole piece hold none of it. A region that holds the piece whole
    /// has one part, the piece itself. The fourth bound the variation of the third across
    /// all pieces where the third derivatives are continuous in both directions. At an interior join where a third
    /// derivative may jump the fourth are infinite. Empty where a ray reaches to infinity.
    ///
    /// # Cost
    /// Per piece over `region` the bounds of the whole piece, mostly kept ([`NurbsSurface::whole_higher_bounds`]), and
    /// of its part where `region` cuts it and the bounds of the whole piece would raise those found, both without the
    /// fourth order where a third derivative may jump inside the region.
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        let [au, av] = self.axes();
        let wide = |p: &Piece| {
            let (a, b) = p.part();
            compare_exact(a, b, "the ends of a piece as cut from the range") == Ordering::Less
        };
        let fourth = au.continuous_below(NEXT_DERIVATIVE_ORDER, region.min.x, region.max.x)
            && av.continuous_below(NEXT_DERIVATIVE_ORDER, region.min.y, region.max.y);
        let mut largest = HigherDerivativeBounds {
            third: [UpperBound::ZERO; 4],
            fourth: [if fourth { UpperBound::ZERO } else { UpperBound::INFINITY }; FOURTH_DERIVATIVES],
        };
        let mut unbounded = false;
        au.pieces(region.min.x, region.max.x, |pu| {
            if !wide(&pu) {
                return;
            }
            av.pieces(region.min.y, region.max.y, |pv| {
                if !pu.is_bounded() || !pv.is_bounded() {
                    unbounded = true;
                    return;
                }
                if !wide(&pv) {
                    return;
                }
                let of_whole = self.whole_higher_bounds(&pu, &pv, fourth);
                // The bounds of the piece are at most those of its whole: where these do not raise the largest found,
                // the piece does not either, whatever its part gives.
                if largest.larger(of_whole) == largest {
                    return;
                }
                let bounds = if equal_exact(
                    &part_of(&pu, &pv),
                    &self.whole_region(&pu, &pv),
                    "the part of a piece against the region of its whole: only the same values are the whole piece",
                ) {
                    of_whole
                } else {
                    of_whole.smaller(self.patch(&pu, &pv).higher_derivative_bounds(fourth))
                };
                largest = largest.larger(bounds);
            });
        });
        (!unbounded).then_some(largest)
    }

    /// Per direction the joins of its pieces as joints ([`Axis::joints`]: every knot with p − m + 1 for its
    /// multiplicity m, the ends of the extension C2), the seams of a periodic direction at its first knot and every
    /// period on, and its poles ([`SurfaceEval::poles`]).
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut out = Vec::new();
        let [au, av] = self.axes();
        // The knots of u are v lines, those of v are u lines.
        for (axis, along) in [(ParameterAxis::V, au), (ParameterAxis::U, av)] {
            let span = across(region, axis);
            lines_in(
                &mut out,
                axis,
                span,
                along
                    .joints(span.0, span.1)
                    .into_iter()
                    .map(|(at, order)| (at, SingularityKind::Joint(order))),
            );
            if let Some(period) = along.knots.period() {
                seams_in(&mut out, axis, span, along.range().0, period);
            }
        }
        poles_in(&mut out, &self.poles(), region);
        canonical(out)
    }

    /// The sides of the range of the knots whose row of control points is one point: the v line at u at a side in u,
    /// the u line at v at a side in v.
    fn poles(&self) -> Vec<Singularity> {
        let range = self.knot_range();
        let sides = [
            (SurfaceSide::VMin, ParameterAxis::U, range.min.y),
            (SurfaceSide::VMax, ParameterAxis::U, range.max.y),
            (SurfaceSide::UMin, ParameterAxis::V, range.min.x),
            (SurfaceSide::UMax, ParameterAxis::V, range.max.x),
        ];
        sides
            .into_iter()
            .filter(|&(side, ..)| self.pole(side.index()))
            .map(|(_, axis, at)| Singularity::new(axis, at, SingularityKind::Pole))
            .collect()
    }

    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        let [au, av] = self.axes();
        (
            au.spans(region.min.x, region.max.x),
            av.spans(region.min.y, region.max.y),
        )
    }

    /// The widths of the spans that [`Axis::span_at`] gives, without allocating.
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        let [au, av] = self.axes();
        let width = |(lo, hi): (f64, f64)| hi - lo;
        Vec2::new(width(au.span_at(u)), width(av.span_at(v)))
    }

    /// In the range of the knots of the other direction (or periodic there) the NURBS curve of the line: its control
    /// points the homogeneous combinations of the rows by the basis functions at `at`, its extension that of the
    /// surface; beyond the range, or where that curve is not regular, the curve on the surface along a line of the
    /// parameter plane. Empty along a pole.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let (along, across, sides) = match axis {
            ParameterAxis::U => (&self.u_knots, &self.v_knots, (SurfaceSide::VMin, SurfaceSide::VMax)),
            ParameterAxis::V => (&self.v_knots, &self.u_knots, (SurfaceSide::UMin, SurfaceSide::UMax)),
        };
        let (lo, hi) = across.range();
        // A line within the parameter resolution of a pole is the pole.
        if (self.pole(sides.0.index()) && same_parameter(at, lo))
            || (self.pole(sides.1.index()) && same_parameter(at, hi))
        {
            return None;
        }
        let surface_line = || {
            let line = PCurve::Line2(axis.line_at(at));
            Curve::Surface(Arc::new(SurfaceCurve::new(
                Surface::Nurbs(Arc::new(self.clone())),
                line,
            )))
        };
        // In the range the line is a NURBS curve, beyond it a curve on the surface; at an end both are the same line.
        let inside = across.is_periodic()
            || (compare_exact(
                at,
                lo,
                "a parameter against an end of the range, where both lines are one",
            ) != Ordering::Less
                && compare_exact(
                    at,
                    hi,
                    "a parameter against an end of the range, where both lines are one",
                ) != Ordering::Greater);
        if !inside {
            return Some(surface_line());
        }
        let control = self.line_controls(axis, at, 0);
        let n = along.count();
        let rational = self.is_rational();
        let mut points = Vec::with_capacity(n);
        let mut weights = Vec::with_capacity(if rational { n } else { 0 });
        for i in 0..n as isize {
            let (h, w) = control(i, 0);
            if rational {
                points.push(h * (1.0 / w));
                weights.push(w);
            } else {
                points.push(h);
            }
        }
        Some(match NurbsCurve::new(Arc::clone(along), points, weights) {
            Ok(curve) => Curve::Nurbs(Arc::new(curve)),
            Err(_) => surface_line(),
        })
    }

    /// Every control point moved, knots and weights unchanged; the regular range is kept, so the moved surface has
    /// the same values for its domain.
    /// Free.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        [false, false]
    }

    /// Every control point moved, knots and weights unchanged: rational B-splines are invariant under affine maps,
    /// and an invertible one keeps the regularity.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        Some(Surface::Nurbs(Arc::new(NurbsSurface {
            u_knots: Arc::clone(&self.u_knots),
            v_knots: Arc::clone(&self.v_knots),
            points: self.points.iter().map(|&p| t.apply_point(p)).collect(),
            weights: self.weights.clone(),
            core: self.core,
            second_order_poles: self.second_order_poles,
            weights_only_across: self.weights_only_across,
            transitions: self.transitions,
            regular: match self.regular.get() {
                Some(&r) => Cache::with_value(r),
                None => Cache::new(),
            },
            spans: Cache::new(),
            sides: Default::default(),
            memo: PieceMemo::default(),
        })))
    }
}

impl fmt::Display for NurbsSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "nurbs surface degree ({}, {}) with {} × {} points{}",
            self.u_knots.degree(),
            self.v_knots.degree(),
            self.u_knots.count(),
            self.v_knots.count(),
            if self.weights.is_empty() { "" } else { ", rational" }
        )
    }
}

#[cfg(test)]
mod regularity_tests {
    //! The control net bound against the proof over extracted patches, and the search for the first normal against a
    //! direction against the one that halves in both directions.

    use pm_numerics::{Box2, Vec2, Vec3, sin};

    use super::*;
    use crate::nurbs_surface_tests::{cap, quarter_cylinder, tube, wave};

    /// A bicubic graph over [0, 7]² that rises and falls by several times its width, with the weights given.
    fn steep_wave(weights: Vec<f64>) -> NurbsSurface {
        let knots = Arc::new(KnotVector::clamped_uniform(3, 5).expect("clamped knots"));
        let count = knots.count();
        let point = |k: usize| {
            let (x, y) = ((k / count) as f64, (k % count) as f64);
            Vec3::new(x, y, 4.0 * sin(1.1 * x + 0.4 * y) + 3.0 * sin(0.7 * y - 0.3 * x))
        };
        let points = (0..count * count).map(point).collect();
        NurbsSurface::new(Arc::clone(&knots), knots, points, weights).expect("a graph is regular")
    }

    /// The start of the first part of `patch` whose normals are not proven against `m`, halved in both directions at
    /// once to the bottom and each part with the numerator of its own points: the search without a choice of the
    /// direction, whose number of parts doubles with every halving.
    fn unproven_by_quarters(s: &NurbsSurface, patch: &Patch, m: Vec3, start: &impl Fn(Box2) -> f64) -> f64 {
        let size = s.normals(patch).size();
        let mut earliest = f64::INFINITY;
        let mut open = vec![(*patch, 0)];
        while let Some((part, depth)) = open.pop() {
            let from = start(part.region);
            if from >= earliest || s.normals(&part).coefficients().all(|c| proves_positive(c, m, size)) {
                continue;
            }
            if depth == REGULARITY_MAX_DEPTH {
                earliest = from;
                continue;
            }
            let mut quarters = part.region.quarters();
            quarters.sort_by(|&a, &b| start(b).total_cmp(&start(a)));
            open.extend(quarters.map(|quarter| (part.subdivided(quarter), depth + 1)));
        }
        earliest
    }

    #[test]
    fn the_joints_inside_a_region_are_those_of_the_domain_and_need_no_proof_within_the_knots() {
        let box2 = |u0, u1, v0, v1| Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
        for net in [wave(), cap(), quarter_cylinder(), tube()] {
            let knots = net.knot_range();
            let quarter = (knots.max - knots.min) * 0.25;
            for (region, within) in [
                (knots, true),
                (Box2::new(knots.min + quarter, knots.max - quarter), true),
                (Box2::new(knots.min - quarter, knots.max + quarter), false),
                (
                    box2(knots.min.x, knots.max.x, knots.min.y - quarter.y, knots.max.y),
                    false,
                ),
            ] {
                // A surface without the regular range, as its creator returns it.
                let fresh = NurbsSurface {
                    regular: Cache::new(),
                    ..net.clone()
                };
                let fresh = Arc::new(fresh);
                let surface = Surface::Nurbs(fresh.clone());
                for order in [1, usize::MAX] {
                    let lines = surface.joints_inside(region, order);
                    if within {
                        assert!(fresh.regular.get().is_none(), "no proof for {region:?}");
                    }
                    let domain = net.domain(Box2::unbounded()).range;
                    let expected: Vec<_> = net
                        .singularities(region)
                        .into_iter()
                        .filter(|line| line.joint_order().is_some_and(|of| of <= order) && line.is_inside(region))
                        .filter(|line| {
                            let [below, above] = line.sides();
                            below >= domain.min.component(line.across()) && above <= domain.max.component(line.across())
                        })
                        .collect();
                    assert_eq!(lines, expected, "{region:?}");
                    let mut rim_too = surface.joints_in(region, order);
                    rim_too.retain(|line| line.is_inside(region));
                    assert_eq!(rim_too, expected, "{region:?}");
                }
            }
        }
        let inner = Surface::Nurbs(Arc::new(wave())).joints_inside(box2(0.0, 1.0, 0.0, 1.0), usize::MAX);
        assert_eq!(inner.len(), 1, "the inner knot of the wave: {inner:?}");
    }

    #[test]
    fn the_first_normal_against_a_direction_is_found_where_halving_in_both_directions_finds_it() {
        // Over a span of a wave, polynomial and rational, against the normal at the middle of the side the search
        // starts from: where the surface turns by a right angle from there, on a line that runs askew.
        for weights in [Vec::new(), (0..64).map(|k| 1.0 + 0.3 * f64::from(k % 5)).collect()] {
            let s = steep_wave(weights);
            let mut found = 0;
            let spans = |knots: &KnotVector| knots.intervals().map(|(span, ..)| span).collect::<Vec<_>>();
            for (su, sv) in spans(&s.u_knots)
                .into_iter()
                .flat_map(|u| spans(&s.v_knots).into_iter().map(move |v| (u, v)))
            {
                let patch = s.interval_patch(su, sv);
                let region = patch.region;
                let middle = region.center();
                for across in ParameterAxis::ALL {
                    let axis = across.index();
                    let width = region.max.component(axis) - region.min.component(axis);
                    let from = middle.with_component(axis, region.min.component(axis));
                    let m = s.normal(from.x, from.y);
                    let start = |part: Box2| part.min.component(axis) - region.min.component(axis);
                    let is = s.unproven(&patch, m, across, &start).unwrap_or(f64::INFINITY);
                    let by_quarters = unproven_by_quarters(&s, &patch, m, &start);
                    // One part at the bottom more or less.
                    let bottom = width / f64::from(1 << REGULARITY_MAX_DEPTH);
                    assert!(
                        is == by_quarters || (is - by_quarters).abs() < 1.5 * bottom,
                        "({su}, {sv}) {across:?}: {is} against {by_quarters}, {bottom} apart"
                    );
                    found += usize::from(is.is_finite() && is > 0.0);
                }
            }
            assert!(found > 5, "{found} spans turn that far");
        }
    }

    #[test]
    fn the_net_certifies_the_wave_and_leaves_poles_and_rational_patches_to_the_full_proof() {
        for (surface, expected) in [
            (wave(), Some(true)),
            (tube(), None),
            (quarter_cylinder(), Some(false)),
            (cap(), Some(false)),
        ] {
            for (su, u0, u1) in surface.u_knots.intervals() {
                for (sv, v0, v1) in surface.v_knots.intervals() {
                    let region = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
                    let bounded = surface.net_proves_regular(su, sv);
                    if let Some(expected) = expected {
                        assert_eq!(bounded, expected, "{surface} over {region:?}");
                    }
                    surface.prove_interval_pair(su, sv, region).expect("a regular patch");
                }
            }
        }
    }
}
