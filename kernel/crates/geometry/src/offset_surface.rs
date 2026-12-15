//! The offset surface: O(u, v) = S(u, v) + d · n(u, v), the surface a distance d from a base surface S along its unit
//! normal n = S_u × S_v / |S_u × S_v|, with the parameters of the base.
//!
//! The type is its definition, the base and the distance, and computes everything from the base by that formula:
//! points and derivatives by differentiating it, bounds over a region from the lengths of the derivatives of the base,
//! and what concerns the parameter plane (periods, spans, singular lines, ends) is that of the base. Nothing is fitted or
//! sampled, and an evaluation costs one of the base.
//!
//! **One order more.** n holds the first derivatives of the base, so the derivatives of the order k of O hold those of
//! the order k + 1 of S: the third ones of O need the fourth of the base at a point
//! ([`SurfaceEval::fourth_derivatives`]), and the bounds of the third ones over a region those of the base up to the
//! fourth order ([`SurfaceEval::higher_derivative_bounds`]). At a point the formula is computed on jets in u whose
//! numbers are jets in v ([`unit_normal`]); over a region its bounds come from the product rule on lengths
//! ([`OffsetSurface::length_bounds`]).
//!
//! **The normal.** O_u × O_v = (1 − d·κ₁)(1 − d·κ₂) · S_u × S_v with κ₁, κ₂ the principal curvatures of S, positive
//! where it bends towards its normal: where both factors are positive O is regular and has the normal of S, so the
//! normals over a region, and the lines of curvature, are those of the base. Where a factor vanishes, d reaches a
//! centre of curvature and the points of O run together; beyond it O is turned inside out. As for every type that can
//! fold ([`Surface::can_fold`]), the regularity where the surface is used is a precondition its creator establishes
//! ([`OffsetSurface::is_regular_over`]), not a property of the type.
//!
//! **Joints.** A line across which the derivatives of the order k of the base may jump is one across which those of
//! the order k − 1 of O may. Across a line where only the curvature of the base jumps (the join of two pieces of the
//! spine of a sweep) O keeps its points and its normal, and the speed of its parameter lines jumps: O is smooth as a
//! set of points and of the order 1 as a map.

use std::cmp::Ordering;
use std::fmt;
use std::sync::Arc;

use pm_cache::KeyedCache;
use pm_numerics::{
    Box2, Box3, Jet, Jet3, LowerBound, Range, Transform, UpperBound, Vec2, Vec3, binomial, compare_exact, equal_exact,
    is_sliver,
};

use crate::approximation::{
    Approximation, HigherDerivativeBounds, TaylorTerm, certified, finite_order, half_widths, second_derivative_bounds,
    summed_taylor,
};
use crate::curve::Curve;
use crate::derivatives::{FOURTH_DERIVATIVES, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::{Domain, ParameterAxis};
use crate::eval::SurfaceEval;
use crate::line2::Line2;
use crate::normal_cone::NormalCone;
use crate::pcurve::PCurve;
use crate::piece_memo::PieceMemo;
use crate::singularity::{Singularity, SingularityKind};
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;

/// The most quarterings of a region over which the bounds of the derivatives of an offset surface are loose
/// ([`SurfaceEval::derivative_bounds`], [`SurfaceEval::higher_derivative_bounds`], [`OFFSET_LENGTH_SPREAD`]): over a
/// region on which S_u × S_v turns far, the lower bound of its length, which the normal divides by, falls to 0 though
/// the base is regular. 3 quarterings, 64 pieces, as many as the halvings of a sweep
/// surface leave of a span of its spine, over which its frame turns by a right angle at most. Depends on nothing else.
const OFFSET_BOUND_QUARTERINGS: usize = 3;

/// How often the bounds of the derivatives of an offset surface are tightened from the middle of the region
/// ([`OffsetSurface::length_bounds`]): 2. A pass takes the second derivatives from the middle by the third ones and
/// makes the third ones anew, so what they were loose by is multiplied by the turn of the normal over the region; after
/// two the bounds over a sixteenth of a right angle hold the derivatives of a circle within a factor of two. Depends
/// on nothing else.
const OFFSET_BOUND_PASSES: usize = 2;

/// The largest ratio of the bounds of |S_u × S_v| over a piece from above and from below at which the bounds of the derivatives
/// of the offset over it stand: the unit normal divides by that length, and each of its derivatives once more, so the
/// bounds are as loose as a power of that ratio. With a factor of 2 between them the quotients keep their order of
/// magnitude; a larger one bounds nothing useful (at a lower bound near 0 the quotient is as large as its rounding),
/// and the piece is quartered. The bounds tighten further with the region. Depends on nothing else.
const OFFSET_LENGTH_SPREAD: f64 = 2.0;

/// The most halvings of a span of the base over which [`OffsetSurface::is_regular_over`] tries to prove the offset
/// regular before it gives up: what is taken off (O_u × O_v) · n towards the border of a piece halves with the piece
/// along the direction it is taken in. 12 halvings, six per direction where both take alike, prove a margin 1 − d·κ
/// down to about a 64th of the turn of the normal over a span, and down to a 4096th where one direction takes it all (a
/// surface bent like a cylinder); a tighter margin fails as focal. At most 2¹² pieces of a span, each its bounds once,
/// where no piece is proven before the last. Depends on nothing else.
const OFFSET_REGULARITY_HALVINGS: usize = 12;

/// The surface a distance from a base surface along its normal (see the module).
///
/// Invariant: `distance` is finite and not 0. The base is none of the types whose offset is a surface of their own
/// type (plane, cylinder, cone, sphere, torus) and no offset surface (the offset of an offset is that of its base by
/// the sum of the distances); it has fourth derivatives at every point and bounds of them over the regions of its
/// spans, and no pole ([`Surface::carries_offset`]). Established by [`OffsetSurface::on`]. The surface
/// is regular where it is used, which its creator establishes ([`OffsetSurface::is_regular_over`]). Each entry of
/// `bounds` is the result of [`OffsetSurface::bounds_over_quarters`] over the rectangle of its key.
///
/// # Cost
/// The base, distance and a shared map of derivative bounds, behind the `Arc` of [`Surface::Offset`]. Parameter
/// lines clone the surface in O(1) and share this map. Each distinct
/// rectangle requested stores a 32-byte key and six bounds (48 bytes), plus map overhead, for the lifetime of the
/// surface. Intermediate quarters cost stack space only. An evaluation costs one of the base
/// one order higher and O(1) arithmetic: about 15 products of jets, of 4, 36 and 100 multiplications each for the
/// derivatives up to the first, the second and the third order.
#[derive(Clone, Debug)]
pub struct OffsetSurface {
    base: Surface,
    distance: f64,
    bounds: Arc<KeyedCache<[i64; 4], Option<RegionalBounds>>>,
    /// The enclosures and the approximations of the pieces of the range the searches asked for ([`PieceMemo`]).
    pub(crate) memo: Arc<PieceMemo>,
}

impl PartialEq for OffsetSurface {
    fn eq(&self, other: &Self) -> bool {
        self.base == other.base && equal_exact(&self.distance, &other.distance, "signed offset distances as defined")
    }
}

/// Upper bounds of the lengths of the partial derivatives of the first, second and third order of the offset and of
/// those of the second and third order of the unit normal n of the base on one rectangle, established by
/// [`OffsetSurface::bounds_over_quarters`]. Each component is the largest of that component on the accepted quarters.
/// Entry i of an order k bounds ∂uⁱ ∂vᵏ⁻ⁱ.
#[derive(Clone, Copy, Debug, PartialEq)]
struct RegionalBounds {
    first: [UpperBound; 2],
    second: [UpperBound; 3],
    third: [UpperBound; MAX_DERIVATIVE_ORDER + 1],
    normal_second: [UpperBound; 3],
    normal_third: [UpperBound; MAX_DERIVATIVE_ORDER + 1],
}

impl RegionalBounds {
    /// The bounds of one piece ([`OffsetSurface::length_bounds`]).
    fn of(piece: &PieceBounds) -> RegionalBounds {
        let (offset, normal) = (&piece.offset, &piece.normal);
        RegionalBounds {
            first: [offset[1][0], offset[0][1]],
            second: std::array::from_fn(|i| offset[i][2 - i]),
            third: std::array::from_fn(|i| offset[i][MAX_DERIVATIVE_ORDER - i]),
            normal_second: std::array::from_fn(|i| normal[i][2 - i]),
            normal_third: std::array::from_fn(|i| normal[i][MAX_DERIVATIVE_ORDER - i]),
        }
    }

    /// No derivative: every bound 0, the start of [`RegionalBounds::larger`] over pieces.
    const ZERO: RegionalBounds = RegionalBounds {
        first: [UpperBound::ZERO; 2],
        second: [UpperBound::ZERO; 3],
        third: [UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1],
        normal_second: [UpperBound::ZERO; 3],
        normal_third: [UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1],
    };

    /// Component by component the larger of the two: the bounds over the union of the pieces of both.
    fn larger(self, other: RegionalBounds) -> RegionalBounds {
        fn each<const N: usize>(a: [UpperBound; N], b: [UpperBound; N]) -> [UpperBound; N] {
            std::array::from_fn(|k| a[k].larger(b[k]))
        }
        RegionalBounds {
            first: each(self.first, other.first),
            second: each(self.second, other.second),
            third: each(self.third, other.third),
            normal_second: each(self.normal_second, other.normal_second),
            normal_third: each(self.normal_third, other.normal_third),
        }
    }
}

/// Bounds of the lengths of the derivatives of a surface up to the third order: entry (i, j) of ∂uⁱ ∂vʲ, i + j ≤ 3, the
/// others 0.
type LengthBounds = [[UpperBound; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];

/// What [`OffsetSurface::length_bounds`] finds over a piece of the parameter plane.
struct PieceBounds {
    /// Of the derivatives of the offset.
    offset: LengthBounds,
    /// Of the derivatives of the unit normal of the base.
    normal: LengthBounds,
    /// |S_u × S_v| of the base from below; at most 0 where it is not proven positive, and then the bounds of `offset`
    /// are ∞.
    least: LowerBound,
    /// |S_u × S_v| of the base from above.
    most: UpperBound,
    /// How far |S_u × S_v| changes from the middle of the piece along u and along v up to its border, at most.
    taken: [UpperBound; 2],
}

impl PieceBounds {
    /// Whether the bounds are tight enough to stand: those of |S_u × S_v| from both sides lie within
    /// [`OFFSET_LENGTH_SPREAD`] of each other.
    fn is_tight(&self) -> bool {
        compare_exact(
            self.most.value(),
            self.least.value() * OFFSET_LENGTH_SPREAD,
            "the bounds of a length from both sides, whose ratio says how much the quotient by it holds",
        ) != Ordering::Greater
    }
}

/// The derivatives (i, j) of a function of (u, v) up to the third order, ascending by order, so that those a derivative
/// follows from by the product rule stand before it.
const DERIVATIVES_TO_THIRD: [(usize, usize); 10] = [
    (0, 0),
    (1, 0),
    (0, 1),
    (2, 0),
    (1, 1),
    (0, 2),
    (3, 0),
    (2, 1),
    (1, 2),
    (0, 3),
];

/// S_u and S_v as functions of (u, v) with their partial derivatives up to the order N − 1, as jets in u of jets in v:
/// place i of the outer and j of the inner jet holds ∂uⁱ ∂vʲ of the coordinate.
///
/// # Parameters
/// - `partial`: (i, j) ↦ the coordinates of ∂uⁱ ∂vʲ S, asked for 1 ≤ i + j ≤ N.
///
/// # Returns
/// [S_u, S_v]. The places with i + j ≥ N would hold derivatives of S above the order N; they are 0, and no place below
/// them depends on them in a sum, a product, a root or a quotient, each of which fills place (i, j) from the places
/// (a, b) with a ≤ i and b ≤ j alone.
///
/// # Preconditions
/// N ≥ 1.
fn tangents<const N: usize>(partial: impl Fn(usize, usize) -> [f64; 3]) -> [Jet3<Jet<f64, N>, N>; 2] {
    let shifted = |du: usize, dv: usize| {
        let values: [[[f64; 3]; N]; N] = std::array::from_fn(|i| {
            std::array::from_fn(|j| if i + j < N { partial(i + du, j + dv) } else { [0.0; 3] })
        });
        Jet3::new(std::array::from_fn(|c| {
            Jet::new(std::array::from_fn(|i| {
                Jet::new(std::array::from_fn(|j| values[i][j][c]))
            }))
        }))
    };
    [shifted(1, 0), shifted(0, 1)]
}

/// The unit normal n = S_u × S_v / |S_u × S_v| with its partial derivatives, from S_u and S_v with theirs
/// ([`tangents`]).
///
/// # Preconditions
/// S_u × S_v does not vanish.
///
/// # Cost
/// 14 products of jets of N jets of N numbers, about N²(N + 1)² / 4 multiplications each.
fn unit_normal<const N: usize>([su, sv]: [Jet3<Jet<f64, N>, N>; 2]) -> Jet3<Jet<f64, N>, N> {
    length_and_unit_normal([su, sv]).1
}

/// [`unit_normal`] with the length |S_u × S_v| it divides by and its partial derivatives.
///
/// # Preconditions
/// Those of [`unit_normal`].
///
/// # Cost
/// That of [`unit_normal`].
fn length_and_unit_normal<const N: usize>(
    [su, sv]: [Jet3<Jet<f64, N>, N>; 2],
) -> (Jet<Jet<f64, N>, N>, Jet3<Jet<f64, N>, N>) {
    let normal = su.cross(sv);
    let length = normal.dot(normal).root();
    (length, normal.times(length.reciprocal()))
}

/// The unit normal of a surface with its partial derivatives up to the order N − 1 ([`unit_normal`]), from those of the
/// surface at a point: `base` up to the order N or the third, whichever is lower, and `fourth`, its fourth ones, read
/// where N = 4.
///
/// # Preconditions
/// 2 ≤ N ≤ 4; `base` holds the derivatives up to the order min(N, 3) at a point where S_u × S_v does not vanish.
///
/// # Cost
/// That of [`unit_normal`].
fn normal_jets<const N: usize>(base: &SurfaceDerivatives, fourth: [Vec3; FOURTH_DERIVATIVES]) -> Jet3<Jet<f64, N>, N> {
    unit_normal(tangents::<N>(|i, j| {
        let partial = if i + j == NEXT_DERIVATIVE_ORDER {
            fourth[i]
        } else {
            base.at(i, j)
        };
        partial.into()
    }))
}

/// The unit normal of a surface and its partial derivatives up to the order N − 1 at a point ([`normal_jets`]), from
/// the derivatives `base` of the surface there up to the order N.
///
/// # Preconditions
/// 2 ≤ N ≤ 3; those of [`normal_jets`].
///
/// # Cost
/// That of [`unit_normal`].
fn normal_derivatives<const N: usize>(base: &SurfaceDerivatives) -> SurfaceDerivatives {
    let jets = normal_jets::<N>(base, [Vec3::ZERO; FOURTH_DERIVATIVES]);
    let mut d = SurfaceDerivatives::new(N - 1);
    for k in 0..N {
        for i in 0..=k {
            let [x, y, z] = partial_of(&jets, i, k - i);
            d.set(i, k - i, Vec3::new(x, y, z));
        }
    }
    d
}

/// The coordinates of ∂uⁱ ∂vʲ of a vector held as jets in u of jets in v.
///
/// # Preconditions
/// i, j < N.
fn partial_of<const N: usize>(vector: &Jet3<Jet<f64, N>, N>, i: usize, j: usize) -> [f64; 3] {
    std::array::from_fn(|c| vector.coordinate(c).derivative(i).derivative(j))
}

/// The ranges between neighbouring boundaries of the spans of one direction ([`SurfaceEval::spans`]); for one
/// boundary, a range of one value, that range of no width.
fn between(spans: &[f64]) -> Vec<(f64, f64)> {
    match spans {
        [a] => vec![(*a, *a)],
        _ => spans.windows(2).map(|w| (w[0], w[1])).collect(),
    }
}

/// The one or two halves of [lo, hi] and how many: one, the range itself, where it is a sliver ([`is_sliver`]), which
/// is not divided further.
fn halves(lo: f64, hi: f64) -> ([(f64, f64); 2], usize) {
    if is_sliver(lo, hi) {
        ([(lo, hi); 2], 1)
    } else {
        let middle = (lo + hi) / 2.0;
        ([(lo, middle), (middle, hi)], 2)
    }
}

impl OffsetSurface {
    /// The offset surface on `base` at `distance` along its normal.
    ///
    /// # Parameters
    /// - `base`: the surface offset.
    /// - `distance`: the distance along the normal of the base, in mm; negative against it.
    ///
    /// # Returns
    /// The surface, or nothing where `base` carries no offset surface ([`Surface::carries_offset`]): a plane, a
    /// cylinder, a cone, a sphere, a torus and an offset surface, whose offsets are surfaces of their own types, and
    /// a surface without fourth derivatives, without enclosures of its derivatives or with a pole.
    ///
    /// # Preconditions
    /// `distance` is finite and not 0.
    ///
    /// # Cost
    /// O(1) and what the base needs to name its poles.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Circle, Curve, ExtrusionSurface, Frame, OffsetSurface, Surface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle of radius 2 about z, extruded along z: the offset by 0.5 along its normal lies at the radius 2.5.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Circle(Circle::new(frame, 2.0)), Vec3::Z)));
    /// let offset = OffsetSurface::on(base, 0.5).expect("an extrusion of a circle carries an offset surface");
    /// let p = offset.eval(0.3, 1.0);
    /// assert!((Vec3::new(p.x, p.y, 0.0).length() - 2.5).abs() < 1e-14 && (p.z - 1.0).abs() < 1e-14);
    /// ```
    pub fn on(base: Surface, distance: f64) -> Option<OffsetSurface> {
        assert!(
            distance.is_finite()
                && compare_exact(distance, 0.0, "a distance as given: exactly zero offsets nothing") != Ordering::Equal,
            "an offset surface lies a finite distance that is not 0 from its base, got {distance}"
        );
        base.carries_offset().then(|| OffsetSurface {
            base,
            distance,
            bounds: Arc::default(),
            memo: Arc::default(),
        })
    }

    /// The surface offset.
    pub fn base(&self) -> &Surface {
        &self.base
    }

    /// The distance from the base along its normal, in mm; negative against it.
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// The box `b` cut at the ends beyond which the surface is not evaluated ([`Surface::held_at_ends`]): those of the
    /// base.
    ///
    /// # Cost
    /// That of the base.
    pub fn held_at_ends(&self, b: Box2) -> Box2 {
        self.base.held_at_ends(b)
    }

    /// Whether the surface is proven regular over `region`, with the normal of its base: (1 − d·κ₁)(1 − d·κ₂) > 0 at
    /// every point of it, and both factors positive ([`crate::Principal::clears`]).
    ///
    /// The region is taken span by span of the base ([`SurfaceEval::spans`]), within which the curvatures of the base
    /// are continuous. Over a piece of a span the proof is: at its middle both factors are positive, clear of the
    /// centres of curvature by more than the linear resolution; and over the whole piece |S_u × S_v| and
    /// (O_u × O_v) · n are positive, each from its value at the middle less what its slopes take off it up to the
    /// border, from the lengths of the derivatives ([`OffsetSurface::length_bounds`]). Then the product of the
    /// factors, the second over the first, is positive over the piece, so neither factor changes its sign in it. The
    /// slopes of the second hold no slope of n, which lies across n: along u it is
    /// (O_uu × O_v + O_u × O_uv) · n ≤ |O_uu| · |O_v| + |O_u| · |O_uv|, along v the same with u and v exchanged. A
    /// piece that is not proven is halved along the direction that takes more off the first of the two that is not,
    /// down to [`OFFSET_REGULARITY_HALVINGS`] halvings of a span.
    ///
    /// # Parameters
    /// - `region`: the region of the parameter plane the surface is used over.
    ///
    /// # Returns
    /// False where a middle of a piece is not clear of a centre of curvature, where the base has no normal or no
    /// bounds over a piece, and where the proof does not close within the halvings: the surface is then not proven
    /// regular, which is not a proof that it folds.
    ///
    /// # Preconditions
    /// `region` is bounded, not empty and lies in the domain.
    ///
    /// # Cost
    /// Per span of the base in `region` that of [`OffsetSurface::length_bounds`] once where the first piece is proven;
    /// at most 2¹² pieces per span otherwise. One allocation, the spans.
    pub fn is_regular_over(&self, region: Box2) -> bool {
        self.spans_in(region)
            .into_iter()
            .all(|span| self.is_regular_over_piece(span, OFFSET_REGULARITY_HALVINGS))
    }

    /// The parts of `region` within the spans of the base ([`SurfaceEval::spans`]): within each the base is smooth,
    /// and it has its enclosures.
    ///
    /// # Cost
    /// The spans of the base; two allocations and that of the parts.
    fn spans_in(&self, region: Box2) -> Vec<Box2> {
        let (us, vs) = self.base.spans(region);
        let (pu, pv) = (between(&us), between(&vs));
        pu.iter()
            .flat_map(|&(u0, u1)| {
                pv.iter()
                    .map(move |&(v0, v1)| Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1)))
            })
            .collect()
    }

    /// [`OffsetSurface::is_regular_over`] over a piece of one span of the base, halved up to `halvings` times.
    fn is_regular_over_piece(&self, piece: Box2, halvings: usize) -> bool {
        let middle = piece.center();
        // The base at the middle once, to the order the bounds need: the lower orders serve the normal, the curvatures
        // and the first derivatives of the offset.
        let at = self.base.derivatives(middle.x, middle.y, MAX_DERIVATIVE_ORDER);
        let (Some(normal), Some(forms)) = (at.normal(), at.fundamental_forms()) else {
            return false;
        };
        if !forms.principal().clears(self.distance) {
            return false;
        }
        let Some(bounds) = self.length_bounds_at(piece, &at) else {
            return false;
        };
        let positive = |least: LowerBound| least.exceeds(UpperBound::ZERO);
        let (reach_u, reach_v) = half_widths(piece, middle);
        let of = &bounds.offset;
        let (along_u, along_v) = (of[1][0], of[0][1]);
        // (O_u × O_v) · n, at the middle as computed, and what its slopes take off it.
        let offset = self.derivatives_from::<2>(&at, [Vec3::ZERO; FOURTH_DERIVATIVES]);
        let value = offset.at(1, 0).cross(offset.at(0, 1)).dot(normal);
        let taken = [
            (of[2][0] * along_v + along_u * of[1][1]) * reach_u,
            (of[1][1] * along_v + along_u * of[0][2]) * reach_v,
        ];
        let turned = LowerBound::new(value).minus(taken[0] + taken[1]);
        if positive(bounds.least) && positive(turned) {
            return true;
        }
        if halvings == 0 {
            return false;
        }
        let open = if positive(bounds.least) { taken } else { bounds.taken };
        let more_along_v = compare_exact(
            open[1].value(),
            open[0].value(),
            "what the two directions take off a quantity, the larger of which is halved; a tie halves along u",
        ) == Ordering::Greater;
        let (us, in_u) = halves(piece.min.x, piece.max.x);
        let (vs, in_v) = halves(piece.min.y, piece.max.y);
        // A direction without a width is not halved; the other one is, where it has one.
        let along_v = match (in_u, in_v) {
            (1, 1) => return false,
            (1, _) => true,
            (_, 1) => false,
            _ => more_along_v,
        };
        let parts = if along_v { &vs[..in_v] } else { &us[..in_u] };
        parts.iter().all(|&(lo, hi)| {
            let half = if along_v {
                Box2::new(Vec2::new(piece.min.x, lo), Vec2::new(piece.max.x, hi))
            } else {
                Box2::new(Vec2::new(lo, piece.min.y), Vec2::new(hi, piece.max.y))
            };
            self.is_regular_over_piece(half, halvings - 1)
        })
    }

    /// Bounds of the first and third partials over `region`. Intersection and classification searches on the same
    /// surface ask for the same rectangles, including the spans of the base. Both orders use the same subdivision.
    ///
    /// # Cost
    /// A lookup in O(log n) for n rectangles kept, and [`Self::bounds_over_quarters`] on a miss.
    fn regional_bounds(&self, region: Box2) -> Option<RegionalBounds> {
        self.bounds.get_or_build(region.total_order_key(), || {
            self.bounds_over_quarters(region, OFFSET_BOUND_QUARTERINGS)
        })
    }

    /// The bounds over `region`, subdivided where the bounds of the length of the normal are loose. Empty if the
    /// base gives no bounds on a required piece. At most `quarterings` subdivisions on a path.
    ///
    /// # Preconditions
    /// `region` is bounded and not empty.
    ///
    /// # Cost
    /// One call of [`Self::length_bounds`] on each visited rectangle, no allocation for subdivision.
    fn bounds_over_quarters(&self, region: Box2, quarterings: usize) -> Option<RegionalBounds> {
        let bounds = self.length_bounds(region)?;
        let (us, in_u) = halves(region.min.x, region.max.x);
        let (vs, in_v) = halves(region.min.y, region.max.y);
        if bounds.is_tight() || quarterings == 0 || in_u * in_v == 1 {
            return Some(RegionalBounds::of(&bounds));
        }
        let mut largest = RegionalBounds::ZERO;
        for &(u0, u1) in &us[..in_u] {
            for &(v0, v1) in &vs[..in_v] {
                let piece = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
                largest = largest.larger(self.bounds_over_quarters(piece, quarterings - 1)?);
            }
        }
        Some(largest)
    }

    /// Bounds of the lengths of the derivatives of the offset over `piece` up to the third order, with those of
    /// |S_u × S_v| they come from ([`PieceBounds`]).
    ///
    /// From lengths alone, which no choice of axes loosens: those of the derivatives of the base over the piece, up to
    /// the second order from its middle by the bounds of the third ([`second_derivative_bounds`]), the third and the
    /// fourth its own ([`SurfaceEval::higher_derivative_bounds`]); then N = S_u × S_v by the product rule; then g = |N|
    /// and n = N / g from N = g · n by the product rule. For a derivative α of n, with the sums over the derivatives β
    /// of it other than none and all (C(α, β) the binomials, `apart` and `along` its parts across n and along it, and
    /// a, b the lengths of what they name):
    /// - along: n · n = 1 gives 2 n·n_α = −Σ C n_β · n_{α−β};
    /// - of g: n · N_α = Σ C (n·n_β) g_{α−β} gives |g_α| ≤ |N_α| + Σ C along_β · g_{α−β} + along_α · g;
    /// - apart: the parts across n of N_α = Σ C n_β g_{α−β} give apart_α ≤ (|N_α| + Σ C |n_β| g_{α−β}) / g.
    ///
    /// These lose what cancels: along a circle |N_u| is the turn of N, and g does not change at all; and near a
    /// centre of curvature S_uu and d · n_uu cancel. So the first and second ones of g, of n and at last of O are taken
    /// from the middle by the bounds of the next order where that is less, and the rules for g and n run again with
    /// them ([`OFFSET_BOUND_PASSES`]). The derivatives at the middle are as computed: as in the Taylor patches, the
    /// error of the evaluation there is not added.
    ///
    /// Empty where the base has no bounds over the piece.
    ///
    /// # Preconditions
    /// `piece` lies in the domain, is bounded and not empty.
    ///
    /// # Cost
    /// The higher derivative bounds of the base, its derivatives up to the third order at the middle and some 800
    /// operations; no allocation.
    fn length_bounds(&self, piece: Box2) -> Option<PieceBounds> {
        let middle = piece.center();
        self.length_bounds_at(piece, &self.base.derivatives(middle.x, middle.y, MAX_DERIVATIVE_ORDER))
    }

    /// [`OffsetSurface::length_bounds`] with the derivatives of the base at the middle of `piece` given: `at`, up to
    /// the third order.
    ///
    /// # Preconditions
    /// Those of [`OffsetSurface::length_bounds`]; `at` holds the derivatives of the base up to the third order at the
    /// middle of `piece`.
    ///
    /// # Cost
    /// That of [`OffsetSurface::length_bounds`] without the evaluation of the base.
    fn length_bounds_at(&self, piece: Box2, at: &SurfaceDerivatives) -> Option<PieceBounds> {
        let higher = self.base.higher_derivative_bounds(piece)?;
        let middle = piece.center();
        let (reach_u, reach_v) = half_widths(piece, middle);
        let [uu, uv, vv] = second_derivative_bounds(at, higher.third, reach_u, reach_v).map(UpperBound::new);
        let first = |i: usize, j: usize, along_u: UpperBound, along_v: UpperBound| {
            UpperBound::length(at.at(i, j)) + along_u * reach_u + along_v * reach_v
        };
        // Of the base, entry (i, j) of ∂uⁱ ∂vʲ S; the point itself is asked by nothing.
        let mut base = [[UpperBound::ZERO; NEXT_DERIVATIVE_ORDER + 1]; NEXT_DERIVATIVE_ORDER + 1];
        base[1][0] = first(1, 0, uu, uv);
        base[0][1] = first(0, 1, uv, vv);
        [base[2][0], base[1][1], base[0][2]] = [uu, uv, vv];
        for (i, bound) in higher.third.into_iter().enumerate() {
            base[i][MAX_DERIVATIVE_ORDER - i] = bound;
        }
        for (i, bound) in higher.fourth.into_iter().enumerate() {
            base[i][NEXT_DERIVATIVE_ORDER - i] = bound;
        }
        let times = |p: usize, i: usize| UpperBound::new(binomial(p, i));
        // Of N, and of its length from both sides.
        let mut cross: LengthBounds = [[UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];
        for (p, q) in DERIVATIVES_TO_THIRD {
            for i in 0..=p {
                for j in 0..=q {
                    let term = base[i + 1][j] * base[p - i][q - j + 1];
                    cross[p][q] = cross[p][q] + times(p, i) * times(q, j) * term;
                }
            }
        }
        let point = |v: Vec3| [v.x, v.y, v.z].map(Range::point);
        let length = point(at.at(1, 0).cross(at.at(0, 1)));
        let sides = |change: UpperBound| {
            let least = LowerBound::length_over(length).minus(change);
            (least, UpperBound::length_over(length) + change)
        };
        let (least, most) = sides(cross[1][0] * reach_u + cross[0][1] * reach_v);
        // Of g, of n and of the part of its derivatives along n.
        let mut g: LengthBounds = cross;
        let mut n: LengthBounds = [[UpperBound::ZERO; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];
        let mut along = n;
        g[0][0] = most;
        n[0][0] = UpperBound::new(1.0);
        let bound = |(p, q): (usize, usize),
                     (least, most): (LowerBound, UpperBound),
                     g: &mut LengthBounds,
                     n: &mut LengthBounds,
                     along: &mut LengthBounds| {
            let (mut twice_along, mut of_g, mut apart) = (UpperBound::ZERO, cross[p][q], cross[p][q]);
            for i in 0..=p {
                for j in 0..=q {
                    if (i, j) == (0, 0) || (i, j) == (p, q) {
                        continue;
                    }
                    let c = times(p, i) * times(q, j);
                    twice_along = twice_along + c * n[i][j] * n[p - i][q - j];
                    of_g = of_g + c * along[i][j] * g[p - i][q - j];
                    apart = apart + c * n[i][j] * g[p - i][q - j];
                }
            }
            along[p][q] = twice_along.scaled(0.5);
            g[p][q] = of_g + along[p][q] * most;
            let apart = apart.over(least);
            n[p][q] = (apart * apart + along[p][q] * along[p][q]).root();
        };
        for which in DERIVATIVES_TO_THIRD.into_iter().skip(1) {
            bound(which, (least, most), &mut g, &mut n, &mut along);
        }
        // The second and then the first derivatives of g and of n from those at the middle by the bounds of the next
        // order, and the third ones again with them.
        let (g_at, n_at) = length_and_unit_normal(tangents::<MAX_DERIVATIVE_ORDER>(|i, j| at.at(i, j).into()));
        let (mut least, mut most) = (least, most);
        for _ in 0..OFFSET_BOUND_PASSES {
            for (p, q) in DERIVATIVES_TO_THIRD.into_iter().skip(1).take(5).rev() {
                let from_middle = |value: UpperBound, over: &LengthBounds| {
                    value + over[p + 1][q] * reach_u + over[p][q + 1] * reach_v
                };
                let [x, y, z] = partial_of(&n_at, p, q);
                let length = UpperBound::new(g_at.derivative(p).derivative(q).abs());
                g[p][q] = g[p][q].smaller(from_middle(length, &g));
                n[p][q] = n[p][q].smaller(from_middle(UpperBound::length(Vec3::new(x, y, z)), &n));
            }
            (least, most) = sides(g[1][0] * reach_u + g[0][1] * reach_v);
            g[0][0] = most;
            for (p, q) in DERIVATIVES_TO_THIRD.into_iter().skip(1) {
                let kept = (g[p][q], n[p][q]);
                bound((p, q), (least, most), &mut g, &mut n, &mut along);
                g[p][q] = g[p][q].smaller(kept.0);
                n[p][q] = n[p][q].smaller(kept.1);
            }
        }
        let distance = UpperBound::new(self.distance.abs());
        let mut offset = n;
        for (p, q) in DERIVATIVES_TO_THIRD {
            offset[p][q] = base[p][q] + distance * n[p][q];
        }
        // The second and then the first ones of the offset from those at the middle as well.
        for (p, q) in DERIVATIVES_TO_THIRD.into_iter().skip(1).take(5).rev() {
            let [x, y, z] = partial_of(&n_at, p, q);
            let middle = UpperBound::length(at.at(p, q) + Vec3::new(x, y, z) * self.distance);
            let from_middle = middle + offset[p + 1][q] * reach_u + offset[p][q + 1] * reach_v;
            offset[p][q] = offset[p][q].smaller(from_middle);
        }
        Some(PieceBounds {
            offset,
            normal: n,
            least,
            most,
            taken: [g[1][0] * reach_u, g[0][1] * reach_v],
        })
    }

    /// The point and the partial derivatives up to the order N − 1 at (u, v): those of the base and d times those of
    /// its unit normal ([`unit_normal`] at a point), from the derivatives of the base up to the order N.
    ///
    /// # Preconditions
    /// 2 ≤ N ≤ 4; (u, v) lies in the domain, off the poles of the base.
    fn derivatives_to<const N: usize>(&self, u: f64, v: f64) -> SurfaceDerivatives {
        let base = self.base.derivatives(u, v, N.min(MAX_DERIVATIVE_ORDER));
        let fourth = if N > MAX_DERIVATIVE_ORDER {
            self.base
                .fourth_derivatives(u, v)
                .expect("the base of an offset surface has fourth derivatives")
        } else {
            [Vec3::ZERO; FOURTH_DERIVATIVES]
        };
        self.derivatives_from::<N>(&base, fourth)
    }

    /// The derivatives of [`OffsetSurface::derivatives_to`] from those of the base at the point: `base` up to the order
    /// N or the third, whichever is lower (higher orders unread), and `fourth`, its fourth ones, read where N = 4.
    ///
    /// # Preconditions
    /// 2 ≤ N ≤ 4; `base` holds the derivatives of the base up to the order min(N, 3) at a point off its poles.
    ///
    /// # Cost
    /// The products of jets of [`unit_normal`]; no evaluation of the base.
    fn derivatives_from<const N: usize>(
        &self,
        base: &SurfaceDerivatives,
        fourth: [Vec3; FOURTH_DERIVATIVES],
    ) -> SurfaceDerivatives {
        let order = N - 1;
        let normal = normal_jets::<N>(base, fourth);
        let mut d = SurfaceDerivatives::new(order);
        for k in 0..=order {
            for i in 0..=k {
                let [x, y, z] = partial_of(&normal, i, k - i);
                d.set(i, k - i, base.at(i, k - i) + Vec3::new(x, y, z) * self.distance);
            }
        }
        d
    }

    /// The Taylor patch of S + d · n over `region` ([`Surface::approximate`]): the Taylor polynomial of the base plus d
    /// times that of its unit normal n, each of the degree one below the order of its own bounds over the region
    /// ([`summed_taylor`]): the base to the third degree where its fourth bounds are finite and to the second where
    /// only its third are ([`HigherDerivativeBounds::remainder_order`]), n to the second degree where the bounds of its
    /// third derivatives are finite and to the first where only those of its second are
    /// ([`OffsetSurface::length_bounds`]). It deviates by the remainder of the base and |d| times that of n. Where the
    /// third derivatives of the base jump within the region, it has no fourth bounds and n no third ones, and the
    /// patch is of the degree 2 in the base and 1 in n; a Taylor polynomial of O itself would need bounds of the third
    /// derivatives of O, which hold those of the fourth order of the base, and has none there. The bounds of the second
    /// derivatives are those of the region; the cone of the normals where the patch makes no statement that of the
    /// base. Empty where the base or n has no finite bounds of either order.
    ///
    /// # Preconditions
    /// `region` lies in the domain, is bounded and has a width in both directions.
    ///
    /// # Cost
    /// The higher derivative bounds of the base, the bounds of the region ([`OffsetSurface::regional_bounds`], a
    /// lookup where asked before), one evaluation of the base up to the third order at the middle, the unit normal on
    /// jets of the order 3 at most, and the some 400 operations of the Bernstein form; no allocation.
    pub(crate) fn approximation(&self, region: Box2) -> Option<Approximation> {
        let base_bounds = self.base.higher_derivative_bounds(region)?;
        let base_order = base_bounds.remainder_order()?;
        let regional = self.regional_bounds(region)?;
        let normal_order = finite_order(&regional.normal_third, &regional.normal_second)?;
        // The base up to the order of its own polynomial and that of n, which takes one order more of it.
        let (own, of_normal) = (base_order.len() - 2, normal_order.len() - 2);
        let middle = region.center();
        let at = self.base.derivatives(middle.x, middle.y, own.max(of_normal + 1));
        let normal = match of_normal {
            1 => normal_derivatives::<2>(&at),
            _ => normal_derivatives::<3>(&at),
        };
        let terms = [
            TaylorTerm::new(&at, base_order, 1.0),
            TaylorTerm::new(&normal, normal_order, self.distance),
        ];
        let (patch, deviation, first) = summed_taylor(&terms, region);
        // |O_uu|, |O_uv|, |O_vv|, the order of the approximation.
        let [vv, uv, uu] = regional.second.map(UpperBound::value);
        Some(certified(patch, deviation, first, [uu, uv, vv], || {
            self.base.normal_cone(region)
        }))
    }

    /// The parameter line `line` of this surface as a curve on it, closing with `period` where the surface repeats
    /// along it.
    fn line_on(&self, line: Line2, period: Option<f64>) -> Curve {
        let surface = Surface::Offset(Arc::new(self.clone()));
        let pcurve = PCurve::Line2(line);
        Curve::Surface(Arc::new(match period {
            Some(period) => SurfaceCurve::closing(surface, pcurve, period),
            None => SurfaceCurve::new(surface, pcurve),
        }))
    }
}

impl SurfaceEval for OffsetSurface {
    /// S + d · n from the first derivatives of the base, one evaluation of it.
    fn eval(&self, u: f64, v: f64) -> Vec3 {
        let at = self.base.derivatives(u, v, 1);
        let normal = at
            .normal()
            .expect("an offset surface is evaluated where its base is regular");
        at.at(0, 0) + normal * self.distance
    }

    /// The derivatives of S + d · n, from those of the base one order higher: up to the third from its fourth
    /// derivatives ([`OffsetSurface::derivatives_to`]).
    fn derivatives(&self, u: f64, v: f64, order: usize) -> SurfaceDerivatives {
        match order {
            0 => {
                let mut d = SurfaceDerivatives::new(0);
                d.set(0, 0, self.eval(u, v));
                d
            }
            1 => self.derivatives_to::<2>(u, v),
            2 => self.derivatives_to::<3>(u, v),
            _ => self.derivatives_to::<{ MAX_DERIVATIVE_ORDER + 1 }>(u, v),
        }
    }

    /// That of the base: where the surface is regular, O_u × O_v is a positive multiple of S_u × S_v.
    fn normal(&self, u: f64, v: f64) -> Vec3 {
        self.base.normal(u, v)
    }

    /// Those of the base.
    fn periods(&self) -> (Option<f64>, Option<f64>) {
        self.base.periods()
    }

    /// That of the base. Where the distance reaches a centre of curvature within it the surface is not regular, which
    /// its creator excludes where it is used ([`OffsetSurface::is_regular_over`]).
    fn domain(&self, within: Box2) -> Domain {
        self.base.domain(within)
    }

    /// That of the base.
    fn defined_region(&self) -> Option<Box2> {
        self.base.defined_region()
    }

    /// The box of the base, grown per coordinate by d times the range of that coordinate of the normals over the
    /// region ([`NormalCone::coordinate_ranges`] of [`SurfaceEval::normal_cone`]): every point is one of the base moved
    /// by d along a normal of the region. Both shrink with the region; where the cone makes no statement, the box
    /// grows by |d| to every side.
    fn bounding_box(&self, region: Box2) -> Box3 {
        let base = self.base.bounding_box(region);
        let moved = self
            .base
            .normal_cone(region)
            .coordinate_ranges()
            .map(|n| n.scaled(self.distance));
        let ranges: [Range; 3] =
            std::array::from_fn(|k| Range::new(base.min.component(k), base.max.component(k)).plus(moved[k]));
        Box3::new(
            Vec3::new(ranges[0].lo(), ranges[1].lo(), ranges[2].lo()),
            Vec3::new(ranges[0].hi(), ranges[1].hi(), ranges[2].hi()),
        )
    }

    /// That of the base.
    fn normal_cone(&self, region: Box2) -> NormalCone {
        self.base.normal_cone(region)
    }

    /// That of the base along `d`, moved by the distance times the range of n · `d` over the cone of the normals
    /// ([`NormalCone::dot_bound`]): along the normal at the middle of a small region the offset so lies the distance
    /// from its base, where its box does not part from that of the base.
    fn extent_along(&self, region: Box2, d: Vec3) -> (f64, f64) {
        let (lo, hi) = self.base.extent_along(region, d);
        let bound = self.base.normal_cone(region).dot_bound();
        let along = Range::new(-bound(-d), bound(d)).scaled(self.distance);
        let moved = Range::new(lo, hi).plus(along);
        (moved.lo(), moved.hi())
    }

    /// Those of the first derivatives ([`OffsetSurface::length_bounds`]): span by span of the base in the region, since
    /// the first derivatives of the offset may jump across the lines between them and are bounded on either side, the
    /// largest of which bounds them over the region; within a span over its quarters where they are loose
    /// ([`OFFSET_BOUND_QUARTERINGS`]). Empty where the base has no bounds over a span.
    fn derivative_bounds(&self, region: Box2) -> Option<Vec2> {
        let mut largest = [UpperBound::ZERO; 2];
        for span in self.spans_in(region) {
            let over = self.regional_bounds(span)?.first;
            largest = std::array::from_fn(|k| largest[k].larger(over[k]));
        }
        Some(Vec2::new(largest[0].value(), largest[1].value()))
    }

    /// The third ones from the lengths of the derivatives of the base up to the fourth order
    /// ([`OffsetSurface::length_bounds`]); over the quarters of the region where they are loose
    /// ([`OFFSET_BOUND_QUARTERINGS`]). The fourth ones are ∞: they would take the fifth derivatives of the base. Empty
    /// where the base has no bounds over the region.
    ///
    /// # Cost
    /// That of [`OffsetSurface::regional_bounds`].
    fn higher_derivative_bounds(&self, region: Box2) -> Option<HigherDerivativeBounds> {
        Some(HigherDerivativeBounds {
            third: self.regional_bounds(region)?.third,
            fourth: [UpperBound::new(f64::INFINITY); FOURTH_DERIVATIVES],
        })
    }

    /// Those of the base.
    fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        self.base.spans(region)
    }

    /// Those of the base.
    fn span_widths(&self, u: f64, v: f64) -> Vec2 {
        self.base.span_widths(u, v)
    }

    /// The lines of the base: its seams; and its joints one order lower, since the normal holds the first derivatives
    /// of the base, so that a jump of the derivatives of the order k of the base is one of the order k − 1 of the
    /// offset. A joint of the order 1 of the base, across which the offset itself would jump, stays one of the order 1:
    /// no such line lies where the surface is used.
    fn singularities(&self, region: Box2) -> Vec<Singularity> {
        let mut lines = self.base.singularities(region);
        for line in &mut lines {
            if let SingularityKind::Joint(order) = line.kind {
                line.kind = SingularityKind::Joint(order.saturating_sub(1).max(1));
            }
        }
        lines
    }

    /// None: the base has none.
    fn poles(&self) -> Vec<Singularity> {
        Vec::new()
    }

    /// The curve of the line on this surface, with its parameter.
    fn parameter_line(&self, axis: ParameterAxis, at: f64) -> Option<Curve> {
        let (pu, pv) = self.periods();
        Some(match axis {
            ParameterAxis::U => self.line_on(Line2::new(Vec2::new(0.0, at), Vec2::new(1.0, 0.0)), pu),
            ParameterAxis::V => self.line_on(Line2::new(Vec2::new(at, 0.0), Vec2::new(0.0, 1.0)), pv),
        })
    }

    /// As on the base: the lines of curvature of a surface and of its offsets are the same.
    fn has_principal_parameter_lines(&self, region: Box2) -> bool {
        self.base.has_principal_parameter_lines(region)
    }

    /// Those of the base.
    fn parameters_are_lengths(&self) -> [bool; 2] {
        self.base.parameters_are_lengths()
    }

    /// The offset surface on the image of the base, at the distance times the length factor of `t`; under a
    /// reflection at the opposite distance, since the normal of the image, its S_u × S_v, points against the image of
    /// the normal.
    fn similar(&self, t: &Transform) -> Option<Surface> {
        let base = self.base.similar(t)?;
        let side = if t.is_mirror() { -1.0 } else { 1.0 };
        OffsetSurface::on(base, self.distance * t.length_factor() * side).map(|o| Surface::Offset(Arc::new(o)))
    }
}

/// A short description for developers, e.g. `offset by 1.5 of sweep of line along ellipse a=5 b=3, twist 0.5/mm`.
impl fmt::Display for OffsetSurface {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "offset by {} of {}", self.distance, self.base)
    }
}

#[cfg(test)]
mod tests;
