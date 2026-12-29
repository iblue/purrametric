//! Exact predicates in the plane: on which side of a line a point lies, and whether a point lies inside the circle
//! through three others. Both decide by the sign of a determinant, and a wrong sign makes a triangulation
//! inconsistent (e.g. flips that never end on four points of a circle, as every sampled circle delivers). What rests on
//! the first alone is exact as well: the convex hull of points ([`convex_hull`]), and the line around points beside a
//! way that turns to the left alone ([`left_turns`]). Where a segment crosses a line, the share along it comes from the
//! determinants that decide its ends' sides, so that it is never undefined or beyond the segment however close to the
//! line the ends lie ([`crossing_share`]).
//!
//! Adaptive: the determinant is first computed in `f64` with a bound of its rounding error; only if the value lies
//! within the bound is it computed exactly as a sum of non-overlapping `f64` numbers (an expansion), whose sign is that
//! of its largest component. The in-circle determinant has a stage between the two (Shewchuk's stage B): computed
//! exactly from the differences of the coordinates as rounded to `f64`, which is the exact determinant where those
//! differences are exact (the usual case: the points of a triangulation lie close together, and the difference of two
//! nearby numbers is exact), and otherwise decides beyond a bound of the error of leaving out the rounding errors of
//! the differences. Every operation is a correctly rounded basic operation of IEEE 754, without fused
//! multiply-add, so the result is the same on every platform.
//!
//! The exact evaluation follows Shewchuk (Adaptive Precision Floating-Point Arithmetic and Fast Robust Geometric
//! Predicates, 1997): expansions in increasing magnitude without zero components, summed by merging in linear time
//! and multiplied by scaling one by each component of the other. They lie in buffers sized by the most components the
//! formula can produce: a triangulation evaluates exactly whenever four points lie on a circle up to rounding (every
//! sampled circle, the corners of every rectangle), so often that allocations and a quadratic sum would dominate it.
//! The large buffers of the in-circle determinant (about 33 KB) are allocated once per thread and reused, the small
//! ones lie on the stack.

use std::cell::RefCell;
use std::cmp::Ordering;

use crate::compare::compare_exact;
use crate::exact::{fast_two_sum, two_product, two_sum};
use crate::vector::Vec2;

/// Half the spacing of `f64` numbers at 1: the relative rounding error of a basic operation, 2⁻⁵³. Follows from the
/// format.
const EPSILON: f64 = f64::EPSILON / 2.0;

/// Relative bound of the rounding error of the orientation in `f64`, (3 + 16 ε) ε: three roundings of the products
/// and differences, with the second-order terms. Follows from the error analysis of the formula.
const ORIENT_BOUND: f64 = (3.0 + 16.0 * EPSILON) * EPSILON;

/// Relative bound of the rounding error of the in-circle determinant in `f64`, (10 + 96 ε) ε, with the permanent of
/// the absolute values. Follows from the error analysis of the formula.
const INCIRCLE_BOUND: f64 = (10.0 + 96.0 * EPSILON) * EPSILON;

/// Relative bound of the error of the in-circle determinant computed exactly from the rounded differences of the
/// coordinates, (4 + 48 ε) ε, with the permanent of the absolute values (Shewchuk's bound B): the error of leaving out
/// the rounding errors of the six differences. Follows from the error analysis of the formula.
const INCIRCLE_BOUND_ROUNDED: f64 = (4.0 + 48.0 * EPSILON) * EPSILON;

/// Relative bound of the error of the sum of the components of an expansion in `f64` against its exact value,
/// (3 + 8 ε) ε (Shewchuk's result bound). Follows from the error analysis of the sum.
const ESTIMATE_BOUND: f64 = (3.0 + 8.0 * EPSILON) * EPSILON;

/// The most components of a cross product of two rounded differences scaled by one of them: two per component.
const SCALED_ROUNDED: usize = 2 * PRODUCT_PARTS;

/// The most components of that scaled once more by the same difference.
const TWICE_ROUNDED: usize = 2 * SCALED_ROUNDED;

/// The most components of the exact difference of two `f64`: the rounded difference and its error.
const DIFFERENCE_PARTS: usize = 2;

/// The most components of the product of two differences: two per product of components.
const PRODUCT_PARTS: usize = 2 * DIFFERENCE_PARTS * DIFFERENCE_PARTS;

/// The most components of a sum of two such products: the lift x² + y² and the cross product x₁y₂ − x₂y₁ of the
/// in-circle determinant, and the orientation.
const FORM_PARTS: usize = 2 * PRODUCT_PARTS;

/// The most components of an expansion scaled by one `f64`: two per component, of a form at most.
const SCALED_PARTS: usize = 2 * FORM_PARTS;

/// The most components of a term of the in-circle determinant, a lift times a cross product.
const TERM_PARTS: usize = 2 * FORM_PARTS * FORM_PARTS;

/// The most components of the sum of two terms.
const PAIR_PARTS: usize = 2 * TERM_PARTS;

/// The most components of the in-circle determinant, the sum of three terms.
const DETERMINANT_PARTS: usize = 3 * TERM_PARTS;

/// The sign of the orientation of c against the line from a to b: `Greater` if c lies left of a → b (a, b, c
/// counterclockwise), `Less` if right, `Equal` if the three are collinear. Exact.
///
/// # Cost
/// Two products and a comparison; near collinearity an exact evaluation without allocation, except where both products
/// have a factor 0 (c is one of a and b, or the three lie on a line parallel to an axis), which four comparisons decide.
#[inline]
pub fn orient(a: Vec2, b: Vec2, c: Vec2) -> Ordering {
    orientation(a, b, c).0
}

/// The corners of the convex hull of `points` as indices into them, counterclockwise from the point of the smallest x,
/// of several the one of the smallest y. A point on a side of the hull is no corner, and of equal points only the first
/// can be one. Points that all lie on one line have two corners, the outermost, equal points one, and no points none.
/// Exact.
///
/// # Preconditions
/// The points are finite.
///
/// # Cost
/// O(n log n) comparisons and O(n) orientations ([`orient`]); three allocations.
///
/// # Examples
/// ```
/// use pm_numerics::{Vec2, convex_hull};
///
/// // A square with its middle and the middle of a side: only the four corners are corners of the hull.
/// let points = [(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (2.0, 2.0), (1.0, 0.0), (0.0, 2.0)].map(|(x, y)| Vec2::new(x, y));
/// assert_eq!(convex_hull(&points), [0, 2, 3, 5]);
/// ```
pub fn convex_hull(points: &[Vec2]) -> Vec<usize> {
    assert!(points.iter().all(|p| p.is_finite()), "a hull is one of finite points");
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| lexicographic(points[a], points[b]).then(a.cmp(&b)));
    order.dedup_by(|later, earlier| lexicographic(points[*later], points[*earlier]) == Ordering::Equal);
    if order.len() < 3 {
        return order;
    }
    // Below the points from left to right, then above them back, each time without the last, where the other begins.
    let mut hull = left_turns(points, order.iter().copied());
    hull.pop();
    hull.extend(left_turns(points, order.iter().rev().copied()));
    hull.pop();
    hull
}

/// The order of two points by x, of the same x by y. Along a line it is the order of its points in one of its two
/// directions. Exact.
fn lexicographic(a: Vec2, b: Vec2) -> Ordering {
    let reason = "the exact order of points along x and y, by which the points of a line follow each other";
    compare_exact(a.x, b.x, reason).then(compare_exact(a.y, b.y, reason))
}

/// The corners of a line from the first point of `order` to the last that turns to the left alone, as the boundary of
/// a convex region does, but may wind on farther than once around: the points of `points` one after the other, each in
/// the place of the last corners before it for as long as the line would turn to the right there on its way to the
/// point, or go straight on. A turn straight back is one to the left. The indices of the corners in `points`, the first
/// and the last of `order` always among them. Exact.
///
/// Over points ordered by x it is the lower part of their convex hull ([`convex_hull`]). Over points on the right of a
/// way, in its order, it goes around them as closely as such a line can, as long as the way does not run back beside
/// itself.
///
/// # Preconditions
/// The indices are those of points.
///
/// # Cost
/// O(n) orientations ([`orient`]); one allocation.
///
/// # Examples
/// ```
/// use pm_numerics::{Vec2, left_turns};
///
/// // Around a square, from its middle on: the line winds on past the point above the middle.
/// let points = [(0.0, 0.0), (0.0, 1.0), (-1.0, 1.0), (-1.0, 0.0), (-1.0, -1.0), (1.0, -1.0), (1.0, 2.0), (0.0, 2.0)];
/// let points = points.map(|(x, y)| Vec2::new(x, y));
/// assert_eq!(left_turns(&points, 0..points.len()), [0, 1, 2, 4, 5, 6, 7]);
/// ```
pub fn left_turns(points: &[Vec2], order: impl IntoIterator<Item = usize>) -> Vec<usize> {
    let mut chain: Vec<usize> = Vec::new();
    for next in order {
        while let [.., a, b] = chain[..] {
            let [a, b, to] = [a, b, next].map(|point| points[point]);
            let goes = match orient(a, b, to) {
                Ordering::Less => true,
                Ordering::Greater => false,
                // On the line through both: straight on, or back.
                Ordering::Equal => {
                    let (on, further) = (lexicographic(a, b), lexicographic(b, to));
                    on == Ordering::Equal || further != on.reverse()
                }
            };
            if !goes {
                break;
            }
            chain.pop();
        }
        chain.push(next);
    }
    chain
}

impl Vec2 {
    /// Barycentric weights in a half-open triangle. A point on a shared side
    /// belongs to the triangle containing a point infinitesimally above it,
    /// with a second-order displacement to the left. The same rule assigns a
    /// vertex of a planar triangulation to at most one incident triangle.
    /// Weights refer to the unperturbed point, in the order of the corners.
    ///
    /// # Preconditions
    /// All coordinates are finite and in the range of [`orient`].
    ///
    /// # Errors
    /// Returns `None` outside the half-open triangle or for collinear corners.
    ///
    /// # Cost
    /// At most three exact orientation predicates and no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec2;
    /// let tri = [Vec2::ZERO, Vec2::new(1.0,0.0), Vec2::new(0.0,1.0)];
    /// assert_eq!(Vec2::new(0.5,0.0).half_open_barycentric(tri), Some([0.5,0.5,0.0]));
    /// assert!(Vec2::new(0.5,0.5).half_open_barycentric(tri).is_none());
    /// ```
    pub fn half_open_barycentric(self, [a, b, c]: [Vec2; 3]) -> Option<[f64; 3]> {
        // At a collinear point the two leading terms of the perturbed
        // determinant are dx · ε + dy · ε².
        let side = |p, q| {
            let (sign, area) = orientation(p, q, self);
            let order = if sign == Ordering::Equal {
                lexicographic(q, p)
            } else {
                sign
            };
            (order, area)
        };
        let (s, x) = side(b, c);
        let (t, y) = side(c, a);
        if s == Ordering::Equal || t != s {
            return None;
        }
        let (u, z) = side(a, b);
        if u != s {
            return None;
        }
        let sum = x + y + z;
        (sum != 0.0).then(|| [x / sum, y / sum, z / sum])
    }
}

/// The share t of the way from `a` to `b` at which the segment between them crosses the line through `p` and `q`: the
/// point a + (b − a) · t lies on the line up to rounding. It is the ratio of the signed distances of a and b from the
/// line, each as twice the area of the triangle it makes with p and q, with the sign [`orient`] gives it: the two
/// have opposite signs and neither is zero, so that the share lies in [0, 1] however close to the line a and b lie.
///
/// # Preconditions
/// a and b lie on opposite sides of the line: [`orient`] of p, q with one of them is `Greater`, with the other `Less`.
///
/// # Cost
/// That of two orientations ([`orient`]).
///
/// # Examples
/// ```
/// use pm_numerics::{Vec2, crossing_share};
///
/// // The line y = 1 crosses the segment from (0, 0) to (2, 4) a quarter of the way along.
/// let share = crossing_share(Vec2::new(0.0, 1.0), Vec2::new(1.0, 1.0), Vec2::ZERO, Vec2::new(2.0, 4.0));
/// assert_eq!(share, 0.25);
/// ```
pub fn crossing_share(p: Vec2, q: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ((side_a, area_a), (side_b, area_b)) = (orientation(p, q, a), orientation(p, q, b));
    assert!(
        side_a != Ordering::Equal && side_b == side_a.reverse(),
        "the ends of a segment crossing a line lie on opposite sides of it, got {side_a:?} and {side_b:?}"
    );
    // Rounded, the magnitude of a sum of two numbers of one sign is at least that of each: the quotient is defined and
    // at most 1.
    area_a / (area_a - area_b)
}

/// [`orient`] with twice the signed area of the triangle a, b, c, (a − c) × (b − c): exactly zero where the sign is
/// `Equal`, of that sign otherwise. The area is the determinant in `f64` where its sign is certain, and the sum of the
/// components of its exact expansion otherwise, within [`ESTIMATE_BOUND`] of the exact value.
#[inline]
fn orientation(a: Vec2, b: Vec2, c: Vec2) -> (Ordering, f64) {
    let (acx, bcy) = (a.x - c.x, b.y - c.y);
    let (acy, bcx) = (a.y - c.y, b.x - c.x);
    let left = acx * bcy;
    let right = acy * bcx;
    let det = left - right;
    let bound = ORIENT_BOUND * (left.abs() + right.abs());
    if let Some(sign) = certain_sign(det, bound) {
        return (sign, det);
    }
    // The difference of two finite numbers is rounded to 0 only where they are equal (it is exact where it is that
    // small), so a factor 0 here is a factor 0 of the exact determinant: where each product has one, that is 0.
    let zero = |x: f64| {
        compare_exact(x, 0.0, "a difference of coordinates, 0 exactly where they are equal") == Ordering::Equal
    };
    if (zero(acx) || zero(bcy)) && (zero(acy) || zero(bcx)) {
        return (Ordering::Equal, 0.0);
    }
    orient_exact(a, b, c)
}

/// [`orientation`] evaluated exactly, from the exact differences of the coordinates as expansions: the sign of the
/// expansion, that of its largest component, and the sum of its components, which has that sign.
fn orient_exact(a: Vec2, b: Vec2, c: Vec2) -> (Ordering, f64) {
    let mut form = Small::<FORM_PARTS>::new();
    form.set_cross(
        &two_diff(a.x, c.x),
        &two_diff(a.y, c.y),
        &two_diff(b.x, c.x),
        &two_diff(b.y, c.y),
    );
    (form.sign(), form.estimate())
}

/// The sign of the in-circle determinant: `Greater` if d lies inside the circle through a, b, c (counterclockwise),
/// `Less` if outside, `Equal` if on it. Exact, an `Ordering` for the reason given at [`orient`].
///
/// # Preconditions
/// a, b, c are counterclockwise (otherwise the sign is reversed).
///
/// # Cost
/// About twenty products and a comparison; near the circle the determinant of the rounded differences as an
/// expansion (four components per term factor), and only where that cannot decide the full exact evaluation; without
/// allocation (the buffers of a thread are allocated on its first exact evaluation).
#[inline]
pub fn in_circle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Ordering {
    let (adx, ady) = (a.x - d.x, a.y - d.y);
    let (bdx, bdy) = (b.x - d.x, b.y - d.y);
    let (cdx, cdy) = (c.x - d.x, c.y - d.y);
    let alift = adx * adx + ady * ady;
    let blift = bdx * bdx + bdy * bdy;
    let clift = cdx * cdx + cdy * cdy;
    let det = alift * (bdx * cdy - cdx * bdy) + blift * (cdx * ady - adx * cdy) + clift * (adx * bdy - bdx * ady);
    let permanent = alift * ((bdx * cdy).abs() + (cdx * bdy).abs())
        + blift * ((cdx * ady).abs() + (adx * cdy).abs())
        + clift * ((adx * bdy).abs() + (bdx * ady).abs());
    let bound = INCIRCLE_BOUND * permanent;
    if let Some(sign) = certain_sign(det, bound) {
        return sign;
    }
    in_circle_near(a, b, c, d, permanent)
}

/// [`in_circle`] where the determinant in `f64` lies within the bound of its rounding error: first from the rounded
/// differences exactly (Shewchuk's stage B, see the module), exact if their rounding errors are all zero and certain
/// beyond [`INCIRCLE_BOUND_ROUNDED`] otherwise; else from the exact differences.
#[cold]
fn in_circle_near(a: Vec2, b: Vec2, c: Vec2, d: Vec2, permanent: f64) -> Ordering {
    let (ax, ay) = (two_diff(a.x, d.x), two_diff(a.y, d.y));
    let (bx, by) = (two_diff(b.x, d.x), two_diff(b.y, d.y));
    let (cx, cy) = (two_diff(c.x, d.x), two_diff(c.y, d.y));
    // The rounded difference is the larger component, its rounding error the smaller.
    let (estimate, sign) = in_circle_rounded([ax[1], ay[1]], [bx[1], by[1]], [cx[1], cy[1]]);
    let exact_differences = [ax, ay, bx, by, cx, cy].iter().all(|e| {
        compare_exact(
            e[0],
            0.0,
            "the rounding error of a difference, exactly zero where the difference is exact",
        ) == Ordering::Equal
    });
    if exact_differences {
        return sign;
    }
    let bound = INCIRCLE_BOUND_ROUNDED * permanent + ESTIMATE_BOUND * estimate.abs();
    if let Some(sign) = certain_sign(estimate, bound) {
        return sign;
    }
    in_circle_exact([&ax, &ay], [&bx, &by], [&cx, &cy]).1
}

/// The in-circle determinant of the differences a − d, b − d, c − d, each coordinate one `f64`, exactly: the sum of
/// its components in `f64` and its sign. Every term is x · (x · (b × c)) + y · (y · (b × c)), scaled by one number at a
/// time (Shewchuk's stage B), without the products of expansions of [`in_circle_exact`].
fn in_circle_rounded(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> (f64, Ordering) {
    IN_CIRCLE_BUFFERS.with_borrow_mut(
        |InCircleBuffers {
             ta,
             tb,
             spare,
             pair,
             det,
         }| {
            // The term of p with the cross product of q and r, into `out`.
            let term = |p: [f64; 2], q: [f64; 2], r: [f64; 2], out: &mut Large| {
                // q × r = q.x · r.y − r.x · q.y, each product exact in two components.
                let (mut left, mut right) = (Small::<DIFFERENCE_PARTS>::new(), Small::<DIFFERENCE_PARTS>::new());
                left.set_scaled(&[q[0]], r[1]);
                right.set_scaled(&[r[0]], q[1]);
                right.negate();
                let mut cross = Small::<PRODUCT_PARTS>::new();
                cross.set_sum(left.parts(), right.parts());
                let (mut once, mut twice_x) = (Small::<SCALED_ROUNDED>::new(), Small::<TWICE_ROUNDED>::new());
                let mut twice_y = Small::<TWICE_ROUNDED>::new();
                once.set_scaled(cross.parts(), p[0]);
                twice_x.set_scaled(once.parts(), p[0]);
                once.set_scaled(cross.parts(), p[1]);
                twice_y.set_scaled(once.parts(), p[1]);
                out.set_sum(twice_x.parts(), twice_y.parts());
            };
            term(a, b, c, ta);
            term(b, c, a, tb);
            pair.set_sum(ta.parts(), tb.parts());
            term(c, a, b, spare);
            det.set_sum(pair.parts(), spare.parts());
            (det.estimate(), det.sign())
        },
    )
}

/// The in-circle determinant of the differences a − d, b − d, c − d, each coordinate given as an expansion, exactly:
/// the sum of its components in `f64` and its sign.
fn in_circle_exact(a: [&[f64]; 2], b: [&[f64]; 2], c: [&[f64]; 2]) -> (f64, Ordering) {
    let (mut lift, mut cross) = (Small::<FORM_PARTS>::new(), Small::<FORM_PARTS>::new());
    IN_CIRCLE_BUFFERS.with_borrow_mut(
        |InCircleBuffers {
             ta,
             tb,
             spare,
             pair,
             det,
         }| {
            lift.set_lift(a[0], a[1]);
            cross.set_cross(b[0], b[1], c[0], c[1]);
            ta.set_product(lift.parts(), cross.parts(), spare);
            lift.set_lift(b[0], b[1]);
            cross.set_cross(c[0], c[1], a[0], a[1]);
            tb.set_product(lift.parts(), cross.parts(), spare);
            pair.set_sum(ta.parts(), tb.parts());
            lift.set_lift(c[0], c[1]);
            cross.set_cross(a[0], a[1], b[0], b[1]);
            ta.set_product(lift.parts(), cross.parts(), spare);
            det.set_sum(pair.parts(), ta.parts());
            (det.estimate(), det.sign())
        },
    )
}

/// The sign of the determinant `det` computed in `f64` if it lies beyond `bound`, the bound of its rounding error;
/// empty where the rounding may have decided the sign and only the exact evaluation can. The bound comes from the
/// error analysis of the formula and is no tolerance: a value at the bound is not certain, so the comparison is exact
/// and strict.
fn certain_sign(det: f64, bound: f64) -> Option<Ordering> {
    let beyond = compare_exact(
        det.abs(),
        bound,
        "a determinant against the bound of its rounding error, which is the decision; at the bound the exact \
         evaluation decides",
    ) == Ordering::Greater;
    beyond.then(|| {
        compare_exact(
            det,
            0.0,
            "a determinant beyond the bound of its rounding error, whose sign is certain",
        )
    })
}

/// The large buffers of the exact in-circle determinant:two terms and the partial sums of a product, the sum of two
/// terms and the determinant.
struct InCircleBuffers {
    ta: Large,
    tb: Large,
    spare: Large,
    pair: Large,
    det: Large,
}

thread_local! {
    /// The buffers of the exact in-circle determinant of this thread, see the module.
    static IN_CIRCLE_BUFFERS: RefCell<InCircleBuffers> = RefCell::new(InCircleBuffers {
        ta: Large::with_capacity(TERM_PARTS),
        tb: Large::with_capacity(TERM_PARTS),
        spare: Large::with_capacity(TERM_PARTS),
        pair: Large::with_capacity(PAIR_PARTS),
        det: Large::with_capacity(DETERMINANT_PARTS),
    });
}

/// a − b exactly, as an expansion of two components, smaller first.
fn two_diff(a: f64, b: f64) -> [f64; DIFFERENCE_PARTS] {
    let x = a - b;
    let bv = a - x;
    let av = x + bv;
    [(a - av) + (bv - b), x]
}

/// An expansion in a buffer `B` of fixed capacity: the exact value is the sum of its components.
///
/// Invariant: the first `len` entries of `parts` are non-overlapping and increase in magnitude, without zeros; an
/// empty expansion is zero. Established by its setters.
///
/// # Cost
/// 8 bytes per component of the capacity, set to zero once.
pub(crate) struct Expansion<B> {
    len: usize,
    parts: B,
}

/// An expansion of at most N components on the stack.
type Small<const N: usize> = Expansion<[f64; N]>;

/// An expansion on the heap, for the large buffers that are reused.
pub(crate) type Large = Expansion<Box<[f64]>>;

impl<const N: usize> Small<N> {
    /// Zero.
    fn new() -> Small<N> {
        Expansion {
            len: 0,
            parts: [0.0; N],
        }
    }
}

impl Large {
    /// Zero, with room for `capacity` components.
    pub(crate) fn with_capacity(capacity: usize) -> Large {
        Expansion {
            len: 0,
            parts: vec![0.0; capacity].into_boxed_slice(),
        }
    }
}

impl<B: AsRef<[f64]> + AsMut<[f64]>> Expansion<B> {
    /// The components, smallest first.
    pub(crate) fn parts(&self) -> &[f64] {
        &self.parts.as_ref()[..self.len]
    }

    /// Appends a component unless it is zero.
    ///
    /// # Preconditions
    /// Fewer components than the capacity; `x` is larger in magnitude than every component and does not overlap them.
    fn push(&mut self, x: f64) {
        if compare_exact(
            x,
            0.0,
            "a component of an exact expansion, of which zeros are eliminated",
        ) != Ordering::Equal
        {
            let parts = self.parts.as_mut();
            assert!(
                self.len < parts.len(),
                "an expansion exceeds its {} components",
                parts.len()
            );
            parts[self.len] = x;
            self.len += 1;
        }
    }

    /// The sign of the value: that of the largest component, `Equal` for zero.
    pub(crate) fn sign(&self) -> Ordering {
        self.parts().last().map_or(Ordering::Equal, |&x| {
            compare_exact(
                x,
                0.0,
                "the largest component of an exact expansion, which is not zero and gives the sign of the value",
            )
        })
    }

    /// The sum of the components in `f64`, smallest first: within [`ESTIMATE_BOUND`] of the exact value, relative.
    fn estimate(&self) -> f64 {
        self.parts().iter().sum()
    }

    /// Sets it to the exact sum of `e` and `f`, merged by magnitude (Shewchuk's fast expansion sum with zero
    /// elimination).
    ///
    /// # Preconditions
    /// `e` and `f` are expansions (non-overlapping, increasing in magnitude) with together at most the capacity.
    pub(crate) fn set_sum(&mut self, e: &[f64], f: &[f64]) {
        self.len = 0;
        let (mut i, mut j) = (0, 0);
        // The next component in magnitude of either expansion.
        // The component of `f` lies above a value: components of exact expansions, ordered by magnitude exactly.
        let above = |x: f64, y: f64| {
            compare_exact(x, y, "components of exact expansions, merged by their exact magnitude") == Ordering::Greater
        };
        let mut next = || {
            let take_e = j == f.len() || (i < e.len() && above(f[j], e[i]) == above(f[j], -e[i]));
            if take_e {
                i += 1;
                e[i - 1]
            } else {
                j += 1;
                f[j - 1]
            }
        };
        let total = e.len() + f.len();
        if total == 0 {
            return;
        }
        let mut q = next();
        for k in 1..total {
            let x = next();
            let (sum, error) = if k == 1 { fast_two_sum(x, q) } else { two_sum(q, x) };
            self.push(error);
            q = sum;
        }
        self.push(q);
    }

    /// Sets it to `e` times `b` exactly (Shewchuk's scaling with zero elimination).
    ///
    /// # Preconditions
    /// `e` is an expansion with at most half the capacity.
    pub(crate) fn set_scaled(&mut self, e: &[f64], b: f64) {
        self.len = 0;
        let Some((&first, rest)) = e.split_first() else {
            return;
        };
        let (mut q, error) = two_product(first, b);
        self.push(error);
        for &x in rest {
            let (high, low) = two_product(x, b);
            let (sum, error) = two_sum(q, low);
            self.push(error);
            let (next, error) = fast_two_sum(high, sum);
            self.push(error);
            q = next;
        }
        self.push(q);
    }

    /// Sets it to the exact product of `e` and `f`: `e` scaled by each component of `f`, summed; `spare` holds the
    /// partial sums.
    ///
    /// # Preconditions
    /// `e` has at most [`FORM_PARTS`] components; 2 · |e| · |f| is at most the capacity of both.
    fn set_product(&mut self, e: &[f64], f: &[f64], spare: &mut Expansion<B>) {
        self.len = 0;
        let mut scaled = Small::<SCALED_PARTS>::new();
        for &b in f {
            scaled.set_scaled(e, b);
            spare.set_sum(self.parts(), scaled.parts());
            self.len = spare.len;
            self.parts.as_mut()[..spare.len].copy_from_slice(spare.parts());
        }
    }

    /// Sets it to x · y₂ − x₂ · y of four exact differences: the cross product of (x, y) and (x₂, y₂).
    fn set_cross(&mut self, x: &[f64], y: &[f64], x2: &[f64], y2: &[f64]) {
        let (mut l, mut r, mut spare) = (
            Small::<PRODUCT_PARTS>::new(),
            Small::<PRODUCT_PARTS>::new(),
            Small::<PRODUCT_PARTS>::new(),
        );
        l.set_product(x, y2, &mut spare);
        r.set_product(x2, y, &mut spare);
        r.negate();
        self.set_sum(l.parts(), r.parts());
    }

    /// Sets it to x² + y² of two differences.
    fn set_lift(&mut self, x: &[f64], y: &[f64]) {
        let (mut xx, mut yy, mut spare) = (
            Small::<PRODUCT_PARTS>::new(),
            Small::<PRODUCT_PARTS>::new(),
            Small::<PRODUCT_PARTS>::new(),
        );
        xx.set_product(x, x, &mut spare);
        yy.set_product(y, y, &mut spare);
        self.set_sum(xx.parts(), yy.parts());
    }

    /// Negates every component.
    fn negate(&mut self) {
        for x in &mut self.parts.as_mut()[..self.len] {
            *x = -*x;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_open_barycentrics_partition_a_fan_in_both_orientations() {
        let o = Vec2::ZERO;
        let ring = [
            Vec2::new(1., 0.),
            Vec2::new(0., 1.),
            Vec2::new(-1., 0.),
            Vec2::new(0., -1.),
        ];
        for p in [
            o,
            ring[0] * 0.5,
            ring[1] * 0.5,
            Vec2::new(0.125, -0.5),
            Vec2::new(-0.25, 0.25),
        ] {
            let mut covered = 0;
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                let forward = p.half_open_barycentric([o, a, b]);
                let reversed = p.half_open_barycentric([o, b, a]);
                assert_eq!(forward, reversed.map(|[x, y, z]| [x, z, y]));
                if let Some([x, y, z]) = forward {
                    assert_eq!(x + y + z, 1.0);
                    assert_eq!(a * y + b * z, p);
                    covered += 1;
                }
            }
            assert_eq!(covered, 1);
        }
        let a = ring[0];
        assert_eq!(o.half_open_barycentric([o, a, a]), None);
        assert_eq!(o.half_open_barycentric([o, a, -a]), None);
        assert_eq!((a * 2.0).half_open_barycentric([o, a, ring[1]]), None);
    }

    #[test]
    fn orientation_of_clear_and_collinear_points() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0));
        assert_eq!(orient(a, b, Vec2::new(0.5, 1.0)), Ordering::Greater);
        assert_eq!(orient(a, b, Vec2::new(0.5, -1.0)), Ordering::Less);
        assert_eq!(orient(a, b, Vec2::new(7.0, 0.0)), Ordering::Equal);
    }

    #[test]
    fn orientation_near_collinear_is_exact() {
        // Points on the line y = x, shifted by one unit in the last place: the f64 formula cannot tell, the
        // expansion can.
        let a = Vec2::new(0.5, 0.5);
        let b = Vec2::new(12.0, 12.0);
        let c = Vec2::new(24.0, 24.0);
        assert_eq!(orient(a, b, c), Ordering::Equal);
        let up = Vec2::new(24.0, f64::from_bits(24.0_f64.to_bits() + 1));
        assert_eq!(orient(a, b, up), Ordering::Greater);
        let down = Vec2::new(24.0, f64::from_bits(24.0_f64.to_bits() - 1));
        assert_eq!(orient(a, b, down), Ordering::Less);
        let big = Vec2::new(1e16, 1e16 + 2.0);
        assert_eq!(
            orient(Vec2::new(1.0, 1.0), Vec2::new(1e15, 1e15), big),
            Ordering::Greater
        );
    }

    #[test]
    fn the_hull_of_points_goes_around_them_with_turns_to_the_left_only() {
        // Points of a circle and points inside it, in no order: the hull is the circle.
        let on = |k: usize, r: f64| {
            let (s, c) = crate::sin_cos(k as f64 * std::f64::consts::TAU / 12.0);
            Vec2::new(r * c, r * s)
        };
        let points: Vec<Vec2> = (0..12).flat_map(|k| [on(7 * k % 12, 3.0), on(k, 2.0)]).collect();
        let hull = convex_hull(&points);
        assert_eq!(hull.len(), 12);
        assert!(hull.iter().all(|&k| k % 2 == 0));
        assert!(
            (points[hull[0]] - on(6, 3.0)).length() < 1e-12,
            "from the smallest x on"
        );
        for k in 0..12 {
            let [a, b, c] = [k, k + 1, k + 2].map(|k| points[hull[k % 12]]);
            assert_eq!(orient(a, b, c), Ordering::Greater);
        }
        for (k, p) in points.iter().enumerate() {
            for (i, &a) in hull.iter().enumerate() {
                let b = hull[(i + 1) % hull.len()];
                assert!(k == a || k == b || orient(points[a], points[b], *p) == Ordering::Greater);
            }
        }
    }

    #[test]
    fn the_hull_of_points_that_bound_no_area_is_their_ends() {
        let on = |t: f64| Vec2::new(1.0 + 2.0 * t, 5.0 - t);
        assert_eq!(convex_hull(&[on(1.0), on(3.0), on(0.0), on(2.0)]), [2, 1]);
        let upright = |y: f64| Vec2::new(4.0, y);
        assert_eq!(
            convex_hull(&[upright(1.0), upright(-2.0), upright(7.0), upright(-2.0)]),
            [1, 2]
        );
        assert_eq!(convex_hull(&[upright(1.0), upright(1.0)]), [0]);
        assert_eq!(convex_hull(&[upright(1.0)]), [0]);
        assert_eq!(convex_hull(&[]), [0; 0]);
    }

    #[test]
    fn a_line_that_turns_to_the_left_alone_drops_what_lies_in_a_dent_and_winds_on_past_its_start() {
        let corners = |points: &[(f64, f64)]| {
            let points: Vec<Vec2> = points.iter().map(|&(x, y)| Vec2::new(x, y)).collect();
            left_turns(&points, 0..points.len())
        };
        // A dent in the lower side, and points on the sides.
        assert_eq!(
            corners(&[
                (0.0, 0.0),
                (2.0, 0.0),
                (2.0, 3.0),
                (4.0, 3.0),
                (4.0, 0.0),
                (6.0, 0.0),
                (6.0, 2.0),
                (6.0, 5.0)
            ]),
            [0, 5, 7]
        );
        // One and a half turns of a spiral: every corner stays, the hull of them is the last turn.
        let spiral: Vec<Vec2> = (0..=18)
            .map(|k| {
                let (s, c) = crate::sin_cos(f64::from(k) * std::f64::consts::TAU / 12.0);
                Vec2::new(c, s) * (1.0 + 0.1 * f64::from(k))
            })
            .collect();
        assert_eq!(left_turns(&spiral, 0..19), (0..19).collect::<Vec<_>>());
        assert!(!convex_hull(&spiral).contains(&0));
        // Back along the way it came: the point where it turns stays, that of the first way on does not.
        assert_eq!(corners(&[(0.0, 0.0), (0.0, -1.0), (0.0, -3.0), (0.0, -2.0)]), [0, 2, 3]);
        assert_eq!(corners(&[(0.0, 0.0), (0.0, -3.0), (0.0, -2.0), (1.0, -2.0)]), [0, 1, 3]);
        // Of equal points the last, but for the first of all.
        assert_eq!(
            corners(&[(0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (1.0, 1.0)]),
            [0, 3, 4]
        );
        assert_eq!(corners(&[(0.0, 0.0), (0.0, 0.0)]), [0, 1]);
        assert_eq!(corners(&[(0.0, 0.0)]), [0]);
        assert_eq!(corners(&[]), [0; 0]);
    }

    #[test]
    fn a_point_a_rounding_beside_a_side_is_a_corner_only_on_the_outer_side() {
        let (a, b, top) = (Vec2::new(0.5, 0.5), Vec2::new(24.0, 24.0), Vec2::new(0.0, 20.0));
        let down = Vec2::new(12.0, f64::from_bits(12.0_f64.to_bits() - 1));
        let up = Vec2::new(12.0, f64::from_bits(12.0_f64.to_bits() + 1));
        assert_eq!(convex_hull(&[a, b, top, down]), [2, 0, 3, 1]);
        assert_eq!(convex_hull(&[a, b, top, up]), [2, 0, 1]);
    }

    #[test]
    fn a_segment_whose_ends_lie_within_rounding_of_the_line_crosses_it_on_the_segment() {
        // Segments between points of a line, each end moved off it by a few units in the last place: where the cross
        // products in f64 vanish or take the wrong sign, the share in f64 is undefined or off the segment, the share
        // from the exact orientations lies on it.
        let (p, q) = (Vec2::new(0.3, 0.7), Vec2::new(7.3, 2.9));
        let on = |t: f64| p + (q - p) * t;
        let moved = |x: Vec2, units: i64| Vec2::new(x.x, f64::from_bits(x.y.to_bits().wrapping_add_signed(units)));
        let mut failing_in_f64 = 0;
        for i in 1..40 {
            let (a, b) = (on(f64::from(i) * 0.37), on(f64::from(i) * 0.37 + 0.5));
            for (ka, kb) in (-3..=3).flat_map(|ka| (-3..=3).map(move |kb| (ka, kb))) {
                let (a, b) = (moved(a, ka), moved(b, kb));
                let side = orient(p, q, a);
                if side == Ordering::Equal || orient(p, q, b) != side.reverse() {
                    continue;
                }
                let share = crossing_share(p, q, a, b);
                assert!((0.0..=1.0).contains(&share), "{share} for {a:?} to {b:?}");
                let (da, db) = ((q - p).cross(a - p), (q - p).cross(b - p));
                if !(0.0..=1.0).contains(&(da / (da - db))) {
                    failing_in_f64 += 1;
                }
            }
        }
        assert!(failing_in_f64 > 0, "the share in f64 fails for some of these segments");
    }

    #[test]
    fn orientation_with_zero_factors_is_that_of_the_exact_evaluation() {
        // Every triple of points of a grid with equal coordinates (coinciding points, lines parallel to an axis, one
        // product 0 and the other not), numbers that are no sums of powers of two, ones a rounding apart, large ones
        // and tiny ones, whose products underflow while no factor is 0.
        let coordinates = [-1.0, 0.0, 0.1, 0.1_f64.next_up(), 3.5e15, 1e-200];
        let points: Vec<Vec2> = coordinates
            .iter()
            .flat_map(|&x| coordinates.iter().map(move |&y| Vec2::new(x, y)))
            .collect();
        for &a in &points {
            for &b in &points {
                for &c in &points {
                    assert_eq!(orient(a, b, c), orient_exact(a, b, c).0, "{a:?} {b:?} {c:?}");
                }
            }
        }
    }

    #[test]
    fn in_circle_of_clear_and_cocircular_points() {
        let (a, b, c) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, 0.0)), Ordering::Greater);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, -2.0)), Ordering::Less);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, -1.0)), Ordering::Equal);
    }

    #[test]
    fn in_circle_near_the_circle_is_exact() {
        let (a, b, c) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        let below = f64::from_bits((-1.0_f64).to_bits() + 1);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, below)), Ordering::Less);
        let above = f64::from_bits((-1.0_f64).to_bits() - 1);
        assert_eq!(in_circle(a, b, c, Vec2::new(0.0, above)), Ordering::Greater);
    }

    #[test]
    fn in_circle_of_a_rectangle_is_decided_from_its_exact_differences() {
        // The corners of a rectangle lie on a circle, and their differences are exact: the stage from the rounded
        // differences decides, as the full evaluation does.
        let (a, b, c, d) = (
            Vec2::new(10.0, 3.0),
            Vec2::new(10.25, 3.0),
            Vec2::new(10.25, 4.5),
            Vec2::new(10.0, 4.5),
        );
        assert_eq!(in_circle(a, b, c, d), Ordering::Equal);
        let full = |p: Vec2, q: Vec2, r: Vec2, s: Vec2| {
            let ([px, py], [qx, qy], [rx, ry]) = (
                [two_diff(p.x, s.x), two_diff(p.y, s.y)],
                [two_diff(q.x, s.x), two_diff(q.y, s.y)],
                [two_diff(r.x, s.x), two_diff(r.y, s.y)],
            );
            in_circle_exact([&px, &py], [&qx, &qy], [&rx, &ry]).1
        };
        assert_eq!(full(a, b, c, d), Ordering::Equal);
    }

    #[test]
    fn in_circle_near_the_circle_is_the_full_exact_evaluation() {
        // Points of a circle rounded to f64 far from the origin, where the differences of distant points are not
        // exact: every stage of the adaptive predicate gives the sign of the full exact evaluation.
        use crate::math::sin_cos;
        let points: Vec<Vec2> = (0..40)
            .map(|k| {
                let (s, c) = sin_cos(0.11 + std::f64::consts::TAU * k as f64 / 40.0);
                Vec2::new(-0.3 + 1e-3 * c, 1.7e3 + 0.9e3 * s)
            })
            .collect();
        let full = |p: Vec2, q: Vec2, r: Vec2, s: Vec2| {
            let ([px, py], [qx, qy], [rx, ry]) = (
                [two_diff(p.x, s.x), two_diff(p.y, s.y)],
                [two_diff(q.x, s.x), two_diff(q.y, s.y)],
                [two_diff(r.x, s.x), two_diff(r.y, s.y)],
            );
            in_circle_exact([&px, &py], [&qx, &qy], [&rx, &ry]).1
        };
        let mut inexact = 0;
        for (i, &a) in points.iter().enumerate() {
            let (b, c) = (points[(i + 7) % 40], points[(i + 19) % 40]);
            for &d in &points {
                assert_eq!(in_circle(a, b, c, d), full(a, b, c, d));
                if [a, b, c]
                    .iter()
                    .any(|p| two_diff(p.x, d.x)[0] != 0.0 || two_diff(p.y, d.y)[0] != 0.0)
                {
                    inexact += 1;
                }
            }
        }
        assert!(inexact > 0, "some differences are not exact");
    }

    #[test]
    fn the_determinant_of_rounded_differences_is_the_one_of_their_expansions() {
        // The special case (one number per coordinate, scaled one at a time) against the general product of
        // expansions, on differences of a circle of points around 10 and some off it.
        use crate::math::sin_cos;
        let points: Vec<Vec2> = (0..16)
            .map(|k| {
                let (s, c) = sin_cos(std::f64::consts::TAU * k as f64 / 16.0);
                let r = if k % 5 == 0 { 2.0 + 1e-13 } else { 2.0 };
                Vec2::new(10.0 + r * c, -7.5 + r * s)
            })
            .collect();
        for (i, &a) in points.iter().enumerate() {
            let (b, c, d) = (points[(i + 3) % 16], points[(i + 8) % 16], points[(i + 13) % 16]);
            let diff = |p: Vec2| [p.x - d.x, p.y - d.y];
            let (pa, pb, pc) = (diff(a), diff(b), diff(c));
            let rounded = in_circle_rounded(pa, pb, pc);
            let general = in_circle_exact([&pa[..1], &pa[1..]], [&pb[..1], &pb[1..]], [&pc[..1], &pc[1..]]);
            assert_eq!(rounded.1, general.1, "quadruple {i}");
            assert!(
                (rounded.0 - general.0).abs() <= 1e-15 * general.0.abs().max(1e-300),
                "{rounded:?} {general:?}"
            );
        }
    }

    #[test]
    fn the_exact_arithmetic_of_expansions() {
        assert_eq!(two_sum(1.0, 1e-20), (1.0, 1e-20));
        assert_eq!(two_diff(1.0, 1e-20), [-1e-20, 1.0]);
        let (p, e) = two_product(1.0 + EPSILON * 2.0, 1.0 + EPSILON * 2.0);
        assert_eq!(p, 1.0 + 4.0 * EPSILON);
        assert_eq!(e, 4.0 * EPSILON * EPSILON);
        let mut e = Small::<4>::new();
        e.set_sum(&[1e-30, 1.0], &[-1.0]);
        assert_eq!(e.parts(), &[1e-30]);
        assert_eq!(e.sign(), Ordering::Greater);
        assert_eq!(e.estimate(), 1e-30);
        e.set_sum(&[], &[]);
        assert_eq!(e.sign(), Ordering::Equal);
        assert_eq!(e.estimate(), 0.0);
        let mut scaled = Small::<4>::new();
        scaled.set_scaled(&[1e-20, 1.0], 4.0);
        assert_eq!(scaled.parts(), &[4e-20, 4.0]);
        // 1e-20 · 3 is not an f64: its rounding error becomes a component of its own.
        scaled.set_scaled(&[1e-20, 1.0], 3.0);
        let (product, error) = two_product(1e-20, 3.0);
        assert_eq!(scaled.parts(), &[error, product, 3.0]);
        // (1 + 2⁻⁵²)² = 1 + 2⁻⁵¹ + 2⁻¹⁰⁴, exactly.
        let one_up = 1.0 + 2.0 * EPSILON;
        let (mut square, mut spare) = (Small::<8>::new(), Small::<8>::new());
        square.set_product(&[one_up], &[one_up], &mut spare);
        assert_eq!(square.parts(), &[4.0 * EPSILON * EPSILON, 1.0 + 4.0 * EPSILON]);
    }

    #[test]
    fn in_circle_of_rounded_points_of_a_circle_is_consistent() {
        // Points of a circle rounded to f64 lie on it only up to rounding, so every quadruple is evaluated exactly:
        // the sign does not change under a cyclic turn of a, b, c and changes with their orientation.
        use crate::math::sin_cos;
        let points: Vec<Vec2> = (0..24)
            .map(|k| {
                let (s, c) = sin_cos(0.37 + std::f64::consts::TAU * k as f64 / 24.0);
                Vec2::new(3.1 + 7.3 * c, -0.7 + 7.3 * s)
            })
            .collect();
        let mut decided = 0;
        for (i, &a) in points.iter().enumerate() {
            let (b, c) = (points[(i + 5) % 24], points[(i + 11) % 24]);
            for &d in &points {
                let s = in_circle(a, b, c, d);
                assert_eq!(in_circle(b, c, a, d), s);
                assert_eq!(in_circle(b, a, c, d), s.reverse());
                if s != Ordering::Equal {
                    decided += 1;
                }
            }
        }
        assert!(decided > 0, "rounding moves some points off the circle");
    }
}
