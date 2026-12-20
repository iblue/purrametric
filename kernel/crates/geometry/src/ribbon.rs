//! The Taylor expansion of a surface over a ribbon of its parameter plane: a parallelogram about a point, long along
//! one vector and narrow across it along another, which need not be perpendicular or run along the parameter lines;
//! and of the difference of two surfaces over two ribbons with common coordinates ([`Ribbon::minus`]).
//! In the coordinates of the ribbon, S̃(s, t) = S(centre + s · along + t · across) for s, t ∈ [−1, 1], it gives every
//! partial derivative ∂ₛⁱ ∂ₜʲ S̃ it can certify as a polynomial along s in Bernstein form whose points are boxes that
//! hold the derivative of the exact surface over a range of t ([`Ribbon::points`]).
//!
//! For deciding how two surfaces lie to each other along a curve where they touch: the curve runs along s, the
//! surfaces part across it along t, and what decides is how the distance behaves across (its value, its slope and its
//! curvature along t) as a function along s. A formula evaluated on these points by an arithmetic of ranges, or of
//! jets of ranges along t and s, gives that function with its derivatives as polynomials along s whose coefficients
//! are certified ([`crate::Implicit::level_of`]).
//!
//! **Construction.** The derivatives of S at the centre up to the order n − 1 give those of S̃ there by the chain rule
//! of an affine map, Dᵐ S[alongⁱ, acrossʲ] with m = i + j: the Taylor polynomial T of S̃ of the degree n − 1, with n = 4
//! where the bounds of the fourth derivatives of S are finite over the box of the ribbon and n = 3 where only those
//! of the third are (a line across which a third derivative jumps runs through it).
//!
//! **Certificate.** ∂ₛⁱ ∂ₜʲ T is the Taylor polynomial of ∂ₛⁱ ∂ₜʲ S̃ of the degree n − 1 − i − j, so along the segment
//! from the centre to a point of the ribbon, as for a patch over a rectangle ([`crate::Approximation`]), the remainder
//! of Lagrange bounds their difference by Σₐ M̃ₐ₊ᵢ / (a! (n − i − j − a)!) over a = 0 … n − i − j, the half widths of the
//! ribbon being 1 in its own coordinates, with M̃ₖ a bound of |∂ₛᵏ ∂ₜⁿ⁻ᵏ S̃| = |Dⁿ S[alongᵏ, acrossⁿ⁻ᵏ]| over the ribbon:
//! the form expanded into the partial derivatives of S of the order n, each by its bound over the box of the ribbon,
//! times the magnitudes of the coordinates of the vectors.
//!
//! Rounding: the derivatives of S̃ at the centre and every point are computed on ranges rounded outward
//! ([`pm_numerics::Range`]) and the bounds rounded up ([`pm_numerics::UpperBound`]), so a point holds its derivative
//! for the quantities as the formulas name them. Not added, as for a patch: the error of the evaluation of the
//! derivatives of S at the centre, which belongs to the evaluator of each type.

use pm_numerics::{Box2, LowerBound, Range, UpperBound, Vec2, binomial, compare_exact};
use std::cmp::Ordering;

use crate::approximation::{FACTORIALS, HigherDerivativeBounds, form_bound};
use crate::eval::SurfaceEval;

/// The number of Bernstein points along s of a derivative of a ribbon ([`Ribbon::points`]): those of a cubic, the
/// degree of the Taylor polynomial of the highest order certified. Follows from the order of the certificate.
pub const RIBBON_POINTS: usize = 4;

/// The highest total order i + j of a derivative ∂ₛⁱ ∂ₜʲ a ribbon may be asked for where its Taylor polynomial is
/// cubic: 4, the order of the bounds its certificate rests on. One less where it is quadratic ([`Ribbon::order`]).
pub const RIBBON_MAX_ORDER: usize = 4;

/// The Bernstein coefficients over [−1, 1] of the cubic 1, s, s², s³ (row = power), times 3 so that every entry is a
/// whole number: the blossoms of the monomials at the arguments (−1, −1, −1), (−1, −1, 1), (−1, 1, 1), (1, 1, 1), e.g.
/// (s₁ s₂ + s₁ s₃ + s₂ s₃) / 3 for s². Mathematics.
const THRICE_BERNSTEIN_OF_POWERS: [[f64; RIBBON_POINTS]; RIBBON_POINTS] = [
    [3.0, 3.0, 3.0, 3.0],
    [-3.0, -1.0, 1.0, 3.0],
    [3.0, -1.0, -1.0, 3.0],
    [-3.0, 3.0, -3.0, 3.0],
];

/// The Taylor expansion of a surface over a ribbon of its parameter plane, or of the difference of two, see the
/// module.
///
/// Invariant: `order` is 3 or 4; `derivatives[i][j]` holds ∂ₛⁱ ∂ₜʲ S̃ at the centre for i + j < `order` (as evaluated,
/// see the module) and is zero above; `bounds[k]` bounds |∂ₛᵏ ∂ₜᵒʳᵈᵉʳ⁻ᵏ S̃| over the ribbon for k ≤ `order` and is
/// finite. Established by [`Ribbon::of`] and kept by [`Ribbon::shortened`] and [`Ribbon::minus`].
///
/// # Cost
/// About 800 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub struct Ribbon {
    derivatives: [[[Range; 3]; RIBBON_POINTS]; RIBBON_POINTS],
    bounds: [UpperBound; RIBBON_MAX_ORDER + 1],
    order: usize,
}

impl Ribbon {
    /// The expansion of `surface` over the ribbon about `centre` with the half length `along` and the half width
    /// `across`, both vectors of the parameter plane; empty where the surface has no finite bounds of its third
    /// derivatives over the box of the ribbon.
    ///
    /// # Preconditions
    /// The box of the ribbon, `centre` ± (|along| + |across|) per coordinate, lies in the domain of `surface`; the
    /// vectors are finite.
    ///
    /// # Cost
    /// One evaluation of the derivatives of the surface up to the third order (the second where a third derivative
    /// may jump over the box), one call of [`SurfaceEval::tight_higher_derivative_bounds`] over the box, and some two
    /// hundred operations on ranges; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Ribbon, Surface, SurfaceEval, Torus};
    /// use pm_numerics::{Range, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let torus = Surface::Torus(Torus::new(frame, 5.0, 1.0));
    /// // A ribbon along a diagonal of the parameter plane, 0.2 long and 0.02 wide.
    /// let ribbon = Ribbon::of(&torus, Vec2::new(0.3, 0.4), Vec2::new(0.07, 0.07), Vec2::new(0.007, -0.007))
    ///     .expect("a torus has bounds of its derivatives");
    /// // Its middle line (t = 0) as a cubic along s: the first point holds the surface at s = −1.
    /// let line = ribbon.points(0, 0, Range::point(0.0));
    /// let start = torus.eval(0.23, 0.33);
    /// assert!(line[0][0].lo() <= start.x && start.x <= line[0][0].hi());
    /// ```
    pub fn of(surface: &impl SurfaceEval, centre: Vec2, along: Vec2, across: Vec2) -> Option<Ribbon> {
        assert!(
            along.x.is_finite() && along.y.is_finite() && across.x.is_finite() && across.y.is_finite(),
            "the vectors of a ribbon are finite, got {along:?} and {across:?}"
        );
        let reach = Vec2::new(along.x.abs() + across.x.abs(), along.y.abs() + across.y.abs());
        let region = Box2::new(centre - reach, centre + reach);
        Ribbon::within(
            surface,
            centre,
            along,
            across,
            &surface.tight_higher_derivative_bounds(region)?,
        )
    }

    /// The expansion of `surface` over the ribbon about `centre` with the half length `along` and the half width
    /// `across`, as [`Ribbon::of`], with its remainder from `higher`, bounds of the partial derivatives of the third and
    /// the fourth order: for many ribbons in one region whose bounds the caller has once. The remainder at a point needs
    /// the bounds on the segment from the centre to it, so the expansion holds at the points of the ribbon in a convex
    /// set over which `higher` holds that contains the centre: at every point where that set holds the box of the
    /// ribbon. Empty where the third bounds are not all finite.
    ///
    /// # Preconditions
    /// Those of [`Ribbon::of`]; `higher` bounds the partials of `surface` over a box holding `centre` and every point of
    /// the ribbon the expansion is used for.
    ///
    /// # Cost
    /// That of [`Ribbon::of`] without the bounds.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Ribbon, Surface, SurfaceEval, Torus};
    /// use pm_numerics::{Box2, Range, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let torus = Surface::Torus(Torus::new(frame, 5.0, 1.0));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// let higher = torus.tight_higher_derivative_bounds(region).expect("a torus has bounds of its derivatives");
    /// let ribbon = Ribbon::within(&torus, Vec2::new(0.3, 0.4), Vec2::new(0.07, 0.07), Vec2::new(0.007, -0.007), &higher)
    ///     .expect("finite bounds");
    /// let line = ribbon.points(0, 0, Range::point(0.0));
    /// let start = torus.eval(0.23, 0.33);
    /// assert!(line[0][0].lo() <= start.x && start.x <= line[0][0].hi());
    /// ```
    pub fn within(
        surface: &impl SurfaceEval,
        centre: Vec2,
        along: Vec2,
        across: Vec2,
        higher: &HigherDerivativeBounds,
    ) -> Option<Ribbon> {
        let finite = |b: &[UpperBound]| b.iter().all(|x| x.is_finite());
        let partials: &[UpperBound] = if finite(&higher.fourth) {
            &higher.fourth
        } else if finite(&higher.third) {
            &higher.third
        } else {
            return None;
        };
        let order = partials.len() - 1;
        let magnitude = |v: Vec2| Vec2::new(v.x.abs(), v.y.abs());
        let (along_size, across_size) = (magnitude(along), magnitude(across));
        // |Dⁿ S[alongᵏ, acrossⁿ⁻ᵏ]| over the ribbon, from the bounds of the partial derivatives over its box.
        let mut bounds = [UpperBound::ZERO; RIBBON_MAX_ORDER + 1];
        for (k, slot) in bounds.iter_mut().enumerate().take(order + 1) {
            let mut vectors = [across_size; RIBBON_MAX_ORDER];
            for v in vectors.iter_mut().take(k) {
                *v = along_size;
            }
            *slot = form_bound(partials, &vectors[..order]);
        }
        let at = surface.derivatives(centre.x, centre.y, order - 1);
        let zero = [Range::point(0.0); 3];
        let mut derivatives = [[zero; RIBBON_POINTS]; RIBBON_POINTS];
        let number = Range::point;
        let power = |x: f64, n: usize| (0..n).fold(number(1.0), |p, _| p.times(number(x)));
        for (i, row) in derivatives.iter_mut().enumerate() {
            for (j, slot) in row.iter_mut().enumerate().take(order - i.min(order)) {
                // Dᵐ S[alongⁱ, acrossʲ]: p of the i and q of the j vectors contribute their u, the others their v.
                let m = i + j;
                for p in 0..=i {
                    for q in 0..=j {
                        let weight = power(along.x, p)
                            .times(power(along.y, i - p))
                            .times(power(across.x, q))
                            .times(power(across.y, j - q))
                            .scaled(binomial(i, p) * binomial(j, q));
                        let partial = at.at(p + q, m - p - q);
                        for (c, value) in slot.iter_mut().zip([partial.x, partial.y, partial.z]) {
                            *c = c.plus(weight.times(number(value)));
                        }
                    }
                }
            }
        }
        Some(Ribbon {
            derivatives,
            bounds,
            order,
        })
    }

    /// The order of the bounds the certificate rests on: 4 where the Taylor polynomial is cubic, 3 where it is
    /// quadratic. A derivative ∂ₛⁱ ∂ₜʲ can be asked for i + j up to it.
    pub fn order(&self) -> usize {
        self.order
    }

    /// The expansion over the part of the ribbon within `share` of its half length about the centre, in the
    /// coordinates of that part: of S̃(`share` · s, t) for s, t ∈ [−1, 1]. Its derivatives at the centre are those of
    /// this ribbon times `share`ⁱ, and its bounds those of this ribbon, which hold over the part, times `share`ᵏ.
    ///
    /// For a ribbon that runs on beyond another it is compared with: expanded over the longer one, used over the
    /// shorter.
    ///
    /// # Preconditions
    /// 0 < `share` ≤ 1.
    ///
    /// # Cost
    /// Some sixty operations on ranges; no allocation.
    pub fn shortened(&self, share: f64) -> Ribbon {
        assert!(
            compare_exact(share, 0.0, "a share as given, checked as the precondition") == Ordering::Greater
                && compare_exact(share, 1.0, "a share as given, checked as the precondition") != Ordering::Greater,
            "a ribbon is shortened to a share of its length in (0, 1], got {share}"
        );
        let mut shortened = *self;
        let mut power = Range::point(1.0);
        let mut bound = UpperBound::new(1.0);
        for i in 0..=RIBBON_MAX_ORDER {
            if let Some(row) = shortened.derivatives.get_mut(i) {
                for slot in row.iter_mut() {
                    *slot = slot.map(|x| x.times(power));
                }
            }
            shortened.bounds[i] = shortened.bounds[i] * bound;
            power = power.scaled(share);
            bound = bound.scaled(share);
        }
        shortened
    }

    /// The expansion of the difference of two surfaces over two ribbons, S̃ − Õ in their common coordinates: the
    /// differences of the derivatives at the centres, and the sums of the bounds; of the lower of the two orders,
    /// the ribbon of the higher one lowered to it ([`Ribbon::lowered`]).
    ///
    /// For two surfaces that lie close along the ribbons: their difference as a polynomial whose coefficients are
    /// the small differences of theirs, where the difference of the boxes that hold each surface over a ribbon would
    /// be as wide as the ribbon is long.
    ///
    /// # Cost
    /// Some fifty operations on ranges; no allocation.
    pub fn minus(&self, other: &Ribbon) -> Ribbon {
        let order = self.order.min(other.order);
        let (mut difference, other) = (self.lowered_to(order), other.lowered_to(order));
        for (row, other_row) in difference.derivatives.iter_mut().zip(other.derivatives) {
            for (slot, other_slot) in row.iter_mut().zip(other_row) {
                for (c, o) in slot.iter_mut().zip(other_slot) {
                    *c = c.minus(o);
                }
            }
        }
        for (bound, other_bound) in difference.bounds.iter_mut().zip(other.bounds) {
            *bound = *bound + other_bound;
        }
        difference
    }

    /// The ribbon with the certificate of the order `order`, its own or one less: [`Ribbon::lowered`] where it is
    /// less.
    fn lowered_to(&self, order: usize) -> Ribbon {
        if order < self.order { self.lowered() } else { *self }
    }

    /// The same expansion with a certificate one order lower: the Taylor polynomial without its terms of the highest
    /// degree, and as the bound of each derivative of that order over the ribbon the length of its value at the centre
    /// plus its deviation ([`Ribbon::deviation`]).
    ///
    /// # Preconditions
    /// The order is [`RIBBON_MAX_ORDER`]: a ribbon has no order below one less.
    fn lowered(&self) -> Ribbon {
        assert!(
            self.order == RIBBON_MAX_ORDER,
            "only a ribbon of the order {RIBBON_MAX_ORDER} is lowered, got {}",
            self.order
        );
        let order = self.order - 1;
        let zero = [Range::point(0.0); 3];
        let mut lowered = Ribbon {
            derivatives: self.derivatives,
            bounds: [UpperBound::ZERO; RIBBON_MAX_ORDER + 1],
            order,
        };
        for k in 0..=order {
            let at_centre = self.derivatives[k][order - k];
            let length = at_centre
                .iter()
                .map(|c| UpperBound::new(c.largest_magnitude()))
                .map(|c| c * c)
                .sum::<UpperBound>()
                .root();
            lowered.bounds[k] = length + self.deviation(k, order - k);
            lowered.derivatives[k][order - k] = zero;
        }
        lowered
    }

    /// A bound of |∂ₛⁱ ∂ₜʲ (S̃ − T)| over the ribbon, T the Taylor polynomial: the remainder of Lagrange of the order
    /// n − i − j with n = [`Ribbon::order`], see the module. For i + j = n the bound of the derivative itself, the
    /// polynomial having none of that order.
    ///
    /// # Preconditions
    /// i + j ≤ [`Ribbon::order`].
    ///
    /// # Cost
    /// O(1).
    pub fn deviation(&self, i: usize, j: usize) -> UpperBound {
        assert!(
            i + j <= self.order,
            "a ribbon of the order {} certifies no derivative ({i}, {j})",
            self.order
        );
        let rest = self.order - i - j;
        (0..=rest)
            .map(|a| self.bounds[a + i].over(LowerBound::new(FACTORIALS[a] * FACTORIALS[rest - a])))
            .sum()
    }

    /// ∂ₛⁱ ∂ₜʲ S̃ at the centre of the ribbon, per coordinate a range that holds it as evaluated (see the module): the
    /// coefficients of the Taylor polynomial of the exact surface there.
    ///
    /// # Preconditions
    /// i + j < [`Ribbon::order`].
    ///
    /// # Cost
    /// O(1).
    pub fn at_centre(&self, i: usize, j: usize) -> [Range; 3] {
        assert!(
            i + j < self.order,
            "a ribbon of the order {} holds no derivative ({i}, {j}) at its centre",
            self.order
        );
        self.derivatives[i][j]
    }

    /// A box that holds ∂ₛⁱ ∂ₜʲ S̃(s, t) of the exact surface for every s in [−1, 1] and every t in `across`: the hull of
    /// the points of [`Ribbon::points`].
    ///
    /// # Preconditions
    /// As for [`Ribbon::points`].
    ///
    /// # Cost
    /// That of [`Ribbon::points`].
    pub fn over(&self, i: usize, j: usize, across: Range) -> [Range; 3] {
        let points = self.points(i, j, across);
        std::array::from_fn(|c| {
            points[1..]
                .iter()
                .fold(points[0][c], |hull, point| hull.union(point[c]))
        })
    }

    /// The Bernstein points along s ∈ [−1, 1] of a cubic with boxes as points that holds ∂ₛⁱ ∂ₜʲ S̃(s, t) of the exact
    /// surface for every t in `across`: at each s and t the derivative is the combination of one point from each box
    /// with the Bernstein weights of (s + 1) / 2. The points of the Taylor polynomial over the range of t, each
    /// widened by the bound of the deviation of this derivative ([`Ribbon::deviation`]).
    ///
    /// # Parameters
    /// - `i`: how often the derivative is taken along s.
    /// - `j`: how often the derivative is taken along t.
    /// - `across`: the range of t, within [−1, 1]; a point for a line of the ribbon.
    ///
    /// # Preconditions
    /// i + j ≤ [`Ribbon::order`]; `across` lies in [−1, 1].
    ///
    /// # Cost
    /// Some sixty operations on ranges; no allocation.
    pub fn points(&self, i: usize, j: usize, across: Range) -> [[Range; 3]; RIBBON_POINTS] {
        let terms = self.coefficients(i, j, across, |d| d);
        let widening = Range::around(0.0, self.deviation(i, j).value());
        terms.map(|p| p.map(|x| x.plus(widening)))
    }

    /// Subtract a displacement affine in the coordinates of the ribbon, `at_centre` + s · `along` + t · `across`, each
    /// vector a box that holds it. Its derivatives of the second order and above are zero, so the derivatives of that
    /// order and the enclosure of the remainder are unchanged; the value and the two first derivatives at the centre
    /// lose the displacement and its two rates.
    pub(crate) fn displaced(mut self, at_centre: [Range; 3], along: [Range; 3], across: [Range; 3]) -> Self {
        for ((i, j), d) in [((0, 0), at_centre), ((1, 0), along), ((0, 1), across)] {
            let p = self.derivatives[i][j];
            self.derivatives[i][j] = std::array::from_fn(|k| p[k].minus(d[k]));
        }
        self
    }

    /// Enclose the scalar product with every vector in `axis`. Project
    /// the Taylor coefficients before ranging over the parameters. The
    /// projected remainder is bounded by the product of the two norms.
    ///
    /// # Preconditions
    /// As for [`Self::points`].
    pub(crate) fn projected_over(&self, i: usize, j: usize, across: Range, axis: [Range; 3]) -> Range {
        let terms = self.coefficients(i, j, across, |d| [pm_numerics::dot_of_ranges(d, axis)]);
        let hull = terms[1..].iter().fold(terms[0][0], |h, [x]| h.union(*x));
        let error = self.deviation(i, j) * UpperBound::length_over(axis);
        hull.plus(Range::around(0.0, error.value()))
    }

    /// Bernstein coefficients of the Taylor polynomial under a fixed
    /// linear map. The caller supplies the corresponding remainder.
    fn coefficients<const K: usize>(
        &self,
        i: usize,
        j: usize,
        across: Range,
        map: impl Fn([Range; 3]) -> [Range; K],
    ) -> [[Range; K]; RIBBON_POINTS] {
        assert!(
            compare_exact(
                across.lo(),
                -1.0,
                "a range of a ribbon against its lower side, both as given"
            ) != Ordering::Less
                && compare_exact(
                    across.hi(),
                    1.0,
                    "a range of a ribbon against its upper side, both as given"
                ) != Ordering::Greater,
            "a range across a ribbon lies in [−1, 1], got {across:?}"
        );
        let zero = Range::point(0.0);
        // The sum of the terms of the cubic per point, of the coefficients of the powers of s times the weights of
        // the powers at the point. A derivative of an order above the degree of the polynomial has none.
        let mut sums = [[zero; K]; RIBBON_POINTS];
        if let Some(rest) = (self.order - 1).checked_sub(i + j) {
            // tᵇ over the range across.
            let mut powers = [Range::point(1.0); RIBBON_POINTS];
            for b in 1..=rest {
                powers[b] = if b == 2 {
                    square(across)
                } else {
                    powers[b - 1].times(across)
                };
            }
            for a in 0..=rest {
                // The a-th derivative along s at s = 0 of the derivative of the polynomial, as a polynomial along t
                // over the range: Σ_b d[a + i][b + j] · tᵇ / b!.
                let mut along = [zero; K];
                for b in 0..=rest - a {
                    let term = map(self.derivatives[a + i][b + j]);
                    for (c, value) in along.iter_mut().zip(term) {
                        *c = c.plus(value.times(powers[b]).over(Range::point(FACTORIALS[b])));
                    }
                }
                // The coefficient of sᵃ is the a-th derivative over a!.
                for (c, coefficient) in along.into_iter().enumerate() {
                    let terms = weighted(
                        coefficient,
                        std::array::from_fn(|k| THRICE_BERNSTEIN_OF_POWERS[a][k]),
                        Range::point(FACTORIALS[a]),
                    );
                    for (sum, term) in sums.iter_mut().zip(terms) {
                        sum[c] = sum[c].plus(term);
                    }
                }
            }
        }
        let three = Range::point(3.0);
        sums.map(|sum| sum.map(|c| c.over(three)))
    }
}

/// The products of `coefficient` with each of `weights`, over `divisor`, rounded outward: the weights of a power at
/// the points of a cubic repeat (they are ±1 and ±3), and the product with each is made once.
///
/// # Cost
/// At most as many products and quotients of ranges as there are distinct weights; no allocation.
fn weighted(coefficient: Range, weights: [f64; RIBBON_POINTS], divisor: Range) -> [Range; RIBBON_POINTS] {
    let mut made = [(0.0, Range::point(0.0)); RIBBON_POINTS];
    let mut count = 0;
    std::array::from_fn(|k| {
        let weight = weights[k];
        let known = made[..count].iter().find(|(w, _)| {
            compare_exact(
                *w,
                weight,
                "weights of one table: the same entry gives the same product",
            ) == Ordering::Equal
        });
        if let Some(&(_, term)) = known {
            return term;
        }
        let term = coefficient.scaled(weight).over(divisor);
        made[count] = (weight, term);
        count += 1;
        term
    })
}

/// {t² : t ∈ r}: not negative, unlike the product of the range with itself where it holds 0.
fn square(r: Range) -> Range {
    let product = r.times(r);
    match (
        compare_exact(
            r.lo(),
            0.0,
            "the lower end of a range against zero, the sign of its values",
        ),
        compare_exact(
            r.hi(),
            0.0,
            "the upper end of a range against zero, the sign of its values",
        ),
    ) {
        (Ordering::Less, Ordering::Greater) => Range::new(0.0, product.hi()),
        _ => product,
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::Vec3;

    use super::*;
    use crate::approximation_tests::{loft, rim_round, tilted_segment, twisted_ring, wave};
    use crate::{Frame, Surface, Torus};

    /// The value at s of the cubic with the boxes `points` as Bernstein points over [−1, 1]: the range of the
    /// combinations of one point from each box.
    fn value(points: &[[Range; 3]; RIBBON_POINTS], s: f64) -> [Range; 3] {
        let x = (s + 1.0) / 2.0;
        let weights = [
            (1.0 - x) * (1.0 - x) * (1.0 - x),
            3.0 * x * (1.0 - x) * (1.0 - x),
            3.0 * x * x * (1.0 - x),
            x * x * x,
        ];
        std::array::from_fn(|c| {
            (0..RIBBON_POINTS).fold(Range::point(0.0), |sum, k| sum.plus(points[k][c].scaled(weights[k])))
        })
    }

    /// Dᵐ S[alongⁱ, acrossʲ] of the exact surface at `uv`.
    fn exact(surface: &Surface, uv: Vec2, along: Vec2, across: Vec2, i: usize, j: usize) -> Vec3 {
        let at = surface.derivatives(uv.x, uv.y, i + j);
        let mut sum = Vec3::ZERO;
        for p in 0..=i {
            for q in 0..=j {
                let power = |x: f64, n: usize| (0..n).fold(1.0, |product, _| product * x);
                let weight = binomial(i, p)
                    * binomial(j, q)
                    * power(along.x, p)
                    * power(along.y, i - p)
                    * power(across.x, q)
                    * power(across.y, j - q);
                sum = sum + at.at(p + q, i + j - p - q) * weight;
            }
        }
        sum
    }

    fn surfaces() -> Vec<(&'static str, Surface, Vec2, f64)> {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        vec![
            (
                "torus",
                Surface::Torus(Torus::new(frame, 5.0, 1.0)),
                Vec2::new(0.3, 0.4),
                0.2,
            ),
            ("NURBS", Surface::Nurbs(Arc::new(wave())), Vec2::new(0.2, 0.2), 0.05),
            ("blend", Surface::Blend(Arc::new(rim_round())), Vec2::new(1.0, 0.1), 0.2),
            (
                "sweep",
                Surface::Sweep(Arc::new(twisted_ring())),
                Vec2::new(1.0, 2.0),
                0.2,
            ),
            ("loft", Surface::Loft(Arc::new(loft())), Vec2::new(0.4, 0.5), 0.1),
            (
                "guided loft",
                Surface::GuidedLoft(Arc::new(tilted_segment())),
                Vec2::new(0.5, 0.5),
                0.1,
            ),
        ]
    }

    /// The slack of a comparison of an exact derivative with its enclosure: the rounding of the evaluation of the
    /// derivative of the test itself, some units in the last place of its terms.
    fn slack(v: Vec3) -> f64 {
        1e-9 * (1.0 + v.length())
    }

    #[test]
    fn the_points_of_a_ribbon_hold_the_derivatives_of_the_surface_along_and_across_it() {
        for (name, surface, centre, size) in surfaces() {
            // A ribbon at an angle to the parameter lines, a tenth as wide as long.
            let along = Vec2::new(0.8 * size, 0.6 * size);
            let across = Vec2::new(-0.06 * size, 0.08 * size);
            let ribbon = Ribbon::of(&surface, centre, along, across).unwrap_or_else(|| panic!("{name}: a ribbon"));
            for i in 0..=2 {
                for j in 0..=2 {
                    // The surfaces deliver their derivatives up to the third order: what the test can compare.
                    if i + j > ribbon.order().min(crate::MAX_DERIVATIVE_ORDER) {
                        continue;
                    }
                    for (t0, t1) in [(0.0, 0.0), (-1.0, 1.0), (0.25, 0.5)] {
                        let points = ribbon.points(i, j, Range::new(t0, t1));
                        for s in [-1.0, -0.6, -0.1, 0.0, 0.3, 0.75, 1.0] {
                            for t in [t0, (t0 + t1) / 2.0, t1] {
                                let d = exact(&surface, centre + along * s + across * t, along, across, i, j);
                                let held = value(&points, s);
                                for (c, x) in [d.x, d.y, d.z].into_iter().enumerate() {
                                    assert!(
                                        held[c].lo() - slack(d) <= x && x <= held[c].hi() + slack(d),
                                        "{name}: ∂s{i} ∂t{j} at ({s}, {t}), coordinate {c}: {x} not in {:?}",
                                        held[c]
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_ribbon_within_the_bounds_of_a_larger_box_holds_the_surface_and_meets_the_ribbon_of_its_own_box() {
        for (name, surface, centre, size) in surfaces() {
            let along = Vec2::new(0.8 * size, 0.6 * size);
            let across = Vec2::new(-0.06 * size, 0.08 * size);
            // The special case, the bounds over the box of the ribbon, against the general one, those over a box half
            // as large again about the same centre.
            let own = Ribbon::of(&surface, centre, along, across).unwrap_or_else(|| panic!("{name}: a ribbon"));
            let reach = Vec2::new(along.x.abs() + across.x.abs(), along.y.abs() + across.y.abs()) * 1.5;
            let larger = surface
                .tight_higher_derivative_bounds(Box2::new(centre - reach, centre + reach))
                .unwrap_or_else(|| panic!("{name}: bounds"));
            let within =
                Ribbon::within(&surface, centre, along, across, &larger).unwrap_or_else(|| panic!("{name}: a ribbon"));
            let order = own.order().min(within.order()).min(crate::MAX_DERIVATIVE_ORDER);
            for i in 0..=2 {
                for j in 0..=2 {
                    if i + j > order {
                        continue;
                    }
                    let points = within.points(i, j, Range::new(-1.0, 1.0));
                    let reference = own.points(i, j, Range::new(-1.0, 1.0));
                    for s in [-1.0, -0.4, 0.0, 0.5, 1.0] {
                        let (held, other) = (value(&points, s), value(&reference, s));
                        for t in [-1.0, 0.0, 1.0] {
                            let d = exact(&surface, centre + along * s + across * t, along, across, i, j);
                            for (c, x) in [d.x, d.y, d.z].into_iter().enumerate() {
                                assert!(
                                    held[c].lo() - slack(d) <= x && x <= held[c].hi() + slack(d),
                                    "{name}: ∂s{i} ∂t{j} at ({s}, {t}), coordinate {c}: {x} not in {:?}",
                                    held[c]
                                );
                            }
                        }
                        for c in 0..3 {
                            assert!(
                                held[c].meet_exact(other[c]).is_some(),
                                "{name}: {:?} {:?}",
                                held[c],
                                other[c]
                            );
                        }
                    }
                }
            }
        }
    }

    /// The points of a ribbon as the formula states them, every term of every point made on its own: the general case
    /// that [`Ribbon::points`] is checked against.
    fn plain_points(ribbon: &Ribbon, i: usize, j: usize, across: Range) -> [[Range; 3]; RIBBON_POINTS] {
        let widening = Range::around(0.0, ribbon.deviation(i, j).value());
        let zero = Range::point(0.0);
        let degree = ribbon.order - 1;
        let mut along = [[zero; 3]; RIBBON_POINTS];
        if i + j <= degree {
            let rest = degree - i - j;
            for (a, slot) in along.iter_mut().enumerate().take(rest + 1) {
                let mut power = Range::point(1.0);
                for (b, factorial) in FACTORIALS.iter().enumerate().take(rest - a + 1) {
                    if b > 0 {
                        power = if b == 2 { square(across) } else { power.times(across) };
                    }
                    let term = ribbon.derivatives[a + i][b + j];
                    for (c, value) in slot.iter_mut().zip(term) {
                        *c = c.plus(value.times(power).over(Range::point(*factorial)));
                    }
                }
            }
        }
        let three = Range::point(3.0);
        std::array::from_fn(|k| {
            std::array::from_fn(|c| {
                let sum = (0..RIBBON_POINTS).fold(zero, |sum, a| {
                    sum.plus(
                        along[a][c]
                            .scaled(THRICE_BERNSTEIN_OF_POWERS[a][k])
                            .over(Range::point(FACTORIALS[a])),
                    )
                });
                sum.over(three).plus(widening)
            })
        })
    }

    #[test]
    fn the_points_of_a_ribbon_are_those_of_the_formula_term_by_term() {
        for (name, surface, centre, size) in surfaces() {
            let along = Vec2::new(0.8 * size, 0.6 * size);
            let across = Vec2::new(-0.06 * size, 0.08 * size);
            let ribbon = Ribbon::of(&surface, centre, along, across).unwrap_or_else(|| panic!("{name}: a ribbon"));
            let sides = [
                Range::point(0.0),
                Range::new(-1.0, 1.0),
                Range::new(0.25, 0.5),
                Range::new(-1.0, 0.0),
            ];
            for i in 0..=RIBBON_MAX_ORDER {
                for j in 0..=RIBBON_MAX_ORDER - i {
                    if i + j > ribbon.order() {
                        continue;
                    }
                    for side in sides {
                        let made = ribbon.points(i, j, side);
                        let plain = plain_points(&ribbon, i, j, side);
                        for (k, (m, p)) in made.iter().zip(plain).enumerate() {
                            for (c, (mc, pc)) in m.iter().zip(p).enumerate() {
                                assert!(
                                    mc.lo() == pc.lo() && mc.hi() == pc.hi(),
                                    "{name}: ∂s{i} ∂t{j} across {side:?}, point {k}, coordinate {c}: {mc:?} against {pc:?}"
                                );
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_deviation_of_a_ribbon_falls_with_the_power_of_its_order() {
        for (name, surface, centre, size) in surfaces() {
            let ribbon = |scale: f64| {
                let along = Vec2::new(0.8 * size, 0.6 * size) * scale;
                let across = Vec2::new(-0.06 * size, 0.08 * size) * scale;
                Ribbon::of(&surface, centre, along, across).unwrap_or_else(|| panic!("{name}: a ribbon"))
            };
            let (whole, half) = (ribbon(1.0), ribbon(0.5));
            // Half the size, a sixteenth of the remainder of the fourth order (an eighth of that of the third, where a
            // join of the pieces of a fit runs through the ribbon), or less where the bounds of the derivatives gain
            // over the smaller box: at least three quarters of that factor.
            let factor = if whole.order() == 4 { 12.0 } else { 6.0 };
            assert!(
                half.deviation(0, 0).value() * factor <= whole.deviation(0, 0).value(),
                "{name}: {:?} against {:?}",
                half.deviation(0, 0),
                whole.deviation(0, 0)
            );
            // The derivative across of the order of the bounds has no polynomial: its points are its bound.
            let top = whole.points(0, whole.order(), Range::new(-1.0, 1.0));
            assert!(top.iter().flatten().all(|r| r.lo() <= 0.0 && r.hi() >= 0.0));
        }
    }

    #[test]
    fn a_thin_ribbon_deviates_by_its_length_alone() {
        // The deviation of a ribbon a thousandth as wide as long is that of its middle line: the bound of the fourth
        // derivative along it over 24, within a hundredth.
        let (_, surface, centre, size) = surfaces().remove(0);
        let along = Vec2::new(0.8 * size, 0.6 * size);
        let across = Vec2::new(-0.6 * size, 0.8 * size) * 1e-3;
        let ribbon = Ribbon::of(&surface, centre, along, across).expect("a ribbon");
        let along_alone = ribbon.bounds[4].value() / 24.0;
        let deviation = ribbon.deviation(0, 0).value();
        assert!(
            deviation >= along_alone && deviation <= along_alone * 1.01,
            "{deviation} against {along_alone}"
        );
    }

    #[test]
    fn the_box_of_a_derivative_holds_it_and_the_centre_has_it_as_evaluated() {
        let (name, surface, centre, size) = surfaces().remove(0);
        let along = Vec2::new(0.8 * size, 0.6 * size);
        let across = Vec2::new(-0.06 * size, 0.08 * size);
        let ribbon = Ribbon::of(&surface, centre, along, across).expect("a ribbon");
        let holds = |held: [Range; 3], d: Vec3| {
            [d.x, d.y, d.z]
                .into_iter()
                .zip(held)
                .all(|(x, r)| r.lo() - slack(d) <= x && x <= r.hi() + slack(d))
        };
        for (i, j) in [(0, 0), (1, 0), (0, 1), (1, 1), (2, 0), (0, 2), (2, 1), (1, 2)] {
            let at = exact(&surface, centre, along, across, i, j);
            assert!(holds(ribbon.at_centre(i, j), at), "{name}: ∂s{i} ∂t{j} at the centre");
            let whole = ribbon.over(i, j, Range::new(-1.0, 1.0));
            // A displacement affine in s and t: its value and rates at the centre leave the value and the first
            // derivatives, nothing else.
            let displacement = Vec3::new(1.0, -0.5, -1.0);
            let rates = [Vec3::new(0.25, 0.5, -0.75), Vec3::new(-0.5, 0.125, 0.25)];
            let shifted = ribbon.displaced(
                Range::coordinates_of(displacement),
                Range::coordinates_of(rates[0]),
                Range::coordinates_of(rates[1]),
            );
            let axis = [Range::new(0.5, 1.0), Range::point(-1.0), Range::point(2.0)];
            let projection = shifted.projected_over(i, j, Range::new(-1.0, 1.0), axis);
            for (s, t) in [(-1.0, -1.0), (1.0, 1.0), (0.3, -0.7), (0.0, 0.0), (-0.5, 1.0)] {
                let d = exact(&surface, centre + along * s + across * t, along, across, i, j);
                assert!(holds(whole, d), "{name}: ∂s{i} ∂t{j} at ({s}, {t})");
                let p = match (i, j) {
                    (0, 0) => d - displacement - rates[0] * s - rates[1] * t,
                    (1, 0) => d - rates[0],
                    (0, 1) => d - rates[1],
                    _ => d,
                };
                for x in [0.5, 0.75, 1.0] {
                    let direction = Vec3::new(x, -1.0, 2.0);
                    let value = direction.dot(p);
                    let error = direction.length() * slack(d);
                    assert!(projection.lo() - error <= value && value <= projection.hi() + error);
                }
            }
        }
    }

    #[test]
    fn a_shortened_ribbon_is_the_ribbon_of_the_shorter_vector_within_wider_bounds() {
        // The special case against the general one: the part of a ribbon within a share of its length holds the
        // derivatives of the surface that the ribbon of the shorter vector holds, each box at least as wide.
        for (name, surface, centre, size) in surfaces() {
            let (along, across) = (Vec2::new(0.8, 0.5) * size, Vec2::new(-0.05, 0.1) * size);
            let share = 0.75;
            let long = Ribbon::of(&surface, centre, along, across).expect("bounds of the derivatives");
            let short = Ribbon::of(&surface, centre, along * share, across).expect("bounds of the derivatives");
            let shortened = long.shortened(share);
            assert_eq!(shortened.order(), short.order(), "{name}");
            let whole = Range::new(-1.0, 1.0);
            for i in 0..=short.order() {
                for j in 0..=short.order() - i {
                    let (wide, tight) = (shortened.over(i, j, whole), short.over(i, j, whole));
                    for c in 0..3 {
                        let slack = 1e-12 * (1.0 + tight[c].largest_magnitude());
                        assert!(
                            wide[c].lo() <= tight[c].lo() + slack && tight[c].hi() <= wide[c].hi() + slack,
                            "{name} ({i}, {j}): {:?} holds {:?}",
                            wide[c],
                            tight[c]
                        );
                    }
                    if i + j < short.order() {
                        let (a, b) = (shortened.at_centre(i, j), short.at_centre(i, j));
                        for c in 0..3 {
                            let slack = 1e-12 * (1.0 + b[c].largest_magnitude());
                            assert!((a[c].middle() - b[c].middle()).abs() <= slack, "{name} ({i}, {j})");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn the_difference_of_two_ribbons_holds_the_difference_of_the_surfaces_tightly() {
        // A torus and the same torus moved by a thousandth: the difference of the ribbons holds the difference of
        // the surfaces, as narrow as the two deviations together, where the difference of the boxes of the two
        // ribbons is as wide as the ribbon is long.
        let frame = |at: Vec3| Frame::new(at, Vec3::Z, Vec3::X).expect("not parallel");
        let shift = Vec3::new(0.0, 0.0, 1e-3);
        let (a, b) = (
            Surface::Torus(Torus::new(frame(Vec3::ZERO), 5.0, 1.0)),
            Surface::Torus(Torus::new(frame(shift), 5.0, 1.0)),
        );
        let (centre, along, across) = (Vec2::new(0.3, 0.4), Vec2::new(0.07, 0.07), Vec2::new(0.007, -0.007));
        let on_a = Ribbon::of(&a, centre, along, across).expect("bounds of the derivatives");
        let on_b = Ribbon::of(&b, centre, along, across).expect("bounds of the derivatives");
        let difference = on_a.minus(&on_b);
        let whole = Range::new(-1.0, 1.0);
        let value = difference.over(0, 0, whole);
        let deviations = on_a.deviation(0, 0).value() + on_b.deviation(0, 0).value();
        assert!(deviations < 1e-4, "{deviations}");
        for (c, wanted) in [0.0, 0.0, -1e-3].into_iter().enumerate() {
            assert!(value[c].lo() <= wanted && wanted <= value[c].hi(), "{:?}", value[c]);
            assert!(
                value[c].hi() - value[c].lo() < 2.0 * deviations + 1e-12,
                "{:?}",
                value[c]
            );
        }
        // The difference of the boxes loses what the surfaces share: the length of the ribbon in space.
        let boxes = on_a.over(0, 0, whole)[0].minus(on_b.over(0, 0, whole)[0]);
        assert!(boxes.hi() - boxes.lo() > 0.1);
        // A ribbon of the order 3 against one of the order 4: the difference has the lower order and still holds.
        let lowered = on_a.lowered().minus(&on_b);
        assert_eq!(lowered.order(), RIBBON_MAX_ORDER - 1);
        let value = lowered.over(0, 0, whole);
        for (c, wanted) in [0.0, 0.0, -1e-3].into_iter().enumerate() {
            assert!(value[c].lo() <= wanted && wanted <= value[c].hi(), "{:?}", value[c]);
        }
    }

    #[test]
    fn a_lowered_ribbon_holds_the_derivatives_of_the_surface() {
        for (name, surface, centre, size) in surfaces() {
            let (along, across) = (Vec2::new(0.8, 0.5) * size, Vec2::new(-0.05, 0.1) * size);
            let ribbon = Ribbon::of(&surface, centre, along, across).expect("bounds of the derivatives");
            if ribbon.order() < RIBBON_MAX_ORDER {
                continue;
            }
            let lowered = ribbon.lowered();
            for i in 0..=lowered.order() {
                for j in 0..=lowered.order() - i {
                    let points = lowered.points(i, j, Range::point(0.5));
                    for s in [-1.0, -0.3, 0.6, 1.0] {
                        let wanted = exact(&surface, centre + along * s + across * 0.5, along, across, i, j);
                        let held = value(&points, s);
                        for (c, x) in [wanted.x, wanted.y, wanted.z].into_iter().enumerate() {
                            let slack = slack(wanted);
                            assert!(
                                held[c].lo() - slack <= x && x <= held[c].hi() + slack,
                                "{name} ({i}, {j}) at {s}: {:?} holds {x}",
                                held[c]
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_square_of_a_range_about_zero_is_not_negative() {
        let r = square(Range::new(-0.5, 1.0));
        assert!(r.lo() == 0.0 && r.hi() >= 1.0);
        let r = square(Range::new(0.5, 1.0));
        assert!(r.lo() <= 0.25 && r.lo() > 0.24 && r.hi() >= 1.0);
    }
}
