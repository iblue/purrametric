//! Quadratic bounds for tangent vectors and finite chords on a smooth rectangle of a base Surface.

use std::cmp::Ordering;

use pm_numerics::{Box2, LowerBound, Range, UpperBound, Vec3, compare_exact, cross_of_ranges, is_sliver};

use crate::analytic_box::dot3;
use crate::approximation::{HigherDerivativeBounds, remainder, second_derivative_bounds};
use crate::derivatives::SurfaceDerivatives;
use crate::domain::ParameterAxis;

/// The contributions of u and v to the change of a quantity over a piece, in one unit: that of the tangent map, scaled
/// by the area at the centre ([`Metric::over`]), or that of the length of the normal
/// ([`super::OffsetSurface::length_bounds`]). They tell along which direction halving the piece tightens its bounds.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Variation([UpperBound; 2]);

impl Variation {
    /// The contributions `along` of u and of v.
    pub(super) fn new(along: [UpperBound; 2]) -> Variation {
        Variation(along)
    }

    /// The bound of the whole change: the sum of both contributions.
    pub(super) fn total(self) -> UpperBound {
        self.0[0] + self.0[1]
    }

    /// The halves of `piece` along the direction that contributes more ([`Variation::axis`]); none where it is too
    /// small to be halved.
    pub(super) fn halves(self, piece: Box2) -> Option<[Box2; 2]> {
        self.axis(piece).map(|axis| axis.halves(piece))
    }

    /// The direction that contributes more, among those in which `piece` is no sliver ([`is_sliver`]); none where it is
    /// one in both. Where both contributions are ∞ nothing tells the directions apart, and it is that of the longer
    /// side in the parameters, so that halving again takes the other in turn.
    pub(super) fn axis(self, piece: Box2) -> Option<ParameterAxis> {
        let [u, v] = self.0;
        match (is_sliver(piece.min.x, piece.max.x), is_sliver(piece.min.y, piece.max.y)) {
            (true, true) => None,
            (true, false) => Some(ParameterAxis::V),
            (false, true) => Some(ParameterAxis::U),
            (false, false) => {
                let [along_u, along_v] = if u.is_finite() || v.is_finite() {
                    [u.value(), v.value()]
                } else {
                    [piece.max.x - piece.min.x, piece.max.y - piece.min.y]
                };
                let more_along_v = compare_exact(
                    along_v,
                    along_u,
                    "the larger contribution chooses the split axis, with u on a tie; either split is valid",
                ) == Ordering::Greater;
                Some(if more_along_v {
                    ParameterAxis::V
                } else {
                    ParameterAxis::U
                })
            }
        }
    }
}

/// Data for the lower bound on the Gram matrix of J, also valid for any average of J on the rectangle.
/// [`Self::over`] bounds the second derivatives and the remainders after the linear terms in J.
struct Metric {
    tangent: [Vec3; 2],
    lengths: [UpperBound; 2],
    h: [Vec3; 3],
    second: [UpperBound; 3],
    residual: [UpperBound; 2],
    variation: Variation,
}

impl Metric {
    fn over(at: &SurfaceDerivatives, t: [UpperBound; 4], hu: UpperBound, hv: UpperBound) -> Self {
        let tangent = [at.at(1, 0), at.at(0, 1)];
        let lengths = tangent.map(UpperBound::length);
        let [u, v] = lengths;
        let second = second_derivative_bounds(at, t, hu, hv).map(UpperBound::new);
        let [uu, uv, vv] = second;
        Self {
            tangent,
            lengths,
            h: [at.at(2, 0), at.at(1, 1), at.at(0, 2)],
            second,
            residual: [remainder(&t[1..], hu, hv), remainder(&t[..3], hu, hv)],
            variation: Variation([(uu * v + uv * u) * hu, (uv * v + vv * u) * hv]),
        }
    }

    /// Entries uu, uv, vv of (J + ΔJ)ᵀ(J + ΔJ) with the positive semidefinite ΔJᵀΔJ omitted. The linear part
    /// of ΔJ takes the mean displacement, its remainder stays bounded by the same third derivatives under averaging.
    fn lower(&self) -> [Affine; 3] {
        let dot = |a, b| dot3(a, Range::coordinates_of(b));
        [(0, 0), (0, 1), (1, 1)].map(|(i, j)| {
            let slope =
                |axis: usize| dot(self.tangent[i], self.h[j + axis]).plus(dot(self.tangent[j], self.h[i + axis]));
            let error = self.lengths[i] * self.residual[j] + self.lengths[j] * self.residual[i];
            let constant = dot(self.tangent[i], self.tangent[j]).plus(Range::around(0.0, error.value()));
            [constant, slope(0), slope(1)]
        })
    }
}

/// An affine entry in the two displacements from the centre, with its bounded remainder in the constant term.
type Affine = [Range; 3];

/// A lower bound in quadratic form order on G − d B valid on the rectangle of half widths `hu`, `hv`.
/// [`Self::over`] and [`Self::chords`] enclose uu, uv, vv in this order.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FormBounds {
    metric: [Affine; 3],
    second: [Affine; 3],
    hu: f64,
    hv: f64,
}

impl FormBounds {
    /// For h = q − p the chord is A h with A the average tangent map along the segment. Twice its projection
    /// onto the normal at p is hᵀ B h, where B averages the second derivatives projected onto that normal with
    /// weight 2(1 − t) on [0, 1]. Each entry is thus bounded in magnitude by its derivative's length bound.
    /// This covers both endpoints and both signs. The metric here bounds AᵀA.
    ///
    /// # Preconditions
    /// `at` holds the centre derivatives through order two. The third derivative bounds hold on the rectangle.
    pub(super) fn chords(
        at: &SurfaceDerivatives,
        higher: HigherDerivativeBounds,
        hu: UpperBound,
        hv: UpperBound,
    ) -> (Self, Variation) {
        let metric = Metric::over(at, higher.third, hu, hv);
        let second = metric
            .second
            .map(|h| [Range::around(0.0, h.value()), Range::point(0.0), Range::point(0.0)]);
        (
            Self {
                metric: metric.lower(),
                second,
                hu: hu.value(),
                hv: hv.value(),
            },
            metric.variation,
        )
    }

    /// Enclose the forms and return the contributions of u and v to the change of the tangent map J.
    /// No enclosure where the relative change may reach one. The rows of the inverse on the tangent plane
    /// have lengths |S_v|/area and |S_u|/area. Thus |ΔJ w| ≤ s |J w| with s the sum of the contributions
    /// divided by the area at the centre.
    ///
    /// # Preconditions
    /// `at` holds the base derivatives through order three at the centre. The bounds hold over the whole piece.
    pub(super) fn over(
        at: &SurfaceDerivatives,
        higher: HigherDerivativeBounds,
        hu: UpperBound,
        hv: UpperBound,
    ) -> (Option<Self>, Variation) {
        let t = higher.third;
        let metric = Metric::over(at, t, hu, hv);
        let Metric {
            tangent,
            h,
            residual,
            variation,
            ..
        } = metric;
        let change = variation.total();
        let cross = cross_of_ranges(Range::coordinates_of(tangent[0]), Range::coordinates_of(tangent[1]));
        let area = LowerBound::length_over(cross);
        if !area.exceeds(change) {
            return (None, variation);
        }

        // The new normal annihilates J + ΔJ. Its projection into the old tangent plane therefore has length ≤ s.
        // Since s < 1 on the whole piece it stays in the same hemisphere, so 1 − n·n₀ ≤ s² and |n − n₀| ≤ √2 s.
        let sine = change.over(area);
        let turn = UpperBound::new(2.0).root() * sine;
        let norm = Range::new(area.value(), UpperBound::length_over(cross).value());
        let normal = cross.map(|x| x.over(norm));
        let dual = [
            cross_of_ranges(Range::coordinates_of(tangent[1]), normal),
            cross_of_ranges(normal, Range::coordinates_of(tangent[0])),
        ]
        .map(|row| row.map(|x| x.over(norm)));
        let second = [0, 1, 2].map(|k| {
            // H = Sᵢⱼ at the centre decomposes as J c + b n₀. Since n annihilates J + ΔJ, the second
            // form is b n·n₀ + n·(ΔH − ΔJ c). Keep the linear terms together before bounding their error.
            let [cu, cv] = dual.map(|row| dot3(h[k], row));
            let b = dot3(h[k], normal);
            let magnitude = |x: Range| UpperBound::new(x.largest_magnitude());
            let linear = |axis: usize| {
                let third = at.at(3 - k - axis, k + axis);
                let a: [f64; 3] = h[axis].into();
                let b: [f64; 3] = h[axis + 1].into();
                let shift = [0, 1, 2].map(|i| cu.scaled(a[i]).plus(cv.scaled(b[i])));
                let vector = [0, 1, 2].map(|i| Range::point(third.component(i)).minus(shift[i]));
                let projection = dot3(third, normal)
                    .minus(dot3(h[axis], normal).times(cu))
                    .minus(dot3(h[axis + 1], normal).times(cv));
                (projection, UpperBound::length_over(vector))
            };
            let (second_u, du) = linear(0);
            let (second_v, dv) = linear(1);
            // Without a finite fourth derivative the change and its linear part are each bounded by the third.
            let h_error =
                remainder(&higher.fourth[2 - k..5 - k], hu, hv).smaller((t[3 - k] * hu + t[2 - k] * hv).scaled(2.0));
            let bend = h_error
                + magnitude(cu) * residual[0]
                + magnitude(cv) * residual[1]
                + turn * (du * hu + dv * hv)
                + sine * sine * magnitude(b);
            [b.plus(Range::around(0.0, bend.value())), second_u, second_v]
        });
        (
            Some(Self {
                metric: metric.lower(),
                second,
                hu: hu.value(),
                hv: hv.value(),
            }),
            variation,
        )
    }

    /// Whether G − d B is proven positive definite for the entire piece. Its affine lower bound at any one
    /// displacement is a convex combination of the bounds at the four corners, with the same admissible errors.
    /// Positive definiteness at the corners suffices by convexity. For regularity the base is regular at d = 0, and
    /// for chords the second form is symmetric about zero. Both proofs cover all intermediate distances.
    pub(super) fn clears(&self, distance: f64) -> bool {
        let coefficients =
            [0, 1, 2].map(|k| [0, 1, 2].map(|i| self.metric[k][i].minus(self.second[k][i].scaled(distance))));
        [-self.hu, self.hu].into_iter().all(|u| {
            let at_u = coefficients.map(|[value, x, y]| (value.plus(x.scaled(u)), y));
            [-self.hv, self.hv].into_iter().all(|v| {
                let [a, b, c] = at_u.map(|(x, y)| x.plus(y.scaled(v)));
                // The lower product is zero if either diagonal could be nonpositive.
                LowerBound::new(a.lo())
                    .times(LowerBound::new(c.lo()))
                    .exceeds(UpperBound::new(b.largest_magnitude()).power(2))
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;

    /// A parabolic cylinder (x, v, x²/2), x = u + a v. Its first focal distance is one at x = 0 for every shear.
    #[test]
    fn one_enclosure_covers_both_signs_and_detects_a_fold_off_centre() {
        for shear in [0.0, 1.0, -2.0] {
            let width = UpperBound::new(0.01);
            let mut at = SurfaceDerivatives::new(3);
            let x = width.value();
            at.set(1, 0, Vec3::X + Vec3::Z * x);
            at.set(0, 1, Vec3::Y + at.at(1, 0) * shear);
            at.set(2, 0, Vec3::Z);
            at.set(1, 1, Vec3::Z * shear);
            at.set(0, 2, Vec3::Z * (shear * shear));
            let bounds = HigherDerivativeBounds {
                third: [UpperBound::ZERO; 4],
                fourth: [UpperBound::ZERO; 5],
            };
            let (forms, _) = FormBounds::over(&at, bounds, width, width);
            let forms = forms.expect("the tangent map stays regular");
            assert!(at.fundamental_forms().unwrap().principal().clears(1.0));
            for d in [-1.0, 0.0, 0.5] {
                assert!(forms.clears(d), "shear {shear}, distance {d}");
            }
            assert!(!forms.clears(1.0));
            assert!(!forms.clears(1.5));
        }
    }
}
