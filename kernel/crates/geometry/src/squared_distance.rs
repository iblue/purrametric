//! The squared distance of a point from a polynomial or rational piece of a curve as a polynomial of its parameter: what
//! proves that no place of the piece lies nearer to the point than a distance, or finds one that does, whatever the
//! curve does between the places a search has looked at.

use std::cmp::Ordering;

use pm_numerics::{
    BernsteinBound, Vec3, bernstein_product, bernstein_split_left, bernstein_split_right, bernstein_within_of,
    larger_exact, sign_of_bound, with_places,
};

use crate::bernstein::Segment;
use crate::knots::MAX_NURBS_DEGREE;

/// The most coefficients of the squared distance from a piece: that of a piece of the highest degree has twice its
/// degree.
const MAX_COEFFICIENTS: usize = 2 * MAX_NURBS_DEGREE + 1;

/// By how many units of the last place of the square of its size a coefficient of the squared distance may be off, per
/// coefficient: each is a sum of at most degree + 1 products, weighted by quotients of binomials, of which the three
/// kinds add up; four roundings per term and coefficient bound them.
const ROUNDINGS_PER_COEFFICIENT: f64 = 4.0;

/// A piece of a curve prepared to compare its distance from many points with a distance.
///
/// With the origin O near the piece, its homogeneous points W(s) (the points for a piece that is not rational) and its
/// weights w(s), s from 0 to 1, a point of the piece is O + W / w, and with q = p − O the squared distance of a point p
/// from it is (|W|² − 2 q · (w W) + |q|² w²) / w². The three products do not depend on p: they are kept in Bernstein
/// form, of twice the degree of the piece.
///
/// Invariant: `terms` holds the coefficients of |W|², w W and w², as many as twice the degree of the piece and one;
/// `reach` is the largest length of a homogeneous point, `weight` the largest weight. Established by
/// [`SquaredDistance::of`].
///
/// # Cost
/// 40 bytes per coefficient, 280 for a cubic; one allocation.
#[derive(Clone, Debug)]
pub struct SquaredDistance {
    origin: Vec3,
    terms: Box<[(f64, Vec3, f64)]>,
    reach: f64,
    weight: f64,
}

impl SquaredDistance {
    /// The squared distance from `piece`.
    ///
    /// # Cost
    /// O(degree²), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Segment, SquaredDistance};
    /// use pm_numerics::Vec3;
    ///
    /// let line = SquaredDistance::of(&Segment::polynomial(0.0, 4.0, &[Vec3::ZERO, Vec3::X * 4.0]));
    /// assert_eq!(line.nearer_than(Vec3::new(1.0, 2.0, 0.0), 1.9, None), None);
    /// ```
    pub fn of(piece: &Segment<Vec3>) -> SquaredDistance {
        let n = piece.degree() + 1;
        let (points, weights) = (&piece.points[..n], &piece.weights[..n]);
        let origin = (points[0] * (1.0 / weights[0]) + points[n - 1] * (1.0 / weights[n - 1])) * 0.5;
        let mut from_origin = [Vec3::ZERO; MAX_COEFFICIENTS];
        for (slot, (&point, &weight)) in from_origin.iter_mut().zip(points.iter().zip(weights)) {
            *slot = point - origin * weight;
        }
        let from_origin = &from_origin[..n];
        let mut squares = [0.0; MAX_COEFFICIENTS];
        let mut product = [0.0; MAX_COEFFICIENTS];
        for axis in 0..3 {
            let mut coordinates = [0.0; MAX_COEFFICIENTS];
            for (slot, point) in coordinates.iter_mut().zip(from_origin) {
                *slot = point.component(axis);
            }
            bernstein_product(&coordinates[..n], &coordinates[..n], &mut product);
            for (sum, &term) in squares.iter_mut().zip(&product) {
                *sum += term;
            }
        }
        let mut moments = [Vec3::ZERO; MAX_COEFFICIENTS];
        bernstein_product(weights, from_origin, &mut moments);
        bernstein_product(weights, weights, &mut product);
        let largest = |sizes: &mut dyn Iterator<Item = f64>| {
            sizes.fold(0.0, |largest, size| {
                larger_exact(
                    largest,
                    size,
                    "sizes of the coefficients, the largest of which bounds their rounding; a tie changes nothing",
                )
            })
        };
        SquaredDistance {
            origin,
            terms: (0..2 * n - 1).map(|k| (squares[k], moments[k], product[k])).collect(),
            reach: largest(&mut from_origin.iter().map(|p| p.length())),
            weight: largest(&mut weights.iter().copied()),
        }
    }

    /// A place of the piece nearer to `point` than `distance`, by the hulls of the polynomial distance² − |C − p|² (times
    /// the square of the weights) over parts of the piece ([`bernstein_within_of`]): empty where it is proven that none is,
    /// up to the rounding of the coefficients.
    ///
    /// # Parameters
    /// - `point`: the point, in the space of the curve.
    /// - `distance`: the distance no place of the piece is known to come below.
    /// - `touch`: a place of the piece, as a fraction, where its distance from the point is known to have a minimum at
    ///   about `distance`, e.g. the foot whose distance is compared. The piece is divided there: beside a minimum the
    ///   hulls of the two sides prove it at once, where one across it would be halved down to it.
    ///
    /// # Returns
    /// The place as a fraction of the piece from its start, 0 to 1.
    ///
    /// # Preconditions
    /// `distance` ≥ 0, finite; `touch` lies in [0, 1].
    ///
    /// # Cost
    /// O(degree) per coefficient where the hull of the whole piece or of the parts beside the touch decides, which it
    /// does for a piece that does not come near the distance; otherwise the halvings of [`bernstein_within_of`]. No
    /// allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // An arch from (0, 0) over (1, 1) to (2, 0), seen from above its top at the middle.
    /// let arch = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::X * 2.0]).expect("regular");
    /// let onto = arch.squared_distance_over(Range::new(0.0, 1.0)).expect("one piece");
    /// let above = Vec3::new(1.0, 3.0, 0.0);
    /// assert_eq!(onto.nearer_than(above, 1.999, Some(0.5)), None);
    /// let nearer = onto.nearer_than(above, 2.1, None).expect("the top lies 2 below");
    /// assert!(arch.eval(nearer).dist(above) < 2.1);
    /// ```
    pub fn nearer_than(&self, point: Vec3, distance: f64, touch: Option<f64>) -> Option<f64> {
        let place = |c: &[f64], noise: f64, from: f64, to: f64| match bernstein_within_of(c, noise) {
            BernsteinBound::Beyond(x) => Some(from + (to - from) * x),
            // Within the rounding of the coefficients the distance is the one compared with.
            BernsteinBound::Within | BernsteinBound::Undecided(_) => None,
        };
        self.with_excess(point, distance, |excess, noise| {
            let Some(touch) = touch else {
                return place(excess, noise, 0.0, 1.0);
            };
            with_places::<MAX_COEFFICIENTS, _, _>(excess.len(), 0.0, |before| {
                before.copy_from_slice(excess);
                bernstein_split_left(before, touch);
                place(before, noise, 0.0, touch).or_else(|| {
                    bernstein_split_right(excess, touch);
                    place(excess, noise, touch, 1.0)
                })
            })
        })
    }

    /// True if the hull of the whole piece proves that no place of it is nearer to `point` than `distance`: the first
    /// step of [`SquaredDistance::nearer_than`] alone, for whoever leaves out the pieces it settles. False where the
    /// piece comes nearer, or where only its parts would show that it does not.
    ///
    /// # Preconditions
    /// `distance` ≥ 0, finite.
    ///
    /// # Cost
    /// O(degree), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NurbsCurve;
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let line = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("regular");
    /// let onto = line.squared_distance_over(Range::new(0.0, 1.0)).expect("one piece");
    /// assert!(onto.is_beyond(Vec3::new(3.0, 0.0, 0.0), 1.9));
    /// assert!(!onto.is_beyond(Vec3::new(3.0, 0.0, 0.0), 2.1));
    /// ```
    pub fn is_beyond(&self, point: Vec3, distance: f64) -> bool {
        self.with_excess(point, distance, |excess, _| {
            excess.iter().all(|&c| sign_of_bound(c) != Ordering::Greater)
        })
    }

    /// `body` of the Bernstein coefficients of (distance² − |C − p|²) · w² over the piece, positive where the piece is
    /// nearer to `point` than `distance`, and a bound of their rounding.
    fn with_excess<R>(&self, point: Vec3, distance: f64, body: impl FnOnce(&mut [f64], f64) -> R) -> R {
        let q = point - self.origin;
        let outer = distance * distance - q.dot(q);
        let n = self.terms.len();
        let size = self.reach + (q.length() + distance) * self.weight;
        let noise = ROUNDINGS_PER_COEFFICIENT * n as f64 * f64::EPSILON * size * size;
        with_places::<MAX_COEFFICIENTS, _, _>(n, 0.0, |excess| {
            for (slot, &(square, moment, weight)) in excess.iter_mut().zip(self.terms.iter()) {
                *slot = 2.0 * q.dot(moment) - square + outer * weight;
            }
            body(excess, noise)
        })
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{Range, SplitMix64};

    use crate::{KnotVector, NurbsCurve};

    use super::*;

    /// The places of a piece at which its distance is compared with the proof.
    const DENSE_PLACES: usize = 2000;

    /// A curve of `degree` over two knot intervals with random points, rational or not.
    fn random_curve(random: &mut SplitMix64, degree: usize, rational: bool) -> NurbsCurve {
        let knots = KnotVector::clamped_uniform(degree, 2).expect("a degree and a count of intervals");
        let mut coordinate = || random.between(-50.0, 50.0);
        let points = (0..degree + 2)
            .map(|_| Vec3::new(coordinate(), coordinate(), coordinate()))
            .collect();
        let weights = if rational {
            (0..degree + 2).map(|_| random.between(0.3, 3.0)).collect()
        } else {
            Vec::new()
        };
        NurbsCurve::new(Arc::new(knots), points, weights).expect("regular")
    }

    #[test]
    fn a_distance_just_below_the_least_is_proven_and_just_above_it_a_nearer_place_is_found() {
        let mut random = SplitMix64::new(3);
        for degree in 3..=MAX_NURBS_DEGREE {
            for rational in [false, true] {
                let curve = random_curve(&mut random, degree, rational);
                for part in [(0.0, 0.5), (0.5, 1.0), (0.1, 0.35)] {
                    let onto = curve
                        .squared_distance_over(Range::new(part.0, part.1))
                        .expect("one knot interval");
                    let at = |s: f64| part.0 + (part.1 - part.0) * s;
                    for _ in 0..20 {
                        let point = Vec3::new(
                            random.between(-60.0, 60.0),
                            random.between(-60.0, 60.0),
                            random.between(-60.0, 60.0),
                        );
                        let (place, least) = (0..=DENSE_PLACES)
                            .map(|k| k as f64 / DENSE_PLACES as f64)
                            .map(|s| (s, point.dist(curve.eval(at(s)))))
                            .fold((0.0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a });
                        // The dense places miss the least distance by the square of their step.
                        assert_eq!(onto.nearer_than(point, least - 1e-2, None), None, "degree {degree}");
                        assert_eq!(onto.nearer_than(point, least - 1e-2, Some(place)), None);
                        for touch in [None, Some(place), Some(0.0), Some(1.0)] {
                            let nearer = onto.nearer_than(point, least + 1e-3, touch).expect("a nearer place");
                            assert!(point.dist(curve.eval(at(nearer))) < least + 1e-3);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn from_the_centre_of_a_rational_arc_no_place_is_nearer_than_its_radius() {
        // A quarter of a circle of radius 10 far from the origin: every place is equally far from its centre.
        let centre = Vec3::new(3000.0, -2000.0, 500.0);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let points = vec![
            centre + Vec3::X * 10.0,
            centre + (Vec3::X + Vec3::Y) * 10.0,
            centre + Vec3::Y * 10.0,
        ];
        let knots = KnotVector::clamped_uniform(2, 1).expect("one interval");
        let arc = NurbsCurve::new(Arc::new(knots), points, vec![1.0, half, 1.0]).expect("regular");
        let onto = arc.squared_distance_over(Range::new(0.0, 1.0)).expect("one piece");
        assert_eq!(onto.nearer_than(centre, 10.0 - 1e-6, None), None);
        assert!(onto.nearer_than(centre, 10.0 + 1e-6, None).is_some());
    }

    #[test]
    fn a_minimum_at_the_distance_is_proven_beside_it() {
        // A point above the top of an arch: the distance has its minimum there, and none below it.
        let arch = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::X * 2.0]).expect("regular");
        let onto = arch.squared_distance_over(Range::new(0.0, 1.0)).expect("one piece");
        let above = Vec3::new(1.0, 1.5, 0.0);
        for touch in [None, Some(0.5)] {
            assert_eq!(onto.nearer_than(above, 0.5, touch), None);
        }
    }

    #[test]
    fn a_piece_is_beyond_a_distance_only_where_no_place_is_nearer() {
        let mut random = SplitMix64::new(11);
        let mut beyond = 0;
        for rational in [false, true] {
            for _ in 0..200 {
                let curve = random_curve(&mut random, 3, rational);
                let onto = curve
                    .squared_distance_over(Range::new(0.0, 0.5))
                    .expect("one knot interval");
                let mut coordinate = || random.between(-90.0, 90.0);
                let point = Vec3::new(coordinate(), coordinate(), coordinate());
                let distance = random.between(0.0, 60.0);
                if onto.is_beyond(point, distance) {
                    beyond += 1;
                    assert_eq!(onto.nearer_than(point, distance, None), None);
                    for k in 0..=100 {
                        assert!(point.dist(curve.eval(0.5 * f64::from(k) / 100.0)) >= distance);
                    }
                }
            }
        }
        assert!(beyond > 100, "the hull settles most pieces off the distance: {beyond}");
    }

    #[test]
    fn a_part_over_a_knot_is_no_piece() {
        let curve = random_curve(&mut SplitMix64::new(5), 3, false);
        assert!(curve.squared_distance_over(Range::new(0.3, 0.7)).is_none());
    }
}
