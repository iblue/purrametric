//! The squared distance of a point from a polynomial or rational piece of a curve or of a surface as a polynomial of
//! its parameters: what proves that no place of the piece lies nearer to the point than a distance, or finds one that
//! does, whatever the piece does between the places a search has looked at.

use std::cmp::Ordering;

use pm_numerics::{
    BernsteinBound, Box2, Vec2, Vec3, bernstein_product_over, bernstein_split_left, bernstein_split_right,
    bernstein_split_rows_left, bernstein_split_rows_right, bernstein_within_of, compare_exact, largest_exact,
    sign_of_bound, with_places,
};

use crate::bernstein::{Patch, Segment};
use crate::knots::MAX_NURBS_DEGREE;

/// The most coefficients of the squared distance from a piece of a curve, and in each direction of that from a piece of
/// a surface: that of a piece of the highest degree has twice its degree.
const MAX_COEFFICIENTS: usize = 2 * MAX_NURBS_DEGREE + 1;

/// The most coefficients of the squared distance from a piece of a surface.
const MAX_PATCH_COEFFICIENTS: usize = MAX_COEFFICIENTS * MAX_COEFFICIENTS;

/// By how many units of the last place of the square of its size a coefficient of the squared distance may be off, per
/// coefficient of a direction: each is a sum of at most degree + 1 products per direction, weighted by quotients of
/// binomials, of which the three kinds add up; four roundings per term and coefficient bound them.
const ROUNDINGS_PER_COEFFICIENT: f64 = 4.0;

/// How many parts of a piece of a surface are laid out at most to decide whether it holds a nearer place
/// ([`SquaredPatchDistance::nearer_than`]): 1,024. Usually the whole piece decides, and a piece that turns sharply
/// takes some tens, a few hundred where it comes about as near at two places; more than that takes a point about
/// equally far from a whole region or line of the piece, such as the axis of a tube, where the parts beside it stay
/// undecided at every size. The parts are divided evenly, so that 1,024 of them look at a part of 1 in 32 of the piece
/// in each direction everywhere.
const MAX_PARTS: usize = 1024;

/// The squared distance of any point from a piece, prepared: with the origin O near the piece, its homogeneous points W
/// (the points for a piece that is not rational) and its weights w, a place of the piece is O + W / w, and with q = p −
/// O the squared distance of a point p from it is (|W|² − 2 q · (w W) + |q|² w²) / w². The three products do not depend
/// on p: they are kept in Bernstein form, of twice the degree of the piece in each direction.
///
/// Invariant: `coefficients` holds the coefficients of |W|², w W and w², row by row as those of the piece; `reach` is
/// the largest length of a homogeneous point, `weight` the largest weight; `rounding` the roundings of a coefficient in
/// units of the last place of the square of its size. Established by [`Products::of`].
///
/// # Cost
/// 40 bytes per coefficient, one allocation.
#[derive(Clone, Debug)]
struct Products {
    origin: Vec3,
    coefficients: Box<[(f64, Vec3, f64)]>,
    reach: f64,
    weight: f64,
    rounding: f64,
}

impl Products {
    /// The products of a piece with the homogeneous points `points` and the weights `weights`, in rows of `across`.
    ///
    /// # Cost
    /// O(coefficients²) of the piece, one allocation.
    fn of(points: &[Vec3], weights: &[f64], across: usize) -> Products {
        let n = points.len();
        let (rows, columns) = (2 * (n / across) - 1, 2 * across - 1);
        let origin = (points[0] * (1.0 / weights[0]) + points[n - 1] * (1.0 / weights[n - 1])) * 0.5;
        let largest = |sizes: &mut dyn Iterator<Item = f64>| {
            largest_exact(
                sizes,
                0.0,
                "sizes of the coefficients, the largest of which bounds their rounding",
            )
        };
        let from_origin = |k: usize| points[k] - origin * weights[k];
        let mut coefficients = vec![(0.0, Vec3::ZERO, 0.0); rows * columns].into_boxed_slice();
        with_places::<MAX_PATCH_COEFFICIENTS, _, _>(rows * columns, 0.0, |product| {
            with_places::<{ crate::bernstein::PATCH_CAPACITY }, _, _>(n, 0.0, |coordinates| {
                for axis in 0..3 {
                    for (k, slot) in coordinates.iter_mut().enumerate() {
                        *slot = from_origin(k).component(axis);
                    }
                    bernstein_product_over(coordinates, across, coordinates, across, product);
                    for ((square, ..), &term) in coefficients.iter_mut().zip(product.iter()) {
                        *square += term;
                    }
                    bernstein_product_over(coordinates, across, weights, across, product);
                    for ((_, moment, _), &term) in coefficients.iter_mut().zip(product.iter()) {
                        *moment = *moment + [Vec3::X, Vec3::Y, Vec3::Z][axis] * term;
                    }
                }
            });
            bernstein_product_over(weights, across, weights, across, product);
            for ((.., square), &term) in coefficients.iter_mut().zip(product.iter()) {
                *square = term;
            }
        });
        Products {
            origin,
            coefficients,
            reach: largest(&mut (0..n).map(|k| from_origin(k).length())),
            weight: largest(&mut weights.iter().copied()),
            rounding: ROUNDINGS_PER_COEFFICIENT * (rows + columns) as f64 * f64::EPSILON,
        }
    }

    /// `body` of the Bernstein coefficients of (distance² − |C − p|²) · w² over the piece, positive where the piece is
    /// nearer to `point` than `distance`, and a bound of their rounding.
    ///
    /// # Preconditions
    /// The piece has at most `MOST` coefficients of the squared distance.
    ///
    /// # Cost
    /// A few operations per coefficient, no allocation.
    fn with_excess<const MOST: usize, R>(
        &self,
        point: Vec3,
        distance: f64,
        body: impl FnOnce(&mut [f64], f64) -> R,
    ) -> R {
        let q = point - self.origin;
        let outer = distance * distance - q.dot(q);
        let size = self.reach + (q.length() + distance) * self.weight;
        let noise = self.rounding * size * size;
        with_places::<MOST, _, _>(self.coefficients.len(), 0.0, |excess| {
            for (slot, &(square, moment, weight)) in excess.iter_mut().zip(&*self.coefficients) {
                *slot = 2.0 * q.dot(moment) - square + outer * weight;
            }
            body(excess, noise)
        })
    }

    /// True if the hull of the whole piece proves that no place of it is nearer to `point` than `distance`.
    ///
    /// # Cost
    /// A few operations per coefficient, no allocation.
    fn is_beyond<const MOST: usize>(&self, point: Vec3, distance: f64) -> bool {
        self.with_excess::<MOST, _>(point, distance, |excess, _| {
            excess.iter().all(|&c| sign_of_bound(c) != Ordering::Greater)
        })
    }
}

/// A piece of a curve prepared to compare its distance from many points with a distance.
///
/// Invariant: `products` holds those of a piece of a curve, one coefficient per row. Established by
/// [`SquaredDistance::of`].
///
/// # Cost
/// 40 bytes per coefficient, 280 for a cubic; one allocation.
#[derive(Clone, Debug)]
pub struct SquaredDistance {
    products: Products,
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
        SquaredDistance {
            products: Products::of(&piece.points[..n], &piece.weights[..n], 1),
        }
    }

    /// A place of the piece nearer to `point` than `distance`, by the hulls of the polynomial distance² − |C − p|²
    /// (times the square of the weights) over parts of the piece ([`bernstein_within_of`]): empty where it is proven
    /// that none is, up to the rounding of the coefficients.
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
        self.products
            .with_excess::<MAX_COEFFICIENTS, _>(point, distance, |excess, noise| {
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
        self.products.is_beyond::<MAX_COEFFICIENTS>(point, distance)
    }
}

/// A piece of a surface prepared to compare its distance from many points with a distance.
///
/// Invariant: `products` holds those of a piece with `across` coefficients per row in v, over `region`. Established by
/// [`SquaredPatchDistance::of`].
///
/// # Cost
/// 40 bytes per coefficient, 1,960 for a bicubic piece; one allocation.
#[derive(Clone, Debug)]
pub struct SquaredPatchDistance {
    region: Box2,
    across: usize,
    products: Products,
}

/// What a part of a piece of a surface says about a nearer place ([`SquaredPatchDistance::nearer_than`]).
enum Part {
    /// It holds none.
    Beyond,
    /// It holds this one, as a fraction of the whole piece.
    Nearer(Vec2),
    /// Its parts have to say, halved in this direction (0 for u, 1 for v), in which the squared distance bends most.
    Open(usize),
}

impl SquaredPatchDistance {
    /// The squared distance from `patch`.
    ///
    /// # Cost
    /// O(coefficients²) of the patch, one allocation.
    pub(crate) fn of(patch: &Patch) -> SquaredPatchDistance {
        let (degree_u, degree_v) = patch.degrees();
        let n = (degree_u + 1) * (degree_v + 1);
        SquaredPatchDistance {
            region: patch.region(),
            across: 2 * degree_v + 1,
            products: Products::of(&patch.points[..n], &patch.weights[..n], degree_v + 1),
        }
    }

    /// A place of the piece nearer to `point` than `distance`, by the polynomial distance² − |S − p|² (times the square
    /// of the weights) over the piece and its parts. A part holds none where the hull of the polynomial lies below
    /// zero, or where the part holds a known foot and the polynomial is concave over it, so that it lies below its
    /// tangent plane there; a corner above zero is a nearer place; any other part is halved, the parts all to one size
    /// before any is divided further.
    ///
    /// # Parameters
    /// - `point`: the point, in the space of the surface.
    /// - `distance`: the distance no place of the piece is known to come below.
    /// - `foot`: a place of the surface whose distance from the point has a local minimum over the piece not below
    ///   `distance`, e.g. the foot whose distance is compared: without it the parts beside such a place are halved down
    ///   to it. It may lie outside the piece, where it says nothing.
    ///
    /// # Returns
    /// The (u, v) of the place; empty where none is, up to the rounding of the coefficients and what is left of the
    /// slope at the foot, or where [`MAX_PARTS`] parts do not decide.
    ///
    /// # Preconditions
    /// `distance` ≥ 0, finite.
    ///
    /// # Cost
    /// A few operations per coefficient where the whole piece decides, which it does where it does not come near the
    /// distance or bends gently about the foot, without allocation. Otherwise O(degree) per coefficient and part, and
    /// one allocation that grows with the parts.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{KnotVector, NurbsSurface, Surface, SurfaceEval};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A shallow bowl over [−1, 1]², z = x² + y², in Bernstein form: its corner values 2, its middle 0.
    /// let knots = KnotVector::clamped_uniform(2, 1).expect("one interval");
    /// let (at, height) = ([-1.0, 0.0, 1.0], [1.0, -1.0, 1.0]);
    /// let points = (0..9).map(|k| Vec3::new(at[k / 3], at[k % 3], height[k / 3] + height[k % 3])).collect();
    /// let bowl = NurbsSurface::new(knots.clone().into(), knots.into(), points, Vec::new()).expect("regular");
    /// let bowl = Surface::Nurbs(bowl.into());
    /// let whole = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let from = bowl.squared_distance_over(whole).expect("one piece");
    /// let below = Vec3::new(0.0, 0.0, -1.0);
    /// assert_eq!(from.nearer_than(below, 0.999, Some(Vec2::new(0.5, 0.5))), None);
    /// let nearer = from.nearer_than(below, 1.1, None).expect("the bottom lies 1 above");
    /// assert!(bowl.eval(nearer.x, nearer.y).dist(below) < 1.1);
    /// ```
    pub fn nearer_than(&self, point: Vec3, distance: f64, foot: Option<Vec2>) -> Option<Vec2> {
        let size = self.region.max - self.region.min;
        let foot = foot.map(|foot| {
            let from = foot - self.region.min;
            Vec2::new(from.x / size.x, from.y / size.y)
        });
        self.products
            .with_excess::<MAX_PATCH_COEFFICIENTS, _>(point, distance, |excess, noise| {
                let whole = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
                match self.part(excess, noise, whole, foot) {
                    Part::Beyond => None,
                    Part::Nearer(at) => Some(at),
                    Part::Open(direction) => self.nearer_part(excess, noise, (whole, direction), foot),
                }
            })
            .map(|at| self.region.min + Vec2::new(at.x * size.x, at.y * size.y))
    }

    /// True if the hull of the whole piece proves that no place of it is nearer to `point` than `distance`, as
    /// [`SquaredDistance::is_beyond`] for a curve.
    ///
    /// # Preconditions
    /// `distance` ≥ 0, finite.
    ///
    /// # Cost
    /// A few operations per coefficient, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, ExtrusionSurface, NurbsCurve, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // The unit square in the plane x–z.
    /// let line = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::X]).expect("regular");
    /// let square = Surface::Extrusion(ExtrusionSurface::new(Curve::Nurbs(line.into()), Vec3::Z).into());
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let from = square.squared_distance_over(region).expect("one piece");
    /// assert!(from.is_beyond(Vec3::new(3.0, 0.0, 0.0), 1.9));
    /// assert!(!from.is_beyond(Vec3::new(3.0, 0.0, 0.0), 2.1));
    /// ```
    pub fn is_beyond(&self, point: Vec3, distance: f64) -> bool {
        self.products.is_beyond::<MAX_PATCH_COEFFICIENTS>(point, distance)
    }

    /// What the coefficients `excess` over the part `part` of the piece, in fractions of it, say about a nearer place.
    ///
    /// # Cost
    /// A few operations per coefficient, no allocation.
    fn part(&self, excess: &[f64], noise: f64, part: Box2, foot: Option<Vec2>) -> Part {
        let is_above = |c: f64| sign_of_bound(c - noise) == Ordering::Greater;
        if !excess.iter().any(|&c| is_above(c)) {
            return Part::Beyond;
        }
        let (n, across) = (excess.len(), self.across);
        let corners = [
            (0, part.min),
            (across - 1, Vec2::new(part.min.x, part.max.y)),
            (n - across, Vec2::new(part.max.x, part.min.y)),
            (n - 1, part.max),
        ];
        if let Some((_, corner)) = corners.into_iter().find(|&(k, _)| is_above(excess[k])) {
            return Part::Nearer(corner);
        }
        // The second derivatives are the second differences of the coefficients times m · (m − 1) of the degree m in u
        // and v, the mixed one the mixed differences times the product of the degrees.
        let rows = n / across;
        let largest = |differences: &mut dyn Iterator<Item = f64>| {
            largest_exact(
                differences,
                f64::NEG_INFINITY,
                "differences of coefficients, the largest of which bounds a derivative",
            )
        };
        let (mu, mv) = ((rows - 1) as f64, (across - 1) as f64);
        let at = |i: usize, j: usize| excess[i * across + j];
        let second = |along_u: bool| {
            let (iu, iv) = if along_u { (2, 0) } else { (0, 2) };
            let (hu, hv) = (iu / 2, iv / 2);
            (0..rows - iu)
                .flat_map(move |i| (0..across - iv).map(move |j| (i, j)))
                .map(move |(i, j)| at(i, j) - 2.0 * at(i + hu, j + hv) + at(i + iu, j + iv))
        };
        let (bend_u, bend_v) = (mu * (mu - 1.0), mv * (mv - 1.0));
        if foot.is_some_and(|foot| part.contains(foot)) {
            // Four coefficients meet in a difference, each off by the noise.
            let least_bend = |along_u: bool, scale: f64| -(largest(&mut second(along_u)) + 4.0 * noise) * scale;
            let mut mixed = (0..rows - 1)
                .flat_map(|i| (0..across - 1).map(move |j| (i, j)))
                .map(|(i, j)| (at(i, j) - at(i + 1, j) - at(i, j + 1) + at(i + 1, j + 1)).abs());
            let mixed = (largest(&mut mixed) + 4.0 * noise) * mu * mv;
            let (u, v) = (least_bend(true, bend_u), least_bend(false, bend_v));
            let is_positive = |x: f64| sign_of_bound(x) == Ordering::Greater;
            if is_positive(u) && is_positive(v) && is_positive(u * v - mixed * mixed) {
                return Part::Beyond;
            }
        }
        let most_bend = |along_u: bool, scale: f64| largest(&mut second(along_u).map(f64::abs)) * scale;
        let more_in_v = compare_exact(
            most_bend(false, bend_v),
            most_bend(true, bend_u),
            "bounds of two second derivatives, which only choose the direction halved; a tie takes u",
        ) == Ordering::Greater;
        Part::Open(usize::from(more_in_v))
    }

    /// A nearer place in the parts of the piece with the coefficients `excess`, whose part `whole` is open in a
    /// direction, all parts of one depth before the next.
    ///
    /// # Cost
    /// O(degree) per coefficient and part, at most [`MAX_PARTS`]; one allocation, which grows with the parts.
    fn nearer_part(&self, excess: &[f64], noise: f64, whole: (Box2, usize), foot: Option<Vec2>) -> Option<Vec2> {
        let n = excess.len();
        let mut coefficients = excess.to_vec();
        let mut open = vec![whole];
        let mut next = 0;
        while next < open.len() && open.len() < MAX_PARTS {
            let (part, direction) = open[next];
            let middle = (part.min.component(direction) + part.max.component(direction)) / 2.0;
            let (first, second) = part.split(direction, middle);
            for (half, is_second) in [(first, false), (second, true)] {
                let from = coefficients.len();
                coefficients.extend_from_within(next * n..(next + 1) * n);
                let cut = &mut coefficients[from..];
                match (direction, is_second) {
                    (0, false) => bernstein_split_rows_left(cut, self.across, 0.5),
                    (0, true) => bernstein_split_rows_right(cut, self.across, 0.5),
                    (_, false) => cut
                        .chunks_exact_mut(self.across)
                        .for_each(|row| bernstein_split_left(row, 0.5)),
                    (_, true) => cut
                        .chunks_exact_mut(self.across)
                        .for_each(|row| bernstein_split_right(row, 0.5)),
                }
                match self.part(cut, noise, half, foot) {
                    Part::Beyond => coefficients.truncate(from),
                    Part::Nearer(at) => return Some(at),
                    Part::Open(direction) => open.push((half, direction)),
                }
            }
            next += 1;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{Range, SplitMix64};

    use crate::{Curve, ExtrusionSurface, KnotVector, NurbsCurve, NurbsSurface, Surface, SurfaceEval};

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

    /// The places of a piece of a surface in each direction at which its distance is compared with the proof.
    const DENSE_ROWS: usize = 120;

    /// A NURBS surface of `degree`, at least 3, over two knot intervals in each direction, rational or not: a sheet of
    /// about 100 × 100 whose points are moved at random, most across it.
    fn random_surface(random: &mut SplitMix64, degree: usize, rational: bool) -> Surface {
        let knots = Arc::new(KnotVector::clamped_uniform(degree, 2).expect("a degree and a count of intervals"));
        let count = (degree + 2) * (degree + 2);
        let step = 100.0 / (degree + 1) as f64;
        let points = (0..count)
            .map(|k| Vec2::new((k / (degree + 2)) as f64, (k % (degree + 2)) as f64) * step)
            .map(|at| {
                let mut moved = |by: f64| random.between(-by, by);
                Vec3::new(
                    at.x - 50.0 + moved(step * 0.3),
                    at.y - 50.0 + moved(step * 0.3),
                    moved(50.0),
                )
            })
            .collect();
        let weights = if rational {
            (0..count).map(|_| random.between(0.3, 3.0)).collect()
        } else {
            Vec::new()
        };
        let surface = NurbsSurface::new(Arc::clone(&knots), knots, points, weights).expect("regular");
        Surface::Nurbs(Arc::new(surface))
    }

    /// The dense places over `region`, each with its point.
    fn places(surface: &Surface, region: Box2) -> Vec<(Vec2, Vec3)> {
        let along = |axis: usize, k: usize| {
            let (from, to) = (region.min.component(axis), region.max.component(axis));
            from + (to - from) * k as f64 / DENSE_ROWS as f64
        };
        (0..=DENSE_ROWS)
            .flat_map(|i| (0..=DENSE_ROWS).map(move |j| (i, j)))
            .map(|(i, j)| Vec2::new(along(0, i), along(1, j)))
            .map(|at| (at, surface.eval(at.x, at.y)))
            .collect()
    }

    #[test]
    fn a_surface_holds_a_nearer_place_just_above_its_least_distance_and_none_well_below_it() {
        let mut random = SplitMix64::new(17);
        let region = Box2::new(Vec2::new(0.5, 0.1), Vec2::new(1.0, 0.4));
        for (degree, rational) in [(3, false), (3, true), (4, false), (5, true)] {
            let surface = random_surface(&mut random, degree, rational);
            let dense = places(&surface, region);
            let from = surface.squared_distance_over(region).expect("one knot interval");
            for _ in 0..20 {
                let mut coordinate = || random.between(-60.0, 60.0);
                let point = Vec3::new(coordinate(), coordinate(), coordinate());
                let least = dense
                    .iter()
                    .map(|(_, at)| point.dist(*at))
                    .fold(f64::INFINITY, f64::min);
                // The dense places miss the least distance by the square of their step.
                let below = (least - 0.2).max(0.0);
                assert_eq!(from.nearer_than(point, below, None), None, "degree {degree}");
                let at = from.nearer_than(point, least + 1e-3, None).expect("a nearer place");
                assert!(region.contains(at) && point.dist(surface.eval(at.x, at.y)) < least + 1e-3);
                if from.is_beyond(point, least + 1e-3) {
                    panic!("the hull holds the nearest place");
                }
            }
        }
    }

    #[test]
    fn a_surface_beyond_a_distance_has_no_nearer_place() {
        let mut random = SplitMix64::new(19);
        let region = Box2::new(Vec2::ZERO, Vec2::new(0.5, 0.5));
        let mut beyond = 0;
        for k in 0..40 {
            let surface = random_surface(&mut random, 3, k % 2 == 0);
            let dense = places(&surface, region);
            let from = surface.squared_distance_over(region).expect("one knot interval");
            for _ in 0..10 {
                let mut coordinate = || random.between(-90.0, 90.0);
                let point = Vec3::new(coordinate(), coordinate(), coordinate());
                let distance = random.between(0.0, 60.0);
                if from.is_beyond(point, distance) {
                    beyond += 1;
                    assert_eq!(from.nearer_than(point, distance, None), None);
                    assert!(dense.iter().all(|(_, at)| point.dist(*at) >= distance));
                }
            }
        }
        assert!(beyond > 100, "the hull settles most pieces off the distance: {beyond}");
    }

    #[test]
    fn a_known_foot_proves_the_places_about_it_and_hides_none_elsewhere() {
        // A trough along v whose profile has two valleys: over the point between them the higher one is a local
        // minimum.
        let profile = [(-3.0, 4.0), (-2.0, -6.0), (0.0, 9.0), (2.0, -8.0), (3.0, 4.0)];
        let points = profile.map(|(x, z)| Vec3::new(x, 0.0, z)).to_vec();
        let curve = Curve::Nurbs(NurbsCurve::bezier(points).expect("regular").into());
        let trough = Surface::Extrusion(ExtrusionSurface::new(curve, Vec3::Y).into());
        let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let from = trough.squared_distance_over(region).expect("one piece");
        let below = Vec3::new(0.0, 0.5, -30.0);
        // The foot in each valley: the lowest dense place left and right of the middle.
        let dense = places(&trough, region);
        let foot = |is_left: bool| {
            dense
                .iter()
                .filter(|(at, _)| (at.x < 0.5) == is_left && (at.y - 0.5).abs() < 1e-9)
                .map(|(at, point)| (*at, below.dist(*point)))
                .fold((Vec2::ZERO, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a })
        };
        let (left, right) = (foot(true), foot(false));
        assert!(right.1 < left.1 - 0.1, "the right valley is the nearer one");
        let nearer = from
            .nearer_than(below, left.1 - 1e-3, Some(left.0))
            .expect("the other valley");
        assert!(nearer.x > 0.5, "{nearer:?}");
        assert_eq!(from.nearer_than(below, right.1 - 1e-3, Some(right.0)), None);
        // A foot outside the piece says nothing.
        let outside = Some(Vec2::new(4.0, 0.5));
        assert!(from.nearer_than(below, left.1 - 1e-3, outside).is_some());
        assert_eq!(from.nearer_than(below, right.1 - 1e-3, outside), None);
    }

    #[test]
    fn from_the_axis_of_a_rational_tube_no_place_is_nearer_than_its_radius() {
        // A quarter of a tube of radius 10 far from the origin: every place is equally far from the point of the axis
        // at its height, and the ones above and below are farther.
        let centre = Vec3::new(3000.0, -2000.0, 500.0);
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let points = [Vec3::X, Vec3::X + Vec3::Y, Vec3::Y]
            .map(|p| centre + p * 10.0)
            .to_vec();
        let knots = KnotVector::clamped_uniform(2, 1).expect("one interval");
        let arc = NurbsCurve::new(Arc::new(knots), points, vec![1.0, half, 1.0]).expect("regular");
        let tube = Surface::Extrusion(ExtrusionSurface::new(Curve::Nurbs(arc.into()), Vec3::Z).into());
        let region = Box2::new(Vec2::new(0.0, -5.0), Vec2::new(1.0, 5.0));
        let from = tube.squared_distance_over(region).expect("one piece");
        assert_eq!(from.nearer_than(centre, 10.0 - 1e-6, None), None);
        assert!(from.nearer_than(centre, 10.0 + 1e-6, None).is_some());
        assert_eq!(from.nearer_than(centre + Vec3::X * 0.5, 9.5 - 1e-6, None), None);
    }

    #[test]
    fn a_region_over_a_knot_is_no_piece_of_a_surface() {
        let surface = random_surface(&mut SplitMix64::new(5), 3, false);
        for region in [
            Box2::new(Vec2::new(0.3, 0.0), Vec2::new(0.7, 0.5)),
            Box2::new(Vec2::new(0.0, 0.3), Vec2::new(0.5, 0.7)),
        ] {
            assert!(surface.squared_distance_over(region).is_none());
        }
    }
}
