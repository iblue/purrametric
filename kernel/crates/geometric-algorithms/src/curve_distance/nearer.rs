//! Whether a span of a curve holds a place nearer to a point than a distance, decided for the whole span and not only
//! at the start values of a search: what makes the foot that the general projection found the nearest place of the
//! curve, or finds the basin of the distance that lies between two start values.
//!
//! Over a span of a NURBS curve the squared distance is a polynomial, whose hull proves it ([`SquaredDistance`]). Any
//! other curve is taken by the cubic pieces through its start values ([`CubicPiece`]): bounds of its derivatives would
//! prove it as well, but over a whole span they are so wide that the curve would have to be evaluated at many places
//! for every point, where the pieces need no evaluation at all.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, Segment, SquaredDistance};
use pm_numerics::{Range, Vec3, compare_exact, is_sliver, larger_exact, sign_of_bound};

use super::{SpanStarts, start_value};
use crate::DISTANCE_SAMPLES;

/// What decides whether a span of a curve holds a place nearer to a point than a distance.
///
/// # Cost
/// The polynomial an allocation of its own ([`SquaredDistance`]); the pieces [`DISTANCE_SAMPLES`] of them and one more.
#[derive(Clone, Debug)]
pub(super) enum Nearness {
    /// The squared distance from the span as a polynomial.
    Polynomial(SquaredDistance),
    /// The cubic pieces between its start values, in their order.
    Pieces(Box<[CubicPiece]>),
    /// Nothing is known beyond the start values: a sliver, or a NURBS curve that is no polynomial there.
    Unknown,
}

/// The cubic through two neighbouring start values of a curve with the derivatives of the curve there, instead of the
/// curve between them.
///
/// Invariant: `deviation` is an estimate of how far the cubic strays from the curve, not a bound. Established by
/// [`CubicPiece::between_starts`].
///
/// # Cost
/// The seven coefficients of the squared distance and about 100 bytes.
#[derive(Clone, Debug)]
pub(super) struct CubicPiece {
    squared: SquaredDistance,
    deviation: f64,
}

/// By what the change of the third difference of the Bézier points from one cubic piece to the next is divided for the
/// deviation of the pieces: a cubic with the values and the first derivatives of a curve at both ends of a width h
/// strays from it by h⁴ |C⁗| / 384 at the most, its third derivative is that of the curve in its middle, so that it
/// changes by h C⁗ to the next piece, and it is 6 / h³ times the third difference: 384 / 6.
const THIRD_DIFFERENCES_PER_DEVIATION: f64 = 64.0;

/// How many estimated deviations a place of a cubic piece has to lie nearer to count: 2, for where the fourth
/// derivative of the curve is up to twice what the neighbouring pieces show. A smaller one leads to a place that the
/// curve does not confirm, at the cost of an evaluation.
const DEVIATIONS_NEARER: f64 = 2.0;

impl CubicPiece {
    /// The pieces between the start values of the span [w0, w1], where the curve has the points `points` and the first
    /// derivatives `slopes`.
    ///
    /// # Cost
    /// A few hundred operations and an allocation per piece, no evaluation.
    fn between_starts(
        (w0, w1): (f64, f64),
        points: &[Vec3; DISTANCE_SAMPLES + 1],
        slopes: &[Vec3; DISTANCE_SAMPLES + 1],
    ) -> Box<[CubicPiece]> {
        let cubics: [Segment<Vec3>; DISTANCE_SAMPLES] = std::array::from_fn(|j| {
            let ends = [j, j + 1].map(|k| [points[k], slopes[k]]);
            Segment::hermite(start_value(w0, w1, j), start_value(w0, w1, j + 1), &ends[0], &ends[1])
        });
        // b₃ − 3 b₂ + 3 b₁ − b₀.
        let third: [Vec3; DISTANCE_SAMPLES] = std::array::from_fn(|j| {
            let terms = cubics[j].hull().zip([-1.0, 3.0, -3.0, 1.0]);
            terms.fold(Vec3::ZERO, |sum, (b, factor)| sum + b * factor)
        });
        let change = |j: usize| (third[j + 1] - third[j]).length();
        (0..DISTANCE_SAMPLES)
            .map(|j| CubicPiece {
                squared: SquaredDistance::of(&cubics[j]),
                deviation: larger_exact(
                    change(j.min(DISTANCE_SAMPLES - 2)),
                    change(j.saturating_sub(1)),
                    "the changes to the pieces on both sides, the larger of which estimates; a tie changes nothing",
                ) / THIRD_DIFFERENCES_PER_DEVIATION,
            })
            .collect()
    }
}

impl Nearness {
    /// What decides over the span [w0, w1] of `curve` with the start values `starts`.
    ///
    /// # Preconditions
    /// w0 < w1, a span of the curve or one cut by a range ([`CurveEval::spans`]).
    ///
    /// # Cost
    /// One extraction of a knot interval of a NURBS curve; otherwise the pieces, without an evaluation.
    pub(super) fn of(curve: &Curve, (w0, w1): (f64, f64), starts: &SpanStarts) -> Nearness {
        if is_sliver(w0, w1) {
            return Nearness::Unknown;
        }
        match (curve, &starts.slopes) {
            (Curve::Nurbs(nurbs), _) => nurbs
                .squared_distance_over(Range::new(w0, w1))
                .map_or(Nearness::Unknown, Nearness::Polynomial),
            (_, Some(slopes)) => Nearness::Pieces(CubicPiece::between_starts((w0, w1), &starts.points, slopes)),
            (_, None) => Nearness::Unknown,
        }
    }

    /// A place of the span [w0, w1] of `curve` nearer to `point` than `distance`. None where the polynomial proves that
    /// there is none, or where no cubic piece comes nearer by more than its deviation, and where nothing is known.
    ///
    /// # Parameters
    /// - `foot`: the parameter of a known foot of `point` at about `distance`, anywhere on the curve; the span is
    ///   divided there if it holds it.
    ///
    /// # Preconditions
    /// `distance` > 0; `curve` and the span are those of [`Nearness::of`].
    ///
    /// # Cost
    /// A few operations per coefficient of the polynomials; an evaluation of the curve per cubic piece that comes
    /// nearer.
    pub(super) fn nearer_than(
        &self,
        (curve, w0, w1): (&Curve, f64, f64),
        (point, distance): (Vec3, f64),
        foot: f64,
    ) -> Option<f64> {
        let within = |squared: &SquaredDistance, (a, b): (f64, f64), distance: f64| {
            let share = (foot - a) / (b - a);
            let is_after = |x: f64, y: f64| {
                compare_exact(
                    x,
                    y,
                    "a share of a span against its ends, which only choose where it is divided",
                ) == Ordering::Greater
            };
            let touch = (is_after(share, 0.0) && is_after(1.0, share)).then_some(share);
            squared
                .nearer_than(point, distance, touch)
                .map(|share| a + (b - a) * share)
        };
        match self {
            Nearness::Polynomial(squared) => within(squared, (w0, w1), distance),
            Nearness::Pieces(pieces) => pieces.iter().enumerate().find_map(|(j, piece)| {
                let from_piece = distance - DEVIATIONS_NEARER * piece.deviation;
                if sign_of_bound(from_piece) != Ordering::Greater {
                    return None;
                }
                let ends = (start_value(w0, w1, j), start_value(w0, w1, j + 1));
                within(&piece.squared, ends, from_piece).filter(|&t| {
                    compare_exact(
                        point.dist(curve.eval(t)),
                        distance,
                        "a distance against the one asked about, which carries the margin of the question",
                    ) == Ordering::Less
                })
            }),
            Nearness::Unknown => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::{Circle, Frame};

    use super::*;

    #[test]
    fn the_cubic_pieces_of_a_circle_tell_what_is_nearer_up_to_their_deviation() {
        let (radius, quarter) = (5.0, std::f64::consts::FRAC_PI_2);
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, radius));
        let nearness = Nearness::of(&circle, (0.0, quarter), &SpanStarts::of(&circle, 0.0, quarter));
        let Nearness::Pieces(pieces) = &nearness else {
            panic!("a circle is no polynomial");
        };
        // The fourth derivative of the circle has the length of the radius everywhere.
        let width = quarter / DISTANCE_SAMPLES as f64;
        let exact = width * width * width * width * radius / 384.0;
        for piece in pieces {
            assert!(
                (piece.deviation / exact - 1.0).abs() < 0.1,
                "{} for {exact}",
                piece.deviation
            );
        }
        let nearer = |point: Vec3, distance: f64, foot: f64| {
            nearness.nearer_than((&circle, 0.0, quarter), (point, distance), foot)
        };
        // Outside at 0.35, between two start values, 3 from the foot.
        let outside = circle.eval(0.35) * (8.0 / radius);
        for foot in [0.35, 0.0, 9.0] {
            assert_eq!(nearer(outside, 2.999, foot), None);
            let place = nearer(outside, 3.001, foot).expect("the foot is nearer");
            assert!(outside.dist(circle.eval(place)) < 3.001);
        }
        // From the centre every place is equally far.
        assert_eq!(nearer(Vec3::ZERO, radius - 1e-6, 0.3), None);
        assert!(nearer(Vec3::ZERO, radius + 0.1, 0.3).is_some());
    }

    #[test]
    fn a_sliver_of_a_curve_tells_nothing() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 5.0));
        let (w0, w1) = (1.0, 1.0 + f64::EPSILON);
        let nearness = Nearness::of(&circle, (w0, w1), &SpanStarts::of(&circle, w0, w1));
        assert_eq!(nearness.nearer_than((&circle, w0, w1), (Vec3::ZERO, 6.0), 0.0), None);
    }
}
