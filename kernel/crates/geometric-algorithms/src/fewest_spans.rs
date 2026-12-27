//! How many equal spans a net needs along one of its directions ([`fewest_spans`]): the fewest with which the lines
//! that run along it are met, and with which the control points of each line follow it instead of running to and fro.
//!
//! A tensor product net that nothing holds is the fit of its lines along the one direction followed by the fit along
//! the other, so each direction has its own count, found from the lines along it alone. A net whose sides are held is
//! not the product of two fits; there the count is where a search over whole nets starts.
//!
//! The distance alone does not decide the count: a line that one span meets to a thousandth of the tolerance can have
//! control points that turn far more than the line does.
//!
//! A line is fitted at the places at which a net of the same spans is ([`freeform_places`]). A fit at more places lies
//! farther off at its ends, so a count found from other places is not that of the net.

use std::cmp::Ordering;

use pm_geometry::{ControlLaying, KnotVector, SplineProjection};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, larger_exact, polyline_turning,
};

use crate::freeform::freeform_places;

/// How equal spans of a degree meet lines ([`line_fit`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineFit {
    /// The largest distance of a point of a line from the point of its fit at the same place, in mm.
    pub deviation: f64,
    /// How much more the control points of a line turn than the line, in rad, the worst line; at least 0.
    pub excess: f64,
}

/// How the least squares fits of `lines` with `spans` equal spans of `degree` over [0, 1] meet them.
///
/// The distance is that of points at the same place, so it bounds the distance of the two curves at the places from
/// above.
///
/// # Parameters
/// - `lines`: per line its points at the places [`freeform_places`] of `degree` and `spans`.
///
/// # Preconditions
/// `degree` ≥ 1 and `spans` ≥ 1; the kernel has knots of them ([`KnotVector::clamped_uniform`]); a point of every line
/// per place.
///
/// # Cost
/// One factorization O(m · (p + 1)²) for m places and the degree p, and per line O(m · (p + 1)).
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::{freeform_places, line_fit};
/// use pm_numerics::Vec3;
///
/// let straight = freeform_places(5, 2).iter().map(|&t| Vec3::X * (9.0 * t)).collect();
/// let fit = line_fit(&[straight], 5, 2);
/// assert!(fit.deviation < 1e-12 && fit.excess < 1e-9);
/// ```
pub fn line_fit(lines: &[Vec<Vec3>], degree: usize, spans: usize) -> LineFit {
    let places = freeform_places(degree, spans);
    let knots = KnotVector::clamped_uniform(degree, spans).expect("a degree with this many spans");
    let layings = vec![ControlLaying::Free; knots.count()];
    let fit = SplineProjection::new(degree, knots.knots().to_vec(), false, &layings, &places)
        .expect("4 (degree + 1) places in every span determine its fit");
    let bases: Vec<_> = places.iter().map(|&t| knots.basis(t, 0)).collect();
    let largest = |a, b| {
        larger_exact(
            a,
            b,
            "measures of the lines of one direction, the largest of which counts",
        )
    };
    let mut found = LineFit {
        deviation: 0.0,
        excess: 0.0,
    };
    for line in lines {
        assert_eq!(line.len(), places.len(), "a point of every line per place");
        let (data, _) = fit.solve(line);
        for (&point, basis) in line.iter().zip(&bases) {
            let first = basis.first() as usize;
            let at = (0..=degree).fold(Vec3::ZERO, |sum, o| sum + data.points()[first + o] * basis.at(0, o));
            found.deviation = largest(found.deviation, at.dist(point));
        }
        let turned = polyline_turning(data.points(), LINEAR_RESOLUTION) - polyline_turning(line, LINEAR_RESOLUTION);
        found.excess = largest(found.excess, turned);
    }
    found
}

/// What a count of spans has to reach.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpanWish {
    /// The degree along the direction, at least 1.
    pub degree: usize,
    /// The fewest spans that count, at least 1: more where the net needs control points for another reason.
    pub least: usize,
    /// The most spans tried.
    pub most: usize,
    /// How far a line may lie from its fit, in mm.
    pub tolerance: f64,
    /// How much more the control points of a line may turn than the line, in rad ([`pm_geometry::NetOrder::excess`]);
    /// none where only the distance counts.
    pub excess: Option<f64>,
}

/// A count of spans and what it reaches ([`fewest_spans`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineSpans {
    /// The number of equal spans.
    pub spans: usize,
    /// How they meet the lines.
    pub fit: LineFit,
    /// Whether the distance is within the tolerance.
    pub is_met: bool,
    /// Whether the control points turn within the bound; true where none was asked.
    pub is_ordered: bool,
}

/// The fewest equal spans with which every one of some lines is met by its least squares fit as `wish` says.
///
/// | From `least` to `most` spans | What is returned |
/// |---|---|
/// | a count meets the tolerance and its control points turn within the bound | the fewest such |
/// | counts meet the tolerance, none with control points within the bound | the fewest that meets it, `is_ordered` false |
/// | no count meets the tolerance | the one with the smallest distance, of equal ones the fewest, `is_met` false |
///
/// Neither the distance nor the turning need fall with the count (whether a span ends at a bend of a line matters as
/// much), so every count is tried from the fewest up.
///
/// # Parameters
/// - `lines`: the points of every line at given places in [0, 1], asked per count at those of [`freeform_places`]; the
///   same lines in every call, at least one.
/// - `wish`: the degree, the range of the count and what it has to reach.
///
/// # Returns
/// The count, and what it reaches at its places. A distance within the linear resolution of the tolerance meets it.
///
/// # Errors
/// The first error of `lines`.
///
/// # Preconditions
/// 1 ≤ `least` ≤ `most`; `tolerance` > 0; the kernel has knots of `degree` with `most` equal spans.
///
/// # Cost
/// Per count tried the points of the lines at its places and one [`line_fit`].
///
/// # Examples
/// ```
/// use std::convert::Infallible;
///
/// use pm_geometric_algorithms::{SpanWish, fewest_spans};
/// use pm_numerics::{Vec3, sin_cos};
///
/// // Half a turn of radius 10: one cubic span misses it by 0.2 mm, a few meet it within 0.01 mm.
/// let half_turn = |places: &[f64]| {
///     let point = |t: &f64| {
///         let (s, c) = sin_cos(t * std::f64::consts::PI);
///         Vec3::new(c, s, 0.0) * 10.0
///     };
///     Ok::<_, Infallible>(vec![places.iter().map(point).collect()])
/// };
/// let wish = SpanWish { degree: 3, least: 1, most: 20, tolerance: 0.01, excess: None };
/// let Ok(found) = fewest_spans(half_turn, &wish);
/// assert!(found.is_met && found.spans > 1 && found.spans < 6, "{found:?}");
/// // A tolerance that 20 spans do not reach: the count that comes nearest, and how near.
/// let Ok(missed) = fewest_spans(half_turn, &SpanWish { most: 2, ..wish });
/// assert!(!missed.is_met && missed.fit.deviation > 0.01);
/// ```
pub fn fewest_spans<E>(
    mut lines: impl FnMut(&[f64]) -> Result<Vec<Vec<Vec3>>, E>,
    wish: &SpanWish,
) -> Result<LineSpans, E> {
    assert!(
        wish.least >= 1 && wish.least <= wish.most,
        "a range of counts from 1 on, got {} to {}",
        wish.least,
        wish.most
    );
    let mut met: Option<LineSpans> = None;
    let mut nearest: Option<LineSpans> = None;
    for spans in wish.least..=wish.most {
        let fit = line_fit(&lines(&freeform_places(wish.degree, spans))?, wish.degree, spans);
        let found = LineSpans {
            spans,
            fit,
            is_met: compare_with_tolerance(fit.deviation, wish.tolerance, LINEAR_RESOLUTION) != Comparison::Greater,
            is_ordered: wish.excess.is_none_or(|bound| {
                compare_exact(
                    fit.excess,
                    bound,
                    "how much a row turns against the bound of an ordered one; a tie counts as ordered",
                ) != Ordering::Greater
            }),
        };
        if found.is_met && found.is_ordered {
            return Ok(found);
        }
        if found.is_met && met.is_none() {
            met = Some(found);
        }
        let nearer = nearest.is_none_or(|best| {
            compare_exact(
                fit.deviation,
                best.fit.deviation,
                "distances of fits of the same lines, the smallest kept; a tie keeps the fewer spans",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some(found);
        }
    }
    Ok(met.or(nearest).expect("the range holds a count"))
}

#[cfg(test)]
mod tests {
    use std::convert::Infallible;
    use std::f64::consts::{PI, TAU};

    use pm_geometry::{ORDERED_EXCESS, SplineData};
    use pm_numerics::{sin, sin_cos};

    use super::*;

    /// The count found for the lines through `points`, each a point per place in [0, 1].
    fn found(points: &[&dyn Fn(f64) -> Vec3], wish: &SpanWish) -> LineSpans {
        let lines = |places: &[f64]| {
            Ok::<_, Infallible>(
                points
                    .iter()
                    .map(|line| places.iter().map(|&t| line(t)).collect())
                    .collect(),
            )
        };
        let Ok(found) = fewest_spans(lines, wish);
        found
    }

    fn wish(tolerance: f64, excess: Option<f64>) -> SpanWish {
        SpanWish {
            degree: 5,
            least: 1,
            most: 25,
            tolerance,
            excess,
        }
    }

    /// Two waves, which one span of degree 5 does not follow.
    fn waves(t: f64) -> Vec3 {
        Vec3::new(20.0 * t, sin(2.0 * TAU * t), 0.0)
    }

    /// The curve of one span whose six control points rise to a kink and run on straight: it is met by one span, its
    /// control points turn far more than it does.
    fn kinked() -> SplineData {
        let row = [
            (0.0, 0.0),
            (1.6, 0.45),
            (3.15, 0.88),
            (4.91, 0.0),
            (6.57, 0.01),
            (8.21, 0.0),
        ];
        let knots = [[0.0; 6], [1.0; 6]].concat();
        let points = row.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        SplineData::new(5, knots, false, points, Vec::new())
    }

    #[test]
    fn the_count_found_meets_the_tolerance_and_no_smaller_one_does() {
        let fewest = found(&[&waves], &wish(0.01, None));
        assert!(fewest.is_met && fewest.is_ordered && fewest.spans > 2, "{fewest:?}");
        for spans in 1..fewest.spans {
            let only = SpanWish {
                least: spans,
                most: spans,
                ..wish(0.01, None)
            };
            let missed = found(&[&waves], &only);
            assert!(!missed.is_met && missed.fit.deviation > 0.01, "{missed:?}");
        }
    }

    #[test]
    fn a_line_that_one_span_meets_takes_more_where_its_control_points_turn_too_much() {
        let data = kinked();
        let line = |t: f64| data.eval(t);
        let near = found(&[&line], &wish(0.01, None));
        assert_eq!(near.spans, 1);
        assert!(
            near.fit.deviation < 1e-9 && near.fit.excess > 2.0 * ORDERED_EXCESS,
            "{near:?}"
        );
        let ordered = found(&[&line], &wish(0.01, Some(ORDERED_EXCESS)));
        assert!(ordered.is_met && ordered.is_ordered, "{ordered:?}");
        assert!(ordered.spans > 1 && ordered.spans < 6, "{ordered:?}");
        assert!(ordered.fit.excess <= ORDERED_EXCESS);
    }

    #[test]
    fn where_no_count_is_ordered_the_fewest_that_meets_the_tolerance_is_taken() {
        let data = kinked();
        let one = SpanWish {
            most: 1,
            ..wish(0.01, Some(ORDERED_EXCESS))
        };
        let fewest = found(&[&|t| data.eval(t)], &one);
        assert!(fewest.is_met && !fewest.is_ordered && fewest.spans == 1, "{fewest:?}");
    }

    #[test]
    fn where_no_count_meets_the_tolerance_the_nearest_is_returned_and_says_so() {
        let few = SpanWish {
            most: 3,
            ..wish(1e-3, None)
        };
        let nearest = found(&[&waves], &few);
        assert!(!nearest.is_met && nearest.fit.deviation > 1e-3, "{nearest:?}");
        for spans in 1..=3 {
            let only = SpanWish {
                least: spans,
                most: spans,
                ..few
            };
            assert!(found(&[&waves], &only).fit.deviation >= nearest.fit.deviation);
        }
    }

    #[test]
    fn a_straight_line_takes_the_least_count_asked_for() {
        for least in [1, 4] {
            let asked = SpanWish {
                least,
                ..wish(0.01, Some(ORDERED_EXCESS))
            };
            let straight = found(&[&|t| Vec3::X * (9.0 * t)], &asked);
            assert_eq!(straight.spans, least);
            assert!(
                straight.is_met && straight.is_ordered && straight.fit.deviation < 1e-9,
                "{straight:?}"
            );
        }
    }

    #[test]
    fn the_worst_of_several_lines_decides() {
        let arc = |t: f64| {
            let (s, c) = sin_cos(PI * t);
            Vec3::new(10.0 * c, 10.0 * s, 5.0)
        };
        let flat = |t: f64| Vec3::new(10.0 - 20.0 * t, 0.0, 0.0);
        let alone = found(&[&arc], &wish(0.001, None));
        let both = found(&[&flat, &arc], &wish(0.001, None));
        assert!(alone.spans > 1);
        assert_eq!((both.spans, both.fit.deviation), (alone.spans, alone.fit.deviation));
    }

    #[test]
    fn an_error_of_the_lines_ends_the_search() {
        let lost = fewest_spans(|places| Err::<Vec<Vec<Vec3>>, _>(places.len()), &wish(0.01, None));
        assert_eq!(lost, Err(freeform_places(5, 1).len()));
    }

    #[test]
    #[should_panic(expected = "a point of every line per place")]
    fn a_line_of_other_places_is_refused() {
        let _ = line_fit(&[vec![Vec3::ZERO; 3]], 5, 1);
    }
}
