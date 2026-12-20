//! The proofs of the contact of the rows of curvature strips with their supports, kept by the data each proof reads: a
//! row of a later strip whose data are the same, to the bit, has the proof without proving it again.

use std::hash::Hasher;

use pm_cache::Memo;
use pm_numerics::{Box2, Range, StableHasher, larger_exact, smaller_exact, total_order_key};

use super::strip::CurvatureStrip;
use crate::eval::SurfaceEval;
use crate::{NormalSide, Surface};

/// The proofs of the contact of the rows of the strips of one blend with the supports of its solver, kept by the data
/// each reads ([`KeptContacts::proven`]). The strips of a blend share it: the trials of every fit, the core and every
/// continuation, so that a row proven in a fit is not proven again where a later strip has the same row.
///
/// Invariant: every kept question was proven: the contact of the row it describes holds. Established by
/// [`KeptContacts::proven`], which keeps a question only after its proof succeeded.
///
/// # Cost
/// Per kept proof its question: the control points of the pieces of a row of the net across the whole band, the knots
/// they are made of and those of the piece of the spring, a few kilobytes.
#[derive(Debug)]
pub struct KeptContacts(Memo<Question, ()>);

impl Default for KeptContacts {
    fn default() -> Self {
        Self(Memo::with_capacity(usize::MAX))
    }
}

/// Kept proofs are no part of the value of a strip: two strips are equal whatever they kept.
impl PartialEq for KeptContacts {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// The question of one proof: the support, the orientation of its normal and the bits of the data the proof reads
/// ([`Question::bits`]).
///
/// Invariant: none beyond its parts; two questions are equal if their supports are, their orientations are and their
/// bits are, exactly.
#[derive(Debug)]
struct Question {
    support: Surface,
    normal: NormalSide,
    bits: Vec<i64>,
}

impl Question {
    /// The bits of what the proof of the contact of the row of `strip` over the knot interval `span` with a support on
    /// the side `side` (0 at v = −1, 1 at v = +1) over its part `part` reads, apart from the support and the orientation
    /// of its normal: the side, the span and the part; the degrees, the knots of the net that its pieces over the span
    /// are made of, every knot across, and the control points and weights of those pieces across the whole band; the
    /// range of the domain across clipped to one span length beyond the springs, as far as a proof widens a line of the
    /// band into a region; and the knots, control points and weights of the piece of the spring over the span.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `span` is a knot interval of the net and of the spring; `part` lies in it.
    ///
    /// # Cost
    /// One entry per number read: for a row of p + 1 control rows of m points across, about 4m(p + 1) entries.
    fn bits(strip: &CurvatureStrip, side: usize, span: Range, part: Range) -> Vec<i64> {
        let net = &strip.net;
        let (along, across) = (net.u_knots(), net.v_knots());
        let spring = &strip.springs[side];
        let knots = spring.knots();
        let su = along.span(along.reduce(span.middle()));
        let j = knots.span(knots.reduce(span.middle()));
        let q = knots.degree() as isize;
        // The springs lie at v = −1 and +1: a proof reads the domain across up to one span length beyond them.
        let reach = span.hi() - span.lo();
        let domain = net.domain(Box2::unbounded()).range;
        let lo = larger_exact(
            domain.min.y,
            -1.0 - reach,
            "a bound of the domain against the reach of a proof",
        );
        let hi = smaller_exact(
            domain.max.y,
            1.0 + reach,
            "a bound of the domain against the reach of a proof",
        );
        let mut bits = vec![
            side as i64,
            along.degree() as i64,
            across.degree() as i64,
            across.count() as i64,
            q as i64,
        ];
        let mut push = |x: f64| bits.push(total_order_key(x));
        for x in [span.lo(), span.hi(), part.lo(), part.hi(), lo, hi] {
            push(x);
        }
        for &x in along.around(su).iter().chain(across.knots()) {
            push(x);
        }
        for (point, weight) in net.row_controls(su) {
            for x in [point.x, point.y, point.z, weight] {
                push(x);
            }
        }
        for &x in knots.around(j) {
            push(x);
        }
        for i in j as isize - q..=j as isize {
            let point = spring.point(i);
            for x in [point.x, point.y, spring.weight(i)] {
                push(x);
            }
        }
        bits
    }

    /// The hash that sorts the questions into buckets: of their bits. Equal questions have equal hashes.
    fn hash(bits: &[i64]) -> u64 {
        let mut hasher = StableHasher::new();
        for &x in bits {
            hasher.write_i64(x);
        }
        hasher.finish()
    }
}

impl KeptContacts {
    /// The proof `prove` of the contact of the row of `strip` over the knot interval `span` with the support `support`
    /// on the side `side` (0 at v = −1, 1 at v = +1), over the part `part` of the span, the normal of the support
    /// oriented by `normal`: where a proof with the same data was kept, to the bit ([`Question::bits`]), it holds
    /// without `prove`; otherwise `prove`, kept where it succeeds.
    ///
    /// # Preconditions
    /// `side` is 0 or 1; `span` is a knot interval of the net and of the spring of the side; `part` lies in it. `prove`
    /// proves exactly this contact: of the line of the net at the spring of the side with the support along that
    /// spring over `part`, against the budget of `span`, and reads nothing else.
    ///
    /// # Errors
    /// The failure of `prove`, which is not kept.
    ///
    /// # Cost
    /// The bits of the question and a lookup; where nothing is kept, `prove` and a copy of the question.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureStrip, NormalSide, Surface};
    /// # use pm_numerics::Range;
    /// # fn check(strip: &CurvatureStrip, support: &Surface, span: Range) {
    /// let mut proofs = 0;
    /// for _ in 0..2 {
    ///     let proven = strip.contacts.proven(strip, support, 0, NormalSide::Positive, span, span, || {
    ///         proofs += 1;
    ///         Ok::<(), ()>(())
    ///     });
    ///     assert_eq!(proven, Ok(()));
    /// }
    /// assert_eq!(proofs, 1);
    /// # }
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the strip, its row and part, the oriented support of the side, and the proof"
    )]
    pub fn proven<E>(
        &self,
        strip: &CurvatureStrip,
        support: &Surface,
        side: usize,
        normal: NormalSide,
        span: Range,
        part: Range,
        prove: impl FnOnce() -> Result<(), E>,
    ) -> Result<(), E> {
        assert!(side < 2, "a strip has the springs 0 and 1, asked for {side}");
        let bits = Question::bits(strip, side, span, part);
        let hash = Question::hash(&bits);
        let is = |q: &Question| q.normal == normal && q.bits == bits && q.support == *support;
        if self.0.get(hash, is).is_some() {
            return Ok(());
        }
        prove()?;
        self.0.get_or_build(
            hash,
            is,
            || Question {
                support: support.clone(),
                normal,
                bits: bits.clone(),
            },
            || (),
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use super::*;
    use crate::{CurvatureStation, Frame, KeptProjections, NurbsSurface, Plane, SectionSolution};

    /// The width of the spans of the test strip, small against the reach of its continuations across.
    const SPAN: f64 = 0.01;

    /// A ball of radius 1 that moves along z between the planes x = 1 and y = 1: its strip over u = 0 to 3·SPAN in three
    /// spans, and the two planes.
    fn translating() -> (CurvatureStrip, [Surface; 2]) {
        let walls = [Vec3::X, Vec3::Y].map(|n| Plane::new(Frame::new(n, n, Vec3::Z).unwrap()));
        let jets = walls.map(|p| p.derivatives(0.0, 0.0, 3));
        let balls = [0.0, 1.0, 2.0, 3.0].map(|k| {
            let u = k * SPAN;
            let centre = Vec3::Z * u;
            SectionSolution {
                u,
                x: [u, 0.0, u, 0.0],
                rate: [1.0, 0.0, 1.0, 0.0],
                ball: centre,
                ball_rate: Vec3::Z,
                radius: 1.0,
                radius_rate: 0.0,
                radius_accel: 0.0,
                contacts: [centre + Vec3::X, centre + Vec3::Y],
                contact_rates: [Vec3::Z; 2],
            }
        });
        let sections = balls.map(|s| CurvatureStation::from_derivatives(jets.each_ref(), &s, 0.5).unwrap());
        let strip = CurvatureStrip::interpolate(&balls, &sections, &[], false, [None; 2], &KeptProjections::default())
            .unwrap()
            .pop()
            .unwrap();
        (strip, walls.map(Surface::Plane))
    }

    /// The knot interval `k` of the strip.
    fn span(k: f64) -> Range {
        Range::new(k * SPAN, (k + 1.0) * SPAN)
    }

    /// The number of proofs that `proven` runs for the strip `strip` on the side 0 against `support`, in the order of
    /// the questions `asked`: per question its orientation, span and part.
    fn proofs(strip: &CurvatureStrip, support: &Surface, asked: &[(NormalSide, Range, Range)]) -> usize {
        let mut count = 0;
        for &(normal, span, part) in asked {
            let proven = strip.contacts.proven(strip, support, 0, normal, span, part, || {
                count += 1;
                Ok::<(), ()>(())
            });
            assert_eq!(proven, Ok(()));
        }
        count
    }

    #[test]
    fn a_proven_row_holds_without_its_proof_and_a_question_that_differs_in_any_part_is_proven() {
        let (strip, [wall, other]) = translating();
        let (row, half) = (span(1.0), Range::new(span(1.0).lo(), span(1.0).middle()));
        let positive = NormalSide::Positive;
        assert_eq!(proofs(&strip, &wall, &[(positive, row, row), (positive, row, row)]), 1);
        // Another span, part or orientation, and another support.
        let asked = [
            (positive, span(2.0), span(2.0)),
            (positive, row, half),
            (NormalSide::Negative, row, row),
        ];
        assert_eq!(proofs(&strip, &wall, &asked), 3);
        assert_eq!(proofs(&strip, &other, &[(positive, row, row)]), 1);
        // The other side.
        let mut count = 0;
        let proven = strip.contacts.proven(&strip, &wall, 1, positive, row, row, || {
            count += 1;
            Ok::<(), ()>(())
        });
        assert_eq!((proven, count), (Ok(()), 1));
    }

    #[test]
    fn a_failed_proof_is_not_kept() {
        let (strip, [wall, _]) = translating();
        let row = span(0.0);
        for _ in 0..2 {
            let mut count = 0;
            let proven = strip
                .contacts
                .proven(&strip, &wall, 0, NormalSide::Positive, row, row, || {
                    count += 1;
                    Err("no contact")
                });
            assert_eq!((proven, count), (Err("no contact"), 1));
        }
    }

    #[test]
    fn a_later_strip_with_the_same_row_has_its_proof_and_one_whose_row_or_domain_near_it_changed_has_not() {
        let (strip, [wall, _]) = translating();
        let (first, last) = (span(0.0), span(2.0));
        let positive = NormalSide::Positive;
        assert_eq!(
            proofs(&strip, &wall, &[(positive, first, first), (positive, last, last)]),
            2
        );
        // A control point of the last control row is moved: the row over the last span changes, that over the first,
        // made of the first p + 1 control rows only, does not.
        let net = &strip.net;
        let mut points = net.points().to_vec();
        let at = points.len() - 1;
        points[at] = points[at] + Vec3::Z * SPAN;
        let moved = NurbsSurface::new(net.u_knots().clone(), net.v_knots().clone(), points, Vec::new()).unwrap();
        let later = CurvatureStrip {
            net: Arc::new(moved),
            ..strip.clone()
        };
        assert_eq!(proofs(&later, &wall, &[(positive, first, first)]), 0);
        assert_eq!(proofs(&later, &wall, &[(positive, last, last)]), 1);
        // The domain across limited beyond the reach of a proof, one span length off the springs, and within it.
        let range = net.knot_range();
        assert!(
            range.min.y < -1.0 - 2.0 * SPAN && range.max.y > 1.0 + 2.0 * SPAN,
            "room beyond the reach"
        );
        let limited = |off: f64| CurvatureStrip {
            net: Arc::new((**net).clone().limited_to_data(Box2::new(
                Vec2::new(range.min.x, -1.0 - off),
                Vec2::new(range.max.x, 1.0 + off),
            ))),
            ..strip.clone()
        };
        assert_eq!(proofs(&limited(2.0 * SPAN), &wall, &[(positive, first, first)]), 0);
        assert_eq!(proofs(&limited(SPAN / 2.0), &wall, &[(positive, first, first)]), 1);
    }
}
