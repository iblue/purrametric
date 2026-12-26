//! A NURBS curve made longer beyond one of its ends ([`Nurbs::prolonged`]), e.g. the spline of a sketch that the user
//! extends up to another curve.
//!
//! The longer curve is the curve itself over its old range, with the same parameter, and joins its prolongation C2. From
//! the end with the point B, the derivative D (outwards) and the second derivative E it runs over a **transition**, a
//! cubic over the length ℓ of the parameter in which E fades linearly to zero, C(s) = B + s · D + (s²/2 − s³/(6ℓ)) · E,
//! and then **straight on**, along D + ℓ/2 · E at the speed of that vector:
//!
//! - ℓ is the width of the last knot interval, over which the shape at the end was fixed, but at most |D| / |E|. So the
//!   derivative changes by at most half its length: the prolongation turns by at most 30°, runs at half the speed at the
//!   end at least, and is regular however the end is bent or parametrized. The continuation every open curve has beyond
//!   its knots (see [`crate::nurbs`]) takes the width alone and may fold back where the curve slows down towards its end,
//!   as it does with a short handle; it says where a curve is defined, not how a user wants it to go on.
//! - Where E does not turn the curve, the prolongation is straight from the end on, without a transition: at a natural end
//!   of a cubic spline.

use std::sync::Arc;

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, InnerProductSpace, classify, smaller_exact, sqrt};

use crate::bernstein::Segment;
use crate::knots::{KnotVector, NurbsError};
use crate::nurbs::{Extension, Nurbs, TRANSITION_DEGREE, joined_points};

/// The most by which the derivative of a prolongation differs from the one at the end of the curve, as a share of the
/// length of that one: half. The transition lowers the second derivative linearly from E to 0, so over the length ℓ it
/// changes the derivative by ℓ/2 · E, and |D| / |E| is the longest one with that share. A larger share would let the
/// prolongation turn far away from where the curve points at its end (at 1 it could stand still), a smaller one bend it
/// straight in a stretch so short that it looks like a kink.
const LARGEST_CHANGE: f64 = 0.5;

impl<P: InnerProductSpace> Nurbs<P> {
    /// The curve made longer beyond an end, by a transition over which its curvature fades out and a straight stretch of
    /// the length `length` after it (see the module): the same curve with the same parameter over the old range, C2 where
    /// it goes on. Its degree is at least [`TRANSITION_DEGREE`], with a knot of the multiplicity degree − 2 at the old
    /// end and one at the end of the transition; a line, a curve of degree 1, stays one. A piece of it
    /// ([`Nurbs::piece`]) is the curve prolonged up to a place.
    ///
    /// # Parameters
    /// - `at_end`: whether beyond the end of the curve, else before its start.
    /// - `length`: the length of the straight stretch.
    ///
    /// # Returns
    /// The longer curve: its range is the old one with the prolongation, further out at that end.
    ///
    /// # Preconditions
    /// The curve is open and not rational; `length` is finite and above the linear resolution.
    ///
    /// # Errors
    /// [`NurbsError::KnotsTooClose`] where the transition is shorter than the parameter resolution;
    /// [`NurbsError::Singular`] where the longer curve cannot be proven regular (as [`Nurbs::new`] checks it).
    ///
    /// # Cost
    /// One extraction to Bernstein form per knot interval and a blossom, O(p²), per control point for the degree p;
    /// allocations of the pieces and of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CubicEnds, CurveEval, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A spline with natural ends goes straight on, at the speed it has at its end: one control point more.
    /// let points = [Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 2.0, 0.0)];
    /// let spline = NurbsCurve::interpolating(&[0.0, 0.5, 1.0], &points, CubicEnds::Open([None, None])).expect("regular");
    /// let longer = spline.prolonged(true, 10.0).expect("regular");
    /// assert_eq!(longer.points().len(), spline.points().len() + 1);
    /// assert!(longer.eval(0.3).dist(spline.eval(0.3)) < 1e-12);
    /// let (_, far) = longer.knots().range();
    /// assert!((longer.eval(far).dist(points[2]) - 10.0).abs() < 1e-9);
    /// ```
    pub fn prolonged(&self, at_end: bool, length: f64) -> Result<Nurbs<P>, NurbsError> {
        assert!(
            !self.is_rational(),
            "a prolongation joins the curve C2 in space, not in its homogeneous form"
        );
        let [before, after] = self.extensions();
        let end = if at_end { after } else { before }.expect("an open curve has two ends to go on from");
        let (lo, hi) = self.knots().range();
        // Outwards from the end: the parameter at s beyond it, and the polynomial of the points `controls` from s = a to b.
        let at = |s: f64| if at_end { hi + s } else { lo - s };
        let piece = |a: f64, b: f64, controls: &mut [P]| {
            if at_end {
                Segment::polynomial(at(a), at(b), controls)
            } else {
                controls.reverse();
                Segment::polynomial(at(b), at(a), controls)
            }
        };
        let speed = sqrt(end.outward.dot(end.outward));
        let bend = sqrt(end.bend.dot(end.bend));
        // The angle by which it would turn over the width of the last interval, or the share of the speed it would lose.
        let turns = classify(LARGEST_CHANGE * end.length * bend / speed, ANGULAR_RESOLUTION) == Comparison::Greater;
        let mut beyond = Vec::with_capacity(2);
        if turns {
            let transition = Extension {
                length: smaller_exact(
                    end.length,
                    2.0 * LARGEST_CHANGE * speed / bend,
                    "two bounds of the length of the transition: at a tie both are the same",
                ),
                ..end
            };
            let straight = transition.at(transition.length);
            let s = transition.length;
            beyond.push(piece(0.0, s, &mut transition.transition()));
            let by = length / sqrt(straight[1].dot(straight[1]));
            beyond.push(piece(s, s + by, &mut [straight[0], straight[0] + straight[1] * by]));
        } else {
            let by = length / speed;
            beyond.push(piece(0.0, by, &mut [end.base, end.base + end.outward * by]));
        }
        self.joined_to(at_end, beyond)
    }

    /// The curve with the pieces `beyond` after its end (`at_end`) or before its start, in their order outwards, joined
    /// C2: the assembly of [`Nurbs::prolonged`].
    ///
    /// # Preconditions
    /// The curve is open and not rational; the pieces are not, of a degree up to [`TRANSITION_DEGREE`], follow each other
    /// from that end outwards and join it and each other C2. After a line there is one, straight.
    ///
    /// # Errors
    /// Those of [`Nurbs::prolonged`].
    fn joined_to(&self, at_end: bool, mut beyond: Vec<Segment<P>>) -> Result<Nurbs<P>, NurbsError> {
        let own = self.knots();
        if own.degree() == 1 {
            // One span, as the knots of a curve leave it C2, and what follows it is the same straight line.
            let (lo, hi) = own.range();
            let far = beyond[0].range();
            let (knots, points) = if at_end {
                ([lo, lo, far.1, far.1], vec![self.points()[0], beyond[0].points[1]])
            } else {
                ([far.0, far.0, hi, hi], vec![beyond[0].points[0], self.points()[1]])
            };
            return Nurbs::new(Arc::new(KnotVector::new(1, knots.to_vec(), false)?), points, Vec::new());
        }
        let mut raised = (**own).clone();
        while raised.degree() < TRANSITION_DEGREE {
            raised = raised.elevated()?;
        }
        let degree = raised.degree();
        let join = degree - 2;
        // The knots of the curve without those at the end it goes on from, then a join per piece and the new end.
        let all = raised.knots();
        let mut knots: Vec<f64>;
        let mut pieces: Vec<Segment<P>> = own.intervals().map(|(span, _, _)| self.extracted(span)).collect();
        if at_end {
            knots = all[..all.len() - degree - 1].to_vec();
            for piece in &beyond {
                knots.extend(std::iter::repeat_n(piece.range().0, join));
            }
            knots.extend(std::iter::repeat_n(beyond[beyond.len() - 1].range().1, degree + 1));
            pieces.append(&mut beyond);
        } else {
            beyond.reverse();
            knots = vec![beyond[0].range().0; degree + 1];
            for piece in &beyond {
                knots.extend(std::iter::repeat_n(piece.range().1, join));
            }
            knots.extend_from_slice(&all[degree + 1..]);
            beyond.append(&mut pieces);
            pieces = beyond;
        }
        for piece in &mut pieces {
            while piece.degree() < degree {
                *piece = piece.elevated();
            }
        }
        let points = joined_points(&pieces, degree, &knots);
        Nurbs::new(Arc::new(KnotVector::new(degree, knots, false)?), points, Vec::new())
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_6;
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use crate::eval::{CurveEval, PCurveEval};
    use crate::interpolation::CubicEnds;
    use crate::knots::KnotVector;
    use crate::nurbs::{NurbsCurve, NurbsCurve2};

    /// How long the straight stretch of the tests is.
    const FAR: f64 = 500.0;

    fn through(ends: [Option<Vec3>; 2]) -> NurbsCurve {
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
            Vec3::new(6.0, 5.0, 1.0),
            Vec3::new(2.0, 7.0, 0.0),
        ];
        NurbsCurve::interpolating(&[0.0, 0.3, 0.8, 1.0], &points, CubicEnds::Open(ends)).expect("regular")
    }

    fn controlled(degree: usize, knots: &[f64], points: &[(f64, f64)]) -> NurbsCurve {
        let knots = KnotVector::new(degree, knots.to_vec(), false).expect("valid");
        let points = points.iter().map(|&(x, y)| Vec3::new(x, y, 0.4 * x)).collect();
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular")
    }

    /// The curves of the tests: with natural ends, with bent ones, with an end that slows down sharply, and by control
    /// points of the degrees 2, 4 with a double knot, and 5.
    fn curves() -> Vec<NurbsCurve> {
        vec![
            through([None, None]),
            through([Some(Vec3::new(20.0, -9.0, 4.0)), Some(Vec3::new(-14.0, -30.0, 3.0))]),
            through([Some(Vec3::new(0.5, 0.4, 0.0)), Some(Vec3::new(0.2, 1.0, 0.0))]),
            controlled(
                2,
                &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                &[(0.0, 0.0), (5.0, 1.0), (6.0, 0.5)],
            ),
            controlled(
                4,
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.4, 1.0, 1.0, 1.0, 1.0, 1.0],
                &[
                    (0.0, 0.0),
                    (1.0, 2.0),
                    (2.0, 2.5),
                    (3.5, 2.0),
                    (4.0, 0.5),
                    (5.0, -1.0),
                    (7.0, 0.0),
                ],
            ),
            controlled(
                5,
                &[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
                &[(0.0, 0.0), (1.0, 2.0), (2.0, 2.5), (3.5, 2.0), (4.0, 0.5), (5.0, -1.0)],
            ),
        ]
    }

    #[test]
    fn a_prolonged_curve_is_the_old_one_and_goes_on_c2() {
        for (i, curve) in curves().iter().enumerate() {
            for at_end in [false, true] {
                let longer = curve.prolonged(at_end, FAR).expect("regular");
                let ((lo, hi), (from, to)) = (curve.knots().range(), longer.knots().range());
                for k in 0..=50 {
                    let t = lo + (hi - lo) * f64::from(k) / 50.0;
                    assert!(longer.eval(t).dist(curve.eval(t)) < 1e-11, "curve {i} at {t}");
                }
                let (end, far) = if at_end { (hi, to) } else { (lo, from) };
                assert_eq!(if at_end { from } else { to }, if at_end { lo } else { hi });
                // Its second derivative is continuous at every knot: it is at the old end, from both sides.
                let step = 1e-7 * (hi - lo);
                let [inside, outside] = [-step, step].map(|by| longer.derivatives(end + by, 2));
                for order in 0..=2 {
                    let (a, b) = (inside.at(order), outside.at(order));
                    assert!(a.dist(b) < 1e-4 * (1.0 + a.length()), "curve {i}, order {order}");
                }
                // As far as asked, straight there, at most 30 degrees off where the curve pointed.
                let away = longer.eval(far).dist(curve.eval(end));
                assert!(away > 0.99 * FAR, "curve {i} goes {away} on");
                let turned = longer.derivative(far).angle(curve.derivative(end));
                assert!(turned <= FRAC_PI_6 + 1e-9, "curve {i} turns by {turned}");
                assert!(longer.derivatives(far, 2).at(2).length() < 1e-7);
                assert!(longer.derivative(far).length() > 0.5 * curve.derivative(end).length() * (1.0 - 1e-9));
            }
        }
    }

    #[test]
    fn a_prolonged_curve_has_no_more_control_points_than_its_joins_need() {
        let more = |curve: &NurbsCurve| {
            let longer = curve.prolonged(true, FAR).expect("regular");
            (longer.knots().degree(), longer.points().len() - curve.points().len())
        };
        let curves = curves();
        // A cubic one per piece: from a natural end the straight one alone, from a bent one the transition as well.
        assert_eq!(more(&curves[0]), (3, 1));
        assert_eq!(more(&curves[1]), (3, 2));
        // A parabola becomes a cubic for it; above the cubic a join C2 takes the degree less 2.
        assert_eq!(more(&curves[3]), (3, 3));
        assert_eq!(more(&curves[4]), (4, 4));
        assert_eq!(more(&curves[5]), (5, 6));
        // A line stays a line.
        let line = NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(3.0, 4.0, 0.0)]).expect("regular");
        for (at_end, points) in [
            (true, [Vec3::ZERO, Vec3::new(9.0, 12.0, 0.0)]),
            (false, [Vec3::new(-6.0, -8.0, 0.0), Vec3::new(3.0, 4.0, 0.0)]),
        ] {
            let longer = line.prolonged(at_end, 10.0).expect("regular");
            assert!(longer.points().iter().zip(points).all(|(a, b)| a.dist(b) < 1e-12));
        }
    }

    #[test]
    fn an_end_that_slows_down_goes_on_where_its_own_continuation_folds() {
        let curve = &curves()[2];
        let own = curve.domain(1.0, f64::INFINITY).range.expect("beyond the end");
        assert!(own.hi().is_finite(), "its own continuation folds");
        let longer = curve.prolonged(true, FAR).expect("regular");
        let (_, far) = longer.knots().range();
        assert!(longer.eval(far).dist(curve.eval(1.0)) > 0.99 * FAR);
    }

    #[test]
    fn a_curve_in_a_parameter_plane_is_prolonged_alike() {
        let points = vec![
            Vec2::ZERO,
            Vec2::new(1.0, 2.0),
            Vec2::new(3.0, 2.0),
            Vec2::new(4.0, 0.0),
        ];
        let curve = NurbsCurve2::bezier(points).expect("regular");
        let longer = curve.prolonged(false, 5.0).expect("regular");
        let (from, _) = longer.knots().range();
        assert!((PCurveEval::eval(&longer, 0.6) - PCurveEval::eval(&curve, 0.6)).length() < 1e-12);
        assert!(PCurveEval::eval(&longer, from).length() > 4.9);
    }

    #[test]
    #[should_panic(expected = "homogeneous")]
    fn a_rational_curve_is_not_prolonged() {
        let points = vec![Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 0.0, 0.0)];
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid");
        let conic = NurbsCurve::new(Arc::new(knots), points, vec![1.0, 0.5, 1.0]).expect("regular");
        let _ = conic.prolonged(true, 5.0);
    }
}
