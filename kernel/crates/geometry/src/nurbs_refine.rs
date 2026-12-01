//! The same NURBS curve in a larger space ([`Nurbs::refined`]): more knots, a higher degree or both, knot insertion
//! and degree elevation as one operation by blossoms.
//!
//! A B-spline of degree q over the knots t has the control points Pⱼ = b(tⱼ₊₁, …, tⱼ₊q), the blossom of its polynomial
//! over any of its knot intervals within the support of the j-th basis function (the dual functional of the basis).
//! A curve whose every polynomial piece lies within one piece of the larger space (its knots among the new ones, each
//! at least as often as before plus the rise of the degree, so that the continuity at every knot stays possible) is a
//! B-spline of the larger space, and its control points there are these blossoms of its own pieces, raised to the new
//! degree.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{InnerProductSpace, compare_exact};

use crate::bernstein::Segment;
use crate::knots::{KnotVector, MAX_NURBS_DEGREE, NurbsError};
use crate::nurbs::Nurbs;

impl<P: InnerProductSpace> Nurbs<P> {
    /// The same curve over `knots`: of the same or a higher degree q, with every knot of this curve at least as often
    /// as here plus the rise of the degree, the same range and the same periodicity ([`KnotVector::with_knot`] and
    /// [`KnotVector::elevated`] give such vectors). Control point j is the blossom at the knots j + 1 to j + q of
    /// `knots` of the polynomial piece of this curve over the knot interval that holds their mean, raised to the degree
    /// q. Over its range it is the same curve with the same parameter, up to the rounding of the blossoms.
    ///
    /// # Preconditions
    /// The curve is not rational and not wound; `knots` is a space of this curve as said.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the curve in the new space cannot be proven regular (as [`Nurbs::new`] checks
    /// it).
    ///
    /// # Cost
    /// O(n′ · q²) for n′ control points of the new space, and one extraction to Bernstein form per knot interval of
    /// this curve that a new control point takes; allocations of the pieces and of the curve.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{CubicEnds, CurveEval, NurbsCurve};
    /// use pm_numerics::Vec3;
    ///
    /// // A spline through three points, a knot inserted and the degree raised: the same curve.
    /// let points = [Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::new(3.0, 0.0, 1.0)];
    /// let curve = NurbsCurve::interpolating(&[0.0, 0.4, 1.0], &points, CubicEnds::Open([None, None])).expect("regular");
    /// let knots = curve.knots().with_knot(0.7).expect("simple").elevated().expect("below the highest degree");
    /// let same = curve.refined(Arc::new(knots)).expect("regular");
    /// assert_eq!(same.knots().degree(), 4);
    /// assert!(same.eval(0.55).dist(curve.eval(0.55)) < 1e-12);
    /// ```
    pub fn refined(&self, knots: Arc<KnotVector>) -> Result<Nurbs<P>, NurbsError> {
        let own = self.knots();
        let (p, q) = (own.degree(), knots.degree());
        assert!(
            !self.is_rational(),
            "a rational curve is refined in its homogeneous form"
        );
        assert!(
            compare_exact(
                self.winding().dot(self.winding()),
                0.0,
                "a winding as stored: none is exactly zero"
            ) == Ordering::Equal,
            "a wound curve is refined with its winding"
        );
        assert!(q >= p, "a larger space has a degree of at least {p}, got {q}");
        assert!(
            own.is_periodic() == knots.is_periodic() && holds(own, &knots, q - p),
            "the knots of a larger space hold every knot of the curve, as often plus the rise of the degree, \
             and its periodicity"
        );
        let mut pieces: Vec<Option<Segment<P>>> = vec![None; own.knots().len()];
        let mut points = Vec::with_capacity(knots.count());
        let mut args = [0.0; MAX_NURBS_DEGREE];
        for j in 0..knots.count() {
            for (r, a) in args[..q].iter_mut().enumerate() {
                *a = knots.knot((j + 1 + r) as isize);
            }
            let mean = args[..q].iter().sum::<f64>() / q as f64;
            // On a periodic curve the arguments may lie a period on; the piece of that interval is the one of the
            // first period moved by whole periods.
            let shift = mean - own.reduce(mean);
            let span = own.span(mean - shift);
            let piece = pieces[span].get_or_insert_with(|| {
                let mut piece = self.extracted(span);
                for _ in p..q {
                    piece = piece.elevated();
                }
                piece
            });
            for a in &mut args[..q] {
                *a -= shift;
            }
            points.push(piece.blossom(&args[..q]));
        }
        Nurbs::new(knots, points, Vec::new())
    }
}

/// Whether `larger` holds every knot of `own` at least as often as `own` plus `rise`, over the same range: of a
/// periodic vector the knots of one period.
fn holds(own: &KnotVector, larger: &KnotVector, rise: usize) -> bool {
    let same_range = |(a, b): (f64, f64), (c, d): (f64, f64)| {
        compare_exact(
            a,
            c,
            "the ends of the range of a space and of the larger one, the same numbers",
        ) == Ordering::Equal
            && compare_exact(
                b,
                d,
                "the ends of the range of a space and of the larger one, the same numbers",
            ) == Ordering::Equal
    };
    if !same_range(own.range(), larger.range()) {
        return false;
    }
    fn period(k: &KnotVector) -> &[f64] {
        let all = k.knots();
        if k.is_periodic() { &all[..all.len() - 1] } else { all }
    }
    let (own, larger) = (period(own), period(larger));
    let count = |knots: &[f64], v: f64| {
        let below = knots.partition_point(|&k| {
            compare_exact(
                k,
                v,
                "knots against one of them, exact: equal knots are one knot of higher multiplicity",
            ) == Ordering::Less
        });
        let upto = knots.partition_point(|&k| {
            compare_exact(
                k,
                v,
                "knots against one of them, exact: equal knots are one knot of higher multiplicity",
            ) != Ordering::Greater
        });
        upto - below
    };
    own.iter().all(|&v| count(larger, v) >= count(own, v) + rise)
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;
    use crate::interpolation::CubicEnds;
    use crate::knots::insert_knot;

    /// The cubic through five points in space with natural ends, over [0, 1].
    fn open_cubic() -> Nurbs<Vec3> {
        let points = [
            Vec3::ZERO,
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(3.0, 2.5, 1.0),
            Vec3::new(4.0, 0.0, 2.0),
            Vec3::new(6.0, -1.0, 0.0),
        ];
        Nurbs::interpolating(&[0.0, 0.2, 0.45, 0.8, 1.0], &points, CubicEnds::Open([None, None])).expect("regular")
    }

    /// The closed cubic through five points in space, periodic over [0, 1].
    fn closed_cubic() -> Nurbs<Vec3> {
        let points = [
            Vec3::ZERO,
            Vec3::new(3.0, -1.0, 0.0),
            Vec3::new(5.0, 2.0, 1.0),
            Vec3::new(2.0, 4.0, 2.0),
            Vec3::new(-1.0, 2.0, 1.0),
        ];
        Nurbs::interpolating(&[0.0, 0.2, 0.4, 0.6, 0.8, 1.0], &points, CubicEnds::Closed).expect("regular")
    }

    /// The largest distance between the two curves at parameters through [lo, hi].
    fn apart(a: &Nurbs<Vec3>, b: &Nurbs<Vec3>, lo: f64, hi: f64) -> f64 {
        let samples = 97;
        (0..=samples)
            .map(|i| lo + (hi - lo) * i as f64 / samples as f64)
            .map(|t| a.eval(t).dist(b.eval(t)))
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_knot_inserted_keeps_the_curve_and_adds_a_control_point() {
        let curve = open_cubic();
        let knots = curve.knots().with_knot(0.3).expect("simple");
        let refined = curve.refined(Arc::new(knots)).expect("regular");
        assert_eq!(refined.points().len(), curve.points().len() + 1);
        assert!(apart(&curve, &refined, 0.0, 1.0) < 1e-12);
    }

    #[test]
    fn a_knot_inserted_is_the_insertion_of_boehm() {
        // The special algorithm of one knot against the general one.
        let curve = open_cubic();
        let mut knots = curve.knots().knots().to_vec();
        let mut lines = vec![curve.points().iter().map(|&p| (p, 1.0)).collect::<Vec<_>>()];
        insert_knot(3, &mut knots, &mut lines, 0.6);
        let refined = curve
            .refined(Arc::new(curve.knots().with_knot(0.6).expect("simple")))
            .expect("regular");
        assert_eq!(refined.knots().knots(), &knots[..]);
        for (a, (b, _)) in refined.points().iter().zip(&lines[0]) {
            assert!(a.dist(*b) < 1e-12, "{a:?} against {b:?}");
        }
    }

    #[test]
    fn the_degree_raised_keeps_the_curve_and_its_ends() {
        let curve = open_cubic();
        let raised = curve
            .refined(Arc::new(curve.knots().elevated().expect("valid")))
            .expect("regular");
        assert_eq!(raised.knots().degree(), 4);
        assert!(apart(&curve, &raised, 0.0, 1.0) < 1e-12);
        assert!(raised.points()[0].dist(curve.points()[0]) < 1e-14);
        let last = |c: &Nurbs<Vec3>| c.points()[c.points().len() - 1];
        assert!(last(&raised).dist(last(&curve)) < 1e-14);
    }

    #[test]
    fn two_degrees_and_a_knot_at_once_are_the_steps_one_by_one() {
        let curve = open_cubic();
        let knots = curve
            .knots()
            .elevated()
            .and_then(|k| k.elevated())
            .and_then(|k| k.with_knot(0.9));
        let at_once = curve.refined(Arc::new(knots.expect("valid"))).expect("regular");
        let once = curve
            .refined(Arc::new(curve.knots().elevated().expect("valid")))
            .expect("regular");
        let twice = once
            .refined(Arc::new(once.knots().elevated().expect("valid")))
            .expect("regular");
        let steps = twice
            .refined(Arc::new(twice.knots().with_knot(0.9).expect("simple")))
            .expect("regular");
        assert_eq!(at_once.knots().knots(), steps.knots().knots());
        for (a, b) in at_once.points().iter().zip(steps.points()) {
            assert!(a.dist(*b) < 1e-12);
        }
        assert!(apart(&curve, &at_once, 0.0, 1.0) < 1e-12);
    }

    #[test]
    fn a_periodic_curve_is_refined_over_its_period_and_beyond() {
        let curve = closed_cubic();
        for knots in [
            curve.knots().with_knot(0.5).expect("simple"),
            curve.knots().elevated().expect("valid"),
        ] {
            let refined = curve.refined(Arc::new(knots)).expect("regular");
            assert!(refined.knots().is_periodic());
            assert!(apart(&curve, &refined, 0.0, 1.0) < 1e-12);
            assert!(apart(&curve, &refined, 1.3, 1.7) < 1e-12, "and a period on");
        }
        // A cubic is C2 at every knot of its period, the one at its start too.
        assert!(curve.knots().with_knot(0.0).is_err());
    }

    #[test]
    fn a_knot_at_the_end_of_a_period_is_the_one_at_its_start() {
        // A periodic quintic over seven intervals around a loop, with room for a knot twice.
        let points: Vec<Vec3> = (0..7)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 7.0;
                Vec3::new(
                    5.0 * pm_numerics::cos(a),
                    3.0 * pm_numerics::sin(a),
                    pm_numerics::sin(2.0 * a),
                )
            })
            .collect();
        let knots = KnotVector::new(5, (0..=7).map(|k| k as f64 / 7.0).collect(), true).expect("valid");
        let curve = Nurbs::new(Arc::new(knots), points, Vec::new()).expect("regular");
        let at_end = curve.knots().with_knot(1.0).expect("twice is C3");
        assert_eq!(at_end.knots()[..2], [0.0, 0.0]);
        assert_eq!(
            at_end.knots(),
            curve.knots().with_knot(0.0).expect("twice is C3").knots()
        );
        let refined = curve.refined(Arc::new(at_end)).expect("regular");
        assert!(apart(&curve, &refined, 0.0, 2.0) < 1e-12);
    }
}
