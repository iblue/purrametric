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

use pm_numerics::{InnerProductSpace, VectorSpace, compare_exact};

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
        Nurbs::new(
            Arc::clone(&knots),
            refined_points(own, self.points(), &knots),
            Vec::new(),
        )
    }
}

/// The control points over `knots` of the B-spline data of degree p over `own` with the control points `points`, not
/// rational: the same function of the parameter in the larger space, of the same or a higher degree q, with every
/// knot of `own` at least as often plus the rise of the degree, the same range and the same periodicity. Control point
/// j is the blossom at the knots j + 1 to j + q of `knots` of the polynomial piece over the knot interval that holds
/// their mean, raised to the degree q. The refinement of [`Nurbs::refined`] without the proof of regularity, for data
/// that need be no curve of the kernel: the rows of a surface, a field of displacements that vanishes in places.
///
/// # Parameters
/// - `own`: the knots of the data.
/// - `points`: their control points, one per basis function of `own`.
/// - `knots`: the knots of the larger space.
///
/// # Returns
/// One control point per basis function of `knots`.
///
/// # Preconditions
/// `points` has `own.count()` entries; `knots` is a space of the data as said.
///
/// # Cost
/// O(n′ · q²) for n′ control points of the new space, and one extraction to Bernstein form per knot interval of `own`
/// that a new control point takes.
///
/// # Examples
/// ```
/// use pm_geometry::{KnotVector, refined_points};
/// use pm_numerics::Vec2;
///
/// // A quadratic Bézier span over [0, 1] raised to the cubic: the end points stay, the inner ones move to the thirds.
/// let own = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("a Bézier span");
/// let points = [Vec2::new(0.0, 0.0), Vec2::new(3.0, 3.0), Vec2::new(6.0, 0.0)];
/// let cubic = own.elevated().expect("below the highest degree");
/// let raised = refined_points(&own, &points, &cubic);
/// assert!((raised[1] - Vec2::new(2.0, 2.0)).length() < 1e-14 && (raised[2] - Vec2::new(4.0, 2.0)).length() < 1e-14);
/// ```
pub fn refined_points<P: InnerProductSpace>(own: &KnotVector, points: &[P], knots: &KnotVector) -> Vec<P> {
    let (p, q) = (own.degree(), knots.degree());
    assert_eq!(points.len(), own.count(), "one control point per basis function");
    assert!(
        knots.contains_space(own),
        "the knots of a larger space have a degree of at least {p}, hold every knot of the data as often plus the rise \
         of the degree, and its periodicity; got the degree {q}"
    );
    let n = points.len() as isize;
    let point = |i: isize| points[i.rem_euclid(n) as usize];
    let mut pieces: Vec<Option<Segment<P>>> = vec![None; own.knots().len()];
    let mut refined = Vec::with_capacity(knots.count());
    let mut args = [0.0; MAX_NURBS_DEGREE];
    for j in 0..knots.count() {
        for (r, a) in args[..q].iter_mut().enumerate() {
            *a = knots.knot((j + 1 + r) as isize);
        }
        let mean = args[..q].iter().sum::<f64>() / q as f64;
        // On periodic data the arguments may lie a period on; the piece of that interval is the one of the first
        // period moved by whole periods.
        let shift = mean - own.reduce(mean);
        let span = own.span(mean - shift);
        let piece = pieces[span].get_or_insert_with(|| {
            let mut piece = Segment::extracted(own, span, point, |_| 1.0, false);
            for _ in p..q {
                piece = piece.elevated();
            }
            piece
        });
        for a in &mut args[..q] {
            *a -= shift;
        }
        refined.push(piece.blossom(&args[..q]));
    }
    refined
}

/// The control points over the knots `u_knots` and `v_knots` of the tensor-product data over `u_own` and `v_own` with
/// the control points `points`, row by row (P(i, j) at i · (count in v) + j, i in u): [`refined_points`] along every
/// row of v, then along every column of u. The same function of the parameters in the larger space; no proof of
/// regularity, so that it serves surfaces ([`crate::NurbsSurface::refined`]) and fields of displacements alike.
///
/// # Parameters
/// - `u_own`, `v_own`: the knots of the data.
/// - `points`: their control points, row by row.
/// - `u_knots`, `v_knots`: the knots of the larger space in each direction.
///
/// # Returns
/// The control points of the larger space, row by row.
///
/// # Preconditions
/// `points` has `u_own.count() · v_own.count()` entries; each new vector is a space of the old one as for
/// [`refined_points`].
///
/// # Cost
/// [`refined_points`] once per row of the data and once per column of the new space.
///
/// # Examples
/// ```
/// use pm_geometry::{KnotVector, refined_net};
/// use pm_numerics::Vec3;
///
/// // A bilinear patch raised to the quadratic in u: three rows in u, the middle one halfway between the outer ones.
/// let line = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("a span");
/// let raised = line.elevated().expect("below the highest degree");
/// let points = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 4.0)];
/// let refined = refined_net(&line, &line, &points, &raised, &line);
/// assert_eq!(refined.len(), 6);
/// assert!(refined[3].dist(Vec3::new(1.0, 1.0, 2.0)) < 1e-15);
/// ```
pub fn refined_net<P: InnerProductSpace>(
    u_own: &KnotVector,
    v_own: &KnotVector,
    points: &[P],
    u_knots: &KnotVector,
    v_knots: &KnotVector,
) -> Vec<P> {
    let (nu, nv) = (u_own.count(), v_own.count());
    assert_eq!(points.len(), nu * nv, "one control point per pair of basis functions");
    let rows: Vec<Vec<P>> = (0..nu)
        .map(|i| refined_points(v_own, &points[i * nv..(i + 1) * nv], v_knots))
        .collect();
    let (mu, mv) = (u_knots.count(), v_knots.count());
    let mut refined = vec![P::ZERO; mu * mv];
    let mut column = Vec::with_capacity(nu);
    for j in 0..mv {
        column.clear();
        column.extend(rows.iter().map(|row| row[j]));
        for (i, point) in refined_points(u_own, &column, u_knots).into_iter().enumerate() {
            refined[i * mv + j] = point;
        }
    }
    refined
}

/// The value at (s, t) of the tensor-product B-spline data over `u_knots` and `v_knots` with the control points
/// `points`, row by row (P(i, j) at i · (count in v) + j): Σ N_i(s) M_j(t) P(i, j) over the basis functions that do
/// not vanish there. Data that need be no surface of the kernel, e.g. a field of displacements that vanishes in places.
///
/// # Preconditions
/// `points` has `u_knots.count() · v_knots.count()` entries; s and t as for [`KnotVector::basis`].
///
/// # Cost
/// Two bases and (p_u + 1) · (p_v + 1) products, no allocation.
///
/// # Examples
/// ```
/// use pm_geometry::{KnotVector, net_value};
/// use pm_numerics::Vec3;
///
/// // A bilinear patch: the middle is the mean of its corners.
/// let line = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("a span");
/// let points = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 4.0)];
/// assert!(net_value(&line, &line, &points, 0.5, 0.5).dist(Vec3::new(1.0, 0.5, 1.0)) < 1e-15);
/// ```
pub fn net_value<P: VectorSpace>(u_knots: &KnotVector, v_knots: &KnotVector, points: &[P], s: f64, t: f64) -> P {
    let (nu, nv) = (u_knots.count(), v_knots.count());
    assert_eq!(points.len(), nu * nv, "one control point per pair of basis functions");
    let (bu, bv) = (u_knots.basis(s, 0), v_knots.basis(t, 0));
    let mut value = P::ZERO;
    for r in 0..=u_knots.degree() {
        let i = (bu.first() + r as isize).rem_euclid(nu as isize) as usize;
        for c in 0..=v_knots.degree() {
            let j = (bv.first() + c as isize).rem_euclid(nv as isize) as usize;
            value = value + points[i * nv + j] * (bu.at(0, r) * bv.at(0, c));
        }
    }
    value
}

impl KnotVector {
    /// Whether the space of splines over these knots contains the space over `smaller`: a degree at least that of
    /// `smaller`, the same periodicity and range, and every knot of `smaller` at least as often as there plus the rise
    /// of the degree. Then every spline over `smaller` is one over these knots ([`refined_points`]).
    ///
    /// # Cost
    /// O(n log n) for n knots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::KnotVector;
    ///
    /// // Two cubic spans lie in four, not in three; one span lies in any number of a higher degree.
    /// let two = KnotVector::clamped_uniform(3, 2).expect("knots");
    /// assert!(KnotVector::clamped_uniform(3, 4).expect("knots").contains_space(&two));
    /// assert!(!KnotVector::clamped_uniform(3, 3).expect("knots").contains_space(&two));
    /// let one = KnotVector::clamped_uniform(3, 1).expect("knots");
    /// assert!(KnotVector::clamped_uniform(5, 3).expect("knots").contains_space(&one));
    /// ```
    pub fn contains_space(&self, smaller: &KnotVector) -> bool {
        self.degree() >= smaller.degree()
            && self.is_periodic() == smaller.is_periodic()
            && holds(smaller, self, self.degree() - smaller.degree())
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

    /// The value at t of scalar B-spline data over `knots`, summed from the basis.
    fn value(knots: &KnotVector, points: &[f64], t: f64) -> f64 {
        let basis = knots.basis(t, 0);
        let n = points.len() as isize;
        (0..=knots.degree())
            .map(|r| basis.at(0, r) * points[(basis.first() + r as isize).rem_euclid(n) as usize])
            .sum()
    }

    /// Scalar data of a cubic over [0, 1] with the inner knots 0.25 and 0.6 that vanish on the first span and at the
    /// end: no curve of the kernel, a field of displacements that only some control points move.
    fn vanishing() -> (KnotVector, Vec<f64>) {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
        (knots, vec![0.0, 0.0, 0.0, 0.0, 1.5, 0.0])
    }

    #[test]
    fn data_that_vanish_in_places_refine_into_the_same_function_and_vanish_where_they_did() {
        let (own, points) = vanishing();
        let larger = own
            .with_knot(0.1)
            .expect("simple")
            .elevated()
            .expect("below the highest degree");
        let refined = refined_points(&own, &points, &larger);
        assert_eq!(refined.len(), larger.count());
        for i in 0..=50 {
            let t = i as f64 / 50.0;
            assert!((value(&own, &points, t) - value(&larger, &refined, t)).abs() < 1e-14);
        }
        // The control points whose functions live only on the first span, where the data vanish, stay zero.
        let on_first = (0..larger.count()).filter(|&i| larger.support(i).1 <= 0.25);
        for i in on_first {
            assert_eq!(refined[i], 0.0, "control point {i} lives where the data vanish");
        }
    }

    #[test]
    fn a_space_contains_another_of_no_higher_degree_whose_knots_it_holds_often_enough() {
        let (own, _) = vanishing();
        assert!(own.contains_space(&own));
        // A knot inserted and the degree raised: the larger space holds the smaller, not the reverse.
        let larger = own
            .with_knot(0.1)
            .expect("simple")
            .elevated()
            .expect("below the highest degree");
        assert!(larger.contains_space(&own));
        assert!(!own.contains_space(&larger));
        // The degree raised without the multiplicities raised: the inner knots are too rare for the old continuity.
        let raised = KnotVector::new(
            4,
            vec![0.0; 5]
                .into_iter()
                .chain([0.25, 0.6])
                .chain(vec![1.0; 5])
                .collect(),
            false,
        )
        .expect("knots");
        assert!(!raised.contains_space(&own));
        // Another periodicity is another space.
        assert!(!closed_cubic().knots().contains_space(open_cubic().knots()));
    }

    #[test]
    fn the_refinement_of_data_is_that_of_the_curve_they_are() {
        // The general case (data) against the curve of the kernel it serves.
        let curve = open_cubic();
        let knots = curve
            .knots()
            .with_knot(0.33)
            .expect("simple")
            .elevated()
            .expect("below the highest degree");
        let data = refined_points(curve.knots(), curve.points(), &knots);
        let refined = curve.refined(Arc::new(knots)).expect("regular");
        assert_eq!(data, refined.points());
    }

    #[test]
    fn a_net_refines_row_by_row_and_column_by_column_into_the_same_function() {
        // Scalar data over two cubic directions, one of them vanishing on its first span: the tensor product of two
        // refinements against the value of the product sum at a grid of places.
        let (u_own, u_points) = vanishing();
        let v_own = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
        let v_points = [0.5, -1.0, 2.0, 0.25, 1.0];
        let net: Vec<f64> = u_points
            .iter()
            .flat_map(|&a| v_points.iter().map(move |&b| a * b))
            .collect();
        let u_knots = u_own.with_knot(0.8).expect("simple");
        let v_knots = v_own.elevated().expect("below the highest degree");
        let refined = refined_net(&u_own, &v_own, &net, &u_knots, &v_knots);
        assert_eq!(refined.len(), u_knots.count() * v_knots.count());
        // The product of the refined directions is the refined product: each direction is refined on its own.
        let (u_refined, v_refined) = (
            refined_points(&u_own, &u_points, &u_knots),
            refined_points(&v_own, &v_points, &v_knots),
        );
        for (i, a) in u_refined.iter().enumerate() {
            for (j, b) in v_refined.iter().enumerate() {
                assert!((refined[i * v_knots.count() + j] - a * b).abs() < 1e-14);
            }
        }
        for i in 0..=10 {
            for j in 0..=10 {
                let (u, v) = (i as f64 / 10.0, j as f64 / 10.0);
                let own = value(&u_own, &u_points, u) * value(&v_own, &v_points, v);
                assert!((own - value(&u_knots, &u_refined, u) * value(&v_knots, &v_refined, v)).abs() < 1e-14);
            }
        }
    }
}
