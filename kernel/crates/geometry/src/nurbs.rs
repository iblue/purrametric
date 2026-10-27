//! B-spline curves in space and in the parameter plane: the pieces of the fits of procedural geometry (the curve and
//! the curves in the parameter planes of an intersection curve).
//!
//! Present is what the fits need: open, clamped knot vectors and curves without weights, evaluated with their
//! derivatives by the basis functions (Piegl–Tiller, The NURBS Book, A2.1 and A2.3). Periodic knot vectors, weights and
//! surfaces join with the first creator that needs them (splines in the sketch, the import, blends); the curves are
//! therefore no variants of [`crate::Curve`] and [`crate::PCurve`] yet, only parts of other types.

use std::ops::{Add, Mul, Sub};
use std::sync::Arc;

use pm_numerics::{Box2, Box3, PARAMETER_RESOLUTION, Vec2, Vec3, same_parameter};

use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, PCurveDerivatives};

/// The highest degree of a B-spline. The import and the splines of the sketch need up to 11, more than any common
/// format uses for curves in mechanical parts; the basis of one span fits on the stack with it.
pub const MAX_NURBS_DEGREE: usize = 11;

/// The width of the tables of the basis functions for the degrees up to 3: cubic is the degree of every fit, so almost
/// every B-spline the kernel evaluates. Degree + 1 functions need degree + 1 entries per row.
const SMALL_TABLE: usize = 4;

/// The number of entries of a [`Basis`]: (`MAX_DERIVATIVE_ORDER` + 1) derivatives of (`MAX_NURBS_DEGREE` + 1)
/// functions. Follows from both.
pub const BASIS_SLOTS: usize = (MAX_DERIVATIVE_ORDER + 1) * (MAX_NURBS_DEGREE + 1);

/// Why a knot vector or a B-spline cannot be built.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NurbsError {
    /// The degree is 0 or above [`MAX_NURBS_DEGREE`].
    Degree(usize),
    /// The knot at this index is smaller than the one before.
    KnotOrder(usize),
    /// An end knot does not have the multiplicity degree + 1.
    NotClamped,
    /// The range of the knots has the length 0.
    EmptyRange,
    /// An inner knot has a multiplicity above degree − 2: a jump of curvature or a kink.
    Multiplicity(f64, usize),
    /// The knots at this index and the next differ, but within the parameter resolution.
    KnotsTooClose(usize),
    /// Fewer than degree + 1 control points.
    TooFewPoints(usize),
    /// The number of control points does not fit the knots: (expected, actual).
    PointCount(usize, usize),
}

/// The knots of an open, clamped B-spline with its degree.
///
/// Invariants: 1 ≤ degree ≤ [`MAX_NURBS_DEGREE`]; the knots do not fall; both end knots have the multiplicity
/// degree + 1 and the range between them is not empty; every inner knot has a multiplicity of at most degree − 2 (the
/// spline is C2); different knots differ by more than the parameter resolution; there are at least degree + 1 control
/// points. Established by [`KnotVector::new`].
///
/// # Cost
/// The knots on the heap, 8 bytes each; shared between the curves of a fit.
#[derive(Clone, Debug, PartialEq)]
pub struct KnotVector {
    degree: usize,
    knots: Vec<f64>,
}

/// The basis functions that do not vanish at a parameter, with their derivatives.
///
/// # Cost
/// 392 bytes, `Copy`, on the stack.
#[derive(Clone, Copy, Debug)]
pub struct Basis {
    first: usize,
    order: usize,
    values: [f64; BASIS_SLOTS],
}

impl Basis {
    /// The index of the first control point whose function does not vanish.
    pub fn first(&self) -> usize {
        self.first
    }

    /// The k-th derivative of the basis function `first + r`.
    ///
    /// # Preconditions
    /// k ≤ the order the basis was computed with; r ≤ the degree.
    pub fn at(&self, k: usize, r: usize) -> f64 {
        assert!(
            k <= self.order,
            "a derivative of order {k} of a basis of order {}",
            self.order
        );
        self.values[k * (MAX_NURBS_DEGREE + 1) + r]
    }
}

impl KnotVector {
    /// The knot vector of degree `degree` with `knots`, checked.
    ///
    /// # Errors
    /// The violated invariant as a [`NurbsError`].
    pub fn new(degree: usize, knots: Vec<f64>) -> Result<KnotVector, NurbsError> {
        if degree == 0 || degree > MAX_NURBS_DEGREE {
            return Err(NurbsError::Degree(degree));
        }
        if let Some(i) = (1..knots.len()).find(|&i| knots[i] < knots[i - 1]) {
            return Err(NurbsError::KnotOrder(i));
        }
        let n = knots.len();
        if n < 2 * (degree + 1) {
            return Err(NurbsError::TooFewPoints(n.saturating_sub(degree + 1)));
        }
        if knots[n - 1] <= knots[0] {
            return Err(NurbsError::EmptyRange);
        }
        // Clamped: exactly degree + 1 equal knots at each end.
        let clamped = knots[..=degree].iter().all(|&k| k == knots[0])
            && knots[n - degree - 1..].iter().all(|&k| k == knots[n - 1])
            && knots[degree + 1] != knots[0]
            && knots[n - degree - 2] != knots[n - 1];
        if !clamped {
            return Err(NurbsError::NotClamped);
        }
        let mut i = degree + 1;
        while i < n - degree - 1 {
            let mut m = 1;
            while i + m < n - degree - 1 && knots[i + m] == knots[i] {
                m += 1;
            }
            if m + 2 > degree {
                return Err(NurbsError::Multiplicity(knots[i], m));
            }
            i += m;
        }
        if let Some(i) = (0..n - 1).find(|&i| knots[i] != knots[i + 1] && same_parameter(knots[i], knots[i + 1])) {
            return Err(NurbsError::KnotsTooClose(i));
        }
        Ok(KnotVector { degree, knots })
    }

    /// The degree.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// The knots.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// The number of control points: the number of knots minus degree + 1.
    pub fn count(&self) -> usize {
        self.knots.len() - self.degree - 1
    }

    /// The range of the knots.
    pub fn range(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.count()])
    }

    /// The inner knots of the range and its ends, each once, ascending: the boundaries of the spans.
    pub fn breaks(&self) -> Vec<f64> {
        let mut breaks: Vec<f64> = self.knots[self.degree..=self.count()].to_vec();
        breaks.dedup();
        breaks
    }

    /// The index i of the interval [knot(i), knot(i + 1)) of positive width that contains t; at the end of the range
    /// the last interval (A2.1).
    ///
    /// # Preconditions
    /// t lies in the range within the parameter resolution.
    pub fn span(&self, t: f64) -> usize {
        let (lo, hi) = self.range();
        let slack = PARAMETER_RESOLUTION * (1.0 + lo.abs().max(hi.abs()));
        assert!(
            t >= lo - slack && t <= hi + slack,
            "a B-spline is evaluated in its range [{lo}, {hi}], got {t}"
        );
        let last = self.count() - 1;
        if t >= self.knots[last + 1] {
            return last;
        }
        if t <= lo {
            return self.degree;
        }
        let (mut low, mut high) = (self.degree, last + 1);
        while high - low > 1 {
            let mid = (low + high) / 2;
            if t < self.knots[mid] {
                high = mid;
            } else {
                low = mid;
            }
        }
        low
    }

    /// The degree + 1 basis functions that do not vanish at t, with their derivatives up to `order` (A2.3), without
    /// allocation.
    ///
    /// # Preconditions
    /// As for [`KnotVector::span`]; `order` ≤ `MAX_DERIVATIVE_ORDER`.
    pub fn basis(&self, t: f64, order: usize) -> Basis {
        assert!(
            order <= MAX_DERIVATIVE_ORDER,
            "derivatives up to order {MAX_DERIVATIVE_ORDER}, got {order}"
        );
        if order == 0 {
            return self.values(t);
        }
        if self.degree < SMALL_TABLE {
            self.derivatives::<SMALL_TABLE>(t, order)
        } else {
            self.derivatives::<{ MAX_NURBS_DEGREE + 1 }>(t, order)
        }
    }

    /// [`KnotVector::basis`] with derivatives, with tables of width `W` (at least degree + 1), so that a spline of low
    /// degree does not set up the tables of the highest; the same arithmetic for every width.
    fn derivatives<const W: usize>(&self, t: f64, order: usize) -> Basis {
        const STRIDE: usize = MAX_NURBS_DEGREE + 1;
        let p = self.degree;
        let span = self.span(t);
        let u = &self.knots;
        let mut ndu = [[0.0; W]; W];
        let mut left = [0.0; W];
        let mut right = [0.0; W];
        ndu[0][0] = 1.0;
        for j in 1..=p {
            left[j] = t - u[span + 1 - j];
            right[j] = u[span + j] - t;
            let mut saved = 0.0;
            for r in 0..j {
                ndu[j][r] = right[r + 1] + left[j - r];
                let temp = ndu[r][j - 1] / ndu[j][r];
                ndu[r][j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j][j] = saved;
        }
        let mut values = [0.0; BASIS_SLOTS];
        for j in 0..=p {
            values[j] = ndu[j][p];
        }
        // The derivatives: for each function r the coefficients a of its k-th derivative as a combination of the
        // functions of degree p − k, two rows that alternate as k grows.
        let pi = p as isize;
        for r in 0..=pi {
            let mut a = [[0.0; W]; 2];
            let (mut s1, mut s2) = (0, 1);
            a[s1][0] = 1.0;
            for k in 1..=order.min(p) as isize {
                let (rk, pk) = (r - k, pi - k);
                let mut d = 0.0;
                if r >= k {
                    a[s2][0] = a[s1][0] / ndu[(pk + 1) as usize][rk as usize];
                    d = a[s2][0] * ndu[rk as usize][pk as usize];
                }
                let j1 = if rk >= -1 { 1 } else { -rk };
                let j2 = if r - 1 <= pk { k - 1 } else { pi - r };
                for j in j1..=j2 {
                    let i = (rk + j) as usize;
                    a[s2][j as usize] = (a[s1][j as usize] - a[s1][(j - 1) as usize]) / ndu[(pk + 1) as usize][i];
                    d += a[s2][j as usize] * ndu[i][pk as usize];
                }
                if r <= pk {
                    a[s2][k as usize] = -a[s1][(k - 1) as usize] / ndu[(pk + 1) as usize][r as usize];
                    d += a[s2][k as usize] * ndu[r as usize][pk as usize];
                }
                values[k as usize * STRIDE + r as usize] = d;
                std::mem::swap(&mut s1, &mut s2);
            }
        }
        // The factors p!/(p − k)! of the k-th derivative.
        let mut factor = p as f64;
        for k in 1..=order.min(p) {
            for r in 0..=p {
                values[k * STRIDE + r] *= factor;
            }
            factor *= (p - k) as f64;
        }
        Basis {
            first: span - p,
            order,
            values,
        }
    }
}

impl KnotVector {
    /// The values of the degree + 1 basis functions that do not vanish at t, without derivatives (A2.2): the triangle
    /// of [`KnotVector::basis`] without the table its derivatives need, with the same arithmetic, so the same bits.
    fn values(&self, t: f64) -> Basis {
        let p = self.degree;
        let span = self.span(t);
        let u = &self.knots;
        const W: usize = MAX_NURBS_DEGREE + 1;
        let mut n = [0.0; W];
        let mut left = [0.0; W];
        let mut right = [0.0; W];
        n[0] = 1.0;
        for j in 1..=p {
            left[j] = t - u[span + 1 - j];
            right[j] = u[span + j] - t;
            let mut saved = 0.0;
            for r in 0..j {
                let temp = n[r] / (right[r + 1] + left[j - r]);
                n[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            n[j] = saved;
        }
        let mut values = [0.0; BASIS_SLOTS];
        values[..=p].copy_from_slice(&n[..=p]);
        Basis {
            first: span - p,
            order: 0,
            values,
        }
    }
}

/// What a control point of a B-spline needs: a vector space over `f64`.
pub trait ControlPoint: Copy + Add<Output = Self> + Sub<Output = Self> + Mul<f64, Output = Self> {
    /// The zero vector.
    const ZERO: Self;
}

impl ControlPoint for Vec3 {
    const ZERO: Vec3 = Vec3::ZERO;
}

impl ControlPoint for Vec2 {
    const ZERO: Vec2 = Vec2::ZERO;
}

/// A B-spline curve with control points of type P: [`NurbsCurve`] in space, [`NurbsCurve2`] in the parameter plane.
///
/// Invariant: as many control points as the knot vector counts. Established by [`Spline::new`].
///
/// # Cost
/// The shared knots plus the control points on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct Spline<P> {
    knots: Arc<KnotVector>,
    points: Vec<P>,
}

/// A B-spline curve in space.
pub type NurbsCurve = Spline<Vec3>;

/// A B-spline curve in the parameter plane.
pub type NurbsCurve2 = Spline<Vec2>;

impl<P: ControlPoint> Spline<P> {
    /// The curve with `knots` and `points`.
    ///
    /// # Errors
    /// [`NurbsError::PointCount`] if the number of points does not fit the knots.
    pub fn new(knots: Arc<KnotVector>, points: Vec<P>) -> Result<Spline<P>, NurbsError> {
        if points.len() != knots.count() {
            return Err(NurbsError::PointCount(knots.count(), points.len()));
        }
        Ok(Spline { knots, points })
    }

    /// The knots, shared.
    pub fn knots(&self) -> &Arc<KnotVector> {
        &self.knots
    }

    /// The control points.
    pub fn points(&self) -> &[P] {
        &self.points
    }

    /// The curve whose control points are the images of these under `f`, with the same knots: e.g. one coordinate group
    /// of a joint fit. `f` must be linear for the result to be the image of the curve.
    pub fn map<Q: ControlPoint>(&self, f: impl Fn(P) -> Q) -> Spline<Q> {
        Spline {
            knots: Arc::clone(&self.knots),
            points: self.points.iter().map(|&p| f(p)).collect(),
        }
    }

    /// The point and its derivatives up to `order` at t, as an array.
    ///
    /// # Preconditions
    /// As for [`KnotVector::basis`].
    ///
    /// # Cost
    /// One basis and (degree + 1) · (order + 1) multiplications, no allocation.
    pub fn derivatives_at(&self, t: f64, order: usize) -> [P; MAX_DERIVATIVE_ORDER + 1] {
        let basis = self.knots.basis(t, order);
        let mut out = [P::ZERO; MAX_DERIVATIVE_ORDER + 1];
        for (k, slot) in out.iter_mut().enumerate().take(order + 1) {
            for r in 0..=self.knots.degree() {
                *slot = *slot + self.points[basis.first() + r] * basis.at(k, r);
            }
        }
        out
    }

    /// The point at t.
    pub fn eval(&self, t: f64) -> P {
        self.derivatives_at(t, 0)[0]
    }

    /// The control points that influence [t0, t1]: by the convex hull property the curve there lies in their hull.
    pub fn influencing(&self, t0: f64, t1: f64) -> &[P] {
        let (lo, hi) = self.knots.range();
        let (a, b) = (self.knots.span(t0.clamp(lo, hi)), self.knots.span(t1.clamp(lo, hi)));
        &self.points[a - self.knots.degree()..=b]
    }

    /// The boundaries of the spans in [t0, t1], with t0 and t1, ascending.
    pub fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        let mut spans = vec![t0];
        spans.extend(self.knots.breaks().into_iter().filter(|&k| k > t0 && k < t1));
        if t1 > t0 {
            spans.push(t1);
        }
        spans
    }
}

impl NurbsCurve {
    /// The point and its derivatives at t.
    pub fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = CurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }

    /// A box of the curve over [t0, t1]: of its influencing control points.
    pub fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        Box3::from_points(self.influencing(t0, t1).iter().copied())
    }
}

impl NurbsCurve2 {
    /// The point and its derivatives at t.
    pub fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let values = self.derivatives_at(t, order);
        let mut d = PCurveDerivatives::new(order);
        for (k, &v) in values.iter().enumerate().take(order + 1) {
            d.set(k, v);
        }
        d
    }

    /// A box of the curve over [t0, t1]: of its influencing control points.
    pub fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        Box2::from_points(self.influencing(t0, t1).iter().copied())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cubic with the inner knots 1, 2.5 and 3 over [0, 4].
    fn knots() -> Arc<KnotVector> {
        let k = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 3.0, 4.0, 4.0, 4.0, 4.0];
        Arc::new(KnotVector::new(3, k).expect("valid knots"))
    }

    fn curve() -> NurbsCurve {
        let points = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (3.0, 2.5, -1.0),
            (4.0, 0.0, 0.0),
            (6.0, -1.0, 2.0),
            (7.0, 1.0, 1.0),
            (8.0, 0.0, 0.0),
        ]
        .map(|(x, y, z)| Vec3::new(x, y, z));
        NurbsCurve::new(knots(), points.to_vec()).expect("seven points")
    }

    #[test]
    fn the_values_alone_are_those_of_the_basis_with_derivatives() {
        // The special case (order 0, A2.2) against the general one (A2.3): the same bits.
        let k = knots();
        for i in 0..=40 {
            let t = i as f64 * 0.1;
            let (alone, full) = (k.basis(t, 0), k.basis(t, 2));
            assert_eq!(alone.first(), full.first());
            for r in 0..=3 {
                assert_eq!(
                    alone.at(0, r).to_bits(),
                    full.at(0, r).to_bits(),
                    "at {t}, function {r}"
                );
            }
        }
    }

    #[test]
    fn the_basis_sums_to_one_and_its_derivatives_to_zero() {
        let k = knots();
        for i in 0..=40 {
            let t = i as f64 * 0.1;
            let b = k.basis(t, 3);
            let sums: Vec<f64> = (0..=3).map(|d| (0..=3).map(|r| b.at(d, r)).sum()).collect();
            assert!((sums[0] - 1.0).abs() < 1e-14, "at {t}: {sums:?}");
            assert!(sums[1..].iter().all(|s| s.abs() < 1e-11), "at {t}: {sums:?}");
        }
    }

    #[test]
    fn the_derivatives_match_differences_and_the_ends_are_the_end_points() {
        let c = curve();
        assert_eq!(c.eval(0.0), Vec3::ZERO);
        assert_eq!(c.eval(4.0), Vec3::new(8.0, 0.0, 0.0));
        let h = 1e-5;
        // Between the knots: the third derivative of a cubic jumps at a knot.
        for t in [0.3, 1.2, 1.7, 2.7, 2.9, 3.6] {
            let d = c.derivatives(t, 3);
            for k in 0..3 {
                let (a, b) = (c.derivatives(t - h, 3).at(k), c.derivatives(t + h, 3).at(k));
                let difference = (b - a) * (1.0 / (2.0 * h));
                assert!(
                    (difference - d.at(k + 1)).length() < 1e-4 * (1.0 + d.at(k + 1).length()),
                    "order {} at {t}",
                    k + 1
                );
            }
        }
    }

    #[test]
    fn the_box_of_a_piece_holds_its_points() {
        let c = curve();
        let b = c.bounding_box(1.2, 2.8);
        for i in 0..=16 {
            let t = 1.2 + 1.6 * i as f64 / 16.0;
            assert!(b.contains(c.eval(t)));
        }
        assert_eq!(c.spans(0.5, 3.5), vec![0.5, 1.0, 2.5, 3.0, 3.5]);
    }

    #[test]
    fn a_curve_in_the_plane_is_the_image_of_the_one_in_space() {
        // The general case (a spline of points in space) against its image (the spline of the images of its points):
        // a linear map of the control points maps the curve.
        let c = curve();
        let flat: NurbsCurve2 = c.map(|p| Vec2::new(p.x, p.y));
        for t in [0.0, 0.7, 2.5, 3.9, 4.0] {
            let (d3, d2) = (c.derivatives(t, 2), flat.derivatives(t, 2));
            for k in 0..=2 {
                assert!((d3.at(k).xy() - d2.at(k)).length() < 1e-12, "order {k} at {t}");
            }
            assert!(flat.bounding_box(0.0, 4.0).contains(flat.eval(t)));
        }
        assert!(Arc::ptr_eq(flat.knots(), c.knots()), "the knots are shared");
    }

    #[test]
    fn invalid_knots_are_refused() {
        assert_eq!(KnotVector::new(0, vec![0.0, 1.0]), Err(NurbsError::Degree(0)));
        let unclamped = vec![0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        assert_eq!(KnotVector::new(3, unclamped), Err(NurbsError::NotClamped));
        let kinked = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
        assert_eq!(KnotVector::new(3, kinked), Err(NurbsError::Multiplicity(1.0, 2)));
        let falling = vec![0.0, 0.0, 0.0, 0.0, 2.0, 1.0, 3.0, 3.0, 3.0, 3.0];
        assert_eq!(KnotVector::new(3, falling), Err(NurbsError::KnotOrder(5)));
        assert_eq!(
            NurbsCurve2::new(knots(), vec![Vec2::ZERO; 3]),
            Err(NurbsError::PointCount(7, 3))
        );
    }
}
