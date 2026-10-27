//! Pieces of NURBS in Bernstein form, in buffers of fixed size on the stack: a [`Segment`] of a curve over [t0, t1]
//! and a [`Patch`] of a surface over a rectangle. Boxes, normal cones, tangent cones and the check of regularity work
//! on them: a polynomial in Bernstein form lies in the convex hull of its coefficients, and a derivative or a normal
//! is a sum of its coefficients with non-negative weights, so it lies in their convex cone.
//!
//! Rational pieces hold their points homogeneous (w · P) with the weights beside them; all weights are positive, so a
//! rational piece lies in the hull of its projected points P = H / w too.

use std::f64::consts::FRAC_PI_2;

use pm_numerics::{ANGULAR_RESOLUTION, Box2, Vec3, acos, sqrt};

use crate::domain::SurfaceSide;
use crate::knots::{KnotVector, MAX_NURBS_DEGREE};
use crate::normal_cone::NormalCone;
use crate::nurbs::ControlPoint;

/// The places of a [`Segment`]: the largest piece of a curve is the numerator of the derivative of a rational curve,
/// of degree 2p − 1 with 2p coefficients; a knot interval has p + 1, the extension 4. Follows from
/// [`MAX_NURBS_DEGREE`].
pub const SEGMENT_CAPACITY: usize = 2 * MAX_NURBS_DEGREE;

/// The places of a [`Patch`]: a knot interval has (p + 1)(q + 1) control points, the transition of the extension of a
/// rational surface (3 + 1)(3q + 1). The larger of both for p = q = [`MAX_NURBS_DEGREE`].
pub const PATCH_CAPACITY: usize = {
    let interval = (MAX_NURBS_DEGREE + 1) * (MAX_NURBS_DEGREE + 1);
    let transition = 4 * (3 * MAX_NURBS_DEGREE + 1);
    if interval > transition { interval } else { transition }
};

/// The places of a [`NormalBuffer`]: the numerator of the normal of a rational knot interval has the degree (3p − 1,
/// 3q − 1), so (3p)(3q) coefficients; that of a rational transition of degree (3, 3q) has 9 · 9q. The larger of both
/// for p = q = [`MAX_NURBS_DEGREE`].
pub const NORMAL_CAPACITY: usize = {
    let interval = (3 * MAX_NURBS_DEGREE) * (3 * MAX_NURBS_DEGREE);
    let transition = 9 * 9 * MAX_NURBS_DEGREE;
    if interval > transition { interval } else { transition }
};

/// The places of the product of two factors of a rational normal (H_u × H_v and its kin) before the third factor:
/// degree at most (2p, 2q). Follows from [`MAX_NURBS_DEGREE`]; covers the transition, whose factors have lower degrees
/// along the side.
const PAIR_CAPACITY: usize = (2 * MAX_NURBS_DEGREE + 1) * (2 * MAX_NURBS_DEGREE + 1);

/// The binomial coefficient n over k as `f64`, exact for the degrees of a NURBS (n ≤ 6 · [`MAX_NURBS_DEGREE`]).
pub fn binomial(n: usize, k: usize) -> f64 {
    if k > n {
        return 0.0;
    }
    let k = k.min(n - k);
    let mut b = 1.0;
    for i in 0..k {
        b = b * (n - i) as f64 / (i + 1) as f64;
    }
    b.round()
}

/// The Bernstein coefficients of the product of two polynomials in Bernstein form over the same interval, of the degrees
/// m = len(f) − 1 and n = len(g) − 1: (f · g)_k = Σ_{i+j=k} binom(m, i) · binom(n, j) / binom(m + n, k) · f_i · g_j,
/// written to `out[..m + n + 1]`.
///
/// # Preconditions
/// `out` has at least m + n + 1 places.
pub fn bernstein_product<P: ControlPoint>(f: &[f64], g: &[P], out: &mut [P]) {
    let (m, n) = (f.len() - 1, g.len() - 1);
    assert!(
        out.len() > m + n,
        "the product of degree {} needs {} places, got {}",
        m + n,
        m + n + 1,
        out.len()
    );
    for slot in out.iter_mut().take(m + n + 1) {
        *slot = P::ZERO;
    }
    for (i, &fi) in f.iter().enumerate() {
        for (j, &gj) in g.iter().enumerate() {
            let c = binomial(m, i) * binomial(n, j) / binomial(m + n, i + j);
            out[i + j] = out[i + j] + gj * (fi * c);
        }
    }
}

/// The cone of directions around coefficients: the axis is the normalized sum of the normalized coefficients in their
/// order, the half angle the largest angle between the axis and a coefficient, grown by the angular resolution;
/// coefficients of length 0 fall away. Empty if all are 0 or the half angle reaches π/2: then the sum of the
/// coefficients with non-negative weights may vanish, and nothing can be said.
pub fn coefficient_cone<P: ControlPoint>(coefficients: impl Iterator<Item = P> + Clone) -> Option<(P, f64)> {
    let mut sum = P::ZERO;
    let mut any = false;
    for c in coefficients.clone() {
        let l = sqrt(c.dot(c));
        if l > 0.0 {
            sum = sum + c * (1.0 / l);
            any = true;
        }
    }
    let length = sqrt(sum.dot(sum));
    if !any || length == 0.0 {
        return None;
    }
    let axis = sum * (1.0 / length);
    let mut half: f64 = 0.0;
    for c in coefficients {
        let l = sqrt(c.dot(c));
        if l > 0.0 {
            half = half.max(acos((axis.dot(c) / l).clamp(-1.0, 1.0)));
        }
    }
    let half = half + ANGULAR_RESOLUTION;
    (half < FRAC_PI_2).then_some((axis, half))
}

/// [`coefficient_cone`] as a cone of directions in space: no statement where it is empty.
pub fn cone_of(coefficients: impl Iterator<Item = Vec3> + Clone) -> NormalCone {
    match coefficient_cone(coefficients) {
        Some((axis, half)) => NormalCone::new(axis, half),
        None => NormalCone::all(),
    }
}

/// A piece of a curve in Bernstein form over [t0, t1]; P is `Vec3` or `Vec2`.
///
/// Invariant: `degree` + 1 places are used, `degree` < [`SEGMENT_CAPACITY`]; all weights are positive (1 for a piece
/// that is not rational); rational points are homogeneous (w · P). Established by its creators in this module.
///
/// # Cost
/// 22 points and weights on the stack: about 0.7 KB for `Vec3`.
#[derive(Clone, Copy, Debug)]
pub struct Segment<P> {
    pub(crate) degree: usize,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) points: [P; SEGMENT_CAPACITY],
    pub(crate) weights: [f64; SEGMENT_CAPACITY],
    pub(crate) rational: bool,
}

impl<P: ControlPoint> Segment<P> {
    /// The polynomial piece of `degree` over [t0, t1] with the Bernstein coefficients `points`, not rational.
    ///
    /// # Preconditions
    /// `points` has degree + 1 entries, degree < [`SEGMENT_CAPACITY`].
    pub fn polynomial(t0: f64, t1: f64, points: &[P]) -> Segment<P> {
        assert!(
            !points.is_empty() && points.len() <= SEGMENT_CAPACITY,
            "a segment has 1 to {SEGMENT_CAPACITY} coefficients, got {}",
            points.len()
        );
        let mut s = Segment::empty(points.len() - 1, t0, t1, false);
        s.points[..points.len()].copy_from_slice(points);
        s
    }

    /// A piece of `degree` over [t0, t1] with zero points and unit weights, to be filled by its creator.
    pub(crate) fn empty(degree: usize, t0: f64, t1: f64, rational: bool) -> Segment<P> {
        assert!(
            degree < SEGMENT_CAPACITY,
            "a segment has a degree below {SEGMENT_CAPACITY}, got {degree}"
        );
        Segment {
            degree,
            t0,
            t1,
            points: [P::ZERO; SEGMENT_CAPACITY],
            weights: [1.0; SEGMENT_CAPACITY],
            rational,
        }
    }

    /// The knot interval [knot(span), knot(span + 1)] of a B-spline with the control points of index span − p to span
    /// (read by `point`, homogeneous for a rational one with `weight`), extracted to Bernstein form: coefficient k is
    /// the blossom at (a, …, a, b, …, b) with k times b, computed with de Boor's scheme with a varying argument per
    /// level (Piegl–Tiller, The NURBS Book, ch. 5).
    pub fn extracted(
        knots: &KnotVector,
        span: usize,
        point: impl Fn(isize) -> P,
        weight: impl Fn(isize) -> f64,
        rational: bool,
    ) -> Segment<P> {
        let p = knots.degree();
        let s = span as isize;
        let (a, b) = (knots.knot(s), knots.knot(s + 1));
        let mut seg = Segment::empty(p, a, b, rational);
        for k in 0..=p {
            let mut d = [P::ZERO; MAX_NURBS_DEGREE + 1];
            let mut w = [1.0; MAX_NURBS_DEGREE + 1];
            for r in 0..=p {
                let i = s - p as isize + r as isize;
                d[r] = point(i);
                w[r] = weight(i);
            }
            for j in 1..=p {
                let x = if j <= p - k { a } else { b };
                for r in (j..=p).rev() {
                    let lo = knots.knot(s - p as isize + r as isize);
                    let hi = knots.knot(s + 1 + r as isize - j as isize);
                    let alpha = (x - lo) / (hi - lo);
                    d[r] = d[r - 1] * (1.0 - alpha) + d[r] * alpha;
                    w[r] = w[r - 1] * (1.0 - alpha) + w[r] * alpha;
                }
            }
            seg.points[k] = d[p];
            seg.weights[k] = w[p];
        }
        seg
    }

    /// The same piece over [a, b] ⊆ [t0, t1], with de Casteljau: split at a, keep the right part, split it at b, keep
    /// the left part.
    pub fn subdivided(&self, a: f64, b: f64) -> Segment<P> {
        let width = self.t1 - self.t0;
        let mut s = *self;
        if a > self.t0 {
            s.split((a - self.t0) / width, false);
        }
        if b < self.t1 {
            s.split((b - a) / (self.t1 - a), true);
        }
        s.t0 = a;
        s.t1 = b;
        s
    }

    /// De Casteljau at the local parameter x in [0, 1]: keeps the left part if `left`, else the right part.
    fn split(&mut self, x: f64, left: bool) {
        let n = self.degree;
        let mut d = self.points;
        let mut w = self.weights;
        let mut keep_p = [P::ZERO; SEGMENT_CAPACITY];
        let mut keep_w = [1.0; SEGMENT_CAPACITY];
        keep_p[0] = if left { d[0] } else { d[n] };
        keep_w[0] = if left { w[0] } else { w[n] };
        for level in 1..=n {
            for i in 0..=n - level {
                d[i] = d[i] * (1.0 - x) + d[i + 1] * x;
                w[i] = w[i] * (1.0 - x) + w[i + 1] * x;
            }
            keep_p[level] = if left { d[0] } else { d[n - level] };
            keep_w[level] = if left { w[0] } else { w[n - level] };
        }
        for k in 0..=n {
            // The left part runs from the start (level 0) to the point (level n); the right part from the point to
            // the end, so its coefficients are read backwards.
            let at = if left { k } else { n - k };
            self.points[k] = keep_p[at];
            self.weights[k] = keep_w[at];
        }
    }

    /// The projected points P = H / w: the curve lies in their convex hull.
    pub fn hull(&self) -> impl Iterator<Item = P> + Clone + '_ {
        (0..=self.degree).map(|k| {
            if self.rational {
                self.points[k] * (1.0 / self.weights[k])
            } else {
                self.points[k]
            }
        })
    }

    /// The coefficients of a numerator of the derivative, without constant positive factors: not rational P_{k+1} −
    /// P_k (degree − 1); rational w · H′ − w′ · H of degree 2 · degree − 1, with the product of Bernstein polynomials.
    /// The derivative is a sum of them with non-negative weights times a positive factor.
    pub fn derivative_coefficients(&self) -> ([P; SEGMENT_CAPACITY], usize) {
        let a = self.degree;
        let mut out = [P::ZERO; SEGMENT_CAPACITY];
        if a == 0 {
            return (out, 0);
        }
        if !self.rational {
            for (slot, w) in out.iter_mut().zip(self.points[..=a].windows(2)) {
                *slot = w[1] - w[0];
            }
            return (out, a);
        }
        // w (degree a) times H′ (degree a − 1) minus w′ (degree a − 1) times H (degree a): degree 2a − 1.
        let n = 2 * a - 1;
        for i in 0..=a {
            for j in 0..a {
                let factor = binomial(a, i) * binomial(a - 1, j) / binomial(n, i + j);
                let h_prime = self.points[j + 1] - self.points[j];
                let w_prime = self.weights[j + 1] - self.weights[j];
                out[i + j] = out[i + j] + (h_prime * self.weights[i] - self.points[i] * w_prime) * factor;
            }
        }
        (out, n + 1)
    }
}

/// A piece of a surface in Bernstein form over a rectangle of (u, v).
///
/// Invariant: (degree_u + 1)(degree_v + 1) ≤ [`PATCH_CAPACITY`] places are used, row by row as the control points of
/// a NURBS surface (index i · (degree_v + 1) + j, i in u); all weights are positive; rational points are homogeneous.
/// Established by its creators.
///
/// # Cost
/// 144 points and weights on the stack, about 4.6 KB.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub(crate) degree_u: usize,
    pub(crate) degree_v: usize,
    pub(crate) region: Box2,
    pub(crate) points: [Vec3; PATCH_CAPACITY],
    pub(crate) weights: [f64; PATCH_CAPACITY],
    pub(crate) rational: bool,
}

impl Patch {
    /// An empty patch of the given degrees over `region`, to be filled by its creator.
    ///
    /// # Preconditions
    /// (degree_u + 1)(degree_v + 1) ≤ [`PATCH_CAPACITY`].
    pub(crate) fn new(degree_u: usize, degree_v: usize, region: Box2, rational: bool) -> Patch {
        assert!(
            (degree_u + 1) * (degree_v + 1) <= PATCH_CAPACITY,
            "a patch of degree ({degree_u}, {degree_v}) does not fit {PATCH_CAPACITY} places"
        );
        Patch {
            degree_u,
            degree_v,
            region,
            points: [Vec3::ZERO; PATCH_CAPACITY],
            weights: [1.0; PATCH_CAPACITY],
            rational,
        }
    }

    /// The index of the coefficient (i, j).
    pub(crate) fn index(&self, i: usize, j: usize) -> usize {
        i * (self.degree_v + 1) + j
    }

    /// The column j (all i) as a segment in u.
    fn column(&self, j: usize) -> Segment<Vec3> {
        let mut s = Segment::empty(self.degree_u, self.region.min.x, self.region.max.x, self.rational);
        for i in 0..=self.degree_u {
            s.points[i] = self.points[self.index(i, j)];
            s.weights[i] = self.weights[self.index(i, j)];
        }
        s
    }

    /// The row i (all j) as a segment in v.
    fn row(&self, i: usize) -> Segment<Vec3> {
        let mut s = Segment::empty(self.degree_v, self.region.min.y, self.region.max.y, self.rational);
        for j in 0..=self.degree_v {
            s.points[j] = self.points[self.index(i, j)];
            s.weights[j] = self.weights[self.index(i, j)];
        }
        s
    }

    /// The same piece over `part` ⊆ `region`, with de Casteljau first in u, then in v.
    pub fn subdivided(&self, part: Box2) -> Patch {
        let mut out = *self;
        out.region = part;
        for j in 0..=self.degree_v {
            let c = self.column(j).subdivided(part.min.x, part.max.x);
            for i in 0..=self.degree_u {
                let k = out.index(i, j);
                out.points[k] = c.points[i];
                out.weights[k] = c.weights[i];
            }
        }
        let tmp = out;
        for i in 0..=self.degree_u {
            let r = tmp.row(i).subdivided(part.min.y, part.max.y);
            for j in 0..=self.degree_v {
                let k = out.index(i, j);
                out.points[k] = r.points[j];
                out.weights[k] = r.weights[j];
            }
        }
        out
    }

    /// The projected points H / w: the piece lies in their convex hull.
    pub fn hull(&self) -> impl Iterator<Item = Vec3> + Clone + '_ {
        let n = (self.degree_u + 1) * (self.degree_v + 1);
        (0..n).map(|k| {
            if self.rational {
                self.points[k] * (1.0 / self.weights[k])
            } else {
                self.points[k]
            }
        })
    }

    /// The Bernstein coefficients of the numerator of the normal, without constant positive factors: not rational
    /// Ñ = S_u × S_v of degree (2a − 1, 2b − 1); rational Ñ = w · (H_u × H_v) − w_v · (H_u × H) − w_u · (H × H_v) of
    /// degree (3a − 1, 3b − 1), which is S_u × S_v times w³. At a pole, on each side whose entry in `poles` (in the
    /// order of [`SurfaceSide`]) is set, the row of coefficients there is zero mathematically; it is set to zero and
    /// the factor t (or 1 − t) is divided out, which lowers the degree in that direction by one and keeps every
    /// direction.
    pub fn normal_coefficients(&self, poles: [bool; 4]) -> NormalBuffer {
        let (a, b) = (self.degree_u, self.degree_v);
        let mut out = NormalBuffer::new(0, 0);
        if a == 0 || b == 0 {
            return out;
        }
        let du = |i: usize, j: usize| self.points[self.index(i + 1, j)] - self.points[self.index(i, j)];
        let dv = |i: usize, j: usize| self.points[self.index(i, j + 1)] - self.points[self.index(i, j)];
        if !self.rational {
            out = NormalBuffer::new(2 * a - 1, 2 * b - 1);
            for i1 in 0..a {
                for i2 in 0..=a {
                    let fu = binomial(a - 1, i1) * binomial(a, i2) / binomial(2 * a - 1, i1 + i2);
                    for j1 in 0..=b {
                        for j2 in 0..b {
                            let fv = binomial(b, j1) * binomial(b - 1, j2) / binomial(2 * b - 1, j1 + j2);
                            let k = out.index(i1 + i2, j1 + j2);
                            out.coefficients[k] = out.coefficients[k] + du(i1, j1).cross(dv(i2, j2)) * (fu * fv);
                        }
                    }
                }
            }
        } else {
            out = NormalBuffer::new(3 * a - 1, 3 * b - 1);
            let w = |i: usize, j: usize| self.weights[self.index(i, j)];
            let h = |i: usize, j: usize| self.points[self.index(i, j)];
            let wu = |i: usize, j: usize| w(i + 1, j) - w(i, j);
            let wv = |i: usize, j: usize| w(i, j + 1) - w(i, j);
            // H_u × H_v: degree (2a − 1, 2b − 1), then times w.
            let pair = Grid::product((a - 1, b), (a, b - 1), |i1, j1, i2, j2| du(i1, j1).cross(dv(i2, j2)));
            out.accumulate(&pair, (a, b), w, 1.0);
            // H_u × H: degree (2a − 1, 2b), times w_v of degree (a, b − 1).
            let pair = Grid::product((a - 1, b), (a, b), |i1, j1, i2, j2| du(i1, j1).cross(h(i2, j2)));
            out.accumulate(&pair, (a, b - 1), wv, -1.0);
            // H × H_v: degree (2a, 2b − 1), times w_u of degree (a − 1, b).
            let pair = Grid::product((a, b), (a, b - 1), |i1, j1, i2, j2| h(i1, j1).cross(dv(i2, j2)));
            out.accumulate(&pair, (a - 1, b), wu, -1.0);
        }
        for side in SurfaceSide::ALL {
            if poles[side.index()] {
                out.divide_pole(side);
            }
        }
        out
    }
}

/// A grid of Bernstein coefficients in two directions, the intermediate product of two factors of a rational normal.
struct Grid {
    degree_u: usize,
    degree_v: usize,
    values: [Vec3; PAIR_CAPACITY],
}

impl Grid {
    /// The product of two Bernstein polynomials of the degrees `f` and `g` whose coefficients combine by `pair`
    /// (coefficient (i1, j1) of the first with (i2, j2) of the second): degree f + g.
    fn product(f: (usize, usize), g: (usize, usize), pair: impl Fn(usize, usize, usize, usize) -> Vec3) -> Grid {
        let (nu, nv) = (f.0 + g.0, f.1 + g.1);
        let mut grid = Grid {
            degree_u: nu,
            degree_v: nv,
            values: [Vec3::ZERO; PAIR_CAPACITY],
        };
        for i1 in 0..=f.0 {
            for i2 in 0..=g.0 {
                let fu = binomial(f.0, i1) * binomial(g.0, i2) / binomial(nu, i1 + i2);
                for j1 in 0..=f.1 {
                    for j2 in 0..=g.1 {
                        let fv = binomial(f.1, j1) * binomial(g.1, j2) / binomial(nv, j1 + j2);
                        let k = (i1 + i2) * (nv + 1) + j1 + j2;
                        grid.values[k] = grid.values[k] + pair(i1, j1, i2, j2) * (fu * fv);
                    }
                }
            }
        }
        grid
    }
}

/// The Bernstein coefficients of a numerator of the normal of a patch.
///
/// Invariant: (degree_u + 1)(degree_v + 1) ≤ [`NORMAL_CAPACITY`] places are used, row by row. Established by
/// [`Patch::normal_coefficients`].
///
/// # Cost
/// 1,089 vectors on the stack, about 26 KB.
#[derive(Clone, Copy, Debug)]
pub struct NormalBuffer {
    degree_u: usize,
    degree_v: usize,
    coefficients: [Vec3; NORMAL_CAPACITY],
}

impl NormalBuffer {
    /// Zero coefficients of the given degrees.
    fn new(degree_u: usize, degree_v: usize) -> NormalBuffer {
        assert!(
            (degree_u + 1) * (degree_v + 1) <= NORMAL_CAPACITY,
            "a numerator of the normal of degree ({degree_u}, {degree_v}) does not fit {NORMAL_CAPACITY} places"
        );
        NormalBuffer {
            degree_u,
            degree_v,
            coefficients: [Vec3::ZERO; NORMAL_CAPACITY],
        }
    }

    fn index(&self, i: usize, j: usize) -> usize {
        i * (self.degree_v + 1) + j
    }

    /// Adds `sign` times the product of `grid` with the scalar polynomial of degree `s` and coefficients `scalar`.
    ///
    /// # Preconditions
    /// The degrees of the grid plus `s` are those of the buffer.
    fn accumulate(&mut self, grid: &Grid, s: (usize, usize), scalar: impl Fn(usize, usize) -> f64, sign: f64) {
        assert!(
            grid.degree_u + s.0 == self.degree_u && grid.degree_v + s.1 == self.degree_v,
            "a product of degree ({}, {}) accumulates into a buffer of the same degree",
            grid.degree_u + s.0,
            grid.degree_v + s.1
        );
        for i1 in 0..=grid.degree_u {
            for i2 in 0..=s.0 {
                let fu = binomial(grid.degree_u, i1) * binomial(s.0, i2) / binomial(self.degree_u, i1 + i2);
                for j1 in 0..=grid.degree_v {
                    let g = grid.values[i1 * (grid.degree_v + 1) + j1];
                    for j2 in 0..=s.1 {
                        let fv = binomial(grid.degree_v, j1) * binomial(s.1, j2) / binomial(self.degree_v, j1 + j2);
                        let k = self.index(i1 + i2, j1 + j2);
                        self.coefficients[k] = self.coefficients[k] + g * (scalar(i2, j2) * fu * fv * sign);
                    }
                }
            }
        }
    }

    /// Divides the factor of a pole out: at VMin, with n the degree in v, m_{k, l−1} = n / l · c_{k, l} for l = 1 … n,
    /// because b_l^n(t) = n / l · t · b_{l−1}^{n−1}(t); at VMax m_{k, l} = n / (n − l) · c_{k, l} for l = 0 … n − 1,
    /// because b_l^n(t) = n / (n − l) · (1 − t) · b_l^{n−1}(t); in u likewise.
    fn divide_pole(&mut self, side: SurfaceSide) {
        let (nu, nv) = (self.degree_u, self.degree_v);
        let old = *self;
        let at = |i: usize, j: usize| old.coefficients[i * (nv + 1) + j];
        match side {
            SurfaceSide::VMin | SurfaceSide::VMax => {
                if nv == 0 {
                    return;
                }
                *self = NormalBuffer::new(nu, nv - 1);
                for i in 0..=nu {
                    for l in 0..nv {
                        let v = if side == SurfaceSide::VMin {
                            at(i, l + 1) * (nv as f64 / (l + 1) as f64)
                        } else {
                            at(i, l) * (nv as f64 / (nv - l) as f64)
                        };
                        let k = self.index(i, l);
                        self.coefficients[k] = v;
                    }
                }
            }
            SurfaceSide::UMin | SurfaceSide::UMax => {
                if nu == 0 {
                    return;
                }
                *self = NormalBuffer::new(nu - 1, nv);
                for l in 0..nu {
                    for j in 0..=nv {
                        let v = if side == SurfaceSide::UMin {
                            at(l + 1, j) * (nu as f64 / (l + 1) as f64)
                        } else {
                            at(l, j) * (nu as f64 / (nu - l) as f64)
                        };
                        let k = self.index(l, j);
                        self.coefficients[k] = v;
                    }
                }
            }
        }
    }

    /// The degrees in u and in v.
    pub fn degrees(&self) -> (usize, usize) {
        (self.degree_u, self.degree_v)
    }

    /// The coefficient (i, j).
    ///
    /// # Preconditions
    /// i and j within the degrees.
    pub fn at(&self, i: usize, j: usize) -> Vec3 {
        assert!(
            i <= self.degree_u && j <= self.degree_v,
            "a coefficient within the degrees ({}, {}), got ({i}, {j})",
            self.degree_u,
            self.degree_v
        );
        self.coefficients[self.index(i, j)]
    }

    /// The coefficients in their order.
    pub fn coefficients(&self) -> impl Iterator<Item = Vec3> + Clone + '_ {
        self.coefficients[..(self.degree_u + 1) * (self.degree_v + 1)]
            .iter()
            .copied()
    }

    /// The cone around all coefficients (see [`coefficient_cone`]); no statement where they do not lie within π/2 of
    /// the axis.
    pub fn cone(&self) -> NormalCone {
        cone_of(self.coefficients())
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;

    fn cubic() -> Segment<Vec2> {
        Segment::polynomial(
            0.0,
            2.0,
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 2.0),
                Vec2::new(3.0, 2.0),
                Vec2::new(4.0, 0.0),
            ],
        )
    }

    /// The Bernstein form at t by de Casteljau, projected.
    fn eval<P: ControlPoint>(s: &Segment<P>, t: f64) -> P {
        let x = (t - s.t0) / (s.t1 - s.t0);
        let mut d = s.points;
        let mut w = s.weights;
        for level in 1..=s.degree {
            for i in 0..=s.degree - level {
                d[i] = d[i] * (1.0 - x) + d[i + 1] * x;
                w[i] = w[i] * (1.0 - x) + w[i + 1] * x;
            }
        }
        d[0] * (1.0 / w[0])
    }

    #[test]
    fn binomials_are_exact() {
        assert_eq!(binomial(5, 2), 10.0);
        assert_eq!(binomial(32, 16), 601_080_390.0);
        assert_eq!(binomial(3, 4), 0.0);
    }

    #[test]
    fn a_product_in_bernstein_form_is_the_product_of_the_values() {
        let f = [1.0, 3.0, 2.0];
        let g = [Vec2::new(1.0, 0.0), Vec2::new(-1.0, 2.0)];
        let mut out = [Vec2::ZERO; 4];
        bernstein_product(&f, &g, &mut out);
        let fs = Segment::polynomial(0.0, 1.0, &[1.0, 3.0, 2.0]);
        let gs = Segment::polynomial(0.0, 1.0, &g);
        let ps = Segment::polynomial(0.0, 1.0, &out);
        for k in 0..=10 {
            let x = k as f64 / 10.0;
            assert!((eval(&ps, x) - eval(&gs, x) * eval(&fs, x)).length() < 1e-14);
        }
    }

    #[test]
    fn a_subdivided_segment_is_the_same_curve() {
        let s = cubic();
        let part = s.subdivided(0.5, 1.5);
        for k in 0..=10 {
            let t = 0.5 + k as f64 * 0.1;
            assert!((eval(&part, t) - eval(&s, t)).length() < 1e-14);
        }
        assert!(part.hull().all(|p| (0.0..=4.0).contains(&p.x)));
    }

    #[test]
    fn a_rational_quarter_circle_keeps_its_points_when_subdivided() {
        let r = std::f64::consts::FRAC_1_SQRT_2;
        let mut s = Segment::polynomial(0.0, 1.0, &[Vec2::new(1.0, 0.0), Vec2::new(r, r), Vec2::new(0.0, 1.0)]);
        s.rational = true;
        s.weights[1] = r;
        let part = s.subdivided(0.25, 0.8);
        for k in 0..=10 {
            let t = 0.25 + k as f64 * 0.055;
            let p = eval(&part, t);
            assert!((p.length() - 1.0).abs() < 1e-14, "on the circle at {t}");
            assert!((p - eval(&s, t)).length() < 1e-14);
        }
        // The derivative of a circle never vanishes: its numerator lies in a cone below π/2 over a quarter.
        let (d, n) = s.derivative_coefficients();
        assert_eq!(n, 4);
        assert!(coefficient_cone(d[..n].iter().copied()).is_some());
    }

    #[test]
    fn the_derivative_coefficients_bound_the_derivative() {
        let s = cubic();
        let (d, n) = s.derivative_coefficients();
        let (axis, half) = coefficient_cone(d[..n].iter().copied()).expect("a regular piece");
        let h = 1e-6;
        for k in 0..=10 {
            let t = k as f64 * 0.2;
            let tangent = eval(&s, (t + h).min(2.0)) - eval(&s, (t - h).max(0.0));
            let angle = acos(axis.dot(tangent) / tangent.length());
            assert!(angle <= half + 1e-6, "{angle} > {half} at {t}");
        }
        // A cusp has no cone.
        let cusp = Segment::polynomial(
            0.0,
            1.0,
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(1.0, 1.0),
                Vec2::new(0.0, 1.0),
                Vec2::new(1.0, 0.0),
            ],
        );
        let (d, n) = cusp.derivative_coefficients();
        assert_eq!(coefficient_cone(d[..n].iter().copied()), None);
    }
}
