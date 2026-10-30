//! The two stages of the derivatives of the solver.
//!
//! **Stage 1**, once per kind of entity: the quantities an equation uses (a point, the direction of a line, the
//! centre and the radius of a circle or an arc) with their derivatives by the unknowns, as [`Scalar`] and [`Planar`].
//! **Stage 2**, once per constraint: the residual as a function of these quantities with its partial derivatives by
//! them, written by the formulas of this module and the equations of the system. The row of the Jacobian is the
//! product of both, accumulated by [`RowRef`] at the columns of the unknowns. A new kind of entity costs a stage 1, a
//! new constraint a stage 2, and combinations cost nothing.
//!
//! Every derivative is written out by hand; there are no difference quotients and no dual numbers. The tests check
//! the assembled rows against central difference quotients.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Matrix, Vec2, Vector, compare_exact, sqrt};

use pm_geometry::representative_from;

use crate::LENGTH_GUARD;

/// Most unknowns a quantity of stage 1 depends on: the radius of an arc depends on its centre and its start, two
/// coordinates each. Quantities live on the stack, so the capacity is fixed.
const GRAD_CAPACITY: usize = 4;

/// The derivative of a quantity by the unknowns: a short sparse row, on the stack.
///
/// Invariant: the first `len` columns are distinct. Established by the constructors and kept by
/// [`Grad::add_scaled`].
///
/// # Cost
/// 72 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Grad {
    len: usize,
    columns: [usize; GRAD_CAPACITY],
    values: [f64; GRAD_CAPACITY],
}

impl Grad {
    /// The derivative of the unknown in `column` by itself: 1 at that column.
    pub(crate) fn unit(column: usize) -> Grad {
        let mut g = Grad {
            len: 1,
            columns: [0; GRAD_CAPACITY],
            values: [0.0; GRAD_CAPACITY],
        };
        g.columns[0] = column;
        g.values[0] = 1.0;
        g
    }

    /// No dependence on any unknown.
    pub(crate) fn zero() -> Grad {
        Grad {
            len: 0,
            columns: [0; GRAD_CAPACITY],
            values: [0.0; GRAD_CAPACITY],
        }
    }

    /// Adds `factor` times `other`, merging equal columns.
    ///
    /// # Preconditions
    /// The result depends on at most `GRAD_CAPACITY` unknowns.
    pub(crate) fn add_scaled(&mut self, factor: f64, other: &Grad) {
        for k in 0..other.len {
            let column = other.columns[k];
            match (0..self.len).find(|&i| self.columns[i] == column) {
                Some(i) => self.values[i] += factor * other.values[k],
                None => {
                    assert!(
                        self.len < GRAD_CAPACITY,
                        "a quantity of an entity depends on at most four unknowns"
                    );
                    self.columns[self.len] = column;
                    self.values[self.len] = factor * other.values[k];
                    self.len += 1;
                }
            }
        }
    }

    /// `a·x + b·y`.
    fn combined(a: f64, x: &Grad, b: f64, y: &Grad) -> Grad {
        let mut g = Grad::zero();
        g.add_scaled(a, x);
        g.add_scaled(b, y);
        g
    }
}

/// A scalar quantity with its derivative by the unknowns.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Scalar {
    /// The value.
    pub(crate) value: f64,
    /// The derivative.
    pub(crate) grad: Grad,
}

impl Scalar {
    /// The unknown in `column` itself, e.g. the radius of a circle.
    pub(crate) fn column(x: &[f64], column: usize) -> Scalar {
        Scalar {
            value: x[column],
            grad: Grad::unit(column),
        }
    }
}

/// A vector quantity in the plane of the sketch with the derivatives of both coordinates by the unknowns.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Planar {
    /// The value.
    pub(crate) value: Vec2,
    /// The derivative of the x coordinate.
    pub(crate) x: Grad,
    /// The derivative of the y coordinate.
    pub(crate) y: Grad,
}

impl Planar {
    /// The point whose x coordinate is the unknown in `column` and whose y coordinate is the next.
    pub(crate) fn point(x: &[f64], column: usize) -> Planar {
        Planar {
            value: Vec2::new(x[column], x[column + 1]),
            x: Grad::unit(column),
            y: Grad::unit(column + 1),
        }
    }

    /// A constant vector, e.g. the position a fixed point stays at.
    pub(crate) fn constant(value: Vec2) -> Planar {
        Planar {
            value,
            x: Grad::zero(),
            y: Grad::zero(),
        }
    }

    /// `self − other`.
    pub(crate) fn minus(&self, other: &Planar) -> Planar {
        Planar {
            value: self.value - other.value,
            x: Grad::combined(1.0, &self.x, -1.0, &other.x),
            y: Grad::combined(1.0, &self.y, -1.0, &other.y),
        }
    }

    /// `(self + other) / 2`.
    pub(crate) fn midpoint(&self, other: &Planar) -> Planar {
        Planar {
            value: (self.value + other.value) * 0.5,
            x: Grad::combined(0.5, &self.x, 0.5, &other.x),
            y: Grad::combined(0.5, &self.y, 0.5, &other.y),
        }
    }

    /// The length |v|, with the derivative v / (|v| + [`LENGTH_GUARD`]).
    pub(crate) fn length(&self) -> Scalar {
        let (n, dn) = length(self.value);
        Scalar {
            value: n,
            grad: Grad::combined(dn.x, &self.x, dn.y, &self.y),
        }
    }
}

/// The residuals and the Jacobian of a system, written row by row.
pub(crate) struct Rows<'a> {
    residuals: &'a mut Vector,
    jacobian: &'a mut Matrix,
    next: usize,
}

impl<'a> Rows<'a> {
    /// Writes into `residuals` and `jacobian` from row 0 on.
    ///
    /// # Preconditions
    /// The Jacobian is zero and has as many rows as `residuals` has entries.
    pub(crate) fn new(residuals: &'a mut Vector, jacobian: &'a mut Matrix) -> Rows<'a> {
        assert_eq!(residuals.len(), jacobian.rows(), "one row of the Jacobian per residual");
        Rows {
            residuals,
            jacobian,
            next: 0,
        }
    }

    /// The number of rows written.
    pub(crate) fn written(&self) -> usize {
        self.next
    }

    /// Starts the next row with its residual; its derivatives are added through the returned reference.
    ///
    /// # Preconditions
    /// A row is left.
    pub(crate) fn row(&mut self, value: f64) -> RowRef<'_> {
        let row = self.next;
        self.residuals[row] = value;
        self.next += 1;
        RowRef {
            jacobian: self.jacobian,
            row,
        }
    }
}

/// One row of the Jacobian: the chain rule adds the partial derivative by a quantity times its derivative by the
/// unknowns.
pub(crate) struct RowRef<'a> {
    jacobian: &'a mut Matrix,
    row: usize,
}

impl RowRef<'_> {
    /// Adds `factor` times the derivative `g`.
    pub(crate) fn grad(&mut self, factor: f64, g: &Grad) -> &mut Self {
        for k in 0..g.len {
            self.jacobian[(self.row, g.columns[k])] += factor * g.values[k];
        }
        self
    }

    /// Adds `factor` times the derivative of the scalar `q`.
    pub(crate) fn scalar(&mut self, factor: f64, q: &Scalar) -> &mut Self {
        self.grad(factor, &q.grad)
    }

    /// Adds the derivative of the residual by the vector `q` (`d`, one entry per coordinate) times the derivative of
    /// `q`.
    pub(crate) fn planar(&mut self, d: Vec2, q: &Planar) -> &mut Self {
        self.grad(d.x, &q.x);
        self.grad(d.y, &q.y)
    }
}

/// 1 / (`length` + [`LENGTH_GUARD`]): every division by a length goes through here, so it stays finite.
pub(crate) fn guarded_inverse(length: f64) -> f64 {
    1.0 / (length + LENGTH_GUARD)
}

/// |v| and its derivative v / (|v| + [`LENGTH_GUARD`]).
pub(crate) fn length(v: Vec2) -> (f64, Vec2) {
    let n = v.length();
    (n, v * guarded_inverse(n))
}

/// r = cross(a, b) / |b|: the signed distance of the tip of `a` from the straight line along `b`, in mm. Returns r
/// and its derivatives by `a` and by `b`.
pub(crate) fn cross_over_length(a: Vec2, b: Vec2) -> (f64, Vec2, Vec2) {
    let (n, _) = length(b);
    let k = guarded_inverse(n);
    let c = a.cross(b);
    let da = -b.perpendicular() * k;
    let db = a.perpendicular() * k - b * (c * k * k * k);
    (c * k, da, db)
}

/// r = dot(a, b) / |b|: the length of `a` along `b`, in mm. Returns r and its derivatives by `a` and by `b`.
pub(crate) fn dot_over_length(a: Vec2, b: Vec2) -> (f64, Vec2, Vec2) {
    let (n, _) = length(b);
    let k = guarded_inverse(n);
    let d = a.dot(b);
    let da = b * k;
    let db = a * k - b * (d * k * k * k);
    (d * k, da, db)
}

/// The residual of a point on an ellipse, in mm: b · (s − 1) with s² = (x/a)² + (y/b)², where `p` is the point
/// relative to the centre, `u` the semi-axis of length a, `b` the length of the other semi-axis (taken as
/// perpendicular), and x, y the coordinates of `p` along and across `u`. On a circle (a = b) it is the distance from
/// the circle; elsewhere it vanishes on the ellipse with a gradient that does not. Returns the residual and its
/// derivatives by `p`, by `u` and by `b`.
///
/// With X = p · u, Y = p · u⊥ and a² = u · u it is s² = X² / a⁴ + Y² / (a² b²), whose derivatives by X, Y, a² and b
/// follow the chain rule; dX/dp = u, dY/dp = u⊥, dX/du = p, dY/du = −p⊥, da²/du = 2u. Divisions by s are guarded as
/// lengths, s · b.
pub(crate) fn on_ellipse(p: Vec2, u: Vec2, b: f64) -> (f64, Vec2, Vec2, f64) {
    let (x, y) = (p.dot(u), p.dot(u.perpendicular()));
    let a2 = u.dot(u);
    let (a4, b2) = (a2 * a2, b * b);
    let q = x * x / a4 + y * y / (a2 * b2);
    let s = sqrt(q);
    let (dq_dx, dq_dy) = (2.0 * x / a4, 2.0 * y / (a2 * b2));
    let dq_da2 = -2.0 * x * x / (a4 * a2) - y * y / (a4 * b2);
    let dq_db = -2.0 * y * y / (a2 * b2 * b);
    // dR/dq = b / (2 s) = b² / (2 s b), guarded at the centre.
    let dr_dq = 0.5 * b2 * guarded_inverse(s * b);
    let dp = (u * dq_dx + u.perpendicular() * dq_dy) * dr_dq;
    let du = (p * dq_dx - p.perpendicular() * dq_dy + u * (2.0 * dq_da2)) * dr_dq;
    let db = (s - 1.0) + dr_dq * dq_db;
    (b * (s - 1.0), dp, du, db)
}

/// The angle from the direction of `a` to that of `b`, counterclockwise, in (−π, π], with its derivatives by `a` and
/// by `b`: (−a.y, a.x) / |a|² turns the angle of `a`, so the angle between them falls by it.
pub(crate) fn angle_between(a: Vec2, b: Vec2) -> (f64, Vec2, Vec2) {
    let angle = a.angle(b);
    let ka = guarded_inverse(length(a).0);
    let kb = guarded_inverse(length(b).0);
    let da = -a.perpendicular() * (ka * ka);
    let db = b.perpendicular() * (kb * kb);
    (angle, da, db)
}

/// An angle in (−π, π] as an opening angle in [0, 2π).
pub(crate) fn opening(angle: f64) -> f64 {
    representative_from(angle, 0.0, TAU)
}

/// The turn of an arc from `start` through `mid` to `end`: (mid − start) × (end − mid), positive if it runs
/// counterclockwise, 0 if the three points lie on a line.
pub(crate) fn arc_turn(start: Vec2, mid: Vec2, end: Vec2) -> f64 {
    (mid - start).cross(end - mid)
}

/// Whether an arc from `start` through `mid` to `end` runs counterclockwise: its [`arc_turn`] is positive.
///
/// The sense as a branch of the equations and of a measured dimension, taken from the positions as they stand, not a
/// decision about the arc as a curve: an arc whose points lie on a line within the linear resolution has no curve
/// (`placed_curve`), and for it both senses lie equally near; the convention is clockwise.
pub(crate) fn arc_counterclockwise(start: Vec2, mid: Vec2, end: Vec2) -> bool {
    compare_exact(
        arc_turn(start, mid, end),
        0.0,
        "the sense of an arc as a branch, from its positions as they stand: on a straight arc both senses lie \
         equally near, and clockwise is the convention",
    ) == Ordering::Greater
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_turn_of_an_arc_tells_its_sense() {
        let (s, e) = (Vec2::new(1.0, 0.0), Vec2::new(-1.0, 0.0));
        assert!(arc_turn(s, Vec2::new(0.0, 1.0), e) > 0.0);
        assert!(arc_counterclockwise(s, Vec2::new(0.0, 1.0), e));
        assert!(arc_turn(s, Vec2::new(0.0, -1.0), e) < 0.0);
        assert!(!arc_counterclockwise(s, Vec2::new(0.0, -1.0), e));
        assert_eq!(arc_turn(s, Vec2::ZERO, e), 0.0);
    }

    /// Central difference quotient of `f` by the coordinates of `v`.
    fn numeric(f: impl Fn(Vec2) -> f64, v: Vec2) -> Vec2 {
        let h = 1e-6;
        Vec2::new(
            (f(Vec2::new(v.x + h, v.y)) - f(Vec2::new(v.x - h, v.y))) / (2.0 * h),
            (f(Vec2::new(v.x, v.y + h)) - f(Vec2::new(v.x, v.y - h))) / (2.0 * h),
        )
    }

    fn close(a: Vec2, b: Vec2) -> bool {
        (a - b).length() <= 1e-7 * (1.0 + b.length())
    }

    #[test]
    fn the_formulas_of_stage_two_match_difference_quotients() {
        let a = Vec2::new(1.3, -0.4);
        let b = Vec2::new(-0.7, 2.1);
        for f in [cross_over_length, dot_over_length, angle_between] {
            let (_, da, db) = f(a, b);
            assert!(close(da, numeric(|v| f(v, b).0, a)));
            assert!(close(db, numeric(|v| f(a, v).0, b)));
        }
        let (n, dn) = length(a);
        assert!((n - a.length()).abs() < 1e-15);
        assert!(close(dn, numeric(|v| v.length(), a)));
    }

    #[test]
    fn quantities_carry_their_derivatives() {
        let x = [1.0, 2.0, 4.0, 6.0];
        let p = Planar::point(&x, 0);
        let q = Planar::point(&x, 2);
        let d = q.minus(&p);
        assert_eq!(d.value, Vec2::new(3.0, 4.0));
        let l = d.length();
        assert_eq!(l.value, 5.0);
        let mut r = Vector::zeros(1);
        let mut j = Matrix::zeros(1, 4);
        let mut rows = Rows::new(&mut r, &mut j);
        rows.row(l.value).scalar(1.0, &l);
        assert_eq!(rows.written(), 1);
        let expected = [-0.6, -0.8, 0.6, 0.8];
        for (c, e) in expected.iter().enumerate() {
            assert!((j[(0, c)] - e).abs() < 1e-12);
        }
        let m = p.midpoint(&q);
        assert_eq!(m.value, Vec2::new(2.5, 4.0));
        assert_eq!(Planar::constant(Vec2::new(1.0, 1.0)).x.len, 0);
        assert_eq!(Scalar::column(&x, 3).value, 6.0);
    }

    #[test]
    #[should_panic(expected = "at most four unknowns")]
    fn a_quantity_of_more_than_four_unknowns_is_a_bug() {
        let mut g = Grad::zero();
        for c in 0..5 {
            g.add_scaled(1.0, &Grad::unit(c));
        }
    }
}
