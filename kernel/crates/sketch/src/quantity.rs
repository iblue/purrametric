//! The two stages of the derivatives of the solver.
//!
//! **Stage 1**, once per kind of entity: the quantities an equation uses (a point, the direction of a line, the
//! centre and the radius of a circle or an arc) with their derivatives by the unknowns, as [`Scalar`] and [`Spatial`].
//! A vector quantity always has three components; in a planar sketch its z component is 0 and depends on no unknown,
//! so the formulas of three components give the planar values bit for bit (a sum with z·z′ = 0 adds nothing).
//! **Stage 2**, once per constraint: the residual as a function of these quantities with its partial derivatives by
//! them, written by the formulas of this module and the equations of the system. The row of the Jacobian is the
//! product of both, accumulated by [`RowRef`] at the columns of the unknowns. A new kind of entity costs a stage 1, a
//! new constraint a stage 2, and combinations cost nothing.
//!
//! Every derivative is written out by hand; there are no difference quotients and no dual numbers. The tests check
//! the assembled rows against central difference quotients.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Matrix, Vec2, Vec3, Vector, atan2, classify, compare_exact, sqrt};

use pm_geometry::representative_from;

use crate::LENGTH_GUARD;

/// Most unknowns a quantity of stage 1 depends on: the radius of an arc depends on its centre and its start, three
/// coordinates each in a spatial sketch. Quantities live on the stack, so the capacity is fixed.
const GRAD_CAPACITY: usize = 6;

/// The derivative of a quantity by the unknowns: a short sparse row, on the stack.
///
/// Invariant: the first `len` columns are distinct. Established by the constructors and kept by
/// [`Grad::add_scaled`].
///
/// # Cost
/// 104 bytes, `Copy`, no heap.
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
                        "a quantity of an entity depends on at most six unknowns"
                    );
                    self.columns[self.len] = column;
                    self.values[self.len] = factor * other.values[k];
                    self.len += 1;
                }
            }
        }
    }

    /// `a·x`.
    fn scaled(a: f64, x: &Grad) -> Grad {
        let mut g = Grad::zero();
        g.add_scaled(a, x);
        g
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

    /// A constant, e.g. the radius of a circle of a solved sketch that a dimension measures.
    pub(crate) fn constant(value: f64) -> Scalar {
        Scalar {
            value,
            grad: Grad::zero(),
        }
    }
}

/// A coordinate axis of the frame of the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    /// The three axes in their order.
    pub(crate) const ALL: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];

    /// The index of the component of a vector along the axis: 0 for x, 1 for y, 2 for z.
    pub(crate) fn index(self) -> usize {
        match self {
            Axis::X => 0,
            Axis::Y => 1,
            Axis::Z => 2,
        }
    }

    /// The unit vector along the axis.
    pub(crate) fn unit(self) -> Vec3 {
        match self {
            Axis::X => Vec3::X,
            Axis::Y => Vec3::Y,
            Axis::Z => Vec3::Z,
        }
    }
}

/// A vector quantity in the coordinates of the sketch with the derivatives of its three components by the unknowns.
///
/// Invariant: in a planar sketch the z component is 0 and `z` is empty. Established by the constructors, kept by the
/// operations, which combine components only with the same component.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Spatial {
    /// The value.
    pub(crate) value: Vec3,
    /// The derivative of the x component.
    pub(crate) x: Grad,
    /// The derivative of the y component.
    pub(crate) y: Grad,
    /// The derivative of the z component.
    pub(crate) z: Grad,
}

impl Spatial {
    /// The point whose coordinates are the `dimension` unknowns from `column` on, x first; in two dimensions its z is
    /// 0 and no unknown.
    ///
    /// # Preconditions
    /// `dimension` is 2 or 3.
    pub(crate) fn point(x: &[f64], column: usize, dimension: usize) -> Spatial {
        let (z, dz) = match dimension {
            2 => (0.0, Grad::zero()),
            3 => (x[column + 2], Grad::unit(column + 2)),
            _ => panic!("a sketch has two or three dimensions, not {dimension}"),
        };
        Spatial {
            value: Vec3::new(x[column], x[column + 1], z),
            x: Grad::unit(column),
            y: Grad::unit(column + 1),
            z: dz,
        }
    }

    /// A constant vector, e.g. the position a fixed point stays at.
    pub(crate) fn constant(value: Vec3) -> Spatial {
        Spatial {
            value,
            x: Grad::zero(),
            y: Grad::zero(),
            z: Grad::zero(),
        }
    }

    /// The derivative of the component along `axis`.
    pub(crate) fn grad(&self, axis: Axis) -> &Grad {
        match axis {
            Axis::X => &self.x,
            Axis::Y => &self.y,
            Axis::Z => &self.z,
        }
    }

    /// `self − other`.
    pub(crate) fn minus(&self, other: &Spatial) -> Spatial {
        Spatial {
            value: self.value - other.value,
            x: Grad::combined(1.0, &self.x, -1.0, &other.x),
            y: Grad::combined(1.0, &self.y, -1.0, &other.y),
            z: Grad::combined(1.0, &self.z, -1.0, &other.z),
        }
    }

    /// `(self + other) / 2`.
    pub(crate) fn midpoint(&self, other: &Spatial) -> Spatial {
        Spatial {
            value: (self.value + other.value) * 0.5,
            x: Grad::combined(0.5, &self.x, 0.5, &other.x),
            y: Grad::combined(0.5, &self.y, 0.5, &other.y),
            z: Grad::combined(0.5, &self.z, 0.5, &other.z),
        }
    }

    /// The length |v|, with the derivative v / (|v| + [`LENGTH_GUARD`]).
    pub(crate) fn length(&self) -> Scalar {
        let (n, dn) = length(self.value);
        let mut grad = Grad::combined(dn.x, &self.x, dn.y, &self.y);
        grad.add_scaled(dn.z, &self.z);
        Scalar { value: n, grad }
    }

    /// The scalar product with the constant vector `v`.
    pub(crate) fn dot(&self, v: Vec3) -> Scalar {
        let mut grad = Grad::combined(v.x, &self.x, v.y, &self.y);
        grad.add_scaled(v.z, &self.z);
        Scalar {
            value: self.value.dot(v),
            grad,
        }
    }

    /// The vector `value` that a scalar s carries along while s follows this vector: `value` changes by `rate` per unit
    /// of s, and s by `gradient` per unit of this vector, so that the derivative of the result is `rate` ⊗ `gradient`
    /// times that of this vector. E.g. the tangent of a curve at the foot of a point: `rate` is its change per
    /// parameter of the curve, `gradient` that of the parameter of the foot with the point.
    ///
    /// Where this vector has no unknown in z (a point of a planar sketch), the result has none either: its z is that
    /// of `value`, a constant.
    pub(crate) fn carried(&self, value: Vec3, rate: Vec3, gradient: Vec3) -> Spatial {
        let s = self.dot(gradient).grad;
        let component = |axis: Axis| Grad::scaled(rate[axis.index()], &s);
        Spatial {
            value,
            x: component(Axis::X),
            y: component(Axis::Y),
            z: match self.z.len {
                0 => Grad::zero(),
                _ => component(Axis::Z),
            },
        }
    }

    /// This point with its component along `axis` taken from `other`: the end of the segment along the axis from this
    /// point to the line (in space the plane) through `other` across the axis.
    pub(crate) fn with_component(&self, axis: Axis, other: &Spatial) -> Spatial {
        let mut point = *self;
        match axis {
            Axis::X => (point.value.x, point.x) = (other.value.x, other.x),
            Axis::Y => (point.value.y, point.y) = (other.value.y, other.y),
            Axis::Z => (point.value.z, point.z) = (other.value.z, other.z),
        }
        point
    }

    /// The foot of this point on the straight line through `start` along `direction`: start + λ·direction with λ =
    /// (p − start) · d / |d|², whose derivative is (d · dq + (q − 2λ·d) · dd) / |d|² for q = p − start and d the
    /// direction; the division by |d|² is guarded as one by the square of a length, so that a line whose ends meet has
    /// its foot at its start.
    ///
    /// # Preconditions
    /// The three lie in the plane (their z is 0 and no unknown): there the foot depends on at most the six unknowns
    /// of a point and a line, as many as a quantity holds.
    pub(crate) fn foot_on(&self, start: &Spatial, direction: &Spatial) -> Spatial {
        let q = self.minus(start);
        let d = direction.value;
        let k = guarded_inverse(d.length());
        let k2 = k * k;
        let lambda = foot_fraction(q.value, d);
        let toward = (q.value - d * (2.0 * lambda)) * k2;
        let mut by = Grad::zero();
        for axis in [Axis::X, Axis::Y] {
            let i = axis.index();
            by.add_scaled(d[i] * k2, q.grad(axis));
            by.add_scaled(toward[i], direction.grad(axis));
        }
        let component = |axis: Axis| {
            let i = axis.index();
            let mut g = Grad::combined(1.0, start.grad(axis), lambda, direction.grad(axis));
            g.add_scaled(d[i], &by);
            g
        };
        Spatial {
            value: start.value + d * lambda,
            x: component(Axis::X),
            y: component(Axis::Y),
            z: Grad::zero(),
        }
    }
}

/// The fraction λ of `direction` at which the foot of the point `start` + `q` lies on the straight line through `start`
/// along `direction`: q · d / |d|², the division guarded as one by the square of a length, so that a line whose ends
/// meet has its foot at its start. The one formula of the foot, which [`Spatial::foot_on`] differentiates and
/// [`foot_point`] places.
pub(crate) fn foot_fraction(q: Vec3, direction: Vec3) -> f64 {
    let k = guarded_inverse(direction.length());
    q.dot(direction) * k * k
}

/// The foot of `p` on the straight line through `start` along `direction`, in the plane or in space
/// ([`foot_fraction`]).
pub(crate) fn foot_point(p: Vec3, start: Vec3, direction: Vec3) -> Vec3 {
    start + direction * foot_fraction(p - start, direction)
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

    /// Adds the derivative of the residual by the vector `q` (`d`, one entry per component) times the derivative of
    /// `q`.
    pub(crate) fn spatial(&mut self, d: Vec3, q: &Spatial) -> &mut Self {
        self.grad(d.x, &q.x);
        self.grad(d.y, &q.y);
        self.grad(d.z, &q.z)
    }

    /// Adds the derivative of the residual by the x and y components of `q` (`d`) times their derivatives: for the
    /// formulas that exist only in the plane, whose `q` has no z.
    pub(crate) fn planar(&mut self, d: Vec2, q: &Spatial) -> &mut Self {
        self.grad(d.x, &q.x);
        self.grad(d.y, &q.y)
    }
}

/// 1 / (`length` + [`LENGTH_GUARD`]): every division by a length goes through here, so it stays finite.
pub(crate) fn guarded_inverse(length: f64) -> f64 {
    1.0 / (length + LENGTH_GUARD)
}

/// |v| and its derivative v / (|v| + [`LENGTH_GUARD`]).
pub(crate) fn length(v: Vec3) -> (f64, Vec3) {
    let n = v.length();
    (n, v * guarded_inverse(n))
}

/// a × b / (|a| |b|): across both `a` and `b`, as long as the sine of the angle between them.
pub(crate) fn sine(a: Vec3, b: Vec3) -> Vec3 {
    a.cross(b) * (guarded_inverse(a.length()) * guarded_inverse(b.length()))
}

/// r = e · (a × b) / (|a| |b|) for the unit vector `e`, a component of [`sine`], and its derivatives by `a` and by `b`.
pub(crate) fn sine_along(a: Vec3, b: Vec3, e: Vec3) -> (f64, Vec3, Vec3) {
    let (ka, kb) = (guarded_inverse(a.length()), guarded_inverse(b.length()));
    let ec = e.dot(a.cross(b));
    let k = ka * kb;
    (
        ec * k,
        b.cross(e) * k - a * (ec * k * ka * ka),
        e.cross(a) * k - b * (ec * k * kb * kb),
    )
}

/// The curvature binormal κB = (c₁ × c₂) / |c₁|³ of a curve whose first two derivatives by its parameter are `c1`
/// and `c2`: the curvature vector κN turned by a quarter turn about the tangent, of the length of the curvature, in
/// 1/mm. In the plane z = 0 it lies along z with the signed curvature, positive where the curve turns counterclockwise.
/// It changes its sign with the sense of travel.
pub(crate) fn binormal_curvature(c1: Vec3, c2: Vec3) -> Vec3 {
    let k = guarded_inverse(c1.length());
    c1.cross(c2) * (k * k * k)
}

/// r = e · κB ([`binormal_curvature`]) for the unit vector `e`, and its derivatives by `c1` and by `c2`.
pub(crate) fn binormal_curvature_along(c1: Vec3, c2: Vec3, e: Vec3) -> (f64, Vec3, Vec3) {
    let k = guarded_inverse(c1.length());
    let (k3, eb) = (k * k * k, e.dot(c1.cross(c2)));
    (
        e.dot(binormal_curvature(c1, c2)),
        c2.cross(e) * k3 - c1 * (3.0 * eb * k3 * k * k),
        e.cross(c1) * k3,
    )
}

/// The change of the curvature binormal along the curve, d(κB)/ds = (c₁ × c₃) / |c₁|⁴ − 3 (c₁ · c₂)(c₁ × c₂) / |c₁|⁶
/// for the first three derivatives `c1`, `c2`, `c3` by its parameter: the components of d(κN)/ds across the tangent,
/// (κ′ N + κτ B), turned by a quarter turn about it, in 1/mm². It keeps its sign with the sense of travel.
pub(crate) fn binormal_curvature_change(c1: Vec3, c2: Vec3, c3: Vec3) -> Vec3 {
    let k = guarded_inverse(c1.length());
    let k2 = k * k;
    c1.cross(c3) * (k2 * k2) - c1.cross(c2) * (3.0 * c1.dot(c2) * k2 * k2 * k2)
}

/// r = e · d(κB)/ds ([`binormal_curvature_change`]) for the unit vector `e`, and its derivatives by `c1`, `c2` and
/// `c3`.
pub(crate) fn binormal_curvature_change_along(c1: Vec3, c2: Vec3, c3: Vec3, e: Vec3) -> (f64, Vec3, Vec3, Vec3) {
    let k = guarded_inverse(c1.length());
    let k2 = k * k;
    let (k4, k6) = (k2 * k2, k2 * k2 * k2);
    let (ea, eb, a) = (e.dot(c1.cross(c3)), e.dot(c1.cross(c2)), c1.dot(c2));
    let r = e.dot(binormal_curvature_change(c1, c2, c3));
    let d1 = c3.cross(e) * k4
        - c1 * (4.0 * ea * k6)
        - (c2 * (eb * k6) + c2.cross(e) * (a * k6) - c1 * (6.0 * a * eb * k6 * k2)) * 3.0;
    let d2 = (c1 * (eb * k6) + e.cross(c1) * (a * k6)) * -3.0;
    let d3 = e.cross(c1) * k4;
    (r, d1, d2, d3)
}

/// r = (a × b) · e / |b| for the unit vector e of `axis`: a component of the distance of the tip of `a` from the
/// straight line along `b`, in mm. For vectors in the plane z = 0 and the axis z it is the signed distance, positive
/// where the tip lies to the right of `b`. Returns r and its derivatives by `a` and by `b`.
pub(crate) fn cross_over_length(a: Vec3, b: Vec3, axis: Axis) -> (f64, Vec3, Vec3) {
    let (n, _) = length(b);
    let k = guarded_inverse(n);
    // The component of a × b and its derivatives by a and by b, written out per axis.
    let (c, ca, cb) = match axis {
        Axis::X => (
            a.y * b.z - a.z * b.y,
            Vec3::new(0.0, b.z, -b.y),
            Vec3::new(0.0, -a.z, a.y),
        ),
        Axis::Y => (
            a.z * b.x - a.x * b.z,
            Vec3::new(-b.z, 0.0, b.x),
            Vec3::new(a.z, 0.0, -a.x),
        ),
        Axis::Z => (
            a.x * b.y - a.y * b.x,
            Vec3::new(b.y, -b.x, 0.0),
            Vec3::new(-a.y, a.x, 0.0),
        ),
    };
    let da = ca * k;
    let db = cb * k - b * (c * k * k * k);
    (c * k, da, db)
}

/// The directions along which a condition across a direction is measured (a point on a line or on a curve, parallel
/// lines, the continuity of curves): in the plane the one along z of a cross product, in space two that turn with the
/// direction.
///
/// In space these are the directions `first` and `along` × `first` across `along`, the direction where the solve
/// starts, carried to the direction as it is now by the smallest turn between the two. Both and the direction are
/// perpendicular unit vectors wherever the solve turns it, so a vector without a component along the two lies along
/// the direction: the condition holds where both components vanish, and nowhere else. The two change steadily with the
/// direction, but for one that is reversed exactly.
///
/// Invariant: `along` and `first` are perpendicular unit vectors.
///
/// # Cost
/// 48 bytes and a tag, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Across {
    /// In the plane z = 0.
    Plane,
    /// In space.
    Space {
        /// The direction where the solve starts.
        along: Vec3,
        /// A direction across it.
        first: Vec3,
    },
}

/// A component of a vector across a direction: its value and its derivatives by the vector and by the direction.
pub(crate) type Component = (f64, Vec3, Vec3);

impl Across {
    /// The directions across a direction in space that is `along` where the solve starts; across any direction where
    /// `along` has no length.
    pub(crate) fn in_space(along: Vec3) -> Across {
        let along = along.normalized().unwrap_or(Vec3::Z);
        Across::Space {
            along,
            first: along.any_perpendicular(),
        }
    }

    /// The number of components.
    pub(crate) fn count(&self) -> usize {
        match self {
            Across::Plane => 1,
            Across::Space { .. } => 2,
        }
    }

    /// The components across `d` of a vector `v`, e.g. of the way from a line along `d` to a point: in mm for a way in
    /// mm. In the plane positive where `v` leads to the right of `d`.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub(crate) fn offset(&self, v: Vec3, d: Vec3) -> impl Iterator<Item = Component> {
        let components = match *self {
            Across::Plane => [cross_over_length(v, d, Axis::Z); 2],
            Across::Space { along, first } => components_across(v, d, along, first),
        };
        components.into_iter().take(self.count())
    }

    /// The components of a vector `w` that stands across `d`, a cross product with it as of tangents or of a curvature
    /// binormal: in the plane the one along z.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub(crate) fn turn(&self, w: Vec3, d: Vec3) -> impl Iterator<Item = Component> {
        let components = match *self {
            Across::Plane => [(w.z, Vec3::Z, Vec3::ZERO); 2],
            Across::Space { along, first } => components_across(w, d, along, first),
        };
        components.into_iter().take(self.count())
    }
}

/// The components of `v` along the two directions across `d` of [`Across::Space`], with their derivatives by `v` and by
/// `d`.
///
/// With o = `along`, u = d / |d| and s = o + u the smallest turn takes a vector e across o to e − s · 2 (e · u) / |s|².
/// The derivatives of the two directions e₁ and e₂ = u × e₁ by u are −u ⊗ e₁ + e₂ ⊗ κ and −u ⊗ e₂ − e₁ ⊗ κ with
/// κ = 2 (u × o) / |s|². Where d is reversed, s = 0, the turn is the half turn about `first`, about which the two do
/// not turn with d.
fn components_across(v: Vec3, d: Vec3, along: Vec3, first: Vec3) -> [Component; 2] {
    let k = guarded_inverse(d.length());
    let u = d * k;
    let s = along + u;
    let (carried, spin) = match classify(s.length(), ANGULAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => (first, Vec3::ZERO),
        Comparison::Greater => {
            let share = 2.0 / s.dot(s);
            (first - s * (first.dot(u) * share), u.cross(along) * share)
        }
    };
    // Perpendicular to u to the last digit also where s is short.
    let e1 = (carried - u * carried.dot(u)).normalized().unwrap_or(first);
    let e2 = u.cross(e1);
    let (r1, r2, lengthwise) = (v.dot(e1), v.dot(e2), v.dot(u));
    [
        (r1, e1, (e1 * -lengthwise + spin * r2) * k),
        (r2, e2, (e2 * -lengthwise - spin * r1) * k),
    ]
}

/// r = |a × b| / |b|: the distance of the tip of `a` from the straight line along `b`, in mm, without a side. Returns
/// r and its derivatives by `a` and by `b`; at r = 0 the derivatives vanish, so a distance of 0 is no dimension but a
/// point on the line.
pub(crate) fn distance_from_line(a: Vec3, b: Vec3) -> (f64, Vec3, Vec3) {
    let (n, _) = length(b);
    let k = guarded_inverse(n);
    let c = a.cross(b);
    let (m, dm) = length(c);
    // d|c|/da = b × ĉ, d|c|/db = ĉ × a with ĉ = c / |c| (guarded), then the quotient by |b|.
    let da = b.cross(dm) * k;
    let db = dm.cross(a) * k - b * (m * k * k * k);
    (m * k, da, db)
}

/// The angle between the directions of `a` and `b` in space, in [0, π], without a sense: atan2(|a × b|, a · b), with
/// its derivatives by `a` and by `b`. With c = a × b, ĉ = c / |c| and w = |a|² |b|² = |c|² + (a · b)², they are
/// ((a · b) (b × ĉ) − |c| b) / w and ((a · b) (ĉ × a) − |c| a) / w; at an angle of 0 or π they vanish, so those are
/// no angles to hold but parallel lines.
pub(crate) fn angle_in_space(a: Vec3, b: Vec3) -> (f64, Vec3, Vec3) {
    let c = a.cross(b);
    let d = a.dot(b);
    let (s, unit) = length(c);
    let angle = atan2(s, d);
    let ka = guarded_inverse(a.length());
    let kb = guarded_inverse(b.length());
    let k = ka * ka * kb * kb;
    let da = (b.cross(unit) * d - b * s) * k;
    let db = (unit.cross(a) * d - a * s) * k;
    (angle, da, db)
}

/// The unit normal n̂ = (a × b) / |a × b| of the plane spanned by `a` and `b`, e.g. by two chords of an arc, with the
/// backward step of its derivatives: the residuals in space that need the plane of an arc take it from here.
#[derive(Clone, Copy, Debug)]
pub(crate) struct UnitNormal {
    /// The value, unit up to the guard of the division.
    pub(crate) value: Vec3,
    a: Vec3,
    b: Vec3,
    /// 1 / (|a × b| + [`LENGTH_GUARD`]).
    inverse: f64,
}

impl UnitNormal {
    /// The normal of the plane of `a` and `b`.
    pub(crate) fn new(a: Vec3, b: Vec3) -> UnitNormal {
        let n = a.cross(b);
        let inverse = guarded_inverse(n.length());
        UnitNormal {
            value: n * inverse,
            a,
            b,
            inverse,
        }
    }

    /// The derivatives of a residual by `a` and by `b`, given its derivative `g` by n̂: with dn̂ = (I − n̂ n̂ᵀ) dn / |n|
    /// and dn = da × b + a × db they are b × g′ and g′ × a for g′ = (g − (g · n̂) n̂) / |n|.
    pub(crate) fn back(&self, g: Vec3) -> (Vec3, Vec3) {
        let along = (g - self.value * g.dot(self.value)) * self.inverse;
        (self.b.cross(along), along.cross(self.a))
    }
}

/// The angle from `u` to `w` counterclockwise about the unit normal `n`, in (−π, π]: atan2((u × w) · n, u · w), with
/// its derivatives by `u`, by `w` and by `n`. With σ = (u × w) · n and κ = u · w they are (κ dσ − σ dκ) / (σ² + κ²),
/// dσ/du = w × n, dσ/dw = n × u, dσ/dn = u × w, dκ/du = w, dκ/dw = u; the division by σ² + κ² (|u|² |w|² for u and w
/// in the plane of n) is guarded as one by the square of a length.
pub(crate) fn angle_about(u: Vec3, w: Vec3, n: Vec3) -> (f64, Vec3, Vec3, Vec3) {
    let c = u.cross(w);
    let (sigma, kappa) = (c.dot(n), u.dot(w));
    let angle = atan2(sigma, kappa);
    let g = guarded_inverse(sqrt(sigma * sigma + kappa * kappa));
    let k = g * g;
    let du = (w.cross(n) * kappa - w * sigma) * k;
    let dw = (n.cross(u) * kappa - u * sigma) * k;
    let dn = c * (kappa * k);
    (angle, du, dw, dn)
}

/// r = dot(a, b) / |b|: the length of `a` along `b`, in mm. Returns r and its derivatives by `a` and by `b`.
pub(crate) fn dot_over_length(a: Vec3, b: Vec3) -> (f64, Vec3, Vec3) {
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
    let ka = guarded_inverse(a.length());
    let kb = guarded_inverse(b.length());
    let da = -a.perpendicular() * (ka * ka);
    let db = b.perpendicular() * (kb * kb);
    (angle, da, db)
}

/// An angle in (−π, π] as an opening angle in [0, 2π).
pub(crate) fn opening(angle: f64) -> f64 {
    representative_from(angle, 0.0, TAU)
}

/// The angle by which a direction turns from `a` through `b` to `c`, from each to the next the shorter way, in
/// [−2π, 2π] and counterclockwise above 0: of an arc with these directions from its centre to its start, its middle and
/// its end the opening angle with the sense it runs in.
pub(crate) fn turn_through(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    a.angle(b) + b.angle(c)
}

/// Whether an arc from `start` through `mid` to `end` runs counterclockwise: the triangle of the three points
/// ([`Vec2::double_area`]) has a positive area.
///
/// The sense as a branch of the equations and of a measured dimension, taken from the positions as they stand, not a
/// decision about the arc as a curve: an arc whose points lie on a line within the linear resolution has no curve
/// (`placed_curve`), and for it both senses lie equally near; the convention is clockwise.
pub(crate) fn arc_counterclockwise(start: Vec2, mid: Vec2, end: Vec2) -> bool {
    compare_exact(
        Vec2::double_area(start, mid, end),
        0.0,
        "the sense of an arc as a branch, from its positions as they stand: on a straight arc both senses lie \
         equally near, and clockwise is the convention",
    ) == Ordering::Greater
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_positions_of_an_arc_tell_its_sense() {
        let (s, e) = (Vec2::new(1.0, 0.0), Vec2::new(-1.0, 0.0));
        assert!(arc_counterclockwise(s, Vec2::new(0.0, 1.0), e));
        assert!(!arc_counterclockwise(s, Vec2::new(0.0, -1.0), e));
    }

    #[test]
    fn a_turn_through_a_direction_is_that_of_the_arc_through_it() {
        let at = |degrees: f64| {
            let angle = degrees.to_radians();
            Vec2::new(pm_numerics::cos(angle), pm_numerics::sin(angle))
        };
        let turn = |a, b, c| turn_through(at(a), at(b) * 3.0, at(c) * 0.5).to_degrees();
        for (start, middle, end, turned) in [
            (0.0, 45.0, 90.0, 90.0),
            // The rest of the circle, which runs the other way, and both the other way round.
            (0.0, 225.0, 90.0, -270.0),
            (90.0, 45.0, 0.0, -90.0),
            (90.0, 225.0, 0.0, 270.0),
            // The middle anywhere on the arc, less than half a turn from each end.
            (10.0, 170.0, 300.0, 290.0),
            // Back to where it began.
            (20.0, 80.0, 20.0, 0.0),
        ] {
            assert!(
                (turn(start, middle, end) - turned).abs() < 1e-12,
                "{start} {middle} {end}"
            );
        }
    }

    /// Central difference quotient of `f` by the coordinates of `v`.
    fn numeric(f: impl Fn(Vec3) -> f64, v: Vec3) -> Vec3 {
        let h = 1e-6;
        let step = |k: usize| {
            let mut e = [0.0; 3];
            e[k] = h;
            let e = Vec3::new(e[0], e[1], e[2]);
            (f(v + e) - f(v - e)) / (2.0 * h)
        };
        Vec3::new(step(0), step(1), step(2))
    }

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() <= 1e-7 * (1.0 + b.length())
    }

    /// The 2D formula of the signed distance from a line before the system had three components:
    /// cross(a, b) / |b| with its derivatives.
    fn planar_cross_over_length(a: Vec2, b: Vec2) -> (f64, Vec2, Vec2) {
        let k = guarded_inverse(b.length());
        let c = a.cross(b);
        (
            c * k,
            -b.perpendicular() * k,
            a.perpendicular() * k - b * (c * k * k * k),
        )
    }

    #[test]
    fn the_curvature_binormal_and_its_change_match_difference_quotients_and_the_circle() {
        let (c1, c2, c3) = (
            Vec3::new(1.3, -0.4, 0.8),
            Vec3::new(-0.7, 2.1, 0.5),
            Vec3::new(0.2, 0.9, -1.4),
        );
        for e in [Vec3::X, Vec3::Y, Vec3::Z] {
            let (r, da, db) = sine_along(c1, c2, e);
            assert!((r - e.dot(c1.cross(c2)) / (c1.length() * c2.length())).abs() < 1e-12);
            assert!(close(da, numeric(|v| sine_along(v, c2, e).0, c1)));
            assert!(close(db, numeric(|v| sine_along(c1, v, e).0, c2)));
            let (r, d1, d2) = binormal_curvature_along(c1, c2, e);
            assert!((r - e.dot(binormal_curvature(c1, c2))).abs() < 1e-15);
            assert!(close(d1, numeric(|v| binormal_curvature_along(v, c2, e).0, c1)));
            assert!(close(d2, numeric(|v| binormal_curvature_along(c1, v, e).0, c2)));
            let (r, d1, d2, d3) = binormal_curvature_change_along(c1, c2, c3, e);
            assert!((r - e.dot(binormal_curvature_change(c1, c2, c3))).abs() < 1e-15);
            assert!(close(
                d1,
                numeric(|v| binormal_curvature_change_along(v, c2, c3, e).0, c1)
            ));
            assert!(close(
                d2,
                numeric(|v| binormal_curvature_change_along(c1, v, c3, e).0, c2)
            ));
            assert!(close(
                d3,
                numeric(|v| binormal_curvature_change_along(c1, c2, v, e).0, c3)
            ));
        }
        // A circle of radius 2 counterclockwise in the plane, by its angle: κB = z / 2, constant along it.
        let (c1, c2, c3) = (
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(-2.0, 0.0, 0.0),
            Vec3::new(0.0, -2.0, 0.0),
        );
        assert!(close(binormal_curvature(c1, c2), Vec3::new(0.0, 0.0, 0.5)));
        assert!(close(binormal_curvature(c1 * -1.0, c2), Vec3::new(0.0, 0.0, -0.5)));
        assert!(binormal_curvature_change(c1, c2, c3).length() < 1e-15);
    }

    #[test]
    fn the_components_across_a_direction_in_space_hide_nothing_wherever_it_has_turned() {
        let along = Vec3::new(0.6, -0.3, 0.7).normalized().expect("a direction");
        let across = Across::in_space(along);
        assert_eq!(across.count(), 2);
        let sideways = along.any_perpendicular();
        let v = Vec3::new(1.3, -0.4, 0.8);
        // Up to a hundredth of a degree short of the reversed direction, near which the two turn ever faster.
        for angle in [0.0, 0.3, 0.9, 1.7, 2.6, 3.1414] {
            for about in [0.0, 1.0, 2.5, 4.0] {
                let side = sideways * pm_numerics::cos(about) + along.cross(sideways) * pm_numerics::sin(about);
                let d = (along * pm_numerics::cos(angle) + side * pm_numerics::sin(angle)) * 2.3;
                let components = |v: Vec3, d: Vec3| across.offset(v, d).collect::<Vec<Component>>();
                let [(r1, v1, d1), (r2, v2, d2)] = components(v, d)[..] else {
                    panic!("two components")
                };
                let whole = v.cross(d).length() / d.length();
                assert!(
                    (sqrt(r1 * r1 + r2 * r2) - whole).abs() < 1e-12,
                    "at {angle} about {about}"
                );
                if angle < 3.0 {
                    assert!(close(v1, numeric(|v| components(v, d)[0].0, v)));
                    assert!(close(v2, numeric(|v| components(v, d)[1].0, v)));
                    assert!(
                        close(d1, numeric(|d| components(v, d)[0].0, d)),
                        "at {angle} about {about}"
                    );
                    assert!(
                        close(d2, numeric(|d| components(v, d)[1].0, d)),
                        "at {angle} about {about}"
                    );
                }
            }
        }
        // Reversed, exactly and to the last digits, and without a length.
        for d in [along * -4.0, along * -4.0 + sideways * 1e-13] {
            let parts: Vec<Component> = across.offset(v, d).collect();
            let sum = parts.iter().fold(0.0, |s, (r, _, _)| s + r * r);
            assert!((sqrt(sum) - v.cross(along).length()).abs() < 1e-12);
            assert!(parts.iter().all(|(_, a, b)| a.is_finite() && b.is_finite()));
        }
        assert!(
            across
                .offset(v, Vec3::ZERO)
                .all(|(r, a, b)| r.is_finite() && a.is_finite() && b.is_finite())
        );
    }

    #[test]
    fn the_component_across_a_direction_in_the_plane_is_the_signed_distance() {
        let (v, d) = (Vec3::new(1.3, -0.4, 0.0), Vec3::new(-0.7, 2.1, 0.0));
        let parts: Vec<Component> = Across::Plane.offset(v, d).collect();
        assert_eq!(parts, [cross_over_length(v, d, Axis::Z)]);
        let parts: Vec<Component> = Across::Plane.turn(v.cross(d), d).collect();
        assert_eq!(parts, [(v.cross(d).z, Vec3::Z, Vec3::ZERO)]);
    }

    #[test]
    fn the_formulas_of_stage_two_match_difference_quotients() {
        let a = Vec3::new(1.3, -0.4, 0.8);
        let b = Vec3::new(-0.7, 2.1, 0.5);
        for axis in Axis::ALL {
            let f = |a, b| cross_over_length(a, b, axis);
            let (_, da, db) = f(a, b);
            assert!(close(da, numeric(|v| f(v, b).0, a)));
            assert!(close(db, numeric(|v| f(a, v).0, b)));
        }
        for f in [dot_over_length, distance_from_line] {
            let (_, da, db) = f(a, b);
            assert!(close(da, numeric(|v| f(v, b).0, a)));
            assert!(close(db, numeric(|v| f(a, v).0, b)));
        }
        let (a2, b2) = (a.xy(), b.xy());
        let (_, da, db) = angle_between(a2, b2);
        let planar = |f: &dyn Fn(Vec2) -> f64, v: Vec2| numeric(|w| f(w.xy()), v.with_z(0.0)).xy();
        assert!(close(
            da.with_z(0.0),
            planar(&|v| angle_between(v, b2).0, a2).with_z(0.0)
        ));
        assert!(close(
            db.with_z(0.0),
            planar(&|v| angle_between(a2, v).0, b2).with_z(0.0)
        ));
        let (n, dn) = length(a);
        assert!((n - a.length()).abs() < 1e-15);
        assert!(close(dn, numeric(|v| v.length(), a)));
    }

    #[test]
    fn the_component_along_z_is_the_planar_signed_distance_bit_for_bit() {
        let (a, b) = (Vec2::new(1.3, -0.4), Vec2::new(-0.7, 2.1));
        let (r, da, db) = cross_over_length(a.with_z(0.0), b.with_z(0.0), Axis::Z);
        let (r2, da2, db2) = planar_cross_over_length(a, b);
        assert_eq!(r.to_bits(), r2.to_bits());
        assert_eq!((da.x.to_bits(), da.y.to_bits()), (da2.x.to_bits(), da2.y.to_bits()));
        assert_eq!((db.x.to_bits(), db.y.to_bits()), (db2.x.to_bits(), db2.y.to_bits()));
    }

    #[test]
    fn the_distance_from_a_line_has_no_side() {
        let b = Vec3::new(1.0, 0.0, 0.0);
        let above = distance_from_line(Vec3::new(3.0, 2.0, 0.0), b).0;
        let below = distance_from_line(Vec3::new(3.0, -2.0, 0.0), b).0;
        assert!((above - below).abs() < 1e-12);
        assert!((above - 2.0).abs() < 1e-6);
        let (r, da, _) = distance_from_line(Vec3::new(3.0, 0.0, 0.0), b);
        assert_eq!((r, da.length()), (0.0, 0.0));
    }

    #[test]
    fn the_angle_in_space_has_no_sense_and_matches_difference_quotients() {
        let (a, b) = (Vec3::new(1.3, -0.4, 0.8), Vec3::new(-0.7, 2.1, 0.5));
        let (angle, da, db) = angle_in_space(a, b);
        assert!((angle - angle_in_space(b, a).0).abs() < 1e-15);
        assert!((angle - pm_numerics::acos(a.dot(b) / (a.length() * b.length()))).abs() < 1e-12);
        assert!(close(da, numeric(|v| angle_in_space(v, b).0, a)));
        assert!(close(db, numeric(|v| angle_in_space(a, v).0, b)));
    }

    #[test]
    fn the_backward_step_of_a_unit_normal_matches_difference_quotients() {
        let (a, b) = (Vec3::new(1.3, -0.4, 0.8), Vec3::new(-0.7, 2.1, 0.5));
        let g = Vec3::new(0.3, -1.1, 0.6);
        let f = |a, b| UnitNormal::new(a, b).value.dot(g);
        let (da, db) = UnitNormal::new(a, b).back(g);
        assert!(close(da, numeric(|v| f(v, b), a)));
        assert!(close(db, numeric(|v| f(a, v), b)));
        assert!((UnitNormal::new(a, b).value.length() - 1.0).abs() < 1e-4);
    }

    #[test]
    fn the_angle_about_a_normal_has_its_sense_and_matches_difference_quotients() {
        let n = Vec3::new(0.0, 0.0, 1.0);
        let (u, w) = (Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0));
        assert!((angle_about(u, w, n).0 - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert!((angle_about(u, w, -n).0 + std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        let (u, w) = (Vec3::new(1.3, -0.4, 0.2), Vec3::new(-0.7, 2.1, -0.1));
        let n = Vec3::new(0.1, 0.2, 1.0) * (1.0 / Vec3::new(0.1, 0.2, 1.0).length());
        let (_, du, dw, dn) = angle_about(u, w, n);
        assert!(close(du, numeric(|v| angle_about(v, w, n).0, u)));
        assert!(close(dw, numeric(|v| angle_about(u, v, n).0, w)));
        assert!(close(dn, numeric(|m| angle_about(u, w, m).0, n)));
    }

    #[test]
    fn quantities_carry_their_derivatives() {
        let x = [1.0, 2.0, 4.0, 6.0];
        let p = Spatial::point(&x, 0, 2);
        let q = Spatial::point(&x, 2, 2);
        let d = q.minus(&p);
        assert_eq!(d.value, Vec3::new(3.0, 4.0, 0.0));
        assert_eq!(d.z.len, 0);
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
        assert_eq!(m.value, Vec3::new(2.5, 4.0, 0.0));
        assert_eq!(Spatial::constant(Vec3::new(1.0, 1.0, 1.0)).x.len, 0);
        assert_eq!(Scalar::column(&x, 3).value, 6.0);
    }

    #[test]
    fn a_point_of_a_spatial_sketch_has_three_unknowns() {
        let x = [1.0, 2.0, 3.0, 4.0, 6.0, 3.0];
        let (p, q) = (Spatial::point(&x, 0, 3), Spatial::point(&x, 3, 3));
        let l = q.minus(&p).length();
        assert_eq!(l.value, 5.0);
        assert_eq!(l.grad.len, 2 * 3);
        assert_eq!(p.grad(Axis::Z).columns[0], 2);
    }

    /// The derivative of the scalar `f` of the unknowns `x` by unknown `k` from `g`, against its central difference
    /// quotient.
    fn matches_quotient(f: impl Fn(&[f64]) -> f64, g: &Grad, x: &[f64], k: usize) -> bool {
        let h = 1e-6;
        let at = |d: f64| {
            let mut y = x.to_vec();
            y[k] += d;
            f(&y)
        };
        let numeric = (at(h) - at(-h)) / (2.0 * h);
        let analytic = (0..g.len)
            .filter(|&i| g.columns[i] == k)
            .map(|i| g.values[i])
            .sum::<f64>();
        (analytic - numeric).abs() <= 1e-7 * (1.0 + numeric.abs())
    }

    #[test]
    fn the_foot_on_a_line_and_its_derivatives() {
        // The point (0, 1), the line from (2, 3) to (5, 4): λ = (q · d) / |d|² = (−6 − 2) / 10, up to the guard
        // of the division.
        let x = [0.0, 1.0, 2.0, 3.0, 5.0, 4.0];
        let foot = |x: &[f64]| {
            let (p, s, e) = (
                Spatial::point(x, 0, 2),
                Spatial::point(x, 2, 2),
                Spatial::point(x, 4, 2),
            );
            p.foot_on(&s, &e.minus(&s))
        };
        let f = foot(&x);
        assert!(
            (f.value - Vec3::new(2.0 - 3.0 * 0.8, 3.0 - 0.8, 0.0)).length() < 1e-10,
            "{:?}",
            f.value
        );
        for k in 0..x.len() {
            assert!(matches_quotient(|y| foot(y).value.x, &f.x, &x, k), "x by {k}");
            assert!(matches_quotient(|y| foot(y).value.y, &f.y, &x, k), "y by {k}");
        }
        // A line whose ends meet has its foot at its start.
        let start = Spatial::point(&[2.0, 3.0], 0, 2);
        let degenerate = Spatial::point(&x, 0, 2).foot_on(&start, &start.minus(&start));
        assert_eq!(degenerate.value, Vec3::new(2.0, 3.0, 0.0));
    }

    #[test]
    fn a_point_takes_one_component_of_another_and_a_scalar_product_with_a_vector() {
        let x = [1.0, 2.0, 3.0, 4.0, 6.0, 3.0];
        let (p, q) = (Spatial::point(&x, 0, 3), Spatial::point(&x, 3, 3));
        let r = p.with_component(Axis::Y, &q);
        assert_eq!(r.value, Vec3::new(1.0, 6.0, 3.0));
        assert_eq!((r.x.columns[0], r.y.columns[0], r.z.columns[0]), (0, 4, 2));
        let s = q.dot(Vec3::new(0.5, 0.0, -1.0));
        assert_eq!(s.value, -1.0);
        for k in 0..x.len() {
            let v = Vec3::new(0.5, 0.0, -1.0);
            assert!(matches_quotient(
                |y| Spatial::point(y, 3, 3).value.dot(v),
                &s.grad,
                &x,
                k
            ));
        }
        assert_eq!(Scalar::constant(2.5).grad.len, 0);
    }

    #[test]
    fn a_vector_carried_along_by_a_point_has_the_derivative_of_the_chain() {
        // The unit tangent of the circle of radius 2 about the origin at the foot of a point p: (−p.y, p.x) / |p|. At
        // the foot its change per angle is −p / |p|, and the angle of the foot changes by (−p.y, p.x) / |p|² with p.
        let tangent = |x: &[f64]| {
            let p = Vec3::new(x[0], x[1], 0.0);
            Vec3::new(-p.y, p.x, 0.0) * (1.0 / p.length())
        };
        let x = [3.0, 4.0, 0.5];
        let p = Vec3::new(x[0], x[1], 0.0);
        let (rate, gradient) = (p * (-1.0 / p.length()), Vec3::new(-p.y, p.x, 0.0) * (1.0 / p.dot(p)));
        for dimension in [2, 3] {
            let carried = Spatial::point(&x, 0, dimension).carried(tangent(&x), rate, gradient);
            assert_eq!(carried.value, tangent(&x));
            for k in 0..dimension {
                assert!(
                    matches_quotient(|y| tangent(y).x, &carried.x, &x, k),
                    "x by unknown {k}"
                );
                assert!(
                    matches_quotient(|y| tangent(y).y, &carried.y, &x, k),
                    "y by unknown {k}"
                );
            }
            // In the plane z is no unknown and nothing depends on it; in space the tangent in the plane z = 0 has
            // no z either, and its derivative by every unknown is 0.
            match dimension {
                2 => assert_eq!(carried.z.len, 0),
                _ => assert!((0..3).all(|k| matches_quotient(|y| tangent(y).z, &carried.z, &x, k))),
            }
        }
        // A constant carries nothing.
        let fixed = Spatial::constant(p).carried(tangent(&x), rate, gradient);
        assert_eq!((fixed.x.len, fixed.y.len, fixed.z.len), (0, 0, 0));
    }

    #[test]
    #[should_panic(expected = "at most six unknowns")]
    fn a_quantity_of_more_than_six_unknowns_is_a_bug() {
        let mut g = Grad::zero();
        for c in 0..=GRAD_CAPACITY {
            g.add_scaled(1.0, &Grad::unit(c));
        }
    }
}
