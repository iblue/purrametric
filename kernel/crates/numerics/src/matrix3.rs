//! The dense 3×3 matrix of fixed size, for transforms and tensors.
//!
//! Comparisons with operators: a determinant against exactly 0, the matrix that has no inverse; in the eigenvalues of
//! a symmetric matrix an entry off the diagonal against the rounding of the entries beside it, the order of the
//! eigenvalues, the component of an axis that gives it its sense, and the handedness of the axes.

use std::cmp::Ordering;
use std::ops::{Add, Mul, Sub};

use crate::math::sqrt;
use crate::vector::Vec3;

/// The most sweeps of the Jacobi iteration over the three entries off the diagonal of a symmetric 3×3 matrix
/// ([`Mat3::symmetric_eigen`]). The iteration converges quadratically once those entries are small, and a matrix of
/// doubles is diagonal to rounding after five or six sweeps; sixteen is a bound that only a matrix with an entry that
/// is no number reaches. Depends on the size of the matrix alone.
const JACOBI_SWEEPS: usize = 16;

/// A dense 3×3 matrix, row by row.
///
/// # Cost
/// 72 bytes, `Copy`, no heap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat3 {
    /// The entries row by row: `values[3 * row + column]`.
    pub values: [f64; 9],
}

impl Mat3 {
    /// The matrix with every entry 0: what a sum of matrices starts at.
    pub const ZERO: Mat3 = Mat3 { values: [0.0; 9] };

    /// The identity.
    pub const IDENTITY: Mat3 = Mat3 {
        values: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    };

    /// The matrix with these rows.
    pub fn from_rows(r0: Vec3, r1: Vec3, r2: Vec3) -> Mat3 {
        Mat3 {
            values: [r0.x, r0.y, r0.z, r1.x, r1.y, r1.z, r2.x, r2.y, r2.z],
        }
    }

    /// The matrix of the cross product with `v`: [v]×·w = v × w for every w; skew-symmetric.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// let v = Vec3::new(1.0, -2.0, 0.5);
    /// let w = Vec3::new(0.3, 4.0, -1.0);
    /// assert_eq!(Mat3::cross_product(v) * w, v.cross(w));
    /// ```
    pub fn cross_product(v: Vec3) -> Mat3 {
        Mat3::from_rows(
            Vec3::new(0.0, -v.z, v.y),
            Vec3::new(v.z, 0.0, -v.x),
            Vec3::new(-v.y, v.x, 0.0),
        )
    }

    /// The matrix of the outer product of `a` and `b`: a bᵀ·w = a (b · w) for every w. E.g. the derivative of a point
    /// that moves along `a` per unit of a quantity whose derivative by another point is `b`.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// let (a, b) = (Vec3::new(1.0, -2.0, 0.5), Vec3::new(4.0, 0.0, 2.0));
    /// let w = Vec3::new(1.0, 3.0, -1.0);
    /// assert_eq!(Mat3::outer_product(a, b) * w, a * b.dot(w));
    /// ```
    pub fn outer_product(a: Vec3, b: Vec3) -> Mat3 {
        Mat3::from_rows(b * a.x, b * a.y, b * a.z)
    }

    /// The matrix with these columns.
    pub fn from_columns(c0: Vec3, c1: Vec3, c2: Vec3) -> Mat3 {
        Mat3::from_rows(c0, c1, c2).transposed()
    }

    /// Row `i`.
    ///
    /// # Preconditions
    /// `i` < 3.
    #[inline]
    pub fn row(&self, i: usize) -> Vec3 {
        let v = &self.values;
        Vec3::new(v[3 * i], v[3 * i + 1], v[3 * i + 2])
    }

    /// Column `j`.
    ///
    /// # Preconditions
    /// `j` < 3.
    #[inline]
    pub fn column(&self, j: usize) -> Vec3 {
        let v = &self.values;
        Vec3::new(v[j], v[3 + j], v[6 + j])
    }

    /// The transposed matrix.
    pub fn transposed(&self) -> Mat3 {
        let v = &self.values;
        Mat3 {
            values: [v[0], v[3], v[6], v[1], v[4], v[7], v[2], v[5], v[8]],
        }
    }

    /// The determinant, expanded along the first row.
    pub fn determinant(&self) -> f64 {
        let v = &self.values;
        v[0] * (v[4] * v[8] - v[5] * v[7]) - v[1] * (v[3] * v[8] - v[5] * v[6]) + v[2] * (v[3] * v[7] - v[4] * v[6])
    }

    /// The inverse, from the adjugate. Empty if the determinant is exactly 0; a nearly singular matrix yields a large
    /// inverse, and judging that is the caller's business.
    pub fn inverse(&self) -> Option<Mat3> {
        let det = self.determinant();
        if det == 0.0 {
            return None;
        }
        let v = &self.values;
        let adjugate = [
            v[4] * v[8] - v[5] * v[7],
            v[2] * v[7] - v[1] * v[8],
            v[1] * v[5] - v[2] * v[4],
            v[5] * v[6] - v[3] * v[8],
            v[0] * v[8] - v[2] * v[6],
            v[2] * v[3] - v[0] * v[5],
            v[3] * v[7] - v[4] * v[6],
            v[1] * v[6] - v[0] * v[7],
            v[0] * v[4] - v[1] * v[3],
        ];
        Some(Mat3 { values: adjugate } * (1.0 / det))
    }

    /// The eigenvalues and the eigenvectors of a symmetric matrix, e.g. the principal moments and axes of an inertia
    /// tensor: A = V · diag(λ) · Vᵀ with the axes as the columns of V.
    ///
    /// By the cyclic Jacobi iteration: plane rotations that each make one entry off the diagonal zero, until all
    /// three are zero against the rounding of the diagonal entries beside them. The iteration starts from the axes of
    /// the coordinate system and turns only as far as the matrix asks: a diagonal matrix keeps them, and so does every
    /// plane in which the matrix has two equal eigenvalues and no entry off the diagonal.
    ///
    /// # Returns
    /// The eigenvalues in ascending order and, in the same order, their unit eigenvectors, pairwise perpendicular
    /// and right-handed (the third is the first × the second). Equal eigenvalues keep the order of the axes they
    /// started from. The first two eigenvectors have their component of the largest magnitude positive (the first
    /// such on a tie); the third has the sense that makes the three right-handed.
    ///
    /// # Preconditions
    /// All entries are finite; the upper triangle defines the symmetric matrix. Its eigenvalues are representable
    /// as finite doubles.
    ///
    /// # Cost
    /// O(1): at most [`JACOBI_SWEEPS`] sweeps of three rotations, a square root each; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // 2 on the diagonal and 1 beside it in the plane of x and y: the eigenvalues 1 and 3 along the diagonals of
    /// // that plane, and 5 along z.
    /// let a = Mat3::from_rows(Vec3::new(2.0, 1.0, 0.0), Vec3::new(1.0, 2.0, 0.0), Vec3::new(0.0, 0.0, 5.0));
    /// let (values, axes) = a.symmetric_eigen();
    /// for (value, expected) in values.iter().zip([1.0, 3.0, 5.0]) {
    ///     assert!((value - expected).abs() < 1e-12);
    /// }
    /// let diagonal = Vec3::new(1.0, -1.0, 0.0) * 0.5_f64.sqrt();
    /// assert!(axes[0].dist(diagonal) < 1e-12);
    /// assert!(axes[2].dist(Vec3::Z) < 1e-12);
    /// ```
    pub fn symmetric_eigen(&self) -> ([f64; 3], [Vec3; 3]) {
        let v = &self.values;
        assert!(
            v.iter().all(|x| x.is_finite()),
            "the eigenvalues of a matrix need finite entries, got {self:?}"
        );
        // Normalize before squaring or subtracting: finite entries alone do not keep Jacobi's intermediate
        // products finite, or above underflow for small tensors. A zero matrix keeps the coordinate axes.
        let scale = v.iter().fold(0.0_f64, |largest, entry| largest.max(entry.abs()));
        let scale = if scale == 0.0 { 1.0 } else { scale };
        let v = v.map(|entry| entry / scale);
        // The symmetric matrix by its upper triangle, and the axes as the rows of `axes`.
        let mut a = [[v[0], v[1], v[2]], [v[1], v[4], v[5]], [v[2], v[5], v[8]]];
        let mut axes = [Vec3::X, Vec3::Y, Vec3::Z];
        for _ in 0..JACOBI_SWEEPS {
            let mut turned = false;
            for (p, q) in [(0, 1), (0, 2), (1, 2)] {
                let off = a[p][q];
                // An entry that no longer changes the entries of the diagonal beside it is zero.
                if off.abs() <= f64::EPSILON * (a[p][p].abs() + a[q][q].abs()) {
                    a[p][q] = 0.0;
                    a[q][p] = 0.0;
                    continue;
                }
                turned = true;
                // The rotation by the angle φ with tan 2φ = 2·a_pq / (a_qq − a_pp), by its tangent t: the smaller
                // root of t² + 2θt − 1 = 0, so that the rotation is at most an eighth of a turn.
                let theta = (a[q][q] - a[p][p]) / (2.0 * off);
                let sense = if theta >= 0.0 { 1.0 } else { -1.0 };
                let t = sense / (theta.abs() + sqrt(theta * theta + 1.0));
                let c = 1.0 / sqrt(t * t + 1.0);
                let s = t * c;
                let r = 3 - p - q;
                a[p][p] -= t * off;
                a[q][q] += t * off;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                let (arp, arq) = (a[r][p], a[r][q]);
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
                let (xp, xq) = (axes[p], axes[q]);
                axes[p] = xp * c - xq * s;
                axes[q] = xp * s + xq * c;
            }
            if !turned {
                break;
            }
        }
        let mut order = [0, 1, 2];
        order.sort_by(|&i, &j| a[i][i].partial_cmp(&a[j][j]).unwrap_or(Ordering::Equal));
        let values = order.map(|i| a[i][i] * scale);
        assert!(
            values.iter().all(|value| value.is_finite()),
            "the eigenvalues must be representable"
        );
        let sensed = |axis: Vec3| {
            let parts = [axis.x, axis.y, axis.z];
            let mut largest = parts[0];
            for part in parts {
                if part.abs() > largest.abs() {
                    largest = part;
                }
            }
            if largest < 0.0 { -axis } else { axis }
        };
        let (first, second) = (sensed(axes[order[0]]), sensed(axes[order[1]]));
        let third = axes[order[2]];
        let third = if first.cross(second).dot(third) < 0.0 {
            -third
        } else {
            third
        };
        (values, [first, second, third])
    }
}

impl Mul<Vec3> for Mat3 {
    type Output = Vec3;
    #[inline]
    fn mul(self, v: Vec3) -> Vec3 {
        Vec3::new(self.row(0).dot(v), self.row(1).dot(v), self.row(2).dot(v))
    }
}

impl Mul<Mat3> for Mat3 {
    type Output = Mat3;
    fn mul(self, other: Mat3) -> Mat3 {
        let mut values = [0.0; 9];
        for i in 0..3 {
            for j in 0..3 {
                values[3 * i + j] = self.row(i).dot(other.column(j));
            }
        }
        Mat3 { values }
    }
}

impl Add<Mat3> for Mat3 {
    type Output = Mat3;
    fn add(self, other: Mat3) -> Mat3 {
        let mut values = self.values;
        for (value, o) in values.iter_mut().zip(other.values) {
            *value += o;
        }
        Mat3 { values }
    }
}

impl Sub<Mat3> for Mat3 {
    type Output = Mat3;
    fn sub(self, other: Mat3) -> Mat3 {
        let mut values = self.values;
        for (value, o) in values.iter_mut().zip(other.values) {
            *value -= o;
        }
        Mat3 { values }
    }
}

impl Mul<f64> for Mat3 {
    type Output = Mat3;
    fn mul(self, factor: f64) -> Mat3 {
        Mat3 {
            values: self.values.map(|x| x * factor),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Mat3 {
        Mat3::from_rows(
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(1.0, 3.0, 0.0),
            Vec3::new(0.0, 1.0, 4.0),
        )
    }

    #[test]
    fn rows_columns_and_transpose() {
        let m = sample();
        assert_eq!(m.row(1), Vec3::new(1.0, 3.0, 0.0));
        assert_eq!(m.column(2), Vec3::new(1.0, 0.0, 4.0));
        assert_eq!(m.transposed().row(2), m.column(2));
        assert_eq!(Mat3::from_columns(m.column(0), m.column(1), m.column(2)), m);
    }

    #[test]
    fn products() {
        let m = sample();
        assert_eq!(m * Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 4.0, 5.0));
        assert_eq!(m * Mat3::IDENTITY, m);
        assert_eq!(Mat3::IDENTITY * m, m);
        assert_eq!((m * 2.0).row(0), Vec3::new(4.0, 0.0, 2.0));
        assert_eq!(m + m, m * 2.0);
        assert_eq!((m * 3.0) - m, m * 2.0);
    }

    #[test]
    fn the_cross_product_matrix_is_skew_and_crosses() {
        let v = Vec3::new(1.5, -2.0, 0.25);
        let k = Mat3::cross_product(v);
        assert_eq!(k.transposed(), k * -1.0);
        for w in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(0.3, 4.0, -1.0)] {
            assert_eq!(k * w, v.cross(w));
        }
    }

    #[test]
    fn determinant_and_inverse() {
        let m = sample();
        assert_eq!(m.determinant(), 25.0);
        let product = m * m.inverse().expect("regular");
        for (a, b) in product.values.iter().zip(Mat3::IDENTITY.values) {
            assert!((a - b).abs() <= 4.0 * f64::EPSILON);
        }
    }

    /// Asserts that `values` and `axes` are the eigenvalues and unit eigenvectors of the symmetric `a`, ascending,
    /// perpendicular and right-handed.
    fn assert_eigen(a: &Mat3, values: [f64; 3], axes: [Vec3; 3]) {
        let scale = a.values.iter().fold(1.0_f64, |m, x| m.max(x.abs()));
        assert!(values[0] <= values[1] && values[1] <= values[2], "{values:?}");
        for (value, axis) in values.iter().zip(axes) {
            assert!((axis.length() - 1.0).abs() < 1e-14);
            assert!(
                (*a * axis).dist(axis * *value) < 1e-13 * scale,
                "{value} along {axis:?}"
            );
        }
        assert!(axes[0].dot(axes[1]).abs() < 1e-14 && axes[1].dot(axes[2]).abs() < 1e-14);
        assert!(axes[0].cross(axes[1]).dist(axes[2]) < 1e-14, "right-handed");
    }

    #[test]
    fn a_diagonal_matrix_has_its_entries_as_eigenvalues_along_the_axes() {
        let a = Mat3::from_rows(Vec3::X * 7.0, Vec3::Y * 2.0, Vec3::Z * 5.0);
        let (values, axes) = a.symmetric_eigen();
        assert_eq!(values, [2.0, 5.0, 7.0]);
        assert_eq!(axes, [Vec3::Y, Vec3::Z, Vec3::X]);
        // Equal eigenvalues keep the axes in their order: a multiple of the identity has the axes of the world.
        let (values, axes) = (Mat3::IDENTITY * 3.0).symmetric_eigen();
        assert_eq!(values, [3.0; 3]);
        assert_eq!(axes, [Vec3::X, Vec3::Y, Vec3::Z]);
        // Two equal eigenvalues in the plane of x and z, the third below them.
        let a = Mat3::from_rows(Vec3::X * 4.0, Vec3::Y, Vec3::Z * 4.0);
        assert_eq!(a.symmetric_eigen(), ([1.0, 4.0, 4.0], [Vec3::Y, Vec3::X, -Vec3::Z]));
    }

    #[test]
    fn a_turned_diagonal_matrix_gives_back_its_eigenvalues_and_axes() {
        // The general case against the special one: R · diag(1, 4, 9) · Rᵀ for a rotation R about an oblique axis.
        let diagonal = Mat3::from_rows(Vec3::X, Vec3::Y * 4.0, Vec3::Z * 9.0);
        let turn = crate::Transform::from_rotation(Vec3::new(1.0, -2.0, 0.5), 0.7).linear();
        let a = turn * diagonal * turn.transposed();
        let (values, axes) = a.symmetric_eigen();
        assert_eigen(&a, values, axes);
        for (value, expected) in values.iter().zip([1.0, 4.0, 9.0]) {
            assert!((value - expected).abs() < 1e-13, "{values:?}");
        }
        for (k, axis) in axes.iter().enumerate() {
            assert!(
                axis.cross(turn.column(k)).length() < 1e-13,
                "axis {k} lies along the turned axis"
            );
        }
    }

    #[test]
    fn symmetric_matrices_of_every_kind_have_their_eigenvalues() {
        let matrices = [
            // Full, with eigenvalues apart.
            [4.0, 1.0, -2.0, 3.0, 0.5, -1.0],
            // Two eigenvalues close together: a part nearly symmetric about an axis.
            [5.0, 1e-9, 0.0, 5.0, 2e-9, 1.0],
            // Negative and zero eigenvalues, which an inertia tensor does not have but a symmetric matrix may.
            [0.0, 2.0, 0.0, 0.0, 0.0, -3.0],
            // Entries of very different sizes.
            [1e9, 3.0, 1e-3, 2.0, 5e-4, 1e-6],
        ];
        for [xx, xy, xz, yy, yz, zz] in matrices {
            let a = Mat3::from_rows(Vec3::new(xx, xy, xz), Vec3::new(xy, yy, yz), Vec3::new(xz, yz, zz));
            let (values, axes) = a.symmetric_eigen();
            assert_eigen(&a, values, axes);
            let trace: f64 = values.iter().sum();
            assert!((trace - (xx + yy + zz)).abs() <= 1e-13 * (xx.abs() + yy.abs() + zz.abs()).max(1.0));
        }
    }

    #[test]
    fn symmetric_eigen_is_independent_of_the_scale_of_the_tensor() {
        let a = Mat3::from_rows(
            Vec3::new(4.0, 1.0, -2.0),
            Vec3::new(1.0, 3.0, 0.5),
            Vec3::new(-2.0, 0.5, 2.0),
        );
        let (expected, expected_axes) = a.symmetric_eigen();
        for scale in [1e-300, 1e300] {
            let (values, axes) = (a * scale).symmetric_eigen();
            for i in 0..3 {
                assert!((values[i] / scale - expected[i]).abs() < 1e-13);
                assert!(axes[i].dist(expected_axes[i]) < 1e-13);
            }
        }
        let zero = Mat3::IDENTITY * 0.0;
        assert_eq!(zero.symmetric_eigen(), ([0.0; 3], [Vec3::X, Vec3::Y, Vec3::Z]));
    }

    #[test]
    #[should_panic(expected = "finite entries")]
    fn the_eigenvalues_of_a_matrix_with_an_entry_that_is_no_number_are_a_bug() {
        Mat3::from_rows(Vec3::new(f64::NAN, 0.0, 0.0), Vec3::Y, Vec3::Z).symmetric_eigen();
    }

    #[test]
    fn singular_matrix_has_no_inverse() {
        let m = Mat3::from_rows(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(2.0, 4.0, 6.0),
            Vec3::new(0.0, 1.0, 1.0),
        );
        assert_eq!(m.determinant(), 0.0);
        assert_eq!(m.inverse(), None);
    }
}
