//! The dense 3×3 matrix of fixed size, for transforms.
//!
//! Comparisons with operators: a determinant against exactly 0, the matrix that has no inverse.

use std::ops::Mul;

use crate::vector::Vec3;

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
