//! Linear algebra of any size: vectors, matrices, the Cholesky and the QR decomposition; and the
//! eigen-decomposition of a symmetric 2×2 matrix in closed form.
//!
//! Every loop runs in a fixed order and every sum is accumulated in index order, so that the bits do not depend on
//! the platform. The one sparse matrix is the symmetric one within its envelope ([`SymmetricEnvelope`]), e.g. the
//! normal equations of a fit with B-splines; other systems are solved densely (see [`crate::GaussNewton`]), and a
//! matrix whose rows and columns fall apart into blocks ([`Matrix::blocks`]) can be decomposed block by block.
//!
//! Comparisons with operators: pivots against `SINGULAR_PIVOT` and the choice of the largest pivot. A pivot is compared
//! with the bound that defines singular, and which of two equal pivots is taken changes nothing but the order of the
//! rows.

use std::cmp::Ordering;
use std::ops::{Index, IndexMut};

use pm_trace::{Counter, Trace};

use crate::compare::{compare_exact, larger_exact};
use crate::math::{atan2, sin_cos, sqrt};
use crate::sets::DisjointSets;
use crate::solve::SolveError;
use crate::vector::{Vec2, Vec3};

/// Margin, in units of the rounding of `f64`, below which a pivot counts as zero relative to the largest pivot.
/// Rounding errors of a factorization grow with the size of the system (about with √n for random rounding, n for the
/// worst case); 64 units cover the dense systems the kernel solves, up to a few hundred unknowns, while any genuinely
/// regular system of that size has pivots far above it.
const PIVOT_ROUNDING_MARGIN: f64 = 64.0;

/// The most sweeps of the method of Jacobi ([`Matrix::symmetric_eigenvalues`]): it converges quadratically, in about ten
/// sweeps for the matrices of a few hundred rows the kernel solves; 50 is far beyond that and only ends a matrix that
/// does not converge, which only NaN entries make.
const JACOBI_SWEEPS_MAX: usize = 50;

/// The size, in units of the rounding of `f64` times the norm of the matrix, below which the entries off the diagonal
/// are no longer rotated away ([`Matrix::symmetric_eigenvalues`]): two units, the rounding of one sum of squares.
const JACOBI_TOLERANCE: f64 = 2.0;

/// A pivot at most this times the largest pivot (or diagonal entry) counts as zero: the system is singular within the
/// rounding of `f64`.
pub const SINGULAR_PIVOT: f64 = PIVOT_ROUNDING_MARGIN * f64::EPSILON;

/// A vector of any length.
///
/// # Cost
/// 24 bytes inline, 8 bytes per entry on the heap.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vector {
    values: Vec<f64>,
}

impl Vector {
    /// The zero vector of length `n`.
    pub fn zeros(n: usize) -> Vector {
        Vector { values: vec![0.0; n] }
    }

    /// The vector with these entries.
    pub fn from_values(values: Vec<f64>) -> Vector {
        Vector { values }
    }

    /// The number of entries.
    pub fn len(&self) -> usize {
        self.values.len()
    }

    /// True if the vector has no entries.
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    /// The entries.
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// The entries, writable.
    pub fn values_mut(&mut self) -> &mut [f64] {
        &mut self.values
    }

    /// The largest absolute value of an entry, 0 for the empty vector. NaN entries make it NaN.
    pub fn max_abs(&self) -> f64 {
        max_abs(&self.values)
    }

    /// The entries, consuming the vector.
    pub fn into_values(self) -> Vec<f64> {
        self.values
    }
}

impl Index<usize> for Vector {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        &self.values[i]
    }
}

impl IndexMut<usize> for Vector {
    fn index_mut(&mut self, i: usize) -> &mut f64 {
        &mut self.values[i]
    }
}

/// A dense matrix of any size, row by row.
///
/// Invariant: `values.len() == rows * columns`. Established by the constructors.
///
/// # Cost
/// 40 bytes inline, 8 bytes per entry on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct Matrix {
    rows: usize,
    columns: usize,
    values: Vec<f64>,
}

impl Matrix {
    /// The zero matrix with `rows` rows and `columns` columns.
    pub fn zeros(rows: usize, columns: usize) -> Matrix {
        Matrix {
            rows,
            columns,
            values: vec![0.0; rows * columns],
        }
    }

    /// The identity of size `n`.
    pub fn identity(n: usize) -> Matrix {
        let mut m = Matrix::zeros(n, n);
        for i in 0..n {
            m[(i, i)] = 1.0;
        }
        m
    }

    /// The matrix with these entries, row by row.
    ///
    /// # Preconditions
    /// `values.len() == rows * columns`.
    pub fn from_rows(rows: usize, columns: usize, values: Vec<f64>) -> Matrix {
        assert_eq!(
            values.len(),
            rows * columns,
            "a {rows}x{columns} matrix has {} entries",
            rows * columns
        );
        Matrix { rows, columns, values }
    }

    /// The number of rows.
    pub fn rows(&self) -> usize {
        self.rows
    }

    /// The number of columns.
    pub fn columns(&self) -> usize {
        self.columns
    }

    /// The entries, row by row.
    pub fn values(&self) -> &[f64] {
        &self.values
    }

    /// Row `i`.
    pub fn row(&self, i: usize) -> &[f64] {
        &self.values[i * self.columns..(i + 1) * self.columns]
    }

    /// The transposed matrix.
    pub fn transposed(&self) -> Matrix {
        let mut t = Matrix::zeros(self.columns, self.rows);
        for i in 0..self.rows {
            for j in 0..self.columns {
                t[(j, i)] = self[(i, j)];
            }
        }
        t
    }

    /// The product with a vector, each entry summed in column order.
    ///
    /// # Preconditions
    /// `v.len() == columns`.
    pub fn mul_vector(&self, v: &Vector) -> Vector {
        assert_eq!(
            v.len(),
            self.columns,
            "a vector of length {} times a matrix with {} columns",
            v.len(),
            self.columns
        );
        Vector::from_values((0..self.rows).map(|i| dot(self.row(i), v.values())).collect())
    }

    /// The product with the matrix `other`, each entry summed in the order of the inner index.
    ///
    /// # Parameters
    /// - `other`: the right factor; its number of rows is the number of columns of `self`.
    ///
    /// # Returns
    /// The matrix with `self.rows()` rows and `other.columns()` columns.
    ///
    /// # Preconditions
    /// `self.columns() == other.rows()`.
    ///
    /// # Cost
    /// O(rows · columns · other.columns()), one allocation of the result; the loops run along the rows of both
    /// factors.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// let a = Matrix::from_rows(2, 2, vec![1.0, 2.0, 3.0, 4.0]);
    /// let b = Matrix::from_rows(2, 1, vec![1.0, -1.0]);
    /// // (1 − 2, 3 − 4): the product of a 2×2 matrix with a column.
    /// assert_eq!(a.times(&b).values(), &[-1.0, -1.0]);
    /// ```
    pub fn times(&self, other: &Matrix) -> Matrix {
        assert_eq!(
            self.columns, other.rows,
            "a matrix with {} columns times one with {} rows",
            self.columns, other.rows
        );
        let mut product = Matrix::zeros(self.rows, other.columns);
        for i in 0..self.rows {
            Trace::count(Counter::MatrixRounds, 1);
            for k in 0..self.columns {
                let factor = self.values[i * self.columns + k];
                let row = &other.values[k * other.columns..(k + 1) * other.columns];
                for (entry, &value) in product.values[i * other.columns..(i + 1) * other.columns]
                    .iter_mut()
                    .zip(row)
                {
                    *entry += factor * value;
                }
            }
        }
        product
    }

    /// The entrywise sum of the matrix and `other`, and with `factor` the sum with `factor` times `other`.
    ///
    /// # Parameters
    /// - `other`: the second summand, of the size of `self`.
    /// - `factor`: the weight of `other`; 1 for the sum, −1 for the difference.
    ///
    /// # Preconditions
    /// Both matrices have the same numbers of rows and columns.
    ///
    /// # Cost
    /// O(rows · columns), one allocation of the result.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// let a = Matrix::from_rows(1, 2, vec![1.0, 2.0]);
    /// let b = Matrix::from_rows(1, 2, vec![10.0, 20.0]);
    /// assert_eq!(a.plus(&b, 1.0).values(), &[11.0, 22.0]);
    /// assert_eq!(a.plus(&b, -1.0).values(), &[-9.0, -18.0]);
    /// ```
    pub fn plus(&self, other: &Matrix, factor: f64) -> Matrix {
        assert!(
            self.rows == other.rows && self.columns == other.columns,
            "the sum of a {}×{} matrix and a {}×{} matrix",
            self.rows,
            self.columns,
            other.rows,
            other.columns
        );
        let mut sum = self.clone();
        for (entry, &value) in sum.values.iter_mut().zip(&other.values) {
            *entry += factor * value;
        }
        sum
    }

    /// The Cholesky decomposition A = L·Lᵀ of a symmetric, positive definite matrix.
    ///
    /// Only the envelope of the lower triangle is factored: row i of L has no entry left of the first entry of row i
    /// of A that is not zero, because the decomposition fills nothing outside that envelope. A banded matrix, e.g. the
    /// normal equations of a fit with B-splines, so costs O(n · b²) for the half bandwidth b instead of O(n³ / 3); the
    /// entries computed are the same, sum by sum, as for the dense decomposition, because every term left out is a
    /// product with zero. The decomposition is that of [`SymmetricEnvelope::cholesky`], to which the envelope of the
    /// matrix is copied; who builds a sparse matrix builds it there and saves the n² entries of the dense one.
    ///
    /// # Preconditions
    /// The matrix is square and symmetric (only the lower triangle is read).
    ///
    /// # Errors
    /// As for [`SymmetricEnvelope::cholesky`].
    ///
    /// # Cost
    /// O(n²) to find the envelope, then as for [`SymmetricEnvelope::cholesky`]; one allocation of the envelope, at
    /// most n² / 2 entries.
    pub fn cholesky(&self) -> Result<Cholesky, SolveError> {
        assert_eq!(
            self.rows, self.columns,
            "the Cholesky decomposition needs a square matrix"
        );
        let n = self.rows;
        let first: Vec<usize> = (0..n)
            .map(|i| (0..i).find(|&k| self[(i, k)] != 0.0).unwrap_or(i))
            .collect();
        let mut envelope = SymmetricEnvelope::zeros(first);
        for i in 0..n {
            for j in envelope.first[i]..=i {
                envelope.add(i, j, self[(i, j)]);
            }
        }
        envelope.cholesky()
    }

    /// The QR decomposition with column pivoting, A·P = Q·R, by Householder reflections. At every step the column
    /// with the largest remaining norm becomes the pivot (the lowest index on ties), so the diagonal of R falls in
    /// magnitude and reveals the rank.
    ///
    /// # Cost
    /// O(m · n · min(m, n)); one copy of the matrix.
    pub fn qr(&self) -> QR {
        let (m, n) = (self.rows, self.columns);
        let steps = m.min(n);
        let mut r = self.clone();
        let mut permutation: Vec<usize> = (0..n).collect();
        let mut tau = vec![0.0; steps];
        for k in 0..steps {
            Trace::count(Counter::MatrixRounds, 1);
            let mut pivot = k;
            let mut best = f64::NEG_INFINITY;
            for j in k..n {
                let norm = r.column_norm(k, j);
                if norm > best {
                    best = norm;
                    pivot = j;
                }
            }
            if pivot != k {
                for i in 0..m {
                    r.values.swap(i * n + k, i * n + pivot);
                }
                permutation.swap(k, pivot);
            }
            tau[k] = reflect_column(&mut r, k, k);
        }
        QR { r, tau, permutation }
    }

    /// The rows that depend linearly on earlier rows, in the order of the rows (e.g. redundant constraints).
    ///
    /// Row i is dependent if its distance from the span of the independent rows before it is at most `threshold`,
    /// the same measure as the diagonal of R in [`QR::rank`]. Computed by Householder reflections on the transpose in
    /// row order, skipping dependent rows. This is a decomposition of its own, not part of [`QR`]: the QR
    /// decomposition pivots its columns and so cannot answer questions about rows in their order, and keeping a copy
    /// of the matrix in every QR only for this would double its memory.
    ///
    /// # Preconditions
    /// `threshold` ≥ 0.
    ///
    /// # Cost
    /// O(m · n · min(m, n)); one copy of the matrix.
    pub fn dependent_rows(&self, threshold: f64) -> Vec<usize> {
        assert!(threshold >= 0.0, "a rank threshold is not negative, got {threshold}");
        let mut t = self.transposed();
        let m = t.columns;
        let mut rank = 0;
        let mut dependent = Vec::new();
        for i in 0..m {
            Trace::count(Counter::MatrixRounds, 1);
            // Every reflection so far was applied to this column when it was built (see reflect_column), so the
            // entries from row `rank` on are the part of row i outside the span of the independent rows before it.
            let residual = t.column_norm(rank, i);
            if residual <= threshold {
                dependent.push(i);
                continue;
            }
            reflect_column(&mut t, rank, i);
            rank += 1;
        }
        dependent
    }

    /// An orthonormal basis of the null space of the matrix: the vectors x with A·x = 0, as the columns of a matrix
    /// of n rows and n − r columns, r the rank. It is the trailing columns of the orthogonal factor of the QR
    /// decomposition of Aᵀ, whose first r columns span the range of Aᵀ, the row space of A, so the others are
    /// orthogonal to every row of A. Unlike [`QR::null_space`], whose basis solves with the triangular factor and is not
    /// orthonormal, the basis does not amplify the rounding of a problem posed in it: the reduced normal equations
    /// of a constrained fit have the condition number of the fit and not that of the basis too.
    ///
    /// The rank is decided as [`QR::solve`] does: a diagonal entry of R of Aᵀ at most [`SINGULAR_PIVOT`] times the
    /// largest counts as zero.
    ///
    /// # Returns
    /// The matrix with n rows and n − r columns, `NᵀN` the identity; no columns if the matrix has full column rank.
    ///
    /// # Cost
    /// O(n · m · min(n, m)) for the decomposition and O(n² · (n − r)) for the basis; two allocations of the size of
    /// the matrix and one of the result.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // The plane x + y + z = 0 has two orthonormal vectors in it.
    /// let a = Matrix::from_rows(1, 3, vec![1.0, 1.0, 1.0]);
    /// let null = a.orthonormal_null_space();
    /// assert_eq!((null.rows(), null.columns()), (3, 2));
    /// let x: f64 = (0..3).map(|i| null[(i, 0)]).sum();
    /// assert!(x.abs() < 1e-15);
    /// ```
    pub fn orthonormal_null_space(&self) -> Matrix {
        let n = self.columns;
        let qr = self.transposed().qr();
        let rank = qr.rank(SINGULAR_PIVOT * qr.largest_pivot());
        let mut basis = Matrix::zeros(n, n - rank);
        for free in 0..n - rank {
            Trace::count(Counter::MatrixRounds, 1);
            let column = qr.q_column(rank + free);
            for i in 0..n {
                basis[(i, free)] = column[i];
            }
        }
        basis
    }

    /// The eigenvalues of the symmetric matrix, ascending, by the cyclic method of Jacobi: every pair of off-diagonal
    /// entries above the diagonal is rotated to zero in turn, sweep after sweep, until the entries off the diagonal
    /// are below the rounding of the matrix. The rotations are orthogonal, so the eigenvalues are those of the matrix,
    /// each to within about a hundred units of the rounding times the largest magnitude of an eigenvalue: a small
    /// eigenvalue is found to that absolute accuracy, not to its own size.
    ///
    /// # Returns
    /// The n eigenvalues, smallest first, with multiplicity.
    ///
    /// # Preconditions
    /// The matrix is square and symmetric (only the lower triangle is read), without NaN.
    ///
    /// # Cost
    /// O(n³) per sweep, about ten sweeps; one copy of the matrix.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // [[2, 1], [1, 2]] has the eigenvalues 1 and 3.
    /// let a = Matrix::from_rows(2, 2, vec![2.0, 1.0, 1.0, 2.0]);
    /// let eigenvalues = a.symmetric_eigenvalues();
    /// assert!((eigenvalues[0] - 1.0).abs() < 1e-14 && (eigenvalues[1] - 3.0).abs() < 1e-14);
    /// ```
    pub fn symmetric_eigenvalues(&self) -> Vec<f64> {
        assert_eq!(
            self.rows, self.columns,
            "the eigenvalues of a symmetric matrix need a square matrix"
        );
        let n = self.rows;
        let mut a = Matrix::zeros(n, n);
        for i in 0..n {
            for j in 0..=i {
                a[(i, j)] = self[(i, j)];
                a[(j, i)] = self[(i, j)];
            }
        }
        let scale = sqrt((0..n).fold(0.0, |sum, i| (0..n).fold(sum, |sum, j| sum + a[(i, j)] * a[(i, j)])));
        for _ in 0..JACOBI_SWEEPS_MAX {
            let off = sqrt((0..n).fold(0.0, |sum, p| (p + 1..n).fold(sum, |sum, q| sum + a[(p, q)] * a[(p, q)])));
            // Twice the rounding of the matrix: below it the rotations only churn the rounding.
            if off <= JACOBI_TOLERANCE * f64::EPSILON * scale {
                break;
            }
            for p in 0..n {
                Trace::count(Counter::MatrixRounds, 1);
                for q in p + 1..n {
                    let apq = a[(p, q)];
                    if apq == 0.0 {
                        continue;
                    }
                    // The rotation that zeroes the entry (p, q): tan θ = t, the root of t² + 2 t cot 2θ − 1 = 0 of
                    // the smaller magnitude.
                    let theta = (a[(q, q)] - a[(p, p)]) / (2.0 * apq);
                    let root = sqrt(theta * theta + 1.0);
                    let t = if theta >= 0.0 {
                        1.0 / (theta + root)
                    } else {
                        -1.0 / (root - theta)
                    };
                    let c = 1.0 / sqrt(t * t + 1.0);
                    let s = t * c;
                    a[(p, p)] -= t * apq;
                    a[(q, q)] += t * apq;
                    a[(p, q)] = 0.0;
                    a[(q, p)] = 0.0;
                    for r in (0..n).filter(|&r| r != p && r != q) {
                        let (arp, arq) = (a[(r, p)], a[(r, q)]);
                        a[(r, p)] = c * arp - s * arq;
                        a[(p, r)] = a[(r, p)];
                        a[(r, q)] = s * arp + c * arq;
                        a[(q, r)] = a[(r, q)];
                    }
                }
            }
        }
        let mut eigenvalues: Vec<f64> = (0..n).map(|i| a[(i, i)]).collect();
        eigenvalues.sort_by(|x, y| compare_exact(*x, *y, "eigenvalues of one matrix: an order of numbers"));
        eigenvalues
    }

    /// The largest Euclidean norm of a column, 0 for a matrix without columns or rows: the magnitude of the first
    /// pivot of [`Matrix::qr`] ([`QR::largest_pivot`]), without the decomposition. A scale for the
    /// thresholds of the rank where only the threshold is needed, or where the matrix is decomposed in blocks
    /// ([`Matrix::blocks`]), whose first pivots are smaller than that of the whole.
    ///
    /// The squares are summed row by row into one sum per column, in row order as the norm of one column sums them,
    /// so that the matrix is read in its order in memory instead of a column at a time.
    ///
    /// # Cost
    /// O(m · n), one allocation of n sums.
    pub fn largest_column_norm(&self) -> f64 {
        let mut squares = vec![0.0; self.columns];
        for i in 0..self.rows {
            for (s, &v) in squares.iter_mut().zip(self.row(i)) {
                *s += v * v;
            }
        }
        squares.into_iter().fold(0.0, |m: f64, s| m.max(sqrt(s)))
    }

    /// The blocks of the matrix: the connected components of the graph in which a row and a column are linked when
    /// their entry is not zero. Every row and every column lies in exactly one block; a row or a column without an
    /// entry that is not zero is a block of its own. The entries outside the blocks are zero, so the matrix is,
    /// after permuting its rows and columns, block diagonal: its rank is the sum of the ranks of the blocks, its null
    /// space the sum of theirs, and a row depends on earlier rows exactly when it depends on the earlier rows of its
    /// block. A decomposition of a block (e.g. [`Matrix::qr`] of [`Matrix::submatrix`]) costs then only what the
    /// block costs, e.g. for the Jacobian of a sketch, whose entities couple only through shared points.
    ///
    /// The rows and columns of a block ascend; the blocks are ordered by their first row, those without rows after
    /// them by their column.
    ///
    /// # Cost
    /// O(m · n) for reading the entries, disjoint sets over m + n nodes; one allocation per block.
    pub fn blocks(&self) -> Vec<MatrixBlock> {
        let (m, n) = (self.rows, self.columns);
        // Nodes 0..m are the rows, m..m + n the columns.
        let mut sets = DisjointSets::new(m + n);
        for i in 0..m {
            for (j, &value) in self.row(i).iter().enumerate() {
                if value != 0.0 {
                    sets.union(i, m + j);
                }
            }
        }
        sets.groups()
            .into_iter()
            .map(|group| {
                let split = group.partition_point(|&node| node < m);
                MatrixBlock {
                    rows: group[..split].to_vec(),
                    columns: group[split..].iter().map(|&node| node - m).collect(),
                }
            })
            .collect()
    }

    /// The matrix of the entries at the given rows and columns, in their order.
    ///
    /// # Preconditions
    /// Every row is below [`Matrix::rows`], every column below [`Matrix::columns`].
    ///
    /// # Cost
    /// O(rows · columns), one allocation.
    pub fn submatrix(&self, rows: &[usize], columns: &[usize]) -> Matrix {
        let mut values = Vec::with_capacity(rows.len() * columns.len());
        for &i in rows {
            let row = self.row(i);
            values.extend(columns.iter().map(|&j| row[j]));
        }
        Matrix::from_rows(rows.len(), columns.len(), values)
    }

    /// The Euclidean norm of column `column` from row `from` down, the squares summed in row order: the part of the
    /// column a Householder reflection at row `from` acts on.
    fn column_norm(&self, from: usize, column: usize) -> f64 {
        sqrt((from..self.rows).fold(0.0, |s, i| s + self[(i, column)] * self[(i, column)]))
    }
}

impl Index<(usize, usize)> for Matrix {
    type Output = f64;
    fn index(&self, (i, j): (usize, usize)) -> &f64 {
        assert!(
            i < self.rows && j < self.columns,
            "entry ({i}, {j}) of a {}x{} matrix",
            self.rows,
            self.columns
        );
        &self.values[i * self.columns + j]
    }
}

impl IndexMut<(usize, usize)> for Matrix {
    fn index_mut(&mut self, (i, j): (usize, usize)) -> &mut f64 {
        assert!(
            i < self.rows && j < self.columns,
            "entry ({i}, {j}) of a {}x{} matrix",
            self.rows,
            self.columns
        );
        &mut self.values[i * self.columns + j]
    }
}

/// The largest absolute value of `values` (their maximum norm), 0 for none; NaN if any value is NaN, so that a NaN
/// never counts as small, e.g. as an improvement of a residual or as the error estimate of a piece of an integral.
/// For vectors of fixed size as well as for [`Vector`].
///
/// # Cost
/// O(n), no allocation.
#[inline]
pub fn max_abs(values: &[f64]) -> f64 {
    values.iter().fold(0.0, |m: f64, &v| {
        if v.is_nan() || m.is_nan() {
            f64::NAN
        } else {
            m.max(v.abs())
        }
    })
}

/// Sum of the products of two slices of equal length, in index order.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).fold(0.0, |s, (x, y)| s + x * y)
}

/// Builds the Householder reflection that zeroes column `column` of `r` below row `k`, applies it to the columns
/// after `column`, and stores it: the diagonal entry becomes β, the entries below hold v (with v₀ = 1 implied).
/// Returns τ of H = I − τ·v·vᵀ; 0 if the column is already zero below and on row `k`.
fn reflect_column(r: &mut Matrix, k: usize, column: usize) -> f64 {
    let m = r.rows;
    let x0 = r[(k, column)];
    let norm = r.column_norm(k, column);
    if norm == 0.0 {
        return 0.0;
    }
    let beta = if x0 >= 0.0 { -norm } else { norm };
    let v0 = x0 - beta;
    for i in k + 1..m {
        r[(i, column)] /= v0;
    }
    let tau = (beta - x0) / beta;
    r[(k, column)] = beta;
    for j in column + 1..r.columns {
        apply_reflection(r, k, column, tau, j);
    }
    tau
}

/// Applies the reflection stored at row `k` of column `column` of `r` to column `target`.
fn apply_reflection(r: &mut Matrix, k: usize, column: usize, tau: f64, target: usize) {
    if tau == 0.0 {
        return;
    }
    let m = r.rows;
    let mut s = r[(k, target)];
    for i in k + 1..m {
        s += r[(i, column)] * r[(i, target)];
    }
    s *= tau;
    r[(k, target)] -= s;
    for i in k + 1..m {
        let v = r[(i, column)];
        r[(i, target)] -= s * v;
    }
}

/// A symmetric matrix stored by the lower triangle within its envelope: row i from its first column `first[i]` to the
/// diagonal, every entry left of it zero. E.g. the normal equations of a fit with B-splines, whose row i couples
/// control point i only with the degree points beside it (and, on a closed curve, with the first ones).
///
/// Invariant: for an n×n matrix, `first` has n entries with `first[i]` ≤ i, `start` n + 1 with `start[0]` = 0 and
/// `start[i + 1]` − `start[i]` = i + 1 − `first[i]`, and `values` has `start[n]` entries. Established by
/// [`SymmetricEnvelope::zeros`].
///
/// # Cost
/// 8 bytes per entry of the envelope and 16 bytes per row; for a banded matrix of half bandwidth b, O(n · b).
#[derive(Clone, Debug, PartialEq)]
pub struct SymmetricEnvelope {
    /// Per row the first column of the envelope.
    first: Vec<usize>,
    /// Per row the index of its first entry in `values`, and the number of entries at the end.
    start: Vec<usize>,
    /// The rows of the lower triangle within the envelope, from `first[i]` to the diagonal.
    values: Vec<f64>,
}

impl SymmetricEnvelope {
    /// The zero matrix with the envelope `first`: row i holds the columns from `first[i]` to i.
    ///
    /// # Preconditions
    /// `first[i]` ≤ i for every row.
    ///
    /// # Cost
    /// One allocation of the envelope and two of n + 1 entries.
    pub fn zeros(first: Vec<usize>) -> SymmetricEnvelope {
        let n = first.len();
        let mut start = Vec::with_capacity(n + 1);
        start.push(0);
        for (i, &f) in first.iter().enumerate() {
            assert!(
                f <= i,
                "the envelope of row {i} begins at column {f}, right of the diagonal"
            );
            start.push(start[i] + i + 1 - f);
        }
        let size = start[n];
        SymmetricEnvelope {
            first,
            start,
            values: vec![0.0; size],
        }
    }

    /// The number of rows (and columns).
    pub fn size(&self) -> usize {
        self.first.len()
    }

    /// The first column of the envelope of row i.
    ///
    /// # Preconditions
    /// i is below the size.
    pub fn first(&self, i: usize) -> usize {
        self.first[i]
    }

    /// The entry (i, j) of the lower triangle, j ≤ i, and with it (j, i); zero outside the envelope.
    ///
    /// # Preconditions
    /// j ≤ i < size.
    pub fn at(&self, i: usize, j: usize) -> f64 {
        assert!(j <= i, "the lower triangle holds ({i}, {j}) only for j ≤ i");
        if j < self.first[i] {
            0.0
        } else {
            self.values[self.start[i] + j - self.first[i]]
        }
    }

    /// Adds `value` to the entry (i, j) of the lower triangle, j ≤ i, and so to (j, i).
    ///
    /// # Preconditions
    /// j ≤ i < size, and (i, j) lies in the envelope: `first[i]` ≤ j.
    pub fn add(&mut self, i: usize, j: usize, value: f64) {
        assert!(
            self.first[i] <= j && j <= i,
            "({i}, {j}) lies outside the envelope of the lower triangle, which begins at column {}",
            self.first[i]
        );
        self.values[self.start[i] + j - self.first[i]] += value;
    }

    /// Divides every entry (i, j) by `by[i]` · `by[j]`: the matrix D⁻¹ A D⁻¹ of the diagonal matrix D of `by`, e.g. the
    /// normal equations in unknowns scaled to a unit diagonal.
    ///
    /// # Preconditions
    /// `by` has the size of the matrix and only positive entries.
    ///
    /// # Cost
    /// One multiplication and one division per entry of the envelope, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::SymmetricEnvelope;
    ///
    /// let mut a = SymmetricEnvelope::zeros(vec![0, 0]);
    /// a.add(0, 0, 4.0);
    /// a.add(1, 0, 6.0);
    /// a.add(1, 1, 9.0);
    /// a.scale_down(&[2.0, 3.0]);
    /// assert_eq!([a.at(0, 0), a.at(1, 0), a.at(1, 1)], [1.0, 1.0, 1.0]);
    /// ```
    pub fn scale_down(&mut self, by: &[f64]) {
        assert!(
            by.len() == self.size() && by.iter().all(|&x| x > 0.0),
            "a positive scale per row of the matrix"
        );
        for (i, &of_row) in by.iter().enumerate() {
            let row = &mut self.values[self.start[i]..self.start[i + 1]];
            for (x, &of_column) in row.iter_mut().zip(&by[self.first[i]..=i]) {
                *x /= of_row * of_column;
            }
        }
    }

    /// The Cholesky decomposition A = L·Lᵀ of the matrix ([`SymmetricEnvelope::cholesky_raised`] by nothing).
    ///
    /// # Errors
    /// Those of [`SymmetricEnvelope::cholesky_raised`].
    ///
    /// # Cost
    /// That of [`SymmetricEnvelope::cholesky_raised`].
    pub fn cholesky(self) -> Result<Cholesky, SolveError> {
        self.cholesky_raised(0.0)
    }

    /// The Cholesky decomposition A + μ I = L·Lᵀ of the matrix A with every diagonal entry raised by μ = `by`, e.g.
    /// the damped normal equations, which are tried with one μ after the other. L lies within the envelope of A: it
    /// fills nothing outside it. Every entry of L is a sum in the order of its columns, the same in every bit as for
    /// the dense decomposition: every term left out, and every term added by the zeros that complete a panel, is a
    /// product with zero, ±0, and subtracting it changes no sum but −0.0. No sum is −0.0: it begins at an entry of A,
    /// which [`SymmetricEnvelope::add`] begins at +0.0 and which so is never −0.0, and in rounding to nearest a
    /// difference is −0.0 only where its first term is.
    ///
    /// L is computed panel by panel ([`PANEL_ROWS`] rows), and within a panel one block of [`PANEL_ROWS`] columns at a
    /// time: the sums of the entries of a block do not depend on each other as far as the columns before the block, so
    /// they run side by side, each in its own order ([`subtract_products`]).
    ///
    /// # Errors
    /// [`SolveError::Singular`] if a pivot is not above [`SINGULAR_PIVOT`] times the largest diagonal entry: the
    /// matrix is not positive definite within rounding.
    ///
    /// # Cost
    /// O(Σ (envelope of row i)²), for a banded matrix O(n · b²) and at most O(n³ / 3); one allocation of L, as large as
    /// the envelope completed to panels, and three of one entry per panel.
    pub fn cholesky_raised(&self, by: f64) -> Result<Cholesky, SolveError> {
        let n = self.size();
        let largest = (0..n).fold(0.0, |m: f64, i| m.max((self.at(i, i) + by).abs()));
        let mut l = Cholesky::zeros(&self.first);
        for p in 0..l.first.len() {
            let from = l.first[p];
            let (before, panel) = l.columns.split_at_mut(l.start[p]);
            let panel = &mut panel[..PANEL_ROWS * (p + 1) - from];
            let rows = PANEL_ROWS * p..n.min(PANEL_ROWS * (p + 1));
            for (r, i) in rows.clone().enumerate() {
                let row = &self.values[self.start[i]..self.start[i + 1]];
                let columns = &mut panel[self.first[i] - from..][..row.len()];
                for k in 0..row.len() {
                    columns[k][r] = row[k];
                }
                columns[row.len() - 1][r] += by;
            }
            // The blocks of columns before the diagonal, each with the finished panel q of the rows of its columns.
            for q in from / PANEL_ROWS..p {
                let finished = &before[l.start[q]..l.start[q + 1]];
                let common = from.max(l.first[q]);
                let (left, diagonal) = finished[common - l.first[q]..].split_at(PANEL_ROWS * q - common);
                let (known, rest) = panel.split_at_mut(PANEL_ROWS * q - from);
                let block = rest
                    .first_chunk_mut()
                    .expect("a panel holds the blocks before its diagonal");
                subtract_products(block, &known[common - from..], left);
                for j in 0..PANEL_ROWS {
                    for k in 0..j {
                        for r in 0..PANEL_ROWS {
                            block[j][r] -= block[k][r] * diagonal[k][j];
                        }
                    }
                    for x in &mut block[j] {
                        *x /= diagonal[j][j];
                    }
                }
            }
            // The block on the diagonal, whose columns are rows of the panel itself.
            let (known, rest) = panel.split_at_mut(PANEL_ROWS * p - from);
            let block: &mut [PanelColumn; PANEL_ROWS] = rest.first_chunk_mut().expect("a panel ends with its diagonal");
            subtract_products(block, known, known);
            for r in 0..rows.len() {
                Trace::count(Counter::MatrixRounds, 1);
                for j in 0..r {
                    let mut s = block[j][r];
                    for column in &block[..j] {
                        s -= column[r] * column[j];
                    }
                    block[j][r] = s / block[j][j];
                }
                let mut d = block[r][r];
                for column in &block[..r] {
                    d -= column[r] * column[r];
                }
                if d.is_nan() || d <= SINGULAR_PIVOT * largest {
                    return Err(SolveError::Singular);
                }
                block[r][r] = sqrt(d);
            }
            // Above the diagonal L is zero, and so are the rows that only complete the last panel.
            for (j, column) in block.iter_mut().enumerate() {
                for (r, x) in column.iter_mut().enumerate() {
                    if r < j || r >= rows.len() {
                        *x = 0.0;
                    }
                }
            }
        }
        Ok(l)
    }
}

/// The rows of a panel of a Cholesky factor ([`Cholesky`]): the entries of 4 rows and 4 columns are summed side by side,
/// 16 sums that fit the registers of every processor with vectors of 2 or 4 numbers, and enough of them that none waits
/// for the rounding of the one before it. Depends on nothing else: the factor is the same for every number.
const PANEL_ROWS: usize = 4;

/// The entries of one column of a panel, one per row.
type PanelColumn = [f64; PANEL_ROWS];

/// Subtracts from `sums[j][r]`, the entry of row r and column j of a block, the products Σ_k `rows[k][r]` ·
/// `columns[k][j]` in the order of k: the terms of a block of the Cholesky decomposition over the columns k before it,
/// `rows` those of the rows of the block and `columns` those of the rows its columns stand for.
///
/// # Cost
/// 16 products per k, no allocation.
fn subtract_products(sums: &mut [PanelColumn; PANEL_ROWS], rows: &[PanelColumn], columns: &[PanelColumn]) {
    let mut block = *sums;
    for (row, column) in rows.iter().zip(columns) {
        for j in 0..PANEL_ROWS {
            for r in 0..PANEL_ROWS {
                block[j][r] -= row[r] * column[j];
            }
        }
    }
    *sums = block;
}

/// The Cholesky decomposition A = L·Lᵀ, with L lower triangular and stored within the envelope of A, in panels of
/// [`PANEL_ROWS`] rows: panel p holds the rows from `PANEL_ROWS` · p on, column by column from the first column in which
/// one of them can be nonzero to the diagonal, the entries of a column beside each other.
///
/// Invariant: for an n×n matrix A, `size` is n and there are ⌈n / `PANEL_ROWS`⌉ panels; per panel p, `first[p]` is a
/// multiple of `PANEL_ROWS` not right of the envelope of any of its rows, and `start[p + 1]` − `start[p]` =
/// `PANEL_ROWS` · (p + 1) − `first[p]`; `columns` has as many entries as `start` ends with, zero left of the envelope of a
/// row, right of the diagonal and in rows beyond n; the diagonal entries L(i, i) are positive; `last[p]` is the last
/// panel with a column among the rows of panel p (at least p). Established by [`SymmetricEnvelope::cholesky`].
///
/// # Cost
/// 8 bytes per entry of the envelope completed to panels, and 24 bytes per panel.
#[derive(Clone, Debug)]
pub struct Cholesky {
    size: usize,
    /// Per panel its first column.
    first: Vec<usize>,
    /// Per panel the index of its first column in `columns`, and the number of columns at the end.
    start: Vec<usize>,
    /// The columns of the panels, panel after panel.
    columns: Vec<PanelColumn>,
    /// Per panel p the last panel whose columns reach the rows of p: below it those columns of L are zero.
    last: Vec<usize>,
}

impl Cholesky {
    /// Room for the factor of a matrix whose row i begins at column `first[i]`, all entries zero.
    fn zeros(first: &[usize]) -> Cholesky {
        let panels: Vec<usize> = first
            .chunks(PANEL_ROWS)
            .map(|rows| rows.iter().min().expect("a panel has a row") / PANEL_ROWS * PANEL_ROWS)
            .collect();
        let mut start = Vec::with_capacity(panels.len() + 1);
        start.push(0);
        let mut last: Vec<usize> = (0..panels.len()).collect();
        for (p, &from) in panels.iter().enumerate() {
            start.push(start[p] + PANEL_ROWS * (p + 1) - from);
            for reached in &mut last[from / PANEL_ROWS..p] {
                *reached = p;
            }
        }
        Cholesky {
            size: first.len(),
            columns: vec![[0.0; PANEL_ROWS]; start[panels.len()]],
            first: panels,
            start,
            last,
        }
    }

    /// The solution x of A·x = b, by forward and back substitution, each within the envelope.
    ///
    /// # Preconditions
    /// `b.len()` is the size of A.
    ///
    /// # Cost
    /// That of [`Cholesky::solve_in_place`]; one allocation.
    pub fn solve(&self, b: &Vector) -> Vector {
        let mut y = b.clone();
        self.solve_in_place(y.values_mut());
        y
    }

    /// Replaces the right side `y` of A·x = b by the solution x, by forward and back substitution, each within the
    /// envelope.
    ///
    /// The forward substitution takes the rows of a panel side by side. The back substitution runs down column i of L
    /// only to the last panel that reaches it (`last`), with the panels between that do not skipped. Both are the same
    /// sums in the same order as over all rows, because every term left out or added by the zeros of a panel is a
    /// product with zero; the solution is that of the substitutions term by term in every bit where `y` holds no −0.0
    /// (see [`SymmetricEnvelope::cholesky`]). Where it does, a sum that is −0.0 becomes +0.0 when a product of a zero
    /// of a panel with a negative value is subtracted, so that a zero of the solution can have the other sign.
    ///
    /// # Preconditions
    /// `y.len()` is the size of A.
    ///
    /// # Cost
    /// Twice as many multiplications as the factor has entries, and as many comparisons as the columns of L span
    /// panels; for a banded matrix of half bandwidth b, O(n · b); no allocation.
    pub fn solve_in_place(&self, y: &mut [f64]) {
        let n = self.size;
        assert_eq!(y.len(), n, "the right-hand side has the size of the matrix");
        for p in 0..self.first.len() {
            let (from, top) = (self.first[p], PANEL_ROWS * p);
            let (left, diagonal) = self.columns[self.start[p]..self.start[p + 1]].split_at(top - from);
            let (known, rest) = y.split_at_mut(top);
            let rows = rest.len().min(PANEL_ROWS);
            let mut sums = [0.0; PANEL_ROWS];
            sums[..rows].copy_from_slice(&rest[..rows]);
            for (column, &x) in left.iter().zip(&known[from..]) {
                for r in 0..PANEL_ROWS {
                    sums[r] -= column[r] * x;
                }
            }
            for r in 0..rows {
                for k in 0..r {
                    sums[r] -= diagonal[k][r] * rest[k];
                }
                rest[r] = sums[r] / diagonal[r][r];
            }
        }
        for i in (0..n).rev() {
            let (p, c) = (i / PANEL_ROWS, i % PANEL_ROWS);
            let own = &self.columns[self.start[p] + i - self.first[p]];
            let mut s = y[i];
            for r in c + 1..PANEL_ROWS.min(n - PANEL_ROWS * p) {
                s -= own[r] * y[PANEL_ROWS * p + r];
            }
            for q in p + 1..=self.last[p] {
                if self.first[q] <= i {
                    let column = &self.columns[self.start[q] + i - self.first[q]];
                    for r in 0..PANEL_ROWS.min(n - PANEL_ROWS * q) {
                        s -= column[r] * y[PANEL_ROWS * q + r];
                    }
                }
            }
            y[i] = s / own[c];
        }
    }

    /// Solves A·X = B for a right-hand side of points, one system per coordinate ([`Cholesky::solve_in_place`]): the
    /// normal equations of a fit of points, whose matrix is the same for x, y and z.
    ///
    /// # Preconditions
    /// `b.len()` is the size of A.
    ///
    /// # Cost
    /// Three solves; one allocation of the result and one of a column.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{SymmetricEnvelope, Vec3};
    ///
    /// // A = diag(2, 4): the points halved and quartered, up to the rounding of the factor √2.
    /// let mut a = SymmetricEnvelope::zeros(vec![0, 1]);
    /// a.add(0, 0, 2.0);
    /// a.add(1, 1, 4.0);
    /// let x = a.cholesky().expect("positive definite").solve_points(&[Vec3::new(2.0, 4.0, 6.0), Vec3::new(4.0, 8.0, 12.0)]);
    /// assert!(x.iter().all(|p| p.coincides(Vec3::new(1.0, 2.0, 3.0), 1e-12)));
    /// ```
    pub fn solve_points(&self, b: &[Vec3]) -> Vec<Vec3> {
        let mut solved = vec![Vec3::ZERO; b.len()];
        let mut column = vec![0.0; b.len()];
        for axis in 0..3 {
            for (c, point) in column.iter_mut().zip(b) {
                *c = point.component(axis);
            }
            self.solve_in_place(&mut column);
            for (point, &c) in solved.iter_mut().zip(&column) {
                let mut coordinates: [f64; 3] = (*point).into();
                coordinates[axis] = c;
                *point = Vec3::from(coordinates);
            }
        }
        solved
    }
}

/// A block of a matrix (see [`Matrix::blocks`]): rows and columns whose entries with the other rows and columns are
/// all zero.
///
/// Invariant: `rows` and `columns` ascend without duplicates, and at least one of them is not empty. Established by
/// [`Matrix::blocks`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MatrixBlock {
    /// The rows of the block, ascending.
    pub rows: Vec<usize>,
    /// The columns of the block, ascending.
    pub columns: Vec<usize>,
}

/// The QR decomposition with column pivoting, A·P = Q·R.
///
/// Invariant: `r` holds R on and above the diagonal and the Householder vectors of Q below it; `tau[k]` is the factor
/// of reflection k; column j of A·P is column `permutation[j]` of A. Established by [`Matrix::qr`].
#[derive(Clone, Debug)]
pub struct QR {
    r: Matrix,
    tau: Vec<f64>,
    permutation: Vec<usize>,
}

impl QR {
    /// The number of diagonal entries of R whose magnitude is above `threshold`.
    ///
    /// # Preconditions
    /// `threshold` ≥ 0.
    pub fn rank(&self, threshold: f64) -> usize {
        assert!(threshold >= 0.0, "a rank threshold is not negative, got {threshold}");
        (0..self.tau.len())
            .filter(|&k| self.r[(k, k)].abs() > threshold)
            .count()
    }

    /// The magnitude of the first diagonal entry of R, the largest; 0 for an empty matrix. A scale for thresholds of
    /// [`QR::rank`].
    pub fn largest_pivot(&self) -> f64 {
        if self.tau.is_empty() { 0.0 } else { self.r[(0, 0)].abs() }
    }

    /// Column `j` of the orthogonal factor Q: Q·eⱼ, with A·P = Q·R. The columns of Q are orthonormal; the first
    /// r = [`QR::rank`] of them span the range of A, the others its orthogonal complement.
    ///
    /// # Parameters
    /// - `j`: the index of the column, below the number of rows of A.
    ///
    /// # Returns
    /// A unit vector with one entry per row of A.
    ///
    /// # Cost
    /// O(m · min(m, n)), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Matrix;
    ///
    /// // The columns of Q of a 2×2 matrix are a basis of the plane turned: orthonormal.
    /// let qr = Matrix::from_rows(2, 2, vec![3.0, 1.0, 4.0, 2.0]).qr();
    /// let (a, b) = (qr.q_column(0), qr.q_column(1));
    /// assert!((a.values()[0] * b.values()[0] + a.values()[1] * b.values()[1]).abs() < 1e-15);
    /// assert!((a.values().iter().map(|x| x * x).sum::<f64>() - 1.0).abs() < 1e-15);
    /// ```
    pub fn q_column(&self, j: usize) -> Vector {
        let m = self.r.rows;
        assert!(j < m, "column {j} of an orthogonal matrix of order {m}");
        let mut y = vec![0.0; m];
        y[j] = 1.0;
        // Q = H₀ H₁ … H_{s−1}: the reflections act in the reverse of the order in which `solve` applies them to b.
        for (k, &tau) in self.tau.iter().enumerate().rev() {
            if tau == 0.0 {
                continue;
            }
            let mut s = y[k];
            for i in k + 1..m {
                s += self.r[(i, k)] * y[i];
            }
            s *= tau;
            y[k] -= s;
            for i in k + 1..m {
                y[i] -= s * self.r[(i, k)];
            }
        }
        Vector::from_values(y)
    }

    /// The least-squares solution x of min |A·x − b|. Diagonal entries of R at most [`SINGULAR_PIVOT`] times the
    /// largest count as zero; their components of x in the pivoted order are 0 (the basic solution).
    ///
    /// # Preconditions
    /// `b.len()` is the number of rows of A.
    ///
    /// # Cost
    /// O(m · n), two allocations.
    pub fn solve(&self, b: &Vector) -> Vector {
        let (m, n) = (self.r.rows, self.r.columns);
        assert_eq!(b.len(), m, "the right-hand side has one entry per row");
        let mut y = b.values().to_vec();
        for (k, &tau) in self.tau.iter().enumerate() {
            if tau == 0.0 {
                continue;
            }
            let mut s = y[k];
            for i in k + 1..m {
                s += self.r[(i, k)] * y[i];
            }
            s *= tau;
            y[k] -= s;
            for i in k + 1..m {
                y[i] -= s * self.r[(i, k)];
            }
        }
        let rank = self.rank(SINGULAR_PIVOT * self.largest_pivot());
        let mut z = vec![0.0; n];
        for i in (0..rank).rev() {
            let mut s = y[i];
            for j in i + 1..rank {
                s -= self.r[(i, j)] * z[j];
            }
            z[i] = s / self.r[(i, i)];
        }
        let mut x = Vector::zeros(n);
        for (j, &p) in self.permutation.iter().enumerate() {
            x[p] = z[j];
        }
        x
    }

    /// A basis of the null space of A: n − r columns, r = [`QR::rank`] with `threshold`. Column j is
    /// P·(−R₁₁⁻¹·R₁₂·eⱼ, eⱼ), so the basis is not orthonormal, but A times it is zero up to the neglected part of R.
    ///
    /// # Preconditions
    /// `threshold` ≥ 0.
    ///
    /// # Cost
    /// O(n² · r), one matrix of n × (n − r).
    pub fn null_space(&self, threshold: f64) -> Matrix {
        let n = self.r.columns;
        let rank = self.rank(threshold);
        let mut basis = Matrix::zeros(n, n - rank);
        for free in 0..n - rank {
            Trace::count(Counter::MatrixRounds, 1);
            let column = rank + free;
            let mut w = vec![0.0; n];
            w[column] = 1.0;
            for i in (0..rank).rev() {
                let mut s = -self.r[(i, column)];
                for j in i + 1..rank {
                    s -= self.r[(i, j)] * w[j];
                }
                w[i] = s / self.r[(i, i)];
            }
            for (j, &p) in self.permutation.iter().enumerate() {
                basis[(p, free)] = w[j];
            }
        }
        basis
    }
}

/// The eigen-decomposition of the symmetric 2×2 matrix [[a, b], [b, c]] in closed form: its eigenvalues are
/// m ± r with the mean m = (a + c) / 2 and the radius r = √(((a − c) / 2)² + b²), and the eigenvector of m + r lies at
/// the angle atan2(b, (a − c) / 2) / 2 from the x axis, the one of m − r perpendicular to it. E.g. the principal
/// curvatures of a quadratic form, or the semi-axes of an ellipse from two conjugate semi-diameters.
///
/// Invariant: `radius` = √(`half_difference`² + `off_diagonal`²) ≥ 0. Established by [`SymmetricEigen2::new`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SymmetricEigen2 {
    mean: f64,
    half_difference: f64,
    off_diagonal: f64,
    radius: f64,
}

impl SymmetricEigen2 {
    /// The decomposition of [[a, b], [b, c]].
    ///
    /// # Cost
    /// One square root; the angle is computed only when asked for.
    pub fn new(a: f64, b: f64, c: f64) -> SymmetricEigen2 {
        let half_difference = (a - c) / 2.0;
        SymmetricEigen2 {
            mean: (a + c) / 2.0,
            half_difference,
            off_diagonal: b,
            radius: sqrt(half_difference * half_difference + b * b),
        }
    }

    /// The mean of the eigenvalues, half the trace.
    pub fn mean(&self) -> f64 {
        self.mean
    }

    /// Half the difference of the eigenvalues, ≥ 0.
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// The larger eigenvalue, mean + radius.
    pub fn larger(&self) -> f64 {
        self.mean + self.radius
    }

    /// The smaller eigenvalue, mean − radius.
    pub fn smaller(&self) -> f64 {
        self.mean - self.radius
    }

    /// The angle of the eigenvector of the larger eigenvalue from the x axis, atan2(b, (a − c) / 2) / 2, in
    /// [−π/2, π/2]; 0 for a multiple of the identity, where every direction is an eigenvector.
    ///
    /// # Cost
    /// One arctangent.
    pub fn angle(&self) -> f64 {
        atan2(self.off_diagonal, self.half_difference) / 2.0
    }

    /// The unit eigenvector of the larger eigenvalue, at [`SymmetricEigen2::angle`]; the one of the smaller is its
    /// [`Vec2::perpendicular`].
    ///
    /// # Cost
    /// One arctangent, one sine and cosine.
    pub fn axis(&self) -> Vec2 {
        let (sin, cos) = sin_cos(self.angle());
        Vec2::new(cos, sin)
    }

    /// The square root of the larger eigenvalue: for a positive semi-definite matrix the larger singular value, e.g.
    /// the major semi-axis of an ellipse. An eigenvalue below zero by rounding counts as zero.
    ///
    /// # Preconditions
    /// The matrix is positive semi-definite up to rounding.
    ///
    /// # Cost
    /// One square root.
    pub fn larger_root(&self) -> f64 {
        sqrt(larger_exact(
            self.larger(),
            0.0,
            "an eigenvalue of a positive semi-definite matrix, below zero only by rounding; a tie changes nothing",
        ))
    }

    /// The square root of the smaller eigenvalue, e.g. the minor semi-axis of an ellipse; an eigenvalue below zero by
    /// rounding counts as zero. Never above [`SymmetricEigen2::larger_root`], since the square root is monotonic.
    ///
    /// # Preconditions
    /// The matrix is positive semi-definite up to rounding.
    ///
    /// # Cost
    /// One square root.
    pub fn smaller_root(&self) -> f64 {
        sqrt(larger_exact(
            self.smaller(),
            0.0,
            "an eigenvalue of a positive semi-definite matrix, below zero only by rounding; a tie changes nothing",
        ))
    }

    /// True if the larger eigenvalue is the one of larger magnitude; on a tie of the magnitudes it is, so that the
    /// second of [`SymmetricEigen2::by_magnitude`] is always the larger.
    fn larger_dominates(&self) -> bool {
        compare_exact(
            self.larger().abs(),
            self.smaller().abs(),
            "the magnitudes of the eigenvalues, of which the larger is the second; on a tie either axis",
        ) != Ordering::Less
    }

    /// The eigenvalues (λ₁, λ₂) ordered by magnitude, |λ₁| ≤ |λ₂|; on a tie λ₂ is the larger.
    ///
    /// # Preconditions
    /// The eigenvalues are not NaN.
    pub fn by_magnitude(&self) -> (f64, f64) {
        if self.larger_dominates() {
            (self.smaller(), self.larger())
        } else {
            (self.larger(), self.smaller())
        }
    }

    /// The unit eigenvector of λ₂, the eigenvalue of larger magnitude of [`SymmetricEigen2::by_magnitude`]; the one of
    /// λ₁ is its [`Vec2::perpendicular`].
    ///
    /// # Preconditions
    /// The eigenvalues are not NaN.
    ///
    /// # Cost
    /// One arctangent, one sine and cosine.
    pub fn dominant_axis(&self) -> Vec2 {
        if self.larger_dominates() {
            self.axis()
        } else {
            self.axis().perpendicular()
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_trace::{TraceLevel, monotonic_clock};

    use super::*;

    /// The share of its size, and of 1 below it, by which an entry of a solution may differ between two ways of
    /// computing it and still be the same entry: the accuracy of a measurement, far above the rounding of either way
    /// and far below what a wrong solution differs by.
    const SAME_ENTRY: f64 = crate::MEASURE_ACCURACY;

    /// The rounds of dense matrix operations `f` counts.
    fn matrix_rounds<T>(f: impl FnOnce() -> T) -> u64 {
        let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
        record.expect("recorded").counters.get(Counter::MatrixRounds)
    }

    #[test]
    fn dense_operations_count_a_round_per_row_or_column() {
        let a = Matrix::from_rows(3, 2, vec![1.0, 2.0, 3.0, 4.0, 5.0, 7.0]);
        assert_eq!(matrix_rounds(|| a.times(&a.transposed())), 3, "a row of the product");
        assert_eq!(matrix_rounds(|| a.qr()), 2, "a column of the factorization");
        let gram = a.transposed().times(&a);
        assert_eq!(matrix_rounds(|| gram.cholesky()), 2, "a row of the factor");
        assert_eq!(matrix_rounds(|| a.dependent_rows(0.0)), 3, "a row tested");
        let wide = a.transposed();
        assert_eq!(
            matrix_rounds(|| wide.orthonormal_null_space()),
            2 + 1,
            "the factorization, then a basis vector"
        );
        let qr = wide.qr();
        assert_eq!(matrix_rounds(|| qr.null_space(SINGULAR_PIVOT)), 1, "a basis vector");
        assert!(
            matrix_rounds(|| gram.symmetric_eigenvalues()) >= 2,
            "the rows of at least one sweep"
        );
    }

    #[test]
    fn the_eigenvectors_of_a_symmetric_2x2_matrix_take_their_eigenvalues() {
        for (a, b, c) in [(3.0, 1.0, -2.0), (1.0, -4.0, 1.0), (-2.0, 0.5, -7.0), (5.0, 0.0, 1.0)] {
            let e = SymmetricEigen2::new(a, b, c);
            let apply = |v: Vec2| Vec2::new(a * v.x + b * v.y, b * v.x + c * v.y);
            let (major, minor) = (e.axis(), e.axis().perpendicular());
            assert!(
                (apply(major) - major * e.larger()).length() <= 1e-14 * e.radius().max(1.0),
                "{a} {b} {c}"
            );
            assert!(
                (apply(minor) - minor * e.smaller()).length() <= 1e-14 * e.radius().max(1.0),
                "{a} {b} {c}"
            );
            assert!(e.larger() >= e.smaller() && e.radius() >= 0.0);
            assert_eq!(e.mean(), (a + c) / 2.0);
            assert!((e.larger() + e.smaller() - (a + c)).abs() <= 1e-14 * (a + c).abs().max(1.0));
            assert!((e.larger() * e.smaller() - (a * c - b * b)).abs() <= 1e-13 * (a * c - b * b).abs().max(1.0));
        }
    }

    #[test]
    fn a_diagonal_matrix_has_the_axes_as_eigenvectors() {
        let e = SymmetricEigen2::new(5.0, 0.0, 1.0);
        assert_eq!((e.larger(), e.smaller(), e.angle()), (5.0, 1.0, 0.0));
        assert_eq!(e.axis(), Vec2::X);
        let swapped = SymmetricEigen2::new(1.0, 0.0, 5.0);
        assert_eq!((swapped.larger(), swapped.smaller()), (5.0, 1.0));
        assert!((swapped.angle() - std::f64::consts::FRAC_PI_2).abs() <= f64::EPSILON);
        let identity = SymmetricEigen2::new(2.0, 0.0, 2.0);
        assert_eq!((identity.radius(), identity.angle()), (0.0, 0.0));
    }

    #[test]
    fn the_roots_are_the_semi_axes_of_an_ellipse_from_conjugate_semi_diameters() {
        // The semi-diameters (3, 0) and (0, 4) are the semi-axes themselves.
        let e = SymmetricEigen2::new(9.0, 0.0, 16.0);
        assert_eq!((e.larger_root(), e.smaller_root()), (4.0, 3.0));
        // A circle of radius 2 from the diameters (2, 0) and (0, 2) turned by 30° has equal roots.
        let circle = SymmetricEigen2::new(4.0, 0.0, 4.0);
        assert_eq!((circle.larger_root(), circle.smaller_root()), (2.0, 2.0));
        // A rank-one matrix has a vanishing minor root, even where rounding takes its eigenvalue below zero: the root of
        // a rounding error of 1e-17 in the eigenvalue is 3e-9.
        let flat = SymmetricEigen2::new(0.1, 0.1, 0.1);
        assert!(flat.smaller_root() <= 1e-8);
        assert!((flat.larger_root() - sqrt(0.2)).abs() <= 1e-15);
    }

    #[test]
    fn the_eigenvalues_by_magnitude_keep_their_product_and_their_order() {
        for (a, b, c) in [
            (3.0, 1.0, -2.0),
            (-5.0, 0.5, 1.0),
            (-2.0, 0.5, -7.0),
            (1.0, -4.0, 1.0),
            (2.0, 0.0, 2.0),
        ] {
            let e = SymmetricEigen2::new(a, b, c);
            let (l1, l2) = e.by_magnitude();
            assert!(l1.abs() <= l2.abs(), "{a} {b} {c}");
            assert!((l1 * l2 - (a * c - b * b)).abs() <= 1e-13 * (a * c - b * b).abs().max(1.0));
            let apply = |v: Vec2| Vec2::new(a * v.x + b * v.y, b * v.x + c * v.y);
            let axis = e.dominant_axis();
            assert!(
                (apply(axis) - axis * l2).length() <= 1e-14 * e.radius().max(1.0),
                "{a} {b} {c}"
            );
        }
        // On a tie of the magnitudes the second is the larger.
        assert_eq!(SymmetricEigen2::new(2.0, 0.0, -2.0).by_magnitude(), (-2.0, 2.0));
        assert_eq!(SymmetricEigen2::new(2.0, 0.0, -2.0).dominant_axis(), Vec2::X);
    }

    fn residual(a: &Matrix, x: &Vector, b: &Vector) -> f64 {
        let ax = a.mul_vector(x);
        (0..b.len()).fold(0.0, |m: f64, i| m.max((ax[i] - b[i]).abs()))
    }

    #[test]
    fn max_abs_is_the_maximum_norm_and_never_drops_a_nan() {
        assert_eq!(max_abs(&[1.0, -3.0, 2.0]), 3.0);
        assert_eq!(max_abs(&[]), 0.0);
        assert!(max_abs(&[f64::NAN, 1.0]).is_nan());
        assert!(max_abs(&[1.0, f64::NAN]).is_nan());
        assert_eq!(max_abs(&[f64::NEG_INFINITY, 1.0]), f64::INFINITY);
    }

    #[test]
    fn vector_basics() {
        let mut v = Vector::from_values(vec![1.0, -3.0, 2.0]);
        assert_eq!(v.len(), 3);
        assert_eq!(v.max_abs(), 3.0);
        v[1] = 0.5;
        assert_eq!(v.values(), &[1.0, 0.5, 2.0]);
        assert_eq!(Vector::zeros(0).max_abs(), 0.0);
        assert!(Vector::from_values(vec![1.0, f64::NAN]).max_abs().is_nan());
    }

    #[test]
    fn matrix_basics() {
        let a = Matrix::from_rows(2, 3, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        assert_eq!(a[(1, 2)], 6.0);
        assert_eq!(a.transposed()[(2, 1)], 6.0);
        assert_eq!(
            a.mul_vector(&Vector::from_values(vec![1.0, 0.0, -1.0])).values(),
            &[-2.0, -2.0]
        );
        assert_eq!(Matrix::identity(2).values(), &[1.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn the_product_of_matrices_is_the_product_of_the_maps() {
        let a = Matrix::from_rows(2, 3, vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        let b = Matrix::from_rows(3, 2, vec![1.0, 0.0, 0.0, 1.0, -1.0, 2.0]);
        let ab = a.times(&b);
        assert_eq!((ab.rows(), ab.columns()), (2, 2));
        assert_eq!(ab.values(), &[-2.0, 8.0, -2.0, 17.0]);
        // The map of a vector through both factors is the map through the product.
        let x = Vector::from_values(vec![0.5, -2.0]);
        assert_eq!(ab.mul_vector(&x).values(), a.mul_vector(&b.mul_vector(&x)).values());
        // The identity is neutral on both sides.
        assert_eq!(Matrix::identity(2).times(&ab), ab);
        assert_eq!(ab.times(&Matrix::identity(2)), ab);
    }

    #[test]
    #[should_panic(expected = "columns times one with")]
    fn the_product_of_matrices_of_other_sizes_is_a_bug() {
        Matrix::zeros(2, 3).times(&Matrix::zeros(2, 3));
    }

    #[test]
    #[should_panic(expected = "entries")]
    fn wrong_number_of_entries_is_a_bug() {
        Matrix::from_rows(2, 2, vec![1.0]);
    }

    #[test]
    fn cholesky_solves_a_positive_definite_system() {
        let a = Matrix::from_rows(3, 3, vec![4.0, 2.0, 0.6, 2.0, 5.0, 1.0, 0.6, 1.0, 3.0]);
        let b = Vector::from_values(vec![1.0, 2.0, 3.0]);
        let x = a.cholesky().expect("positive definite").solve(&b);
        assert!(residual(&a, &x, &b) <= 1e-14);
    }

    #[test]
    fn cholesky_rejects_singular_and_indefinite_matrices() {
        let singular = Matrix::from_rows(2, 2, vec![1.0, 1.0, 1.0, 1.0]);
        assert_eq!(singular.cholesky().err(), Some(SolveError::Singular));
        let indefinite = Matrix::from_rows(2, 2, vec![1.0, 2.0, 2.0, 1.0]);
        assert_eq!(indefinite.cholesky().err(), Some(SolveError::Singular));
        assert_eq!(Matrix::zeros(1, 1).cholesky().err(), Some(SolveError::Singular));
    }

    #[test]
    fn qr_solves_a_square_system() {
        let a = Matrix::from_rows(3, 3, vec![2.0, -1.0, 0.0, -1.0, 2.0, -1.0, 0.0, -1.0, 2.0]);
        let b = Vector::from_values(vec![1.0, 0.0, 1.0]);
        let qr = a.qr();
        assert_eq!(qr.rank(1e-12), 3);
        let x = qr.solve(&b);
        assert!(residual(&a, &x, &b) <= 1e-14);
    }

    #[test]
    fn qr_solves_least_squares() {
        // The line through (0, 1), (1, 3), (2, 5), (3, 7.5): the normal equations give the reference.
        let a = Matrix::from_rows(4, 2, vec![1.0, 0.0, 1.0, 1.0, 1.0, 2.0, 1.0, 3.0]);
        let b = Vector::from_values(vec![1.0, 3.0, 5.0, 7.5]);
        let x = a.qr().solve(&b);
        let at = a.transposed();
        let ata = Matrix::from_rows(2, 2, vec![4.0, 6.0, 6.0, 14.0]);
        let atb = at.mul_vector(&b);
        let reference = ata.cholesky().expect("regular").solve(&atb);
        assert!((x[0] - reference[0]).abs() <= 1e-13 && (x[1] - reference[1]).abs() <= 1e-13);
    }

    #[test]
    fn rank_and_null_space_of_a_rank_deficient_matrix() {
        // Row 2 is row 0 plus row 1; the null space is spanned by (1, 1, −1).
        let a = Matrix::from_rows(3, 3, vec![1.0, 0.0, 1.0, 0.0, 1.0, 1.0, 1.0, 1.0, 2.0]);
        let qr = a.qr();
        assert_eq!(qr.rank(1e-10), 2);
        let null = qr.null_space(1e-10);
        assert_eq!((null.rows(), null.columns()), (3, 1));
        let v = Vector::from_values((0..3).map(|i| null[(i, 0)]).collect());
        assert!(a.mul_vector(&v).max_abs() <= 1e-14);
        assert!(v.max_abs() > 0.5);
    }

    #[test]
    fn null_space_of_a_wide_matrix() {
        let a = Matrix::from_rows(1, 3, vec![1.0, 2.0, 3.0]);
        let null = a.qr().null_space(1e-12);
        assert_eq!(null.columns(), 2);
        for j in 0..2 {
            let v = Vector::from_values((0..3).map(|i| null[(i, j)]).collect());
            assert!(a.mul_vector(&v).max_abs() <= 1e-14);
        }
    }

    #[test]
    fn the_sum_of_matrices_adds_entry_by_entry_with_the_factor() {
        let a = Matrix::from_rows(2, 2, vec![1.0, 2.0, 3.0, 4.0]);
        let b = Matrix::from_rows(2, 2, vec![4.0, 3.0, 2.0, 1.0]);
        assert_eq!(a.plus(&b, 1.0).values(), &[5.0, 5.0, 5.0, 5.0]);
        assert_eq!(a.plus(&b, -2.0).values(), &[-7.0, -4.0, -1.0, 2.0]);
        assert_eq!(a.plus(&Matrix::zeros(2, 2), 3.0), a);
    }

    #[test]
    #[should_panic(expected = "the sum of a 2×2 matrix and a 2×1 matrix")]
    fn the_sum_of_matrices_of_different_sizes_is_a_bug() {
        Matrix::zeros(2, 2).plus(&Matrix::zeros(2, 1), 1.0);
    }

    #[test]
    fn the_eigenvalues_of_a_diagonal_matrix_are_its_entries_in_order() {
        let a = Matrix::from_rows(3, 3, vec![5.0, 0.0, 0.0, 0.0, -2.0, 0.0, 0.0, 0.0, 3.0]);
        assert_eq!(a.symmetric_eigenvalues(), vec![-2.0, 3.0, 5.0]);
        assert_eq!(Matrix::identity(4).symmetric_eigenvalues(), vec![1.0; 4]);
        assert!(Matrix::zeros(0, 0).symmetric_eigenvalues().is_empty());
    }

    #[test]
    fn the_eigenvalues_of_a_symmetric_2x2_matrix_are_those_of_its_closed_form() {
        for (a, b, c) in [(3.0, 1.0, -2.0), (1.0, -4.0, 1.0), (-2.0, 0.5, -7.0), (5.0, 2.0, 5.0)] {
            let e = SymmetricEigen2::new(a, b, c);
            let found = Matrix::from_rows(2, 2, vec![a, b, b, c]).symmetric_eigenvalues();
            assert!((found[0] - e.smaller()).abs() < 1e-13, "{a} {b} {c}");
            assert!((found[1] - e.larger()).abs() < 1e-13, "{a} {b} {c}");
        }
    }

    #[test]
    fn the_eigenvalues_of_a_rotated_diagonal_matrix_are_the_diagonal_and_the_trace_is_kept() {
        // A = Rᵀ D R with D = diag(1, 10⁻⁶, 4, 250) and R the product of three rotations: the small eigenvalue is found
        // to the accuracy of the largest.
        let d = [1.0, 1e-6, 4.0, 250.0];
        let (c1, s1, c2, s2) = (0.6, 0.8, 5.0 / 13.0, 12.0 / 13.0);
        let mut r = Matrix::identity(4);
        let mut turn = |i: usize, j: usize, c: f64, s: f64| {
            let mut g = Matrix::identity(4);
            g[(i, i)] = c;
            g[(j, j)] = c;
            g[(i, j)] = -s;
            g[(j, i)] = s;
            r = g.times(&r);
        };
        turn(0, 1, c1, s1);
        turn(1, 3, c2, s2);
        turn(0, 2, c1, s1);
        let mut diagonal = Matrix::zeros(4, 4);
        for i in 0..4 {
            diagonal[(i, i)] = d[i];
        }
        let a = r.transposed().times(&diagonal.times(&r));
        let found = a.symmetric_eigenvalues();
        let mut expected = d.to_vec();
        expected.sort_by(f64::total_cmp);
        for (f, e) in found.iter().zip(&expected) {
            assert!((f - e).abs() < 1e-13 * 250.0, "{f} against {e}");
        }
        let trace: f64 = (0..4).map(|i| a[(i, i)]).sum();
        assert!((found.iter().sum::<f64>() - trace).abs() < 1e-12);
    }

    #[test]
    fn the_eigenvalues_of_a_rank_deficient_positive_matrix_hold_the_zeros() {
        // vvᵀ for v = (1, 2, 3) has the eigenvalues 0, 0 and 14.
        let v = [1.0, 2.0, 3.0];
        let mut a = Matrix::zeros(3, 3);
        for i in 0..3 {
            for j in 0..3 {
                a[(i, j)] = v[i] * v[j];
            }
        }
        let found = a.symmetric_eigenvalues();
        assert!(found[0].abs() < 1e-14 && found[1].abs() < 1e-14);
        assert!((found[2] - 14.0).abs() < 1e-13);
    }

    #[test]
    fn the_columns_of_q_are_orthonormal_and_the_first_ones_span_the_range() {
        // Rank 2: the third column is the sum of the first two.
        let a = Matrix::from_rows(4, 3, vec![1.0, 0.0, 1.0, 0.0, 1.0, 1.0, 2.0, 1.0, 3.0, 1.0, -1.0, 0.0]);
        let qr = a.qr();
        let rank = qr.rank(1e-12);
        assert_eq!(rank, 2);
        let q: Vec<Vector> = (0..4).map(|j| qr.q_column(j)).collect();
        for i in 0..4 {
            for j in 0..4 {
                let dot: f64 = (0..4).map(|k| q[i][k] * q[j][k]).sum();
                assert!((dot - if i == j { 1.0 } else { 0.0 }).abs() < 1e-14, "({i}, {j})");
            }
        }
        // Every column of A lies in the span of the first `rank` columns of Q.
        for column in 0..3 {
            let mut rest: Vec<f64> = (0..4).map(|i| a[(i, column)]).collect();
            for basis in &q[..rank] {
                let dot: f64 = (0..4).map(|k| basis[k] * rest[k]).sum();
                for k in 0..4 {
                    rest[k] -= dot * basis[k];
                }
            }
            assert!(max_abs(&rest) < 1e-14, "column {column}");
        }
    }

    #[test]
    #[should_panic(expected = "orthogonal matrix of order")]
    fn a_column_of_q_beyond_its_order_is_a_bug() {
        Matrix::identity(2).qr().q_column(2);
    }

    #[test]
    fn the_orthonormal_null_space_is_orthonormal_and_in_the_null_space() {
        // Three rows, one of them the sum of the other two: rank 2 in 5 unknowns, so a null space of dimension 3.
        let a = Matrix::from_rows(
            3,
            5,
            vec![
                1.0, 2.0, 0.0, -1.0, 3.0, 0.0, 1.0, 1.0, 1.0, 0.0, 1.0, 3.0, 1.0, 0.0, 3.0,
            ],
        );
        let null = a.orthonormal_null_space();
        assert_eq!((null.rows(), null.columns()), (5, 3));
        let gram = null.transposed().times(&null);
        for i in 0..3 {
            for j in 0..3 {
                assert!((gram[(i, j)] - if i == j { 1.0 } else { 0.0 }).abs() < 1e-14);
            }
        }
        let product = a.times(&null);
        assert!(max_abs(product.values()) < 1e-14);
        // It spans the same space as the other basis: the basis of `QR::null_space` lies in it.
        let qr = a.qr();
        let other = qr.null_space(SINGULAR_PIVOT * qr.largest_pivot());
        assert_eq!(other.columns(), null.columns());
        let projected = null.times(&null.transposed().times(&other));
        for i in 0..5 {
            for j in 0..3 {
                assert!((projected[(i, j)] - other[(i, j)]).abs() < 1e-13);
            }
        }
    }

    #[test]
    fn the_orthonormal_null_space_has_no_columns_for_full_column_rank_and_all_for_zero() {
        let full = Matrix::from_rows(3, 2, vec![1.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert_eq!(full.orthonormal_null_space().columns(), 0);
        assert_eq!(Matrix::zeros(2, 3).orthonormal_null_space(), Matrix::identity(3));
    }

    #[test]
    fn dependent_rows_in_row_order() {
        // Row 1 = 2 · row 0; row 3 = row 0 + row 2; row 4 is independent.
        let a = Matrix::from_rows(
            5,
            3,
            vec![
                1.0, 2.0, 0.0, 2.0, 4.0, 0.0, 0.0, 1.0, 1.0, 1.0, 3.0, 1.0, 0.0, 0.0, 1.0,
            ],
        );
        assert_eq!(a.dependent_rows(1e-10), vec![1, 3]);
        assert!(Matrix::identity(3).dependent_rows(1e-10).is_empty());
        assert_eq!(Matrix::zeros(2, 2).dependent_rows(0.0), vec![0, 1]);
    }

    /// A 5×6 matrix of two interleaved blocks, rows {0, 2, 3} with columns {0, 3, 5} and row 4 with columns {1, 4},
    /// a zero row 1 and a zero column 2. Row 3 is row 0 plus row 2.
    fn interleaved() -> Matrix {
        #[rustfmt::skip]
        let values = vec![
            1.0, 0.0, 0.0, 2.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 1.0, 0.0, 3.0,
            1.0, 0.0, 0.0, 3.0, 0.0, 3.0,
            0.0, 4.0, 0.0, 0.0, -1.0, 0.0,
        ];
        Matrix::from_rows(5, 6, values)
    }

    #[test]
    fn the_blocks_are_the_connected_rows_and_columns() {
        let block = |rows: &[usize], columns: &[usize]| MatrixBlock {
            rows: rows.to_vec(),
            columns: columns.to_vec(),
        };
        assert_eq!(
            interleaved().blocks(),
            [
                block(&[0, 2, 3], &[0, 3, 5]),
                block(&[1], &[]),
                block(&[4], &[1, 4]),
                block(&[], &[2]),
            ]
        );
        assert_eq!(Matrix::zeros(0, 2).blocks(), [block(&[], &[0]), block(&[], &[1])]);
        assert!(Matrix::zeros(0, 0).blocks().is_empty());
        // A chain links everything into one block.
        let chain = Matrix::from_rows(2, 3, vec![1.0, 1.0, 0.0, 0.0, 1.0, 1.0]);
        assert_eq!(chain.blocks(), [block(&[0, 1], &[0, 1, 2])]);
    }

    #[test]
    fn a_submatrix_takes_the_entries_in_the_given_order() {
        let a = interleaved();
        let sub = a.submatrix(&[3, 0], &[5, 0, 3]);
        assert_eq!(sub, Matrix::from_rows(2, 3, vec![3.0, 1.0, 3.0, 0.0, 1.0, 2.0]));
        assert_eq!(a.submatrix(&[], &[1]).rows(), 0);
    }

    #[test]
    fn the_largest_column_norm_is_the_first_pivot() {
        let a = interleaved();
        assert_eq!(a.largest_column_norm(), a.qr().largest_pivot());
        let b = Matrix::from_rows(2, 3, vec![0.3, -1.7, 2.9, 1.1, 0.7, -0.2]);
        assert_eq!(b.largest_column_norm(), b.qr().largest_pivot());
        assert_eq!(Matrix::zeros(0, 3).largest_column_norm(), 0.0);
        assert_eq!(Matrix::zeros(3, 0).largest_column_norm(), 0.0);
    }

    #[test]
    fn rank_null_space_and_dependent_rows_follow_from_the_blocks() {
        // The special case (block by block) against the general one (the whole matrix).
        let a = interleaved();
        let threshold = 1e-10;
        let (mut rank, mut nullity, mut dependent) = (0, 0, Vec::new());
        for block in a.blocks() {
            let sub = a.submatrix(&block.rows, &block.columns);
            let qr = sub.qr();
            rank += qr.rank(threshold);
            nullity += qr.null_space(threshold).columns();
            dependent.extend(sub.dependent_rows(threshold).into_iter().map(|r| block.rows[r]));
        }
        dependent.sort_unstable();
        let qr = a.qr();
        assert_eq!(rank, qr.rank(threshold));
        assert_eq!(nullity, qr.null_space(threshold).columns());
        assert_eq!(dependent, a.dependent_rows(threshold));
        assert_eq!(dependent, [1, 3]);
    }

    #[test]
    fn more_rows_than_columns_are_dependent_beyond_the_rank() {
        let a = Matrix::from_rows(3, 2, vec![1.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert_eq!(a.dependent_rows(1e-12), vec![2]);
    }

    #[test]
    fn qr_of_the_zero_matrix() {
        let qr = Matrix::zeros(2, 2).qr();
        assert_eq!(qr.rank(0.0), 0);
        assert_eq!(qr.solve(&Vector::from_values(vec![1.0, 1.0])).values(), &[0.0, 0.0]);
        assert_eq!(qr.null_space(0.0).columns(), 2);
    }

    #[test]
    fn a_banded_matrix_is_factored_within_its_envelope() {
        // A tridiagonal matrix with entries coupling the last row to the first, as the normal equations of a closed
        // fit have them: the envelope against the general way, the QR decomposition.
        let n = 9;
        let mut a = Matrix::zeros(n, n);
        for i in 0..n {
            a[(i, i)] = 4.0 + i as f64 * 0.1;
            if i + 1 < n {
                a[(i, i + 1)] = 1.0;
                a[(i + 1, i)] = 1.0;
            }
        }
        a[(n - 1, 0)] = 0.5;
        a[(0, n - 1)] = 0.5;
        let b = Vector::from_values((0..n).map(|i| 1.0 + (i * i) as f64 * 0.25).collect());
        let x = a.cholesky().expect("positive definite").solve(&b);
        let y = a.qr().solve(&b);
        for i in 0..n {
            assert!((x[i] - y[i]).abs() < 1e-13, "{i}: {} against {}", x[i], y[i]);
        }
    }

    /// The matrix of the banded test with its coupling of the last row to the first, as an envelope and dense.
    fn wrapped_band(n: usize) -> (SymmetricEnvelope, Matrix) {
        let mut first: Vec<usize> = (0..n).map(|i| i.saturating_sub(2)).collect();
        first[n - 1] = 0;
        let mut envelope = SymmetricEnvelope::zeros(first);
        let mut dense = Matrix::zeros(n, n);
        let mut put = |i: usize, j: usize, v: f64| {
            envelope.add(i, j, v);
            dense[(i, j)] += v;
            if i != j {
                dense[(j, i)] += v;
            }
        };
        for i in 0..n {
            put(i, i, 6.0 + i as f64 * 0.1);
            if i >= 1 {
                put(i, i - 1, 1.5 - i as f64 * 0.01);
            }
            if i >= 2 {
                put(i, i - 2, 0.25);
            }
        }
        put(n - 1, 0, 0.5);
        (envelope, dense)
    }

    #[test]
    fn the_envelope_holds_its_entries_and_zeros_outside() {
        let (envelope, dense) = wrapped_band(7);
        assert_eq!(envelope.size(), 7);
        assert_eq!(envelope.first(4), 2);
        assert_eq!(envelope.first(6), 0);
        for i in 0..7 {
            for j in 0..=i {
                assert_eq!(envelope.at(i, j), dense[(i, j)], "({i}, {j})");
            }
        }
    }

    #[test]
    fn the_solution_in_place_is_that_of_the_solution() {
        let n = 12;
        let (envelope, _) = wrapped_band(n);
        let cholesky = envelope.cholesky().expect("positive definite");
        let b = Vector::from_values((0..n).map(|i| 1.0 - (i * i) as f64 * 0.125).collect());
        let mut y = b.values().to_vec();
        cholesky.solve_in_place(&mut y);
        assert_eq!(y.as_slice(), cholesky.solve(&b).values());
        // A·x = b for the band that is the matrix: its product with the solution gives the right side back.
        let (_, dense) = wrapped_band(n);
        for i in 0..n {
            let row: f64 = (0..n).map(|j| dense[(i, j)] * y[j]).sum();
            assert!(
                (row - b[i]).abs() <= SAME_ENTRY * b[i].abs().max(1.0),
                "row {i}: {row} against {}",
                b[i]
            );
        }
    }

    #[test]
    fn the_decomposition_of_an_envelope_is_that_of_the_dense_matrix() {
        // The special case, built without the dense matrix, against the general one, the same solution within the
        // accuracy of a measurement; and both against the QR decomposition.
        let n = 12;
        let (envelope, dense) = wrapped_band(n);
        let b = Vector::from_values((0..n).map(|i| 1.0 - (i * i) as f64 * 0.125).collect());
        let x = envelope.cholesky().expect("positive definite").solve(&b);
        let y = dense.cholesky().expect("positive definite").solve(&b);
        for i in 0..n {
            assert!(
                (x[i] - y[i]).abs() <= SAME_ENTRY * x[i].abs().max(y[i].abs()).max(1.0),
                "{i}: {} against {}",
                x[i],
                y[i]
            );
        }
        let z = dense.qr().solve(&b);
        for i in 0..n {
            assert!((x[i] - z[i]).abs() < 1e-13, "{i}: {} against {}", x[i], z[i]);
        }
    }

    /// The factor of `a` row by row and term by term, as its definition gives it, dense; none where a pivot is not
    /// positive.
    fn factor_by_definition(a: &SymmetricEnvelope) -> Option<Vec<Vec<f64>>> {
        let n = a.size();
        let mut l = vec![vec![0.0; n]; n];
        for i in 0..n {
            for j in a.first(i)..=i {
                let mut s = a.at(i, j);
                for k in a.first(i).max(a.first(j))..j {
                    s -= l[i][k] * l[j][k];
                }
                l[i][j] = match j.cmp(&i) {
                    Ordering::Less => s / l[j][j],
                    _ if s > 0.0 => sqrt(s),
                    _ => return None,
                };
            }
        }
        Some(l)
    }

    /// A positive definite matrix whose envelope has rows of every length up to `reach` and, where `wraps`, ends with
    /// rows that reach back to the first column, as the equations of a closed map do.
    fn ragged(n: usize, reach: usize, wraps: bool) -> SymmetricEnvelope {
        let first = (0..n)
            .map(|i| match wraps && i + 3 > n {
                true => 0,
                false => i.saturating_sub((i * 7 + 3) % (reach + 1)),
            })
            .collect();
        let mut a = SymmetricEnvelope::zeros(first);
        for i in 0..n {
            for j in a.first(i)..i {
                a.add(i, j, ((i * 31 + j * 17) % 23) as f64 / 7.0 - 1.5);
            }
            a.add(i, i, 4.0 * n as f64 + (i % 5) as f64 / 3.0);
        }
        a
    }

    #[test]
    fn the_factor_in_panels_is_in_every_bit_that_of_the_decomposition_term_by_term() {
        // Sizes around whole panels, narrow and wide envelopes, with and without rows back to the first column.
        for n in (1..=13).chain([40, 61]) {
            for (reach, wraps) in [(0, false), (1, false), (3, true), (9, false), (30, true), (60, false)] {
                let a = ragged(n, reach, wraps);
                let expected = factor_by_definition(&a).expect("positive definite");
                let l = a.cholesky().expect("positive definite");
                for (i, row) in expected.iter().enumerate() {
                    for (j, &value) in row.iter().enumerate() {
                        let (p, r) = (i / PANEL_ROWS, i % PANEL_ROWS);
                        let held = l.first[p]..PANEL_ROWS * (p + 1);
                        let found = if held.contains(&j) {
                            l.columns[l.start[p] + j - l.first[p]][r]
                        } else {
                            0.0
                        };
                        assert_eq!(found.to_bits(), value.to_bits(), "({i}, {j}) of {n} with reach {reach}");
                    }
                }
                // The substitutions term by term over all rows.
                let substituted = |b: &[f64]| {
                    let mut x = b.to_vec();
                    for i in 0..n {
                        for k in 0..i {
                            x[i] -= expected[i][k] * x[k];
                        }
                        x[i] /= expected[i][i];
                    }
                    for i in (0..n).rev() {
                        for k in i + 1..n {
                            x[i] -= expected[k][i] * x[k];
                        }
                        x[i] /= expected[i][i];
                    }
                    x
                };
                let bits = |x: &[f64]| x.iter().map(|v| v.to_bits()).collect::<Vec<u64>>();
                // A right side with zeros, all +0.0: the same solution in every bit.
                let b: Vec<f64> = (0..n)
                    .map(|i| {
                        if i % 3 == 1 {
                            0.0
                        } else {
                            1.0 - (i * i % 11) as f64 * 0.125
                        }
                    })
                    .collect();
                let found = l.solve(&Vector::from_values(b.clone()));
                assert_eq!(bits(found.values()), bits(&substituted(&b)), "{n} with reach {reach}");
                // Its zeros as −0.0, and the zero right side as −0.0: every value the same in every bit but zeros,
                // which may have the other sign.
                for b in [
                    b.iter().map(|&v| if v == 0.0 { -0.0 } else { v }).collect(),
                    vec![-0.0; n],
                ] {
                    let found = l.solve(&Vector::from_values(b.clone()));
                    for (f, e) in found.values().iter().zip(substituted(&b)) {
                        assert!(f.to_bits() == e.to_bits() || (*f == 0.0 && e == 0.0), "{f} against {e}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_matrix_that_is_not_positive_definite_fails_at_the_row_that_shows_it() {
        // The row without a positive pivot, in every place of a panel: the rows up to it are counted.
        for bad in 0..9 {
            let mut a = ragged(9, 4, false);
            a.add(bad, bad, -1e3);
            let mut outcome = None;
            assert_eq!(matrix_rounds(|| outcome = Some(a.cholesky())), bad as u64 + 1);
            assert_eq!(outcome.expect("ran").err(), Some(SolveError::Singular));
        }
    }

    #[test]
    fn a_matrix_scaled_or_raised_in_place_is_the_one_written_entry_by_entry() {
        for wraps in [false, true] {
            let a = ragged(23, 6, wraps);
            let n = a.size();
            let by: Vec<f64> = (0..n).map(|i| 0.5 + 0.3 * i as f64).collect();
            let mut scaled = a.clone();
            scaled.scale_down(&by);
            let mut written = SymmetricEnvelope::zeros(a.first.clone());
            for i in 0..n {
                for j in a.first(i)..=i {
                    written.add(i, j, a.at(i, j) / (by[i] * by[j]));
                }
            }
            assert_eq!(scaled, written);
            // Raised by μ: the decomposition of the matrix with μ added to its diagonal, in every bit.
            for raised in [0.0, 1e-6, 3.0] {
                let mut added = scaled.clone();
                for i in 0..n {
                    added.add(i, i, raised);
                }
                let of = |l: Result<Cholesky, SolveError>| l.expect("positive definite").columns;
                assert_eq!(of(scaled.cholesky_raised(raised)), of(added.cholesky()));
            }
        }
        // A matrix that is not positive becomes so where it is raised enough.
        let mut indefinite = SymmetricEnvelope::zeros(vec![0, 0]);
        indefinite.add(1, 0, 1.0);
        assert!(indefinite.cholesky_raised(0.5).is_err());
        assert!(indefinite.cholesky_raised(1.5).is_ok());
    }

    #[test]
    #[should_panic(expected = "a positive scale per row of the matrix")]
    fn a_scale_of_zero_is_a_bug() {
        SymmetricEnvelope::zeros(vec![0, 0]).scale_down(&[1.0, 0.0]);
    }

    #[test]
    fn a_singular_envelope_has_no_decomposition() {
        let mut envelope = SymmetricEnvelope::zeros(vec![0, 0]);
        for (i, j) in [(0, 0), (1, 0), (1, 1)] {
            envelope.add(i, j, 1.0);
        }
        assert_eq!(envelope.cholesky().err(), Some(SolveError::Singular));
    }

    #[test]
    #[should_panic(expected = "outside the envelope")]
    fn an_entry_outside_the_envelope_is_a_bug() {
        SymmetricEnvelope::zeros(vec![0, 1, 1]).add(2, 0, 1.0);
    }

    #[test]
    #[should_panic(expected = "right of the diagonal")]
    fn an_envelope_beginning_right_of_the_diagonal_is_a_bug() {
        SymmetricEnvelope::zeros(vec![0, 2]);
    }
}
