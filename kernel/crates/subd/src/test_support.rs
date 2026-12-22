//! Cages for the tests: grids with chosen heights, boxes, and the tags of their edges; and the eigenvalues of a form.

use pm_geometry::Frame;
use pm_numerics::{Matrix, Vec3, sqrt};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::cuboid::BoxParameters;
use crate::ops::{Anchor, Placement};
use crate::sharpness::Sharpness;
use crate::{CageOp, NoGeometry};

/// A grid of nx × ny quads in the plane z = height(i, j) over the points (i, j), the faces facing +z. Its vertex at the
/// grid point (i, j) has the number j · (nx + 1) + i + 1.
pub(crate) fn grid(nx: usize, ny: usize, height: impl Fn(usize, usize) -> f64) -> Cage {
    grid_with(nx, ny, |i, j| Vec3::new(i as f64, j as f64, height(i, j)))
}

/// A grid of nx × ny quads whose vertex at the grid point (i, j) lies at `position(i, j)`, numbered as in [`grid`].
pub(crate) fn grid_with(nx: usize, ny: usize, position: impl Fn(usize, usize) -> Vec3) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            ids.push(builder.add_vertex(position(i, j)));
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let at = |a: usize, b: usize| ids[b * (nx + 1) + a];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// The vertex of a grid built by [`grid`] at the grid point (i, j).
pub(crate) fn grid_vertex(cage: &Cage, nx: usize, i: usize, j: usize) -> CageVertexId {
    cage.vertex_by_number((j * (nx + 1) + i + 1) as u32)
        .expect("the grid point is a vertex")
}

/// The edge between two grid points of a grid built by [`grid`].
pub(crate) fn grid_edge(cage: &Cage, nx: usize, a: (usize, usize), b: (usize, usize)) -> CageEdgeId {
    let (a, b) = (grid_vertex(cage, nx, a.0, a.1), grid_vertex(cage, nx, b.0, b.1));
    CageBuilder::new(cage)
        .edge_between(a, b)
        .expect("the grid points are joined by an edge")
}

/// An edge of a grid by the grid points at its ends.
pub(crate) type GridEdge = ((usize, usize), (usize, usize));

/// The cage with the edges between the given grid points tagged.
pub(crate) fn tagged(cage: &Cage, nx: usize, edges: &[GridEdge], sharpness: Sharpness) -> Cage {
    let ids: Vec<CageEdgeId> = edges.iter().map(|&(a, b)| grid_edge(cage, nx, a, b)).collect();
    let mut builder = CageBuilder::new(cage);
    for id in ids {
        builder.set_sharpness(id, sharpness);
    }
    builder.finish().cage
}

/// The parameters of a box in the world frame standing on its corner.
pub(crate) fn box_parameters(size: [f64; 3], faces: [u32; 3]) -> BoxParameters {
    BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        height: size[2],
        faces,
    }
}

/// The cube of side 2 centred on the origin, as the tool Box makes it.
pub(crate) fn cube() -> Cage {
    let parameters = BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Centre,
        },
        length: 2.0,
        width: 2.0,
        // The tool puts the height above the base rectangle, so the cube is lowered by its half height below.
        height: 2.0,
        faces: [1, 1, 1],
    };
    let cage = Cage::new()
        .apply(&CageOp::Box(parameters), &NoGeometry)
        .expect("the sizes are positive")
        .cage;
    let mut builder = CageBuilder::new(&cage);
    let ids: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    for id in ids {
        let position = cage.vertex(id).position();
        builder.set_position(id, position - Vec3::Z);
    }
    builder.finish().cage
}

/// The most sweeps of the method of Jacobi ([`symmetric_eigenvalues`]): it converges quadratically, in about ten
/// sweeps for the matrices of a few hundred rows of the caps; 50 is far beyond that and only ends a matrix that
/// does not converge, which only NaN entries make.
const JACOBI_SWEEPS_MAX: usize = 50;

/// The size, in units of the rounding of `f64` times the norm of the matrix, below which the entries off the diagonal
/// are no longer rotated away ([`symmetric_eigenvalues`]): two units, the rounding of one sum of squares.
const JACOBI_TOLERANCE: f64 = 2.0;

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
pub(crate) fn symmetric_eigenvalues(matrix: &Matrix) -> Vec<f64> {
    assert_eq!(
        matrix.rows(),
        matrix.columns(),
        "the eigenvalues of a symmetric matrix need a square matrix"
    );
    let n = matrix.rows();
    let mut a = Matrix::zeros(n, n);
    for i in 0..n {
        for j in 0..=i {
            a[(i, j)] = matrix[(i, j)];
            a[(j, i)] = matrix[(i, j)];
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
    eigenvalues.sort_by(f64::total_cmp);
    eigenvalues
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
    let found = symmetric_eigenvalues(&a);
    let mut expected = d.to_vec();
    expected.sort_by(f64::total_cmp);
    for (f, e) in found.iter().zip(&expected) {
        assert!((f - e).abs() < 1e-13 * 250.0, "{f} against {e}");
    }
    let trace: f64 = (0..4).map(|i| a[(i, i)]).sum();
    assert!((found.iter().sum::<f64>() - trace).abs() < 1e-12);
}
