use super::*;
use crate::hasher::SplitMix64;
use crate::linalg::{Matrix, Vector};

/// The operator x ↦ M x of a dense matrix.
fn apply_of(matrix: &Matrix) -> impl FnMut(&[f64], &mut [f64]) + '_ {
    move |v, out| out.copy_from_slice(matrix.mul_vector(&Vector::from_values(v.to_vec())).values())
}

/// The operator y ↦ Mᵀ y of a dense matrix.
fn apply_transposed_of(matrix: &Matrix) -> impl FnMut(&[f64], &mut [f64]) + '_ {
    let transposed = matrix.transposed();
    move |v, out| out.copy_from_slice(transposed.mul_vector(&Vector::from_values(v.to_vec())).values())
}

const ACCURACY: ConstrainedAccuracy = ConstrainedAccuracy {
    slack: 1e-9,
    relative_tolerance: 1e-13,
};

fn random_matrix(rows: usize, columns: usize, seed: u64) -> Matrix {
    let mut random = SplitMix64::new(seed);
    Matrix::from_rows(
        rows,
        columns,
        (0..rows * columns).map(|_| random.between(-1.0, 1.0)).collect(),
    )
}

/// The diagonal of MᵀM.
fn diagonal(matrix: &Matrix) -> Vec<f64> {
    (0..matrix.columns())
        .map(|j| (0..matrix.rows()).map(|i| matrix.row(i)[j] * matrix.row(i)[j]).sum())
        .collect()
}

fn objective(matrix: &Matrix, b: &[f64], x: &[f64]) -> f64 {
    let product = matrix.mul_vector(&Vector::from_values(x.to_vec()));
    0.5 * product
        .values()
        .iter()
        .zip(b)
        .map(|(p, b)| (p - b) * (p - b))
        .sum::<f64>()
}

#[test]
fn the_point_nearest_to_a_point_outside_a_halfspace_is_its_projection() {
    let identity = |v: &[f64], out: &mut [f64]| out.copy_from_slice(v);
    let inequality = LinearInequality {
        terms: vec![(0, -1.0), (1, -1.0)],
        offset: 2.0,
    };
    let solution = ConstrainedLeastSquares::solve(
        identity,
        identity,
        &[1.0, 1.0],
        &[2.0, 2.0],
        &[inequality],
        &[0.0, 0.0],
        ACCURACY,
    );
    assert!(solution.settled);
    assert!(
        (solution.x[0] - 1.0).abs() < 1e-6 && (solution.x[1] - 1.0).abs() < 1e-6,
        "{:?}",
        solution.x
    );
}

#[test]
fn inequalities_that_the_minimum_of_the_least_squares_meets_change_nothing() {
    for seed in 0..6 {
        let a = random_matrix(9, 5, 100 + seed);
        let mut random = SplitMix64::new(200 + seed);
        let b: Vec<f64> = (0..9).map(|_| random.between(-1.0, 1.0)).collect();
        let free = ConstrainedLeastSquares::solve(
            apply_of(&a),
            apply_transposed_of(&a),
            &diagonal(&a),
            &b,
            &[],
            &[0.0; 5],
            ACCURACY,
        );
        assert!(free.settled && free.rounds <= 2, "{}", free.rounds);
        // Halfspaces that hold with room at the minimum.
        let constraints: Vec<LinearInequality> = (0..5)
            .map(|i| LinearInequality {
                terms: vec![(i, 1.0)],
                offset: 100.0 + free.x[i].abs() - free.x[i],
            })
            .collect();
        let constrained = ConstrainedLeastSquares::solve(
            apply_of(&a),
            apply_transposed_of(&a),
            &diagonal(&a),
            &b,
            &constraints,
            &[0.0; 5],
            ACCURACY,
        );
        assert!(constrained.settled);
        for (c, f) in constrained.x.iter().zip(&free.x) {
            assert_eq!(
                c, f,
                "inactive inequalities leave the minimum of the least squares as it is"
            );
        }
        // And from the minimum itself, no round at all.
        let again = ConstrainedLeastSquares::solve(
            apply_of(&a),
            apply_transposed_of(&a),
            &diagonal(&a),
            &b,
            &constraints,
            &free.x,
            ConstrainedAccuracy {
                slack: 1e-6,
                ..ACCURACY
            },
        );
        assert_eq!((again.rounds, again.x), (0, free.x));
    }
}

#[test]
fn the_solution_meets_the_inequalities_and_no_nearby_feasible_point_is_better() {
    for seed in 0..8 {
        let a = random_matrix(8, 4, 300 + seed);
        let mut random = SplitMix64::new(400 + seed);
        let b: Vec<f64> = (0..8).map(|_| random.between(-2.0, 2.0)).collect();
        // Three random halfspaces through points near the origin.
        let constraints: Vec<LinearInequality> = (0..3)
            .map(|_| {
                let normal: Vec<f64> = (0..4).map(|_| random.between(-1.0, 1.0)).collect();
                LinearInequality {
                    terms: normal.iter().enumerate().map(|(i, &c)| (i, c)).collect(),
                    offset: random.between(0.0, 0.5),
                }
            })
            .collect();
        let solution = ConstrainedLeastSquares::solve(
            apply_of(&a),
            apply_transposed_of(&a),
            &diagonal(&a),
            &b,
            &constraints,
            &[0.0; 4],
            ACCURACY,
        );
        assert!(solution.settled, "seed {seed}");
        for constraint in &constraints {
            assert!(constraint.value(&solution.x) >= -1e-8, "seed {seed}");
        }
        let best = objective(&a, &b, &solution.x);
        let mut tried = 0;
        for _ in 0..4000 {
            let candidate: Vec<f64> = solution.x.iter().map(|x| x + random.between(-0.05, 0.05)).collect();
            if constraints.iter().all(|c| c.value(&candidate) >= 0.0) {
                tried += 1;
                assert!(objective(&a, &b, &candidate) >= best - 1e-9, "seed {seed}");
            }
        }
        assert!(tried > 100, "seed {seed}: only {tried} feasible neighbours");
    }
}
