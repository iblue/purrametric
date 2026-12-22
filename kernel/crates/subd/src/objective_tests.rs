//! The objective of a cap and the alternative objectives of the survey: that a criterion is the integral of the squared
//! derivatives it names, that the minimizer of every objective is stationary along every direction the constraints
//! leave, and that objectives that the frames of a regular fan can satisfy leave them as they are.

use pm_numerics::{Matrix, Vec3, bernstein_gram, binomial, gauss_legendre, sqrt};

use crate::cap::FrameEntry;
use crate::cap::{CapTable, Projection};
use crate::fan::FanShape;
use crate::fan_test_support::{Net, cap_fans, evaluate, grid_point, random_points, regular_fan};
use crate::frame::{CAP_DEGREE, CAP_ORDER, Frames, OUTER_LAYERS, PATCH_POINTS};
use crate::kinds::VertexKind;
use crate::objective::{CURVATURE_ORDER, curvature_form, derivative_form, weigh_by_cells};
use crate::objective_survey::{Criterion, DERIVATIVE_ORDER_MAX, OBJECTIVES, Objective, table};
use crate::test_support::symmetric_eigenvalues;

/// An eigenvalue at most this share of the largest counts as zero: the forms here are exact in the rounding of a few
/// units, and their smallest eigenvalue that is not zero is above 10⁻⁵ of the largest.
const ZERO_EIGENVALUE: f64 = 1e-9;

/// How far the gradient of a criterion along a direction may be from zero at a minimizer, as a share of the product of
/// the norms of the direction and of the point in the norm of the criterion: the minimizers carry the condition number
/// of the reduced normal equations (a few thousand) times the rounding of the table.
const STATIONARY: f64 = 1e-9;

/// The number of Gauss points per direction that integrates a squared derivative of a patch of degree 5 exactly: the
/// integrand has at most degree 10 in each variable, which six points integrate.
const GAUSS_POINTS: usize = 6;

/// The seed of the random frames of the minimization tests.
const SEED: u64 = 71;

/// The number of random directions along which a minimizer is tested.
const DIRECTIONS: usize = 6;

/// The number of zero eigenvalues of the form of the criterion of the derivatives of order `order`: the dimension of the
/// polynomials of two variables of total degree below `order`.
fn zero_eigenvalues(order: usize) -> usize {
    order * (order + 1) / 2
}

/// The number of eigenvalues of `form` that are zero.
fn count_zeros(form: &Matrix) -> usize {
    let eigenvalues = symmetric_eigenvalues(form);
    let largest = eigenvalues.last().copied().expect("a form has eigenvalues");
    eigenvalues.iter().filter(|&&e| e <= ZERO_EIGENVALUE * largest).count()
}

/// A patch of one coordinate: the control net with the values `values` (index j · 6 + l) as the x coordinates of points.
fn scalar_net(values: &[f64]) -> Net {
    (0..CAP_ORDER)
        .map(|j| {
            (0..CAP_ORDER)
                .map(|l| Vec3::new(values[j * CAP_ORDER + l], 0.0, 0.0))
                .collect()
        })
        .collect()
}

#[test]
fn the_form_of_a_criterion_of_derivatives_is_symmetric_with_the_polynomials_below_its_order_as_null_space() {
    for order in 0..=DERIVATIVE_ORDER_MAX {
        let form = &derivative_form(order);
        assert_eq!((form.rows(), form.columns()), (PATCH_POINTS, PATCH_POINTS));
        for p in 0..PATCH_POINTS {
            for q in 0..PATCH_POINTS {
                assert!(
                    (form[(p, q)] - form[(q, p)]).abs() < 1e-14 * (1.0 + form[(p, p)].abs()),
                    "order {order} entry ({p}, {q})"
                );
            }
        }
        assert_eq!(count_zeros(form), zero_eigenvalues(order), "order {order}");
    }
}

#[test]
fn the_form_of_a_criterion_of_derivatives_is_the_integral_of_the_squared_derivatives_it_names() {
    // Σᵢ binom(a, i) ∫∫ |∂ᵤᵃ⁻ⁱ ∂ᵥⁱ p|² for a patch with pseudo-random coefficients, by Gauss quadrature that is exact.
    let (nodes, weights) = gauss_legendre(GAUSS_POINTS);
    let values: Vec<f64> = (0..PATCH_POINTS)
        .map(|i| ((i * 7919 + 13) % 101) as f64 / 50.0 - 1.0)
        .collect();
    let net = scalar_net(&values);
    for order in 0..=DERIVATIVE_ORDER_MAX {
        let mut integral = 0.0;
        for (&x, &wx) in nodes.iter().zip(&weights) {
            for (&y, &wy) in nodes.iter().zip(&weights) {
                // The rule is on [−1, 1]; the unit square has a quarter of the area of the square of the rule.
                let (u, v) = ((x + 1.0) / 2.0, (y + 1.0) / 2.0);
                for i in 0..=order {
                    let derivative = evaluate(&net, u, v, order - i, i).x;
                    integral += wx * wy / 4.0 * binomial(order, i) * derivative * derivative;
                }
            }
        }
        let form = derivative_form(order);
        let column = Matrix::from_rows(PATCH_POINTS, 1, values.clone());
        let value = column.transposed().times(&form.times(&column))[(0, 0)];
        assert!(
            (value - integral).abs() < 1e-12 * (1.0 + integral.abs()),
            "order {order}: the form gives {value}, the integral {integral}"
        );
    }
}

#[test]
fn the_squared_distance_is_the_weighted_distance_of_the_gram_matrix_of_the_bernstein_basis() {
    let weighted = Criterion::weighted_distance(&bernstein_gram(CAP_DEGREE));
    assert_eq!(weighted.form(), &derivative_form(0));
    assert!(weighted.on_difference());
    assert_eq!(Criterion::derivatives(0, true).form(), &derivative_form(0));
}

#[test]
fn the_form_of_the_objective_of_a_cap_is_that_of_the_second_derivatives_and_vanishes_on_affine_differences() {
    assert_eq!(CURVATURE_ORDER, 2);
    let form = curvature_form();
    assert_eq!(&form, &derivative_form(CURVATURE_ORDER));
    // The differences that are affine in u and v, 1, u and v with a point as coefficient, have zero second derivatives:
    // the control points at j and l of the Bernstein form of u and v are j / 5 and l / 5.
    let n = CAP_DEGREE as f64;
    let affine = [
        vec![1.0; PATCH_POINTS],
        (0..PATCH_POINTS)
            .map(|i| (i / CAP_ORDER) as f64 / n)
            .collect::<Vec<f64>>(),
        (0..PATCH_POINTS)
            .map(|i| (i % CAP_ORDER) as f64 / n)
            .collect::<Vec<f64>>(),
    ];
    for values in affine {
        let column = Matrix::from_rows(PATCH_POINTS, 1, values);
        let value = column.transposed().times(&form.times(&column))[(0, 0)];
        assert!(value.abs() < 1e-13, "{value}");
    }
    // The product of u and v has a mixed second derivative.
    let bilinear: Vec<f64> = (0..PATCH_POINTS)
        .map(|i| (i / CAP_ORDER) as f64 / n * ((i % CAP_ORDER) as f64 / n))
        .collect();
    let column = Matrix::from_rows(PATCH_POINTS, 1, bilinear);
    assert!(column.transposed().times(&form.times(&column))[(0, 0)] > 1.0);
}

#[test]
fn the_criterion_of_the_second_derivative_layer_counts_the_points_of_the_layer_in_both_directions() {
    let layer = CAP_ORDER - OUTER_LAYERS - 1;
    let criterion = Criterion::second_derivative_layer();
    let form = criterion.form();
    let mut counted = 0;
    for j in 0..CAP_ORDER {
        for l in 0..CAP_ORDER {
            let at = j * CAP_ORDER + l;
            let on_layer = j == layer || l == layer;
            counted += usize::from(on_layer);
            for other in 0..PATCH_POINTS {
                let expected = if on_layer && other == at { 1.0 } else { 0.0 };
                assert_eq!(form[(at, other)], expected, "({j}, {l}) against {other}");
            }
        }
    }
    assert_eq!(counted, 2 * CAP_ORDER - 1);
    assert!(criterion.on_difference());
}

/// The values of the entries `entries` of `frames` in the coordinate `axis`.
fn entry_values(entries: &[FrameEntry], frames: &Frames<Vec3>, axis: usize) -> Vec<f64> {
    entries
        .iter()
        .map(|entry| {
            let point = frames.cell(entry.cell)[entry.row][entry.column];
            [point.x, point.y, point.z][axis]
        })
        .collect()
}

/// `matrix` times the column of `values`.
fn apply(matrix: &Matrix, values: &[f64]) -> Vec<f64> {
    let column = Matrix::from_rows(values.len(), 1, values.to_vec());
    matrix.times(&column).values().to_vec()
}

/// The inner product of `a` and `b` in the form of the criterion, summed over the cells: Σ aᵀ Q b.
fn inner(criterion: &Criterion, a: &[f64], b: &[f64]) -> f64 {
    let b = Matrix::from_rows(b.len(), 1, b.to_vec());
    weigh_by_cells(criterion.form(), &b)
        .values()
        .iter()
        .zip(a)
        .map(|(x, y)| x * y)
        .sum()
}

/// A pseudo-random vector of `n` entries in [−1, 1], from `seed`.
fn pseudo_random(n: usize, seed: usize) -> Vec<f64> {
    (0..n)
        .map(|i| ((i * 104_729 + seed * 7_919 + 17) % 2_003) as f64 / 1_001.5 - 1.0)
        .collect()
}

#[test]
fn the_minimizer_of_every_objective_is_stationary_along_every_direction_the_constraints_leave() {
    let fans = [
        FanShape::new(VertexKind::Smooth, 3),
        FanShape::new(VertexKind::Smooth, 5),
        FanShape::new(VertexKind::Smooth, 8),
        FanShape::new(VertexKind::Dart, 4),
        FanShape::new(VertexKind::Crease, 2),
        FanShape::new(VertexKind::Crease, 4),
    ];
    for fan in fans {
        let projection = Projection::new(fan);
        let frames = Frames::new(&random_points(fan, SEED));
        for objective in OBJECTIVES {
            let criteria = objective.criteria();
            let (table, minimum) = table(&projection, objective);
            let inputs = table.inputs();
            // The freedom the criteria before the last leave is a subspace; the criterion at hand is stationary along it.
            for (stage, criterion) in criteria.iter().enumerate() {
                let freedom = if stage == 0 {
                    projection.free().clone()
                } else {
                    // The directions that the first criterion does not decide: the null space of its matrix.
                    let first = &criteria[0];
                    let normal = projection
                        .free()
                        .transposed()
                        .times(&weigh_by_cells(first.form(), projection.free()));
                    projection.free().times(&normal.orthonormal_null_space())
                };
                assert!(freedom.columns() > 0, "{fan:?} {objective:?} stage {stage}");
                for axis in 0..3 {
                    let t = entry_values(inputs, &frames, axis);
                    let points = apply(table.weights(), &t);
                    let raised = apply(projection.raised(), &t);
                    let seen: Vec<f64> = if criterion.on_difference() {
                        points.iter().zip(&raised).map(|(p, r)| p - r).collect()
                    } else {
                        points.clone()
                    };
                    for direction in 0..DIRECTIONS {
                        let z = pseudo_random(freedom.columns(), direction + 3 * axis);
                        let d = apply(&freedom, &z);
                        let gradient = inner(criterion, &d, &seen);
                        let scale = sqrt(inner(criterion, &d, &d) * inner(criterion, &seen, &seen));
                        assert!(
                            gradient.abs() <= STATIONARY * (scale + 1.0),
                            "{fan:?} {objective:?} stage {stage} axis {axis} direction {direction}: gradient {gradient} \
                             against the scale {scale}"
                        );
                    }
                }
            }
            assert_eq!(
                minimum.freedom_after_first.is_some(),
                criteria.len() > 1,
                "{fan:?} {objective:?}"
            );
        }
    }
}

#[test]
fn the_reduced_hessian_of_every_objective_is_positive_definite() {
    // The minimizer of every objective is unique over what its criteria before the last leave: the matrix of the last
    // criterion has no eigenvalue at zero.
    for fan in cap_fans().into_iter().filter(|fan| fan.has_cap() && fan.cells() <= 12) {
        let projection = Projection::new(fan);
        for objective in OBJECTIVES {
            let (_, minimum) = table(&projection, objective);
            let eigenvalues = symmetric_eigenvalues(&minimum.hessian);
            let (smallest, largest) = (eigenvalues[0], eigenvalues[eigenvalues.len() - 1]);
            assert!(
                smallest > ZERO_EIGENVALUE * largest,
                "{fan:?} {objective:?}: eigenvalues from {smallest} to {largest}"
            );
        }
    }
}

#[test]
fn only_the_layered_objective_leaves_freedom_to_its_second_criterion() {
    for fan in cap_fans().into_iter().filter(|fan| fan.has_cap() && fan.cells() <= 8) {
        let projection = Projection::new(fan);
        for objective in OBJECTIVES {
            let (_, minimum) = table(&projection, objective);
            match objective {
                Objective::Layered => assert!(
                    minimum.freedom_after_first.is_some_and(|freedom| freedom > 0),
                    "{fan:?}: {:?}",
                    minimum.freedom_after_first
                ),
                _ => assert_eq!(minimum.freedom_after_first, None, "{fan:?} {objective:?}"),
            }
        }
    }
}

#[test]
fn the_outer_layers_and_the_weights_of_every_table_are_those_of_the_raised_frames() {
    for fan in cap_fans().into_iter().filter(|fan| fan.has_cap() && fan.cells() <= 8) {
        let projection = Projection::new(fan);
        for objective in OBJECTIVES {
            let (table, _) = table(&projection, objective);
            let (weights, raised) = (table.weights(), projection.raised());
            for cell in 0..fan.cells() {
                for j in 0..CAP_ORDER {
                    for l in 0..CAP_ORDER {
                        let row = cell * PATCH_POINTS + j * CAP_ORDER + l;
                        let sum: f64 = weights.row(row).iter().sum();
                        assert!(
                            (sum - 1.0).abs() < 1e-10,
                            "{fan:?} {objective:?} row {row}: weights sum to {sum}"
                        );
                        if j >= CAP_ORDER - OUTER_LAYERS || l >= CAP_ORDER - OUTER_LAYERS {
                            let worst = weights
                                .row(row)
                                .iter()
                                .zip(raised.row(row))
                                .map(|(a, b)| (a - b).abs())
                                .fold(0.0, f64::max);
                            assert!(
                                worst < 1e-10,
                                "{fan:?} {objective:?} point ({j}, {l}) of cell {cell}: {worst}"
                            );
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn every_objective_on_the_difference_leaves_the_frames_of_a_regular_fan_as_they_are() {
    // The raised frames of a regular fan meet the constraints, so their difference from them is zero, the least value of
    // every norm of a difference.
    let points = regular_fan(&grid_point);
    let frames = Frames::new(&points);
    let fan = points.fan();
    let projection = Projection::new(fan);
    for order in 0..=DERIVATIVE_ORDER_MAX {
        let (table, _) = table(&projection, Objective::Difference(order));
        let cap = table.apply(&frames);
        for (cell, net) in cap.iter().enumerate() {
            let raised = frames.raised(cell);
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    assert!(
                        (net[j][l] - raised[j][l]).length() < 1e-10,
                        "order {order}, cell {cell}, point ({j}, {l})"
                    );
                }
            }
        }
    }
}

#[test]
fn the_table_of_the_cap_is_that_of_the_curvature_objective_of_the_survey() {
    // The objective of a cap built by the projection and the same objective by the survey, which minimizes a list of
    // criteria by its own loop, agree.
    for fan in cap_fans().into_iter().filter(|fan| fan.has_cap() && fan.cells() <= 8) {
        let projection = Projection::new(fan);
        let (surveyed, _) = table(&projection, Objective::Difference(CURVATURE_ORDER));
        let produced = CapTable::of(fan);
        assert_eq!(projection.table().weights(), produced.weights(), "{fan:?}");
        let worst = surveyed
            .weights()
            .values()
            .iter()
            .zip(produced.weights().values())
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        assert!(worst < 1e-12, "{fan:?}: {worst}");
    }
}
