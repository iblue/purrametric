//! Tests of the evaluation of a NURBS surface on a grid: every point of a grid is the point the single evaluation gives,
//! to the bit.

use crate::nurbs_surface_tests::{cap, quarter_cylinder, tube, wave};
use crate::{MAX_DERIVATIVE_ORDER, NurbsSurface, SurfaceEval};

/// `count` + 1 parameters from `lo` to `hi`, the ends exact.
fn parameters(lo: f64, hi: f64, count: usize) -> Vec<f64> {
    (0..=count)
        .map(|k| {
            if k == count {
                hi
            } else {
                lo + (hi - lo) * k as f64 / count as f64
            }
        })
        .collect()
}

/// Asserts that every point of the grid of `us` × `vs` equals the single evaluation at the same pair, for every order,
/// by the point and by the visit of all points, which visits each once.
fn assert_grid_is_pointwise(surface: &NurbsSurface, us: &[f64], vs: &[f64]) {
    for order in 0..=MAX_DERIVATIVE_ORDER {
        let grid = surface.grid(us, vs, order);
        let mut visits = vec![0; us.len() * vs.len()];
        grid.for_each(|i, j, at| {
            visits[i * vs.len() + j] += 1;
            assert_eq!(
                at,
                surface.derivatives(us[i], vs[j], order),
                "order {order} at ({}, {}) by the visit",
                us[i],
                vs[j]
            );
        });
        assert!(visits.iter().all(|&count| count == 1), "every point once: {visits:?}");
        for (i, &u) in us.iter().enumerate() {
            for (j, &v) in vs.iter().enumerate() {
                assert_eq!(
                    grid.derivatives(i, j),
                    surface.derivatives(u, v, order),
                    "order {order} at ({u}, {v})"
                );
            }
        }
    }
}

#[test]
fn a_grid_of_an_open_surface_equals_its_points_to_the_bit() {
    // The wave has an inner knot in u at 0.5: the grid has it, and both ends of both directions.
    let surface = wave();
    let (u, v) = (surface.knot_range().min, surface.knot_range().max);
    assert_grid_is_pointwise(&surface, &parameters(u.x, v.x, 8), &parameters(u.y, v.y, 5));
}

#[test]
fn a_grid_of_a_rational_surface_equals_its_points_to_the_bit() {
    let surface = quarter_cylinder();
    assert_grid_is_pointwise(&surface, &parameters(0.0, 1.0, 6), &parameters(0.0, 1.0, 3));
}

#[test]
fn a_grid_of_a_surface_with_a_pole_equals_its_points_to_the_bit() {
    let surface = cap();
    assert_grid_is_pointwise(&surface, &parameters(0.0, 1.0, 4), &parameters(0.0, 1.0, 4));
}

#[test]
fn a_grid_of_a_periodic_direction_equals_its_points_to_the_bit_across_the_period() {
    // The tube is periodic in u with period 5: parameters beyond the period are reduced, as a single evaluation does.
    let surface = tube();
    let us = [-2.5, -0.5, 0.0, 1.5, 4.9, 5.0, 7.25, 12.5];
    assert_grid_is_pointwise(&surface, &us, &parameters(0.0, 1.0, 4));
}

#[test]
#[should_panic(expected = "a grid lies in the range of the knots")]
fn a_grid_beyond_the_range_of_an_open_direction_is_refused() {
    let surface = wave();
    let _ = surface.grid(&[0.0, 10.0], &[0.0], 1);
}
