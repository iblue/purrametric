//! Tests of the evaluation of a NURBS surface on a grid: every point of a grid is the point the single evaluation gives,
//! to the bit.

use std::sync::Arc;

use pm_numerics::{Box2, Vec2};

use crate::nurbs_surface_tests::{cap, quarter_cylinder, tube, wave};
use crate::{Chart, MAX_DERIVATIVE_ORDER, NurbsSurface, Surface, SurfaceDerivatives, SurfaceEval};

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

/// Asserts that the derivatives on the grid of `us` × `vs` ([`SurfaceEval::derivatives_on_grid`]), of the surface and
/// of the surface as a [`Surface`], are the single evaluations at the same pairs, each visited once by each.
fn assert_on_grid_is_pointwise(surface: &NurbsSurface, us: &[f64], vs: &[f64]) {
    let wrapped = Surface::Nurbs(Arc::new(surface.clone()));
    for order in 0..=MAX_DERIVATIVE_ORDER {
        let mut visits = vec![0; us.len() * vs.len()];
        let mut check = |i: usize, j: usize, at: SurfaceDerivatives| {
            visits[i * vs.len() + j] += 1;
            assert_eq!(
                at,
                surface.derivatives(us[i], vs[j], order),
                "order {order} at ({}, {})",
                us[i],
                vs[j]
            );
        };
        surface.derivatives_on_grid(us, vs, order, &mut check);
        wrapped.derivatives_on_grid(us, vs, order, &mut check);
        assert!(
            visits.iter().all(|&count| count == 2),
            "every point once by each: {visits:?}"
        );
    }
}

#[test]
fn the_derivatives_on_a_grid_in_the_range_are_those_of_its_points_to_the_bit() {
    let surface = wave();
    let (u, v) = (surface.knot_range().min, surface.knot_range().max);
    assert_on_grid_is_pointwise(&surface, &parameters(u.x, v.x, 8), &parameters(u.y, v.y, 5));
    assert_on_grid_is_pointwise(&quarter_cylinder(), &parameters(0.0, 1.0, 6), &parameters(0.0, 1.0, 3));
    assert_on_grid_is_pointwise(&tube(), &[-2.5, 0.0, 4.9, 7.25], &parameters(0.0, 1.0, 4));
}

#[test]
fn the_derivatives_on_a_grid_into_the_extension_are_those_of_its_points_to_the_bit() {
    // Beyond the range of the knots the surface is its extension, which a grid does not evaluate: point by point.
    let surface = wave();
    let (u, v) = (surface.knot_range().min, surface.knot_range().max);
    assert_on_grid_is_pointwise(&surface, &parameters(u.x - 0.1, v.x + 0.1, 8), &parameters(u.y, v.y, 5));
    assert_on_grid_is_pointwise(&surface, &parameters(u.x, v.x, 8), &parameters(u.y - 0.1, v.y, 5));
}

#[test]
fn the_conformal_chart_of_a_nurbs_surface_is_the_one_from_its_points_to_the_bit() {
    // The chart from the lengths on grids against the chart from the lengths of single evaluations.
    let point_by_point = |surface: &NurbsSurface, region: Box2, least: Vec2, pieces: [usize; 2]| {
        Chart::conformal(region, least, pieces, |us, vs, out| {
            for (i, &u) in us.iter().enumerate() {
                for (j, &v) in vs.iter().enumerate() {
                    let d = surface.derivatives(u, v, 1);
                    out[i * vs.len() + j] = (d.at(1, 0).length(), d.at(0, 1).length());
                }
            }
        })
    };
    let wave = wave();
    let range = wave.knot_range();
    let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    let cases = [
        (wave.clone(), range, 0.01),
        (wave, Box2::new(range.min - Vec2::new(0.1, 0.0), range.max), 0.01),
        (quarter_cylinder(), unit, 0.05),
        (cap(), unit, 0.05),
    ];
    for (surface, region, shortest) in &cases {
        // Every parameter line across the region at least `shortest` long.
        let width = region.max - region.min;
        let least = Vec2::new(shortest / width.x, shortest / width.y);
        for pieces in [[crate::CHART_PIECES; 2], [3, 5]] {
            assert_eq!(
                surface.conformal_chart(*region, least, pieces),
                point_by_point(surface, *region, least, pieces),
                "over {region:?} with {pieces:?} pieces"
            );
        }
    }
}

#[test]
#[should_panic(expected = "a grid lies in the range of the knots")]
fn a_grid_beyond_the_range_of_an_open_direction_is_refused() {
    let surface = wave();
    let _ = surface.grid(&[0.0, 10.0], &[0.0], 1);
}
