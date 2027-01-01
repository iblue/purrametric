//! Tests of the curvature of faces: at points, over meshes with their automatic ranges, and the combs of parameter
//! lines and edges, on spheres, cylinders and squares against their closed forms.

use std::f64::consts::FRAC_PI_2;

use pm_geometry::ParameterAxis;
use pm_numerics::{Vec2, Vec3};
use pm_topology::{FaceId, World};

use crate::distance_tests::{mantle, sphere, square};
use crate::prelude::*;
use crate::{
    CURVATURE_RANGE_WITHOUT_CURVATURE, CurvatureQuantity, CurvatureRanges, MeshQuality, RADIUS_RANGE_OF_ONE_RADIUS,
    RADIUS_RANGE_WITHOUT_CURVATURE,
};

#[test]
fn a_sphere_bulges_out_by_its_inverse_radius_also_at_its_pole() {
    let mut world = World::new();
    let ball = sphere(&mut world, Vec3::ZERO, 2.0);
    let ball = world.face(ball);
    for uv in [Vec2::new(0.3, 0.2), Vec2::new(1.0, FRAC_PI_2)] {
        let c = ball.curvature_at(uv).expect("curved");
        assert!(
            (c.k1 - 0.5).abs() < 1e-9 && (c.k2 - 0.5).abs() < 1e-9,
            "{c:?} at {uv:?}"
        );
        assert!((c.gaussian() - 0.25).abs() < 1e-9 && (c.mean() - 0.5).abs() < 1e-9);
        assert!(c.d1.dot(c.d2).abs() < 1e-9);
    }
}

#[test]
fn a_cylinder_bulges_around_its_axis_and_not_along_it() {
    let mut world = World::new();
    let face = mantle(&mut world, 1.5, 4.0);
    let face = world.face(face);
    let c = face.curvature_at(Vec2::new(0.4, 1.0)).expect("curved");
    assert!((c.k1 - 1.0 / 1.5).abs() < 1e-12 && c.k2.abs() < 1e-12, "{c:?}");
    assert!(c.d2.cross(Vec3::Z).length() < 1e-12, "k2 along the axis");
}

#[test]
fn the_curvatures_of_a_mesh_give_ranges_about_their_values() {
    let mut world = World::new();
    let ball = sphere(&mut world, Vec3::ZERO, 2.0);
    let face = world.face(ball);
    let mesh = face.mesh(MeshQuality::new(0.05, 0.3));
    let curvatures = face.mesh_curvatures(&mesh);
    assert_eq!(curvatures.len(), mesh.points.len());
    assert!(
        curvatures
            .iter()
            .all(|[k1, k2]| (k1 - 0.5).abs() < 1e-9 && (k2 - 0.5).abs() < 1e-9)
    );
    let ranges = CurvatureRanges::of(&[(&mesh, &curvatures)]);
    assert!((ranges.mean[1] - 0.5).abs() < 1e-9 && (ranges.mean[0] + 0.5).abs() < 1e-9);
    assert!((ranges.gaussian[1] - 0.25).abs() < 1e-9);
    let one = RADIUS_RANGE_OF_ONE_RADIUS.map(|f| f * 2.0);
    assert!((ranges.radius[0] - one[0]).abs() < 1e-9 && (ranges.radius[1] - one[1]).abs() < 1e-9);
}

/// The automatic ranges over the faces `faces` of `world`, meshed as a display does.
fn ranges_of(world: &World, faces: &[FaceId]) -> CurvatureRanges {
    let measured: Vec<_> = faces
        .iter()
        .map(|&f| {
            let mesh = world.face(f).mesh(MeshQuality::new(0.05, 0.3));
            let curvatures = world.face(f).mesh_curvatures(&mesh);
            (mesh, curvatures)
        })
        .collect();
    let measured: Vec<_> = measured.iter().map(|(mesh, k)| (mesh, k.as_slice())).collect();
    CurvatureRanges::of(&measured)
}

#[test]
fn a_flat_face_has_the_fixed_ranges() {
    let mut world = World::new();
    let flat = square(&mut world, 0.0, 0.0, 0.0, 10.0, 7);
    let ranges = ranges_of(&world, &[flat]);
    let reach = CURVATURE_RANGE_WITHOUT_CURVATURE;
    assert_eq!(ranges.radius, RADIUS_RANGE_WITHOUT_CURVATURE);
    assert_eq!([ranges.mean, ranges.max, ranges.min], [[-reach, reach]; 3]);
    assert_eq!(ranges.gaussian, [-reach * reach, reach * reach]);
}

#[test]
fn flat_faces_leave_the_whole_range_to_the_curved_ones() {
    let mut world = World::new();
    // A square of 100 × 100 beside a mantle of radius 1.5 and height 4: 0.4 % of the area is curved.
    let flat = square(&mut world, 0.0, 0.0, 0.0, 100.0, 7);
    let round = mantle(&mut world, 1.5, 4.0);
    let both = ranges_of(&world, &[flat, round]);
    assert_eq!(both, ranges_of(&world, &[round]));
    assert!((both.max[1] - 1.0 / 1.5).abs() < 1e-9 && (both.mean[1] - 0.5 / 1.5).abs() < 1e-9);
    // Along its axis the mantle is as flat as the square, so its smaller and its Gaussian curvature are 0.
    let reach = CURVATURE_RANGE_WITHOUT_CURVATURE;
    assert_eq!(both.min, [-reach, reach]);
    assert_eq!(both.gaussian, [-reach * reach, reach * reach]);
}

#[test]
fn every_quantity_is_made_of_the_principal_curvatures() {
    let at = [0.5, -0.25];
    let values = CurvatureQuantity::ALL.map(|quantity| quantity.of(at));
    assert_eq!(values, [-0.125, 0.125, 0.5, -0.25, 2.0]);
    assert_eq!(CurvatureQuantity::Radius.of([0.0, 0.0]), f64::INFINITY);
    // The radius is that of the stronger curvature, whichever of the two it is.
    assert_eq!(CurvatureQuantity::Radius.of([0.25, -0.5]), 2.0);
}

#[test]
fn the_combs_of_a_mantle_bend_around_its_axis_and_not_along_it() {
    let mut world = World::new();
    let face = mantle(&mut world, 1.5, 4.0);
    let face = world.face(face);
    let around = face.isoline_combs(&[ParameterAxis::U], 3, 20).expect("crossings");
    let teeth: Vec<_> = around.iter().flatten().collect();
    assert!(teeth.len() >= 3 * 20, "{} teeth", teeth.len());
    for tooth in &teeth {
        assert!((tooth.curvature.length() - 1.0 / 1.5).abs() < 1e-9);
        assert!(tooth.point.z > 0.0 && tooth.point.z < 4.0);
    }
    let along = face.isoline_combs(&[ParameterAxis::V], 2, 10).expect("crossings");
    assert!(!along.is_empty());
    assert!(along.iter().flatten().all(|tooth| tooth.curvature.length() < 1e-12));
    // The ring at the bottom combs like the lines around.
    let ring = face.edges().next().expect("a ring");
    assert!(
        ring.comb(10)
            .iter()
            .flatten()
            .all(|t| (t.curvature.length() - 1.0 / 1.5).abs() < 1e-12)
    );
}

#[test]
fn weighted_percentiles_include_exact_cumulative_boundaries() {
    let mut samples = [(7.0, 3.0), (1.0, 1.0)];
    assert_eq!(crate::weighted_percentile(&mut [], 0.5), None);
    assert_eq!(crate::weighted_percentile(&mut samples, 0.0), Some(1.0));
    assert_eq!(crate::weighted_percentile(&mut samples, 0.25), Some(1.0));
    assert_eq!(crate::weighted_percentile(&mut samples, 0.5), Some(7.0));
    assert_eq!(crate::weighted_percentile(&mut samples, 1.0), Some(7.0));
}
