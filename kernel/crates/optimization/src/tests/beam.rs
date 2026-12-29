//! Directionally constrained beam sections and mechanical comparisons.

use super::*;

pub(crate) fn beam(width: f64, volume: f64) -> (World, Study) {
    let mut world = World::new();
    let b = block(
        &mut world,
        Vec3::new(-width * 0.5, -100., -75.),
        Vec3::new(width, 200., 150.),
    );
    let (_, mut study) = bar();
    study.source = b;
    study.material = Material {
        density: 2700.,
        strength: 300.,
        elasticity: Elasticity::Isotropic {
            young: 70000.,
            poisson: 0.33,
        },
    };
    study.fixed = vec![planar(&world, b, -Vec3::Y)];
    study.loads = vec![(vec![planar(&world, b, Vec3::Z)], Action::Force(-Vec3::Z * 1000.))];
    study.resolution = Resolution::Volume(volume);
    study.shapes = vec![Shape::Extrude(Vec3::X)];
    study.limits = vec![Limit::MassFraction(0.30)];
    (world, study)
}

#[test]
fn decreasing_the_requested_voxel_size_refines_the_design_beyond_the_automatic_range() {
    let (world, mut study) = beam(40.0, 10.0);
    study.shapes.clear();
    let mut previous = crate::grid::AUTOMATIC[4];
    for volume in [10.0, 1.0, 0.1, 0.01] {
        let grid = crate::grid::Grid::new(world.body(study.source), Resolution::Volume(volume), &[]).unwrap();
        let search = grid.search().unwrap_or_else(|| grid.clone());
        assert!(search.n[1] > previous, "volume {volume} gave {:?}", search.n);
        assert!(search.n.iter().zip(grid.n).all(|(&m, n)| m <= n));
        previous = search.n[1];
    }
}
