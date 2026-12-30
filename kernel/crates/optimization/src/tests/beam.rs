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

#[test]
fn response_checks_bisect_small_grids_and_preserve_the_design_lattice() {
    use crate::{domain::Domain, grid::Grid, printing::Support};
    let (world, mut study) = bar();
    study.shapes = vec![Shape::Print(Vec3::Z, std::f64::consts::FRAC_PI_4)];
    let base = Grid::new(world.body(study.source), study.resolution, &study.shapes).unwrap();
    study.limits = vec![Limit::MassFraction(0.6)];
    assert!(base.verification(&study).is_none());
    for bound in [
        Limit::Stress(4.),
        Limit::StrengthFraction(0.25),
        Limit::Displacement(0.1),
    ] {
        study.limits = vec![bound];
        let (analysis, search) = Domain::for_support(&world, &study, Support::Cone).unwrap();
        assert_eq!(search.unwrap().grid.n, base.n);
        let fine = analysis.grid;
        assert_eq!(fine.n, base.n.map(|n| 2 * n));
        assert_eq!(fine.pitch * 2., base.pitch);
        assert_eq!(fine.support.unwrap().reach * 2., base.support.unwrap().reach);
        assert_eq!(Domain::new(&world, &study).unwrap().grid.n, fine.n);
        for axis in 0..3 {
            for i in 0..=base.n[axis] {
                assert_eq!(fine.at(axis, 2 * i), base.at(axis, i));
            }
        }
    }
    let dense = Grid::new(world.body(study.source), Resolution::Volume(0.001), &study.shapes).unwrap();
    assert!(dense.verification(&study).is_none());
}

#[test]
fn a_redundant_mass_cap_keeps_the_response_search_and_its_checkpoint() {
    let (world, mut study) = bar();
    study.limits = vec![Limit::Displacement(0.03), Limit::MassFraction(1.0)];
    let answer = study.solve(&world, None).unwrap();
    let report = &answer.report;
    assert!(report.best.mass < report.best.original_mass);
    assert!(report.best.displacement <= 0.03);
    let restored = study.restore(&world, &report.checkpoint).unwrap();
    assert_eq!(restored.report.best, report.best);
}
