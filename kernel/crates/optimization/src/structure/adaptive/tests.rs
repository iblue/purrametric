//! The projected operator and its residual-driven refinement against a direct solve.

use super::*;
use crate::{Resolution, domain::Domain};

#[test]
fn the_axial_response_is_preserved_and_refinement_recovers_a_material_interface() {
    let (world, mut study) = crate::tests::bar();
    study.resolution = Resolution::Volume(0.0025);
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let coarse = Analysis::new(&system, &domain.inside, &domain.required).unwrap();
    let mut scale = vec![1.0; domain.inside.len()];
    let solve =
        |scale: &[f64], analysis: Option<&Analysis>| system.relaxed(&domain.inside, scale, analysis, &[]).unwrap().0;
    let uniform = solve(&scale, Some(&coarse));
    assert!((uniform.compliance - 0.096).abs() < 1e-5);

    // Split the longest interior interval at its midpoint. Each side
    // has a constant modulus, so the exact displacement kinks here.
    let pair = coarse.lines[0].windows(2).max_by_key(|p| p[1] - p[0]).unwrap();
    assert_eq!(pair[1] - pair[0], DESIGN_SPAN);
    let at = (pair[0] + pair[1]) / 2;
    for (i, s) in scale.iter_mut().enumerate() {
        if domain.grid.coordinates(i)[0] >= at {
            *s = 0.125;
        }
    }
    let initial = solve(&scale, Some(&coarse));
    let fine = coarse.refined(&system, &domain.inside, &scale, &initial).unwrap();
    assert!(fine.lines[0].contains(&at));
    let refined = solve(&scale, Some(&fine));
    let direct = solve(&scale, None);
    assert!(initial.compliance < refined.compliance);
    assert!((refined.compliance - direct.compliance).abs() < 1e-5);
}

#[test]
fn local_displacements_resolve_a_thin_layer_without_adding_grid_planes() {
    let (world, mut study) = crate::tests::bar();
    study.resolution = Resolution::Volume(0.0025);
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let mut space = Analysis::new(&system, &domain.inside, &domain.required).map(Arc::new);
    let original = space.clone().unwrap();
    let pair = original.lines[0]
        .windows(2)
        .find(|p| p[1] - p[0] == DESIGN_SPAN)
        .unwrap();
    let at = (pair[0] + pair[1]) / 2;
    let grid = &system.grid;
    let site = grid.index([at, grid.n[1] / 2, grid.n[2] / 2]);
    let mut detached = vec![false; grid.count()];
    detached[site] = true;
    let scale: Vec<_> = (0..grid.count())
        .map(|i| if grid.coordinates(i)[0] == at { 0.125 } else { 1.0 })
        .collect();
    let solve = |space: Option<&Analysis>, start: &[f64]| system.relaxed(&domain.inside, &scale, space, start).unwrap();
    let (base, start) = solve(space.as_deref(), &[]);
    assert!(Analysis::resolve(&mut space, &system, &domain.inside, &detached));
    let local = space.clone().unwrap();
    assert!(Arc::ptr_eq(&original.base, &local.base));
    let nodes = &local.patch.as_ref().unwrap().nodes;
    let neighbors = grid.neighbors(site);
    for &node in nodes {
        assert!(
            grid.node_coordinates(node)
                .iter()
                .zip(&local.lines)
                .any(|(i, l)| !l.contains(i))
        );
        assert!(grid.nodes(site).contains(&node) || neighbors.iter().flatten().any(|&i| grid.nodes(i).contains(&node)));
    }
    assert!(!Analysis::resolve(&mut space, &system, &domain.inside, &detached));
    let (partial, warm) = solve(space.as_deref(), &start);
    assert!(base.compliance < partial.compliance);
    // Evaluate K u from the original fine bricks, independently of
    // both assembled blocks and the coupling used by the iteration.
    let active = system.scaled(&domain.inside, &scale);
    let matrices: Vec<_> = system.bricks.iter().map(|b| &b.stiffness).collect();
    let fine = system.operator(&active, &matrices);
    let displacement = Vec3::flatten(partial.displacement.iter().copied());
    let mut reactions = vec![0.0; displacement.len()];
    fine.apply(&displacement, &mut reactions);
    let residual: f64 = nodes
        .iter()
        .flat_map(|&node| 3 * node..3 * node + 3)
        .map(|j| {
            let r = reactions[j] - fine.load[j];
            r * r
        })
        .sum();
    let norm: f64 = local.base.transfer.load.iter().map(|x| x * x).sum();
    assert!(residual < pm_numerics::EQUILIBRIUM_RESIDUAL * norm);
    let refined = local.refined(&system, &domain.inside, &scale, &partial).unwrap();
    let retained = &refined.patch.as_ref().unwrap().nodes;
    for &node in nodes {
        let anchor = grid
            .node_coordinates(node)
            .iter()
            .zip(&refined.lines)
            .all(|(i, l)| l.contains(i));
        assert_eq!(retained.contains(&node), !anchor);
    }
    for (i, d) in detached.iter_mut().enumerate() {
        *d = grid.coordinates(i)[0] == at;
    }
    assert!(Analysis::resolve(&mut space, &system, &domain.inside, &detached));
    let whole = space.as_deref().unwrap();
    assert_eq!(whole.lines, original.lines);
    assert!(whole.patch.as_ref().unwrap().nodes.starts_with(nodes));
    let (full, motion) = solve(space.as_deref(), &warm);
    let (direct, _) = solve(None, &[]);
    assert!(partial.compliance < full.compliance);
    assert!((full.compliance - direct.compliance).abs() < 1e-5);
    let (reused, _) = solve(space.as_deref(), &motion);
    assert_eq!(reused.rounds, 0);
    assert!(!Analysis::resolve(&mut None, &system, &domain.inside, &detached));
}
