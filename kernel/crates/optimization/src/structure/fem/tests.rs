//! Element stiffness, projection, force transfer and adaptive equilibrium.

use super::*;
use crate::{Elasticity, Material, Resolution, domain::Domain, tests::bar};

fn bar_mesh(resolution: Resolution) -> (Domain, Structure, Fem) {
    let (world, mut study) = bar();
    study.resolution = resolution;
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let mesh = Fem::new(&system, &domain.inside, 2.0 * domain.grid.pitch).unwrap();
    (domain, system, mesh)
}

impl Fem {
    fn sites(&self, system: &Structure) -> Sites {
        Sites::cells(self, system)
    }

    /// The filtered means of the leaves at the lattice cells.
    fn smooth(&self, system: &Structure, x: &[f64], warm: &mut Arc<[f32]>) -> Vec<f64> {
        let sites = self.sites(system);
        sites.gather(&self.filter(&sites, x, warm).unwrap())
    }

    /// A field of the independent nodes at every lattice node.
    fn lattice(&self, system: &Structure, u: &[f64]) -> Vec<Vec3> {
        let mut terms = Vec::new();
        (0..system.grid.node_count())
            .map(|i| {
                self.basis.terms(&system.grid, &self.tree.cubes, i, &mut terms);
                let sum = |a: usize| terms.iter().map(|&(j, w)| w * u[3 * j + a]).sum::<f64>();
                Vec3::new(sum(0), sum(1), sum(2))
            })
            .collect()
    }
}

#[test]
fn condensed_unit_cube_matches_the_bending_and_shear_columns() {
    let law = Material {
        density: 1.0,
        strength: 1.0,
        elasticity: Elasticity::Isotropic {
            young: 1.0,
            poisson: 0.33,
        },
    }
    .law()
    .unwrap();
    let positions = array::from_fn(|i| Vec3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64));
    let element = Element::new(positions, law).unwrap();
    let k = element.stiffness.0;
    for (j, expected) in [
        (0, 0.2175287501751159),
        (1, 0.08465385368601487),
        (3, -0.09221546696709582),
        (6, 0.0614280800039314),
        (7, -0.02199721208200485),
        (11, 0.02223100552082577),
        (21, -0.0926830538447377),
    ] {
        assert!((k[0][j] - expected).abs() < 1e-14);
        assert_eq!(k[j][0], k[0][j]);
    }
    assert!(element.laplace.iter().all(|row| row.iter().sum::<f64>().abs() < 1e-14));
    assert!((element.laplace[0][0] - 1.0 / 3.0).abs() < 1e-14);
}

#[test]
fn axial_work_and_constant_stress_survive_coarsening_and_refinement() {
    let (domain, system, mesh) = bar_mesh(Resolution::Volume(0.015625));
    let scale = vec![1.0; domain.grid.count()];
    let (u, warm) = mesh
        .solve(&system, &mesh.sites(&system), &scale, &[], 1e-7, 150)
        .unwrap();
    assert!(u.rounds < 150);
    assert!((u.compliance - 0.096).abs() < 1e-6);
    assert!((u.peak_stress() - 1.0).abs() < 1e-5);
    assert!((u.peak_displacement() - 0.006).abs() < 1e-8);
    assert!(mesh.count() < scale.len());
    let refined = mesh.adapt(&system, &vec![5; mesh.count()], 5).unwrap();
    let warm = refined.carry(&domain.grid, &mesh, &warm);
    let (v, start) = refined
        .solve(&system, &refined.sites(&system), &scale, &warm, 1e-7, 150)
        .unwrap();
    assert_eq!(refined.count(), scale.len());
    assert!((v.compliance - u.compliance).abs() < 1e-6);
    assert_eq!(
        refined
            .solve(&system, &refined.sites(&system), &scale, &start, 1e-7, 150)
            .unwrap()
            .0
            .rounds,
        0
    );
    let coarse = refined.adapt(&system, &vec![0; refined.count()], 5).unwrap();
    assert_eq!(mesh.tree.levels, coarse.tree.levels);
    assert_eq!(mesh.leaves(), coarse.leaves());
}

#[test]
fn hanging_interpolation_matches_coordinates_and_leaf_averages() {
    let (domain, system, mesh) = bar_mesh(Resolution::Volume(0.015625));
    let grid = &domain.grid;
    let mut desired: Vec<_> = (0..mesh.count()).map(|i| mesh.level(i)).collect();
    desired[mesh.leaves()[grid.index(grid.n.map(|n| n / 2))]] += 1;
    let local = mesh.adapt(&system, &desired, 5).unwrap();
    assert!(local.count() > mesh.count() && local.count() < grid.count());
    let coords = Vec3::flatten(local.basis.masters.iter().map(|&i| domain.nodes[i]));
    for (&p, q) in domain.nodes.iter().zip(local.lattice(&system, &coords)) {
        assert!(p.dist(q) < 1e-10);
    }
    let constant = vec![1.0; grid.count()];
    let mut solution: Arc<[f32]> = Arc::from([]);
    let avg = local.smooth(&system, &constant, &mut solution);
    let nodes = local.nodal(grid, &solution);
    for (&v, c) in avg.iter().zip(&system.cells) {
        assert!((v - 1.0).abs() < 1e-3);
        if local.tree.levels[c.index] == local.tree.depth {
            assert!((v - c.nodes.map(|i| nodes[i]).iter().sum::<f64>() / 8.0).abs() < 1e-12);
        }
    }
}

#[test]
fn a_local_jump_in_modulus_is_resolved_after_splitting_a_parent() {
    let (domain, system, mesh) = bar_mesh(Resolution::Volume(0.015625));
    let grid = &domain.grid;
    let at = grid.n[0] / 2 + 1;
    let scale: Vec<_> = (0..grid.count())
        .map(|i| if grid.coordinates(i)[0] >= at { 0.125 } else { 1.0 })
        .collect();
    let (coarse, start) = mesh
        .solve(&system, &mesh.sites(&system), &scale, &[], 1e-7, 150)
        .unwrap();
    let fine = mesh.adapt(&system, &vec![5; mesh.count()], 5).unwrap();
    let start = fine.carry(grid, &mesh, &start);
    let (refined, _) = fine
        .solve(&system, &fine.sites(&system), &scale, &start, 1e-7, 150)
        .unwrap();
    let exact = 0.096 * (at as f64 + 8.0 * (grid.n[0] - at) as f64) / grid.n[0] as f64;
    assert!(coarse.compliance < refined.compliance);
    assert!((refined.compliance - exact).abs() < 1e-6);
}

#[test]
fn filter_adjoint_includes_volume_and_does_not_cross_a_void() {
    let (domain, system, _) = bar_mesh(Resolution::Automatic(0));
    let grid = &domain.grid;
    let active: Vec<_> = (0..grid.count())
        .map(|i| grid.coordinates(i)[0] != grid.n[0] / 2)
        .collect();
    let mesh = Fem::new(&system, &active, grid.pitch * 2.0).unwrap();
    let mut x = vec![0.0; grid.count()];
    x[0] = 1.0;
    let y: Vec<_> = domain.centers.iter().map(|p| p.y).collect();
    let fx = mesh.smooth(&system, &x, &mut Arc::from([]));
    let fy = mesh.smooth(&system, &y, &mut Arc::from([]));
    let mut diff = 0.0;
    for i in 0..grid.count() {
        diff += (x[i] * fy[i] - y[i] * fx[i]) * system.volume(i);
        if grid.coordinates(i)[0] >= grid.n[0] / 2 {
            assert_eq!(fx[i], 0.0);
        }
    }
    assert!(diff.abs() < 1e-3, "{diff}");
}

#[test]
fn a_solid_has_half_its_density_at_an_open_wall_and_all_of_it_at_a_support() {
    let (domain, system, _) = bar_mesh(Resolution::Automatic(3));
    let grid = &domain.grid;
    let borders = Borders {
        open: domain.open_sides().into(),
        ..Borders::default()
    };
    let mesh = Fem::walled(&system, &domain.inside, 4.0 * grid.pitch, borders).unwrap();
    let mesh = (0..mesh.depth()).fold(mesh, |mesh, _| {
        mesh.adapt(&system, &vec![mesh.depth(); mesh.count()], mesh.depth())
            .unwrap()
    });
    let mut solution = Arc::from([]);
    mesh.smooth(&system, &vec![1.0; grid.count()], &mut solution);
    let nodal = mesh.nodal(grid, &solution);
    let near = |p: Vec3| {
        let i = (0..nodal.len())
            .min_by(|&a, &b| domain.nodes[a].dist(p).total_cmp(&domain.nodes[b].dist(p)))
            .unwrap();
        nodal[i]
    };
    let wall = near(Vec3::new(6.0, 2.0, 0.0));
    assert!((wall - 0.5).abs() < 0.05, "{wall}");
    let support = near(Vec3::new(0.0, 0.0, 0.0));
    let core = near(Vec3::new(6.0, 0.0, 0.0));
    assert!((support - core).abs() < 0.01 && core > 0.9, "{support} {core}");
}

#[test]
fn the_symmetric_wall_bracket_has_the_half_model_work_and_filter_profile() {
    // The full model doubles the strain energy of a half model with
    // normal displacement restrained at the symmetry plane.
    let (mut world, mut study) = bar();
    let size = Vec3::new(200.0, 200.0, 50.0);
    study.source = crate::tests::block(&mut world, Vec3::ZERO, size);
    study.fixed = vec![crate::tests::planar(&world, study.source, -Vec3::X)];
    study.loads = vec![(
        vec![crate::tests::planar(&world, study.source, Vec3::Y)],
        crate::Action::Force(-Vec3::Y),
    )];
    study.material.elasticity = Elasticity::Isotropic {
        young: 1.0,
        poisson: 0.33,
    };
    let pitch = 6.25;
    study.resolution = Resolution::Volume(pitch * pitch * pitch);
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let mesh = Fem::new(&system, &domain.inside, 16.0).unwrap();
    assert_eq!(mesh.count(), 8192);
    let result = mesh
        .solve(
            &system,
            &mesh.sites(&system),
            &vec![1.0; domain.grid.count()],
            &[],
            1e-8,
            150,
        )
        .unwrap()
        .0;
    assert!(
        (result.compliance - 0.03952150300162713).abs() < 1e-9,
        "{}",
        result.compliance
    );
    let density: Vec<_> = domain.centers.iter().map(|p| f64::from(p.x < 100.0)).collect();
    let field = mesh.smooth(&system, &density, &mut Arc::from([]));
    let wall_profile = [
        0.6795588135719299,
        0.9097138047218323,
        0.9745590388774872,
        0.9928294867277145,
    ];
    for (&value, p) in field.iter().zip(&domain.centers) {
        if p.x < 100.0 && p.x >= 75.0 {
            let i = ((100.0 - p.x) / pitch) as usize;
            assert!((value - wall_profile[i]).abs() < 1e-5, "{p:?} {value}");
        }
    }
}

#[test]
fn the_periodic_seam_transmits_the_applied_couple() {
    let (world, study) = crate::tests::annulus();
    let domain = Domain::new(&world, &study).unwrap();
    let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
    let fem = Fem::new(&system, &domain.inside, 2.0 * domain.grid.pitch).unwrap();
    let scale = vec![1.0; domain.grid.count()];
    let (response, motion) = fem.solve(&system, &fem.sites(&system), &scale, &[], 1e-6, 150).unwrap();
    assert!(response.rounds < 150);
    let work: f64 = domain
        .forces
        .iter()
        .zip(fem.lattice(&system, &motion))
        .map(|(f, u)| f.dot(u))
        .sum();
    assert!((response.compliance - work).abs() < 1e-5 * work);
}

#[test]
fn supports_between_coarse_corners_constrain_every_level() {
    // All four fixed nodes lie in face interiors of the first coarse grid.
    let (domain, mut system, _) = bar_mesh(Resolution::Automatic(0));
    system.fixed.retain(|&i| {
        let [_, y, z] = domain.grid.node_coordinates(i);
        y % 2 == 1 && z % 2 == 1
    });
    assert_eq!(system.fixed.len(), 4);
    let mesh = Fem::new(&system, &domain.inside, domain.grid.pitch).unwrap();
    assert!(!mesh.links.is_empty());
    let scale = vec![1.0; domain.grid.count()];
    let (response, motion) = mesh
        .solve(&system, &mesh.sites(&system), &scale, &[], 1e-7, 60)
        .unwrap();
    assert!(response.rounds < 60);
    let motion = mesh.lattice(&system, &motion);
    for &i in &system.fixed {
        assert_eq!(motion[i], Vec3::ZERO);
    }
    let work: f64 = domain.forces.iter().zip(motion).map(|(f, u)| f.dot(u)).sum();
    assert!((response.compliance - work).abs() < 1e-6 * work);
}

#[test]
fn scalar_warm_starts_preserve_previous_checkpoints_and_handle_zero_load() {
    let (domain, system, mesh) = bar_mesh(Resolution::Automatic(0));
    let input: Vec<_> = domain.centers.iter().map(|p| p.x).collect();
    let mut warm = Arc::from([]);
    let first = mesh.smooth(&system, &input, &mut warm);
    let checkpoint = Arc::clone(&warm);
    let next = mesh.smooth(&system, &input, &mut warm);
    assert_eq!(first, next);
    let empty = vec![0.0; input.len()];
    let cleared = mesh.smooth(&system, &empty, &mut warm);
    assert_eq!(cleared, empty);
    assert!(warm.iter().all(|&x| x == 0.0));
    assert!(checkpoint.iter().any(|&x| x > 0.0));
}

#[test]
fn the_bending_modes_preserve_uniform_strain_on_a_polar_wedge_in_rotated_material_axes() {
    // At the pole each layer has two coincident corners. Away from the
    // pole the Jacobian still varies with radius.
    let law = Material {
        density: 1000.0,
        strength: 25.0,
        elasticity: Elasticity::Orthotropic {
            build: Vec3::new(1.0, 3.0, -2.0),
            bead: Vec3::new(1.0, 2.0, 3.5),
            poisson: Vec3::new(0.1, 0.2, 0.01),
            young: Vec3::new(3000.0, 2000.0, 500.0),
            shear: Vec3::new(800.0, 200.0, 250.0),
        },
    }
    .law()
    .unwrap();
    assert!(Element::new([Vec3::ZERO; CORNERS], law).is_err());
    for inner in [0.0, 1.0] {
        let positions = array::from_fn(|i| {
            let r = inner + (i & 1) as f64;
            let z = (i >> 2) as f64;
            if i & 2 == 0 {
                Vec3::new(r, 0.0, z)
            } else {
                Vec3::new(0.8 * r, 0.6 * r, z)
            }
        });
        let element = Element::new(positions, law).unwrap();
        let linear = crate::element::Brick::new(positions, law).unwrap();
        let u = array::from_fn(|i| {
            let p = positions[i / 3];
            Vec3::new(p.x + p.z, p.x - p.y, 0.5 * p.y)[i % 3] * 0.01
        });
        for (f, g) in element
            .stiffness
            .product(&u)
            .into_iter()
            .zip(linear.stiffness.product(&u))
        {
            assert!((f - g).abs() < 1e-10);
        }
        let (energy, stress) = element.response(&u, law);
        let (reference, expected) = linear.response(&u, law);
        assert!((energy - reference).abs() < 1e-12);
        assert!((stress - expected).abs() < 1e-10);
    }
}

#[test]
fn a_resolved_cell_stays_a_leaf_of_its_own() {
    let (domain, system, _) = bar_mesh(Resolution::Automatic(3));
    let count = domain.grid.count();
    let single = count / 2;
    let borders = Borders {
        resolved: (0..count).map(|i| i == single).collect(),
        ..Borders::default()
    };
    let mesh = Fem::walled(&system, &domain.inside, domain.grid.pitch, borders).unwrap();
    let whole = Fem::new(&system, &domain.inside, domain.grid.pitch).unwrap();
    assert!(whole.width(whole.leaves()[single]) > 1);
    // Merging everything else leaves the cell alone as well.
    let merged = mesh.adapt(&system, &vec![0; mesh.count()], mesh.depth()).unwrap();
    for mesh in [&mesh, &merged] {
        assert_eq!(mesh.width(mesh.leaves()[single]), 1);
    }
}

/// A bar with fine leaves in one half, coarser ones in the other and hanging nodes between.
fn graded_mesh() -> (Structure, Fem) {
    let (domain, system, mut mesh) = bar_mesh(Resolution::Volume(0.008));
    let depth = mesh.tree.depth;
    let half = domain.grid.n[0] / 2;
    for _ in 0..depth {
        let level = |leaf| depth - usize::from(mesh.span(&domain.grid, leaf).0[0] >= half);
        let want: Vec<_> = (0..mesh.count()).map(level).collect();
        mesh = mesh.adapt(&system, &want, depth).unwrap();
    }
    (system, mesh)
}

#[test]
fn the_product_on_several_threads_has_the_bits_of_adding_element_by_element() {
    let (_, mesh) = graded_mesh();
    let mut cells = mesh.cells.clone();
    for (e, cell) in cells.iter_mut().enumerate() {
        cell.scale = 1.0 / (1 + e % 7) as f64;
    }
    let n = mesh.basis.masters.len();
    let x: Vec<[f64; 3]> = (0..n).map(|i| [1.0 / (i + 1) as f64, (i % 13) as f64, -0.1]).collect();
    let mut plain = vec![[0.0; 3]; n];
    for cell in &cells {
        let mut u = [[0.0; 3]; CORNERS];
        for (&node, v) in cell.nodes.iter().zip(&mut u) {
            for &(i, w) in mesh.basis.row(node) {
                *v = array::from_fn(|a| v[a] + w * x[i][a]);
            }
        }
        let f = mesh.elements[cell.template]
            .stiffness
            .product(u.as_flattened().try_into().unwrap());
        for (&node, v) in cell.nodes.iter().zip(f.as_chunks::<3>().0) {
            for &(i, w) in mesh.basis.row(node) {
                plain[i] = array::from_fn(|a| plain[i][a] + v[a] * (w * cell.scale));
            }
        }
    }
    for &i in &mesh.fixed {
        plain[i] = [0.0; 3];
    }
    assert!(
        cells
            .iter()
            .flat_map(|cell| cell.nodes)
            .any(|node| mesh.basis.row(node).len() > 1)
    );
    for threads in [1, 3, 8] {
        let (input, forces, out) = (Triples::new(n), Triples::new(CORNERS * cells.len()), Triples::new(n));
        pm_trace::team(threads, |member| {
            input.fill(member, |i| x[i]);
            mesh.apply(member, &cells, &input, &forces, &out);
        });
        let bits = |v: [f64; 3]| v.map(f64::to_bits);
        assert!((0..n).all(|i| bits(out.get(i)) == bits(plain[i])), "{threads}");
    }
}

#[test]
fn a_solve_on_several_threads_has_the_bits_of_a_single_one() {
    let (_, mesh) = graded_mesh();
    assert!(mesh.threads() > 1);
    let mut cells = mesh.cells.clone();
    for (e, cell) in cells.iter_mut().enumerate() {
        cell.scale = if e % 5 == 0 { 1.0e-3 } else { 1.0 };
    }
    let values = mesh.assembly.stiffness(&cells, &mesh.elements, 1);
    let cycle = Cycle::new(&mesh.assembly.pattern, values, &mesh.fixed, &mesh.links).unwrap();
    let solve = |previous: &[f64], tol, threads| {
        let (u, rounds) = mesh.iterate(&cells, previous, (tol, 150), &cycle, threads).unwrap();
        (u.into_iter().map(f64::to_bits).collect::<Vec<_>>(), rounds)
    };
    let cold = solve(&[], 1e-4, 1);
    assert!(cold.1 > 1);
    let start: Vec<_> = cold.0.iter().copied().map(f64::from_bits).collect();
    let warm = solve(&start, 1e-7, 1);
    assert!(warm.1 > 1);
    for threads in [2, 5, 8] {
        assert_eq!(solve(&[], 1e-4, threads), cold, "{threads}");
        assert_eq!(solve(&start, 1e-7, threads), warm, "{threads}");
    }
}

#[test]
fn parts_cover_all_items_once_in_order() {
    assert_eq!(parts(7, 1).len(), 1);
    for (items, threads) in [(7, 1), (0, 3), (2, 8), (1000, 8)] {
        let all: Vec<_> = parts(items, threads).into_iter().flatten().collect();
        assert_eq!(all, (0..items).collect::<Vec<_>>());
        assert_eq!(joined(&parts(items, threads), threads, |r| r.clone().collect()), all);
    }
}

#[test]
fn the_operators_on_several_threads_have_the_bits_of_plain_loops() {
    let (_, mesh) = graded_mesh();
    let mut cells = mesh.cells.clone();
    for (e, cell) in cells.iter_mut().enumerate() {
        cell.scale = 1.0 / (1 + e % 7) as f64;
    }
    let bits = |blocks: &[sparse::Block]| blocks.iter().map(|b| b.0.map(f32::to_bits)).collect::<Vec<_>>();
    // Each element adds its blocks in turn.
    let pattern = &mesh.assembly.pattern;
    let mut plain = vec![sparse::Block::default(); pattern.columns.len()];
    for cell in &cells {
        let k = &mesh.elements[cell.template].stiffness.0;
        let hanging = cell.nodes.iter().any(|&node| mesh.basis.row(node).len() > 1);
        for (a, &row) in cell.nodes.iter().enumerate() {
            for &(i, wi) in mesh.basis.row(row) {
                for (b, &column) in cell.nodes.iter().enumerate() {
                    for &(j, wj) in mesh.basis.row(column) {
                        let range = pattern.rows[i].clone();
                        let slot = range.start + pattern.columns[range].binary_search(&j).unwrap();
                        let weight = if hanging {
                            (wi * wj) as f32 * cell.scale as f32
                        } else {
                            cell.scale as f32
                        };
                        for (at, v) in plain[slot].0.iter_mut().enumerate() {
                            *v += k[3 * a + at / 3][3 * b + at % 3] as f32 * weight;
                        }
                    }
                }
            }
        }
    }
    let threads = mesh.threads();
    assert!(threads > 1);
    for threads in [1, threads] {
        assert_eq!(
            bits(&mesh.assembly.stiffness(&cells, &mesh.elements, threads)),
            bits(&plain)
        );
    }
    // The coarse matrices in one part and in several.
    let mut fine = (pattern, plain);
    for link in &mesh.links {
        let n = link.rows();
        let whole = link.reduce(fine.0, &fine.1, 0..n);
        let split = joined(&parts(n, 5), 5, |rows| link.reduce(fine.0, &fine.1, rows.clone()));
        assert_eq!(bits(&split), bits(&whole));
        assert_eq!(bits(&link.aggregate(fine.0, &fine.1)), bits(&whole));
        fine = (link.pattern(), whole);
    }
}

#[test]
fn the_filter_on_several_threads_has_the_bits_of_a_single_one() {
    let (_, mesh) = graded_mesh();
    let integrals: Vec<_> = (0..mesh.count())
        .map(|e| f64::from(u8::from(e % 3 == 0)) / (1 + e % 11) as f64)
        .collect();
    let solve = |start: &Arc<[f32]>, threads| {
        let mut x = start.clone();
        mesh.assembly
            .solve(&mesh.incidence, &integrals, &mut x, threads)
            .unwrap();
        x
    };
    let bits = |x: &[f32]| x.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
    let none = Arc::from([]);
    let cold = solve(&none, 1);
    assert!(cold.iter().any(|v| v.is_normal()));
    let start: Arc<[f32]> = cold.iter().map(|v| 0.5 * v).collect();
    let warm = solve(&start, 1);
    for threads in [2, 5, 8] {
        assert_eq!(bits(&solve(&none, threads)), bits(&cold));
        assert_eq!(bits(&solve(&start, threads)), bits(&warm));
    }
}

#[test]
fn the_tree_joins_every_group_of_balanced_siblings_and_no_other() {
    let (domain, system, mesh) = bar_mesh(Resolution::Volume(0.008));
    let grid = &domain.grid;
    assert!(threads(grid.count()) > 1);
    let depth = mesh.tree.depth;
    // Wanted levels that change from one block of cells to the next, and a hole.
    let want: Vec<_> = (0..grid.count())
        .map(|i| {
            let block = grid.coordinates(i).map(|x| x / 6);
            depth - (block[0] + 2 * block[1] + 3 * block[2]) % (depth + 1)
        })
        .collect();
    let active: Vec<_> = (0..grid.count())
        .map(|i| {
            let [x, y, _] = grid.coordinates(i);
            !(20..31).contains(&x) || !(5..12).contains(&y)
        })
        .collect();
    let tree = Tree::build(&system, &active, &mesh.locked, &[], &want);
    // Every cube in turn, with the smallest neighbor found among all cells around it.
    let mut width = vec![1; grid.count()];
    for l in (0..depth).rev() {
        let step = 1 << (depth - l);
        let old = width.clone();
        for low in (0..grid.count()).map(|i| grid.coordinates(i)) {
            let cube = Cube { low, size: step };
            if (0..3).any(|a| !low[a].is_multiple_of(step) || low[a] + step > grid.n[a]) {
                continue;
            }
            let near = |p: usize| {
                let at = grid.coordinates(p);
                let around = |a: usize| at[a].saturating_sub(1)..(at[a] + 2).min(grid.n[a]);
                around(2).all(|z| {
                    around(1).all(|y| {
                        around(0).all(|x| {
                            let i = grid.index([x, y, z]);
                            !active[i] || old[i] >= step / 2
                        })
                    })
                })
            };
            let supported = cube
                .cells(grid)
                .any(|p| system.cells[p].nodes.iter().any(|&i| mesh.locked[i]));
            let partial = depth > tree::INITIAL + 1 && step == 2;
            if cube
                .cells(grid)
                .all(|p| (active[p] && want[p] <= l || !active[p] && partial) && old[p] == step / 2 && near(p))
                && cube.cells(grid).any(|p| active[p])
                && (!supported || cube.clamps(grid, &mesh.locked))
            {
                cube.cells(grid).for_each(|p| width[p] = step);
            }
        }
    }
    let sizes: Vec<_> = tree
        .leaves
        .iter()
        .map(|&leaf| tree.cubes.get(leaf).map(|cube| cube.size))
        .collect();
    assert!((0..grid.count()).all(|p| !active[p] || sizes[p] == Some(width[p])));
    let mut distinct: Vec<_> = tree.cubes.iter().map(|cube| cube.size).collect();
    distinct.sort_unstable();
    distinct.dedup();
    assert!(distinct.len() > 2);
}
