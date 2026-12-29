//! The element Galerkin product and inter-grid transfer use the same trilinear basis.

use super::*;
use crate::element::Brick;
use pm_numerics::Vec3;

#[test]
fn coarse_force_is_the_restriction_of_the_fine_force_for_each_child() {
    // All values are small integers or dyadic fractions, so the identities are exact.
    let fine = Stiffness(array::from_fn(|i| array::from_fn(|j| (i * j + i + j) as f64)));
    let motion: [f64; DOFS] = array::from_fn(|i| (i * i) as f64);
    for mask in 0..CORNERS {
        let halves = array::from_fn(|a| mask & (1 << a) != 0);
        let mut coarse = Stiffness([[0.0; DOFS]; DOFS]);
        let mut load = [0.0; DOFS];
        for child in (0..CORNERS).filter(|child| child & !mask == 0) {
            let offset = array::from_fn(|a| (child >> a) & 1);
            // Clamp one corner and interpolate the remaining seven.
            let rows = array::from_fn(|i| {
                if i == 0 {
                    Row::default()
                } else {
                    Row::local(offset, halves.map(|half| if half { 0.5 } else { 1.0 }), i)
                }
            });
            let mut transfer = Transfer::new(rows.into(), CORNERS);
            transfer.motion.copy_from_slice(&motion);
            let mut u = [0.0; DOFS];
            transfer.prolong(&transfer.motion, &mut u);
            for (i, xyz) in u.as_chunks::<3>().0.iter().enumerate() {
                let p: [f64; 3] = array::from_fn(|a| {
                    let end = offset[a] + ((i >> a) & 1);
                    end as f64 / if halves[a] { 2.0 } else { 1.0 }
                });
                let weights = Brick::weights(Vec3::from(p));
                for (j, &value) in xyz.iter().enumerate() {
                    let expected: f64 = (0..CORNERS).map(|k| weights[k] * motion[3 * k + j]).sum();
                    assert_eq!(value, if i == 0 { 0.0 } else { expected });
                }
            }
            transfer.restrict(&fine.product(&u));
            for (total, contribution) in load.iter_mut().zip(transfer.load) {
                *total += contribution;
            }
            coarse.accumulate(&fine, 1.0, &rows);
        }
        assert_eq!(coarse.product(&motion), load);
    }
}

#[test]
fn uneven_pairs_and_a_lone_interval_transfer_rigid_rotation() {
    // Unequal first pair. The unpaired interval must still have its
    // own width in the next parent, in every direction.
    let mut planes = Planes([vec![0.0, 1.0, 5.0, 12.0], vec![-2.0, -1.0, 2.0], vec![4.0, 9.0]]);
    let rotation = Vec3::new(0.75, -0.5, 1.25);
    for _ in 0..2 {
        let (parent, splits) = planes.coarsen();
        for x in 0..planes.0[0].len() - 1 {
            for y in 0..planes.0[1].len() - 1 {
                let child = [x, y, 0];
                let offsets = child.map(|i| i % 2);
                let weights = array::from_fn(|a| splits[a][child[a] / 2]);
                let motion = |planes: &Planes, index: [usize; 3], corner: usize| {
                    let p: [f64; 3] = array::from_fn(|a| planes.0[a][index[a] + ((corner >> a) & 1)]);
                    Vec3::from(p).cross(rotation)
                };
                let coarse = child.map(|i| i / 2);
                let u = array::from_fn::<_, DOFS, _>(|i| motion(&parent, coarse, i / 3)[i % 3]);
                let rows = (0..CORNERS).map(|i| Row::local(offsets, weights, i)).collect();
                let mut v = [0.0; DOFS];
                Transfer::new(rows, CORNERS).prolong(&u, &mut v);
                for (i, p) in v.as_chunks::<3>().0.iter().enumerate() {
                    assert!((Vec3::from(*p) - motion(&planes, child, i)).length() < 1e-13);
                }
            }
        }
        planes = parent;
    }
}

#[test]
fn shared_parent_stiffness_matches_distinct_assembly_with_a_fixture_and_a_cut() {
    let (world, study) = crate::tests::bar();
    let mut grid = Grid::new(world.body(study.source), crate::Resolution::Automatic(0), &[]).unwrap();
    grid.n = [10, 6, 6];
    let law = study.material.law().unwrap();
    let corners = grid.nodes(0).map(|id| grid.position(id));
    let full = Brick::new(corners, law).unwrap();
    let corner = Vec3::new(1.0, 1.0, 1.0);
    let cut = Brick::integrated(corners, law, &[pm_numerics::Box3::new(-corner, corner * 0.75)]).unwrap();
    let fixed: Vec<_> = (0..grid.node_count())
        .map(|i| grid.node_coordinates(i)[0] == 0)
        .collect();
    let load: Vec<_> = (0..3 * grid.node_count())
        .map(|i| if fixed[i / 3] { 0.0 } else { (i % 7) as f64 - 3.0 })
        .collect();
    let solve = |share: bool| {
        let mut cells = Vec::new();
        let mut bricks = Vec::new();
        for index in 0..grid.count() {
            if index == 15 {
                continue;
            }
            let template = if share { usize::from(index == 38) } else { cells.len() };
            if template == bricks.len() {
                bricks.push(if index == 38 { &cut.stiffness } else { &full.stiffness });
            }
            cells.push(Cell {
                index,
                nodes: grid.nodes(index),
                template,
                scale: if index == 56 { 0.5 } else { 1.0 },
            });
        }
        let mut cycle = Cycle::new(&grid, &cells, &bricks, &fixed, None, Sections::natural(&grid));
        let mut out = vec![0.0; load.len()];
        cycle.apply(&load, &mut out);
        out
    };
    for (a, b) in solve(true).iter().zip(solve(false)) {
        assert!((a - b).abs() < 1e-12);
    }
}
