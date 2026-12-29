//! Comparison of the compressed, fused sweep to scalar relaxation on the assembled matrix.

use super::*;
use crate::element::{Brick, DOFS};
use crate::{Elasticity, Material};
use pm_numerics::Vec3;
use std::array;

fn brick(width: f64) -> Stiffness {
    let law = Material {
        density: 2700.0,
        strength: 300.0,
        elasticity: Elasticity::Isotropic {
            young: 70000.0,
            poisson: 0.33,
        },
    }
    .law()
    .unwrap();
    let points = array::from_fn(|i| Vec3::new((i & 1) as f64 * width, ((i >> 1) & 1) as f64, (i >> 2) as f64));
    Brick::new(points, law).unwrap().stiffness
}

/// Assemble all entries directly, with an explicit row and column for every
/// free component. The coarse correction in this test is diagonal scaling.
fn reference(cells: &[Cell], matrices: &[&Stiffness], fixed: &[bool], b: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let n = b.len();
    let mut a = vec![vec![0.0; n]; n];
    for cell in cells {
        let global = |j: usize| 3 * cell.nodes[j / 3] + j % 3;
        let k = &matrices[cell.template].0;
        for i in 0..DOFS {
            for j in 0..DOFS {
                a[global(i)][global(j)] += k[i][j] * cell.scale;
            }
        }
    }
    let mut x = vec![0.0; n];
    let update = |i: usize, x: &[f64]| {
        let residual = b[i] - a[i].iter().zip(x).map(|(k, y)| k * y).sum::<f64>();
        residual / a[i][i]
    };
    let free = |&i: &usize| !fixed[i / 3] && a[i][i] > 0.0;
    for i in (0..n).filter(free) {
        x[i] += OMEGA * update(i, &x);
    }
    let previous = x.clone();
    for i in (0..n).filter(free) {
        x[i] += update(i, &previous);
    }
    for i in (0..n).rev().filter(free) {
        x[i] += OMEGA * update(i, &x);
    }
    let inverse = (0..n).map(|i| if free(&i) { 1.0 / a[i][i] } else { 0.0 }).collect();
    (x, inverse)
}

#[test]
fn repeated_and_distinct_stencils_match_an_explicit_symmetric_sweep() {
    let matrices = [brick(1.0), brick(1.25)];
    for case in 0..4 {
        let polar = case == 2;
        let mixed = case == 1;
        let cells: Vec<_> = (0..4)
            .map(|i| {
                let nodes = array::from_fn(|corner| {
                    let x = i + (corner & 1);
                    let y = if polar && x == 0 { 0 } else { (corner >> 1) & 1 };
                    x + 5 * (y + 2 * (corner >> 2))
                });
                Cell {
                    index: i,
                    nodes,
                    scale: if case == 3 { 1.0 / (i + 1) as f64 } else { 1.0 },
                    template: if mixed { i % 2 } else { 0 },
                }
            })
            .collect();
        let k: Vec<_> = matrices.iter().take(if mixed { 2 } else { 1 }).collect();
        let fixed: Vec<_> = (0..21).map(|i| i % 5 == 4 || i == 8).collect();
        let mut sweep = Sweep::new(
            if polar { Sections::Polar } else { Sections::Regular(20) },
            &cells,
            &k,
            &fixed,
        );
        let shared = sweep.matrix.clone();
        let rows = &shared.slabs[0].rows;
        if case == 0 {
            assert!(sweep.matrix.stencils.len() < rows.len());
        } else {
            assert_eq!(sweep.matrix.stencils.len(), rows.len());
        }
        let mut out = vec![0.0; 3 * fixed.len()];
        for seed in [2, 3] {
            let mut rhs = vec![0.0; out.len()];
            for &Row { index: j, .. } in rows {
                for (offset, value) in rhs[j..j + 3].iter_mut().enumerate() {
                    *value = (((j + offset) * seed) % 7) as f64 - 3.0;
                }
            }
            let (expected, inverse) = reference(&cells, &k, &fixed, &rhs);
            sweep.apply(&rhs, &mut out, |r, z| {
                for ((value, &force), &scale) in z.iter_mut().zip(r).zip(&inverse) {
                    *value = force * scale;
                }
            });
            for (x, y) in out.iter().zip(&expected) {
                assert!((x - y).abs() < 1e-15, "{case} {x} {y}");
            }
            // With zero off-diagonal coupling the disjoint pair is
            // exactly the ordinary sweep with no coarse correction.
            let mut uncoupled = vec![0.0; out.len()];
            sweep.apply(&rhs, &mut uncoupled, |_, _| {});
            sweep.coupled(&rhs, &mut out, |_, work| assert!(work.iter().all(|&x| x == 0.0)));
            assert_eq!(out, uncoupled);
        }
    }
}

#[test]
fn separated_slabs_have_the_full_stiffness_and_the_symmetric_sweep_of_their_ordering() {
    const PLANE: usize = 6;
    const PLANES: usize = 13;
    let element = brick(1.);
    let matrices = [&element];
    for graded in [false, true] {
        let cells: Vec<_> = (0..2 * (PLANES - 1))
            .filter(|&i| i != 6 && i != 11)
            .map(|i| {
                let base = i % 2 + PLANE * (i / 2);
                let nodes = array::from_fn(|j| base + (j & 1) + 3 * ((j >> 1) & 1) + PLANE * (j >> 2));
                Cell {
                    index: i,
                    nodes,
                    scale: if graded { 1. / (i + 1) as f64 } else { 1. },
                    template: 0,
                }
            })
            .collect();
        let n = PLANE * PLANES;
        let fixed: Vec<_> = (0..n).map(|i| i % 13 == 2 || i < PLANE).collect();
        let fixed_ids: Vec<_> = (0..n).filter(|&i| fixed[i]).collect();
        let rhs: Vec<_> = (0..3 * n)
            .map(|i| if fixed[i / 3] { 0. } else { (i % 9) as f64 - 4. })
            .collect();
        let mut force = vec![0.; rhs.len()];
        for c in &cells {
            c.scatter(&element.product(&c.gather(&rhs)), &mut force);
        }
        let mut out = vec![0.; rhs.len()];
        let mut sweep = Sweep::partition(Sections::Regular(PLANE), 3, &cells, &matrices, &fixed);
        sweep.matrix.product(&rhs, &mut out, &fixed_ids);
        for (i, &f) in out.iter().enumerate() {
            if fixed[i / 3] {
                assert_eq!(f, 0.);
            } else {
                assert!((f - force[i]).abs() < 1e-8);
            }
        }
        // The last plane of each slab except the last is a separator.
        let separator = |i: usize| i / PLANE == PLANES / 3 - 1 || i / PLANE == 2 * PLANES / 3 - 1;
        let mut order: Vec<_> = (0..n).collect();
        order.sort_by_key(|&id| separator(id));
        let mut position = vec![0; n];
        for (i, &j) in order.iter().enumerate() {
            position[j] = i;
        }
        let reordered: Vec<_> = cells
            .iter()
            .map(|c| Cell {
                nodes: c.nodes.map(|i| position[i]),
                ..*c
            })
            .collect();
        let clamped: Vec<_> = order.iter().map(|&id| fixed[id]).collect();
        let forces: Vec<_> = order.iter().flat_map(|&id| &rhs[3 * id..3 * id + 3]).copied().collect();
        let (expected, inverse) = reference(&reordered, &matrices, &clamped, &forces);
        sweep.apply(&rhs, &mut out, |r, z| {
            for (i, &j) in position.iter().enumerate() {
                for a in 0..3 {
                    z[3 * i + a] = inverse[3 * j + a] * r[3 * i + a];
                }
            }
        });
        for (i, &j) in position.iter().enumerate() {
            for a in 0..3 {
                assert!((out[3 * i + a] - expected[3 * j + a]).abs() < 1e-14);
            }
        }
    }
}
