//! Tests of the cap tables: every constraint of the cap holds at rounding for every kind of fan, the cap is the
//! projection of the frames, and what the plan says of its symmetry, its affine invariance and the regular fans.

use std::sync::Arc;

use pm_numerics::{ANGULAR_RESOLUTION, Matrix, Vec3, binomial};

use crate::Cap;
use crate::cap::{CapTable, Projection};
use crate::fan::FanShape;
use crate::fan_test_support::{
    affine, cap_fans, cells_of_spoke, evaluate, grid_point, mapped, mirrored, net_of, normal, random_points,
    regular_crease_fan, regular_fan, turned,
};
use crate::frame::{
    CAP_DEGREE, CAP_ORDER, CapNet, CellPoints, FRAME_ORDER, FanPoints, Frames, PATCH_POINTS, SpokePoints,
};
use crate::kinds::VertexKind;
use crate::objective::curvature_form;
use crate::objective_survey::{Criterion, OBJECTIVES, minimize_in_turn, table};
use crate::sharpness::VALENCE_MAX;
use crate::stencil::Stencil;

/// How far a constraint of a cap may be violated, relative to the size of the fan (the largest distance of one of its
/// points from the origin, a few units for the random fans). The constraints themselves hold to about 10⁻¹⁴; the weights
/// of the table, which are the minimizer, carry the condition number of the reduced normal equations, a few thousand,
/// times the rounding, and this tolerance holds that with a margin of a factor of six.
const CONSTRAINT_ROUNDING: f64 = 1e-11;

/// The parameters at which the identity of a G1 join is checked along a spoke: the ends and a spread of the inside.
const JOIN_SAMPLES: usize = 9;

/// The number of parameters along a spoke at which the normals of the two patches beside it are compared.
const NORMAL_SAMPLES: usize = 33;

/// The number of random fans per fan the geometric tests of the join draw.
const RANDOM_FANS: u64 = 5;

/// The first seed of the random fans of the geometric tests of the join.
const FIRST_SEED: u64 = 100;

/// The size of a fan: the largest distance from the origin of any of its points.
fn size_of(points: &FanPoints<Vec3>) -> f64 {
    let fan = points.fan();
    let spokes = (0..fan.spokes()).flat_map(|m| [points.spoke(m).first, points.spoke(m).second]);
    let cells = (0..fan.cells()).flat_map(|i| {
        let cell = points.cell(i);
        [cell.p11, cell.p21, cell.p12, cell.p22]
    });
    spokes
        .chain(cells)
        .chain([*points.vertex(), *points.limit()])
        .map(Vec3::length)
        .fold(0.0, f64::max)
}

/// The frames of random points of the fan and their cap.
fn cap_of_random(fan: FanShape, seed: u64) -> (FanPoints<Vec3>, Frames<Vec3>, Vec<CapNet<Vec3>>) {
    let points = random_points(fan, seed);
    let frames = Frames::new(&points);
    let cap = CapTable::of(fan).apply(&frames);
    (points, frames, cap)
}

#[test]
fn a_cap_is_built_once_per_fan() {
    for fan in cap_fans() {
        let table = CapTable::of(fan);
        assert!(Arc::ptr_eq(&table, &CapTable::of(fan)), "{fan:?}");
        assert_eq!(table.fan(), fan);
    }
}

#[test]
fn the_table_reads_the_independent_entries_of_the_frames() {
    // Per cell the three points of its u axis beyond V and the nine points off the spokes; the last spoke of an open
    // fan runs along the v axis of the last cell, three more points; V once, except in a crease sector, where the
    // midpoint of two of the others stands for it.
    for fan in cap_fans() {
        let k = fan.cells();
        let expected = match fan.kind() {
            VertexKind::Smooth | VertexKind::Dart => 12 * k + 1,
            VertexKind::Crease => 12 * k + 3,
            VertexKind::Corner | VertexKind::AutomaticCorner => 12 * k + 4,
        };
        let table = CapTable::of(fan);
        assert_eq!(table.inputs().len(), expected, "{fan:?}");
        assert_eq!(table.weights().columns(), expected);
        assert_eq!(table.weights().rows(), k * CAP_ORDER * CAP_ORDER);
        assert!(
            table.inputs().windows(2).all(|w| w[0] < w[1]),
            "{fan:?}: sorted and distinct"
        );
    }
}

#[test]
fn the_equations_of_the_join_are_independent_but_for_those_at_the_centre() {
    // The identity at V alone, d_{i+1} + d_{i−1} = 2 c d_i for the first control points of the spokes, has the
    // null space of the regular fan of the angle: two vectors around a closed fan (k − 2 independent equations of k),
    // one in a crease sector, where the spokes at both ends are fixed; none at the corner of three faces, where c = 0
    // and the two inner spokes are determined by the two fixed ones.
    for fan in cap_fans() {
        let table = CapTable::of(fan);
        let k = fan.cells();
        let (equations, deficiency) = match fan.kind() {
            // The regular vertex of four cells (c = 0) has one dependent equation more.
            VertexKind::Smooth if k == 4 => (4 * k, 3),
            VertexKind::Smooth => (4 * k, 2),
            VertexKind::Dart => (4 * (k - 1) + 1, 2),
            VertexKind::Crease => (4 * (k - 1), 1),
            VertexKind::Corner | VertexKind::AutomaticCorner => (4 * (k - 1), 0),
        };
        assert_eq!(table.equations(), equations, "{fan:?}");
        assert_eq!(table.rank(), equations - deficiency, "{fan:?}");
    }
}

#[test]
fn the_weights_of_every_control_point_sum_to_one() {
    for fan in cap_fans() {
        let table = CapTable::of(fan);
        for row in 0..table.weights().rows() {
            let sum: f64 = table.weights().row(row).iter().sum();
            assert!((sum - 1.0).abs() < CONSTRAINT_ROUNDING, "{fan:?} row {row}: {sum}");
        }
    }
}

#[test]
fn the_sharp_spoke_of_a_dart_is_a_curve_of_the_cap_and_not_the_boundary_of_the_frames() {
    for k in [3, 4, 5, 6] {
        let fan = FanShape::new(VertexKind::Dart, k);
        let (points, frames, cap) = cap_of_random(fan, 36);
        // The spoke runs along the u axis of the first cell. Its first control points are determined by the join at
        // V, so they differ from those of the frame; its last two are those of the frame.
        let raised = frames.raised(0);
        let differences: Vec<f64> = (0..CAP_ORDER).map(|j| (cap[0][j][0] - raised[j][0]).length()).collect();
        assert!(differences[1] > 1e-4 * size_of(&points), "{fan:?}: {differences:?}");
        assert!(
            differences[CAP_ORDER - 1] < CONSTRAINT_ROUNDING * size_of(&points),
            "{fan:?}"
        );
    }
}

#[test]
fn the_centre_of_a_crease_cap_is_the_midpoint_of_the_first_points_of_its_sharp_spokes() {
    // For a crease sector the limit point of V is the midpoint of the first control points of the two sharp spokes
    // (a + 4 V + b) / 6; the table reads that midpoint, whatever limit point the frames hold at V.
    for k in [2, 3, 5] {
        let fan = FanShape::new(VertexKind::Crease, k);
        let points = random_points(fan, 37);
        let other_limit = FanPoints::new(
            fan,
            *points.vertex(),
            *points.limit() + Vec3::new(5.0, -3.0, 2.0),
            (0..fan.spokes()).map(|m| *points.spoke(m)).collect(),
            (0..k).map(|i| *points.cell(i)).collect(),
        );
        let table = CapTable::of(fan);
        let (cap, other) = (
            table.apply(&Frames::new(&points)),
            table.apply(&Frames::new(&other_limit)),
        );
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for (patch, other_patch) in cap.iter().zip(&other) {
            assert!(
                (patch[0][0] - *points.limit()).length() < tolerance,
                "{fan:?}: the centre is the limit point"
            );
            for (a, b) in patch.iter().flatten().zip(other_patch.iter().flatten()) {
                assert!(
                    (*a - *b).length() < tolerance,
                    "{fan:?}: the cap does not depend on the given limit point"
                );
            }
        }
    }
}

#[test]
fn the_cap_maps_with_the_points_under_an_affine_map() {
    for fan in cap_fans() {
        let points = random_points(fan, 21);
        let table = CapTable::of(fan);
        let cap = table.apply(&Frames::new(&points));
        let mapped_cap = table.apply(&Frames::new(&mapped(&points, affine)));
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points) * 4.0;
        for (patch, mapped_patch) in cap.iter().zip(&mapped_cap) {
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    let expected = affine(patch[j][l]);
                    assert!(
                        (mapped_patch[j][l] - expected).length() < tolerance,
                        "{fan:?} ({j}, {l})"
                    );
                }
            }
        }
    }
}

#[test]
fn the_outer_layers_of_every_patch_are_those_of_its_raised_frame() {
    for fan in cap_fans() {
        let (points, frames, cap) = cap_of_random(fan, 22);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for (cell, patch) in cap.iter().enumerate() {
            let raised = frames.raised(cell);
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    if j >= CAP_ORDER - 2 || l >= CAP_ORDER - 2 {
                        assert!(
                            (patch[j][l] - raised[j][l]).length() < tolerance,
                            "{fan:?} cell {cell} ({j}, {l})"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn every_patch_has_the_limit_point_at_v() {
    for fan in cap_fans() {
        let (points, _, cap) = cap_of_random(fan, 23);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for (cell, patch) in cap.iter().enumerate() {
            assert!(
                (patch[0][0] - *points.limit()).length() < tolerance,
                "{fan:?} cell {cell}"
            );
        }
    }
}

#[test]
fn the_two_patches_beside_a_spoke_share_a_curve_of_degree_four() {
    for fan in cap_fans() {
        let (points, _, cap) = cap_of_random(fan, 24);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for spoke in 0..fan.spokes() {
            let (after, before) = cells_of_spoke(fan, spoke);
            // The control points of the spoke as a quintic, from each side.
            let mut curves: Vec<[Vec3; CAP_ORDER]> = Vec::new();
            if let Some(cell) = after {
                curves.push(std::array::from_fn(|j| cap[cell][j][0]));
            }
            if let Some(cell) = before {
                curves.push(std::array::from_fn(|l| cap[cell][0][l]));
            }
            if let [first, second] = curves[..] {
                for (j, (a, b)) in first.iter().zip(&second).enumerate() {
                    assert!((*a - *b).length() < tolerance, "{fan:?} spoke {spoke} point {j}");
                }
            }
            // The fifth difference of a quintic is zero if it is a quartic raised.
            for curve in &curves {
                let fifth = (0..CAP_ORDER).fold(Vec3::ZERO, |sum, i| {
                    let sign = if (CAP_DEGREE - i).is_multiple_of(2) { 1.0 } else { -1.0 };
                    sum + curve[i] * (sign * binomial(CAP_DEGREE, i))
                });
                assert!(
                    fifth.length() < tolerance * 32.0,
                    "{fan:?} spoke {spoke}: {}",
                    fifth.length()
                );
            }
        }
    }
}

#[test]
fn a_sharp_spoke_of_an_open_fan_is_the_boundary_curve_of_its_frame() {
    for fan in cap_fans().into_iter().filter(|fan| !fan.is_closed()) {
        let (points, frames, cap) = cap_of_random(fan, 25);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        let last = fan.cells() - 1;
        // The first spoke along the u axis of the first cell, the last along the v axis of the last cell.
        let (first, last_raised) = (frames.raised(0), frames.raised(last));
        for l in 0..CAP_ORDER {
            let (a, b) = (cap[0][l][0] - first[l][0], cap[last][0][l] - last_raised[0][l]);
            assert!(a.length() < tolerance, "{fan:?} first spoke point {l}");
            assert!(b.length() < tolerance, "{fan:?} last spoke point {l}");
        }
    }
}

/// The residual of the identity of the G1 join across `spoke` at the parameter `u`:
/// ∂ᵥP(u, 0) + ∂ᵤP⁻(0, u) − 2 c (1 − u)² ∂ᵤP(u, 0), from the derivatives of the two patches themselves.
fn join_residual(fan: FanShape, cap: &[CapNet<Vec3>], spoke: usize, u: f64) -> Vec3 {
    let (after, before) = cells_of_spoke(fan, spoke);
    let (after, before) = (
        after.expect("a smooth spoke has a cell on each side"),
        before.expect("both sides"),
    );
    let (p, q) = (net_of(&cap[after]), net_of(&cap[before]));
    let c = fan.cosine().expect("a fan with a cap has an angle");
    evaluate(&p, u, 0.0, 0, 1) + evaluate(&q, 0.0, u, 1, 0)
        - evaluate(&p, u, 0.0, 1, 0) * (2.0 * c * (1.0 - u) * (1.0 - u))
}

#[test]
fn the_identity_of_the_g1_join_holds_across_every_smooth_spoke() {
    for fan in cap_fans() {
        for seed in FIRST_SEED..FIRST_SEED + RANDOM_FANS {
            let (points, _, cap) = cap_of_random(fan, seed);
            // The derivative of a patch of degree 5 is five times the differences of its control points.
            let tolerance = CONSTRAINT_ROUNDING * size_of(&points) * CAP_DEGREE as f64;
            for spoke in (0..fan.spokes()).filter(|&s| !fan.is_fixed(s)) {
                // At the sharp spoke of a dart the identity is required at the centre only.
                let samples = if fan.is_sharp(spoke) { 1 } else { JOIN_SAMPLES };
                for k in 0..samples {
                    let u = k as f64 / (JOIN_SAMPLES - 1) as f64;
                    let residual = join_residual(fan, &cap, spoke, u);
                    assert!(
                        residual.length() < tolerance,
                        "{fan:?} seed {seed} spoke {spoke} at {u}: {}",
                        residual.length()
                    );
                }
            }
        }
    }
}

#[test]
fn the_normals_of_the_patches_beside_a_smooth_spoke_agree() {
    for fan in cap_fans() {
        for seed in FIRST_SEED..FIRST_SEED + RANDOM_FANS {
            let (_, _, cap) = cap_of_random(fan, seed);
            for spoke in (0..fan.spokes()).filter(|&s| !fan.is_sharp(s)) {
                let (after, before) = cells_of_spoke(fan, spoke);
                let (p, q) = (
                    net_of(&cap[after.expect("a cell")]),
                    net_of(&cap[before.expect("a cell")]),
                );
                for k in 0..NORMAL_SAMPLES {
                    let u = k as f64 / (NORMAL_SAMPLES - 1) as f64;
                    let ((n, length), (m, other)) = (normal(&p, u, 0.0), normal(&q, 0.0, u));
                    assert!(
                        length > 0.0 && other > 0.0,
                        "{fan:?} seed {seed} spoke {spoke} at {u}: the patch is not regular"
                    );
                    let angle = n.angle(m);
                    assert!(
                        angle <= ANGULAR_RESOLUTION,
                        "{fan:?} seed {seed} spoke {spoke} at {u}: {angle}"
                    );
                }
            }
        }
    }
}

#[test]
fn the_cap_joins_the_frames_beyond_it_in_position_and_slope_along_both_outer_sides() {
    for fan in cap_fans() {
        let (points, frames, cap) = cap_of_random(fan, 28);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points) * CAP_DEGREE as f64;
        for (cell, patch) in cap.iter().enumerate() {
            let (cap_net, frame_net) = (net_of(patch), net_of(frames.cell(cell)));
            for k in 0..JOIN_SAMPLES {
                let t = k as f64 / (JOIN_SAMPLES - 1) as f64;
                // The side u = 1: the value and the derivative across it, then the side v = 1.
                for (du, dv) in [(0, 0), (1, 0)] {
                    let (a, b) = (evaluate(&cap_net, 1.0, t, du, dv), evaluate(&frame_net, 1.0, t, du, dv));
                    assert!(
                        (a - b).length() < tolerance,
                        "{fan:?} cell {cell} side u = 1 at {t} order {du}"
                    );
                }
                for (du, dv) in [(0, 0), (0, 1)] {
                    let (a, b) = (evaluate(&cap_net, t, 1.0, du, dv), evaluate(&frame_net, t, 1.0, du, dv));
                    assert!(
                        (a - b).length() < tolerance,
                        "{fan:?} cell {cell} side v = 1 at {t} order {dv}"
                    );
                }
            }
        }
    }
}

#[test]
fn the_cap_of_a_planar_fan_is_planar() {
    // The points of a random fan moved onto the plane z = 0.3 x − 0.2 y + 0.5.
    let plane = |p: Vec3| Vec3::new(p.x, p.y, 0.3 * p.x - 0.2 * p.y + 0.5);
    for fan in cap_fans() {
        let points = mapped(&random_points(fan, 29), plane);
        let cap = CapTable::of(fan).apply(&Frames::new(&points));
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for patch in &cap {
            for b in patch.iter().flatten() {
                assert!((b.z - (0.3 * b.x - 0.2 * b.y + 0.5)).abs() < tolerance, "{fan:?}");
            }
        }
    }
}

#[test]
fn turning_a_smooth_fan_by_a_cell_turns_its_cap() {
    for k in [3, 5, 7, 8, 12] {
        let fan = FanShape::new(VertexKind::Smooth, k);
        let points = random_points(fan, 30);
        let table = CapTable::of(fan);
        let cap = table.apply(&Frames::new(&points));
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for by in [1, 2] {
            let turned_cap = table.apply(&Frames::new(&turned(&points, by)));
            for (cell, patch) in turned_cap.iter().enumerate() {
                let original = &cap[(cell + by) % k];
                for j in 0..CAP_ORDER {
                    for l in 0..CAP_ORDER {
                        assert!(
                            (patch[j][l] - original[j][l]).length() < tolerance,
                            "k {k} by {by} cell {cell}"
                        );
                    }
                }
            }
        }
    }
}

/// The points of the fan with every point its own cage vertex, as stencils, and the positions of those vertices: V,
/// the limit point, then the two points of every spoke and the four of every cell.
fn stencils_of(points: &FanPoints<Vec3>) -> (FanPoints<Stencil>, Vec<Vec3>) {
    let fan = points.fan();
    let mut positions = vec![*points.vertex(), *points.limit()];
    let (vertex, limit) = (Stencil::unit(0), Stencil::unit(1));
    let mut spokes = Vec::new();
    let mut cells = Vec::new();
    let add = |positions: &mut Vec<Vec3>, p: Vec3| {
        positions.push(p);
        Stencil::unit(positions.len() - 1)
    };
    for m in 0..fan.spokes() {
        spokes.push(SpokePoints {
            first: add(&mut positions, points.spoke(m).first),
            second: add(&mut positions, points.spoke(m).second),
        });
    }
    for i in 0..fan.cells() {
        cells.push(CellPoints {
            p11: add(&mut positions, points.cell(i).p11),
            p21: add(&mut positions, points.cell(i).p21),
            p12: add(&mut positions, points.cell(i).p12),
            p22: add(&mut positions, points.cell(i).p22),
        });
    }
    (FanPoints::new(fan, vertex, limit, spokes, cells), positions)
}

#[test]
fn the_frames_and_the_cap_of_stencils_are_those_of_the_positions() {
    // A stencil says which cage vertices a point is a weighted sum of; the frames and the cap are weighted sums of the
    // points of the fan, so the stencils of their points, applied to the positions, are their points.
    for fan in cap_fans().into_iter().filter(|fan| fan.cells() <= 8) {
        let points = random_points(fan, 38);
        let (stencil_points, positions) = stencils_of(&points);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        let frames = Frames::new(&points);
        let stencil_frames = Frames::new(&stencil_points);
        for cell in 0..fan.cells() {
            for j in 0..FRAME_ORDER {
                for l in 0..FRAME_ORDER {
                    let stencil = &stencil_frames.cell(cell)[j][l];
                    assert!(
                        (stencil.apply(&positions) - frames.cell(cell)[j][l]).length() < tolerance,
                        "{fan:?}"
                    );
                    assert!(
                        (stencil.weight_sum() - 1.0).abs() < CONSTRAINT_ROUNDING,
                        "{fan:?} frame point ({j}, {l})"
                    );
                }
            }
        }
        let table = CapTable::of(fan);
        let (cap, stencil_cap) = (table.apply(&frames), table.apply(&stencil_frames));
        for (patch, stencil_patch) in cap.iter().zip(&stencil_cap) {
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    let stencil = &stencil_patch[j][l];
                    assert!(
                        (stencil.apply(&positions) - patch[j][l]).length() < tolerance,
                        "{fan:?} ({j}, {l})"
                    );
                    assert!(
                        (stencil.weight_sum() - 1.0).abs() < CONSTRAINT_ROUNDING,
                        "{fan:?} cap point ({j}, {l})"
                    );
                }
            }
        }
    }
}

#[test]
fn the_cap_of_a_mirrored_fan_is_the_mirrored_cap() {
    for fan in cap_fans() {
        let points = random_points(fan, 31);
        let table = CapTable::of(fan);
        let cap = table.apply(&Frames::new(&points));
        let mirror_cap = table.apply(&Frames::new(&mirrored(&points)));
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        let k = fan.cells();
        for (cell, patch) in mirror_cap.iter().enumerate() {
            // The mirror image of cell k − 1 − cell with its axes exchanged.
            let original = &cap[k - 1 - cell];
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    assert!(
                        (patch[j][l] - original[l][j]).length() < tolerance,
                        "{fan:?} cell {cell} ({j}, {l})"
                    );
                }
            }
        }
    }
}

#[test]
fn the_cap_of_a_regular_fan_is_its_frames() {
    // Four cells at a smooth vertex and two at a crease: the frames meet every constraint, so the projection leaves
    // them where they are.
    let regular_points = [regular_fan(&|x, y| grid_point(x, y)), regular_crease_fan()];
    for points in regular_points {
        let fan = points.fan();
        assert!(fan.is_regular());
        let frames = Frames::new(&points);
        let cap = CapTable::of(fan).apply(&frames);
        let tolerance = CONSTRAINT_ROUNDING * size_of(&points);
        for (cell, patch) in cap.iter().enumerate() {
            let raised = frames.raised(cell);
            for j in 0..CAP_ORDER {
                for l in 0..CAP_ORDER {
                    assert!(
                        (patch[j][l] - raised[j][l]).length() < tolerance,
                        "{fan:?} cell {cell} ({j}, {l})"
                    );
                }
            }
        }
    }
}

/// The objective of a cap for the form `form` of one patch: Σ over cells and coordinates of (b − t)ᵀ Q (b − t) for the
/// control points b of the patch and t of the net `reference`, the control point (j, l) at the index j · 6 + l.
fn objective(cap: &[CapNet<Vec3>], reference: &[CapNet<Vec3>], form: &Matrix) -> f64 {
    let mut sum = 0.0;
    for (patch, target) in cap.iter().zip(reference) {
        for pick in [|p: Vec3| p.x, |p: Vec3| p.y, |p: Vec3| p.z] {
            let differences: Vec<f64> = (0..PATCH_POINTS)
                .map(|i| pick(patch[i / CAP_ORDER][i % CAP_ORDER] - target[i / CAP_ORDER][i % CAP_ORDER]))
                .collect();
            for (p, a) in differences.iter().enumerate() {
                for (q, b) in differences.iter().enumerate() {
                    sum += a * form[(p, q)] * b;
                }
            }
        }
    }
    sum
}

#[test]
fn the_cap_is_the_nearest_patches_to_the_frames_in_curvature_among_all_that_meet_the_constraints() {
    // A cap built for another objective meets the same constraints. If the cap is the projection of the raised frames
    // in the seminorm of the second derivatives, the Pythagorean identity holds in that seminorm:
    // |other − frames|² = |cap − frames|² + |other − cap|².
    let form = curvature_form();
    let identity = Matrix::identity(CAP_ORDER);
    for fan in cap_fans().into_iter().filter(|fan| fan.cells() <= 8) {
        let (points, frames, cap) = cap_of_random(fan, 32);
        let projection = Projection::new(fan);
        let raised: Vec<CapNet<Vec3>> = (0..fan.cells()).map(|cell| frames.raised(cell)).collect();
        let mut others: Vec<CapTable> = OBJECTIVES.iter().map(|&o| table(&projection, o).0).collect();
        let unit_weights = minimize_in_turn(
            &[Criterion::weighted_distance(&identity)],
            projection.free(),
            projection.given(),
            projection.raised(),
        );
        others.push(projection.table_of(&unit_weights.coefficients));
        let to_frames = objective(&cap, &raised, &form);
        assert!(
            to_frames > 0.0 || fan.is_regular(),
            "{fan:?}: a random fan is not its own cap"
        );
        for (index, other) in others.iter().enumerate() {
            let other = other.apply(&frames);
            let (other_to_frames, between) = (objective(&other, &raised, &form), objective(&other, &cap, &form));
            let tolerance = 1e-9 * (other_to_frames + size_of(&points));
            assert!(
                (other_to_frames - (to_frames + between)).abs() < tolerance,
                "{fan:?} objective {index}: {other_to_frames} against {to_frames} + {between}"
            );
            assert!(to_frames <= other_to_frames + tolerance, "{fan:?} objective {index}");
        }
    }
}

#[test]
fn a_fan_without_an_angle_is_covered_by_its_frames() {
    let fan = FanShape::new(VertexKind::Corner, 4);
    let frames = Frames::new(&random_points(fan, 33));
    match Cap::of(&frames) {
        Cap::Frames(nets) => assert_eq!(nets, frames.nets()),
        Cap::Quintic(_) => panic!("a corner sector of four faces has no cap"),
    }
    let with_cap = Frames::new(&random_points(FanShape::new(VertexKind::Corner, 3), 34));
    let cap = Cap::of(&with_cap);
    assert_eq!(cap.degree(), CAP_DEGREE);
    assert_eq!(Cap::of(&frames).degree(), FRAME_ORDER - 1);
}

#[test]
#[should_panic(expected = "no cap")]
fn a_table_of_a_fan_without_an_angle_is_a_bug() {
    CapTable::of(FanShape::new(VertexKind::Corner, 5));
}

#[test]
#[should_panic(expected = "not those of the table")]
fn frames_of_another_fan_do_not_fit_a_table() {
    let frames = Frames::new(&random_points(FanShape::new(VertexKind::Smooth, 5), 35));
    CapTable::of(FanShape::new(VertexKind::Smooth, 6)).apply(&frames);
}

#[test]
fn the_tables_are_built_in_milliseconds_and_the_largest_is_a_few_megabytes() {
    // The time and the size are printed (run with `--no-capture`); only the size is asserted.
    for k in [3, 5, 8, 12, VALENCE_MAX] {
        let fan = FanShape::new(VertexKind::Smooth, k);
        let started = std::time::Instant::now();
        let table = CapTable::of(fan);
        let elapsed = started.elapsed();
        let (rows, columns) = (table.weights().rows(), table.weights().columns());
        println!(
            "TABLE the smooth fan of {k} cells: {rows} x {columns} weights ({} KiB), built in {elapsed:?}",
            rows * columns * std::mem::size_of::<f64>() / 1024
        );
        assert_eq!((rows, columns), (k * CAP_ORDER * CAP_ORDER, 12 * k + 1));
    }
}
