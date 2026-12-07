//! Tests of the frames of a fan: the properties the plan names for them, and the frame of a regular fan against the
//! uniform bicubic B-spline it must be.

use pm_numerics::Vec3;

use crate::fan::FanShape;
use crate::fan_test_support::{
    affine, bezier_of_net, cap_fans, crease_grid, evaluate, grid_point, mapped, net_of, random_points,
    regular_crease_fan, regular_fan, turned_grid,
};
use crate::frame::{CAP_ORDER, CellPoints, FRAME_ORDER, FanPoints, Frames, SpokePoints};
use crate::kinds::VertexKind;

/// How far a Bézier point or a derivative of a patch may lie from its exact value by rounding, in the unit of the
/// layout of the random fans, in which the points are a few units from the origin: a few sums of a handful of
/// weights, with the factor of the degree for a derivative.
const ROUNDING: f64 = 1e-13;

/// The corner sectors tested besides those of the cap tables: the regular one, the one of two faces and larger ones.
const CORNER_SECTORS: [usize; 6] = [1, 2, 4, 5, 6, 9];

/// The corner rings tested: the valences of a cube, a grid, a pentagonal and a hexagonal pole, and a larger one.
const CORNER_RINGS: [usize; 5] = [3, 4, 5, 6, 9];

/// The fans of the frame tests: those of the cap tables, the other corner sectors and the corner rings.
fn fans() -> Vec<FanShape> {
    let mut fans = cap_fans();
    fans.extend(CORNER_SECTORS.map(|k| FanShape::new(VertexKind::Corner, k)));
    fans.extend(CORNER_RINGS.map(|k| FanShape::corner_ring(k).expect("a corner ring")));
    fans
}

#[test]
fn the_frames_of_the_two_cells_beside_a_spoke_share_its_points() {
    for fan in fans() {
        let frames = Frames::new(&random_points(fan, 11));
        for spoke in 0..fan.spokes() {
            // The cell that has the spoke on its u axis, and the one before it, which has it on its v axis; the first
            // and the last spoke of an open fan have one cell only.
            if spoke >= fan.cells() || (!fan.is_closed() && spoke == 0) {
                continue;
            }
            let (after, before) = (spoke, fan.previous_cell(spoke));
            for j in 0..FRAME_ORDER {
                let (along_u, along_v) = (frames.cell(after)[j][0], frames.cell(before)[0][j]);
                assert!(
                    (along_u - along_v).length() < ROUNDING,
                    "{fan:?} spoke {spoke} point {j}"
                );
            }
        }
    }
}

#[test]
fn the_cross_differences_along_a_smooth_spoke_are_opposite_beyond_its_first_point() {
    for fan in fans() {
        let frames = Frames::new(&random_points(fan, 12));
        for spoke in 0..fan.spokes() {
            if fan.is_sharp(spoke) {
                continue;
            }
            let (after, before) = (spoke, fan.previous_cell(spoke));
            for j in 1..FRAME_ORDER {
                // The step across the spoke into the cell after it and out of the cell before it.
                let across_after = frames.cell(after)[j][1] - frames.cell(after)[j][0];
                let across_before = frames.cell(before)[1][j] - frames.cell(before)[0][j];
                assert!(
                    (across_after + across_before).length() < ROUNDING,
                    "{fan:?} spoke {spoke} index {j}"
                );
            }
        }
    }
}

#[test]
fn the_point_at_v_alone_depends_on_the_limit_point() {
    for fan in fans() {
        let points = random_points(fan, 13);
        let moved = FanPoints::new(
            fan,
            *points.vertex(),
            *points.limit() + Vec3::new(1.0, -2.0, 3.0),
            (0..fan.spokes()).map(|m| *points.spoke(m)).collect(),
            (0..fan.cells()).map(|i| *points.cell(i)).collect(),
        );
        let (frames, other) = (Frames::new(&points), Frames::new(&moved));
        for cell in 0..fan.cells() {
            for j in 0..FRAME_ORDER {
                for l in 0..FRAME_ORDER {
                    let same = (frames.cell(cell)[j][l] - other.cell(cell)[j][l]).length() < ROUNDING;
                    assert_eq!(same, (j, l) != (0, 0), "{fan:?} cell {cell} point ({j}, {l})");
                }
            }
        }
        assert_eq!(*other.limit(), *points.limit() + Vec3::new(1.0, -2.0, 3.0));
    }
}

#[test]
fn frames_map_with_the_points_under_an_affine_map() {
    for fan in fans() {
        let points = random_points(fan, 14);
        let (frames, mapped_frames) = (Frames::new(&points), Frames::new(&mapped(&points, affine)));
        for cell in 0..fan.cells() {
            for j in 0..FRAME_ORDER {
                for l in 0..FRAME_ORDER {
                    let expected = affine(frames.cell(cell)[j][l]);
                    assert!(
                        (mapped_frames.cell(cell)[j][l] - expected).length() < ROUNDING,
                        "{fan:?} cell {cell} point ({j}, {l})"
                    );
                }
            }
        }
    }
}

#[test]
fn the_boundary_of_a_cell_beside_a_sharp_spoke_is_the_cubic_through_the_points_of_the_spoke() {
    // Beyond a sharp spoke the net holds the phantom row 2 P₀ − P₁, so the Bézier points along the spoke are those of
    // the uniform B-spline of the points of the spoke alone: (2 V + a) / 3, (V + 2 a) / 3, (V + 4 a + a′) / 6.
    for fan in fans() {
        let points = random_points(fan, 15);
        let frames = Frames::new(&points);
        for spoke in (0..fan.spokes()).filter(|&s| fan.is_sharp(s)) {
            let (vertex, first, second) = (*points.vertex(), points.spoke(spoke).first, points.spoke(spoke).second);
            let expected = [
                (vertex * 2.0 + first) * (1.0 / 3.0),
                (vertex + first * 2.0) * (1.0 / 3.0),
                (vertex + first * 4.0 + second) * (1.0 / 6.0),
            ];
            // Along the u axis of the cell of the same number, and along the v axis of the cell before it.
            let along_u = (spoke < fan.cells()).then_some(spoke);
            let along_v = if spoke == 0 {
                fan.is_closed().then(|| fan.cells() - 1)
            } else {
                Some(spoke - 1)
            };
            assert!(along_u.is_some() || along_v.is_some(), "{fan:?} spoke {spoke}");
            for (j, want) in expected.iter().enumerate() {
                if let Some(cell) = along_u {
                    assert!(
                        (frames.cell(cell)[j + 1][0] - *want).length() < ROUNDING,
                        "{fan:?} spoke {spoke} u"
                    );
                }
                if let Some(cell) = along_v {
                    assert!(
                        (frames.cell(cell)[0][j + 1] - *want).length() < ROUNDING,
                        "{fan:?} spoke {spoke} v"
                    );
                }
            }
        }
    }
}

/// Asserts that two nets of Bézier points agree at every point within [`ROUNDING`].
fn assert_same_net(net: &[[Vec3; 4]; 4], expected: &[[Vec3; 4]; 4], what: &str) {
    for (j, (row, expected_row)) in net.iter().zip(expected).enumerate() {
        for (l, (point, expected_point)) in row.iter().zip(expected_row).enumerate() {
            assert!(
                (*point - *expected_point).length() < ROUNDING,
                "{what} point ({j}, {l})"
            );
        }
    }
}

#[test]
fn the_frames_of_a_regular_vertex_are_the_pieces_of_the_uniform_bicubic_b_spline() {
    let at = |x, y| grid_point(x, y);
    let frames = Frames::new(&regular_fan(&at));
    for cell in 0..4 {
        let chart = turned_grid(cell, &at);
        let net: [[Vec3; 4]; 4] = std::array::from_fn(|r| std::array::from_fn(|s| chart(r as i32 - 1, s as i32 - 1)));
        let expected = bezier_of_net(net);
        assert_same_net(frames.cell(cell), &expected, &format!("cell {cell}"));
    }
}

#[test]
fn the_frames_of_a_regular_crease_are_the_pieces_of_the_b_spline_with_a_phantom_row() {
    let frames = Frames::new(&regular_crease_fan());
    for cell in 0..2 {
        let chart = turned_grid(cell, &crease_grid);
        let net: [[Vec3; 4]; 4] = std::array::from_fn(|r| std::array::from_fn(|s| chart(r as i32 - 1, s as i32 - 1)));
        let expected = bezier_of_net(net);
        assert_same_net(frames.cell(cell), &expected, &format!("cell {cell}"));
    }
}

#[test]
fn the_frame_of_the_one_face_at_a_corner_is_the_b_spline_with_the_phantom_point_and_ends_at_the_corner() {
    // A corner with one face: the net of the grid x, y ≥ 0 with the rows −1 reflected and the point (−1, −1) the
    // phantom 4 P₀₀ − 2 P₁₀ − 2 P₀₁ + P₁₁, whose limit point is V.
    let reflect = |x: i32, y: i32| {
        let row = |x: i32, y: i32| {
            if y >= 0 {
                grid_point(x, y)
            } else {
                grid_point(x, 0) * 2.0 - grid_point(x, -y)
            }
        };
        if x >= 0 {
            row(x, y)
        } else {
            row(0, y) * 2.0 - row(-x, y)
        }
    };
    let fan = FanShape::new(VertexKind::Corner, 1);
    let spokes = vec![
        SpokePoints {
            first: reflect(1, 0),
            second: reflect(2, 0),
        },
        SpokePoints {
            first: reflect(0, 1),
            second: reflect(0, 2),
        },
    ];
    let cells = vec![CellPoints {
        p11: reflect(1, 1),
        p21: reflect(2, 1),
        p12: reflect(1, 2),
        p22: reflect(2, 2),
    }];
    let vertex = reflect(0, 0);
    let frames = Frames::new(&FanPoints::new(fan, vertex, vertex, spokes, cells));
    let net: [[Vec3; 4]; 4] = std::array::from_fn(|r| std::array::from_fn(|s| reflect(r as i32 - 1, s as i32 - 1)));
    let expected = bezier_of_net(net);
    assert_same_net(frames.cell(0), &expected, "the cell");
    // The phantom point is the reflection of the opposite corner of the net, and the B-spline ends at V.
    assert!((frames.cell(0)[0][0] - vertex).length() < ROUNDING);
}

#[test]
fn a_raised_frame_is_the_same_patch_in_degree_five() {
    for fan in [
        FanShape::new(VertexKind::Smooth, 5),
        FanShape::new(VertexKind::Crease, 3),
    ] {
        let frames = Frames::new(&random_points(fan, 16));
        for cell in 0..fan.cells() {
            let raised = frames.raised(cell);
            let (low, high) = (net_of(frames.cell(cell)), net_of(&raised));
            // The value and the first and mixed derivatives at points of the square, corners included.
            for (u, v) in [(0.0, 0.0), (0.3, 0.8), (1.0, 0.25), (0.5, 0.5), (1.0, 1.0)] {
                for (du, dv) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let (a, b) = (evaluate(&low, u, v, du, dv), evaluate(&high, u, v, du, dv));
                    assert!(
                        (a - b).length() < ROUNDING,
                        "{fan:?} cell {cell} at ({u}, {v}) order ({du}, {dv})"
                    );
                }
            }
            // The corners of the net are kept exactly.
            assert_eq!(raised[0][0], frames.cell(cell)[0][0]);
            assert_eq!(raised[CAP_ORDER - 1][0], frames.cell(cell)[FRAME_ORDER - 1][0]);
            assert_eq!(raised[0][CAP_ORDER - 1], frames.cell(cell)[0][FRAME_ORDER - 1]);
            assert_eq!(
                raised[CAP_ORDER - 1][CAP_ORDER - 1],
                frames.cell(cell)[FRAME_ORDER - 1][FRAME_ORDER - 1]
            );
        }
    }
}

#[test]
#[should_panic(expected = "spokes")]
fn a_fan_with_the_wrong_number_of_spokes_is_a_bug() {
    let fan = FanShape::new(VertexKind::Crease, 3);
    let spoke = SpokePoints {
        first: Vec3::X,
        second: Vec3::Y,
    };
    let cell = CellPoints {
        p11: Vec3::X,
        p21: Vec3::X,
        p12: Vec3::X,
        p22: Vec3::X,
    };
    // An open fan of three cells has four spokes, not three.
    FanPoints::new(fan, Vec3::ZERO, Vec3::ZERO, vec![spoke; 3], vec![cell; 3]);
}
