//! The shape of the caps: fans whose points are sampled from a sphere, an elliptic paraboloid and a saddle, in the
//! regular layout of the plane around V, and what the cap of such a fan does: whether its patches are regular, whether
//! it has the sign of the curvature of the surface, and how far it lies from the surface and from the frames.
//!
//! The numbers are measured and printed (run with `--no-capture`); the tests pin them with a margin, so that a change
//! of the construction that moves them is seen and decided on.

use pm_numerics::Vec3;

use crate::cap::CapTable;
use crate::fan::FanShape;
use crate::fan_test_support::{
    CELL_CURVATURE, Net, SHAPES, Shape, cells_of_spoke, evaluate, kernel_accepts_as_regular, net_of, random_points,
    sampled_fan,
};
use crate::frame::Frames;
use crate::kinds::VertexKind;
use crate::survey_tests::{Curvatures, GRID, SAMPLINGS, curvatures, distances, parameters};

/// The numbers of cells of the smooth fans measured: from the triangle to the dodecagon.
const MEASURED_CELLS: std::ops::RangeInclusive<usize> = 3..=12;

/// How many fans of `MEASURED_CELLS` there are.
const MEASURED_FANS: usize = 10;

/// The numbers of cells of the smooth fans whose cap has the sign of the curvature of the surface on the whole grid, for
/// every shape and every curvature per cell measured.
const SIGN_KEPT_CELLS: std::ops::RangeInclusive<usize> = 3..=8;

/// The numbers of cells of the darts measured, and of the crease sectors.
const MEASURED_DARTS: std::ops::RangeInclusive<usize> = 3..=6;
const MEASURED_CREASES: std::ops::RangeInclusive<usize> = 3..=5;

/// The share by which a measured distance may exceed the value recorded below before a test fails: it holds the
/// rounding of the table and of the platform, and nothing of a change of the construction.
const MEASURED_MARGIN: f64 = 1.02;

/// The distance below which a measured distance counts as zero: a few units of the rounding of the table.
const MEASURED_ZERO: f64 = 1e-10;

/// How far a derivative of a frame that is zero in exact arithmetic may be from zero, in the unit of the layout: the
/// second derivative of a cubic whose control points are a few units apart, a few units of the rounding of `f64`.
const DERIVATIVE_ROUNDING: f64 = 1e-12;

/// The share of the largest second derivative of a frame across a smooth spoke above which it is not zero: the frames of
/// a random fan are curved by their deviation from the plane of the layout.
const SMOOTH_SPOKE_CROSS_DERIVATIVE: f64 = 1e-2;

/// The largest distance of the cap of the smooth fan sampled from each shape at [`CELL_CURVATURE`] from its frames, as a
/// share of the size of a cell, for 3 to 12 cells, as measured. A fan of four cells is regular: its cap is its frames.
const MEASURED_GAP: [[f64; MEASURED_FANS]; 3] = [
    [
        0.01494, 0.0, 0.00520, 0.00776, 0.00972, 0.01150, 0.01329, 0.01487, 0.01627, 0.01751,
    ],
    [
        0.01514, 0.0, 0.00581, 0.00921, 0.01184, 0.01424, 0.01630, 0.01804, 0.01951, 0.02077,
    ],
    [
        0.01495, 0.0, 0.00745, 0.01335, 0.01827, 0.02200, 0.02479, 0.02691, 0.02854, 0.02981,
    ],
];

/// The largest distance of the cap of the same fans from the surface they are sampled from, as measured. It is
/// dominated by the offset of the limit surface of a cage from the surface its points are sampled from, which the
/// frames have as well: the cap adds the distance of [`MEASURED_GAP`] at most.
const MEASURED_DEVIATION: [[f64; MEASURED_FANS]; 3] = [
    [
        0.08165, 0.08276, 0.08202, 0.08164, 0.08174, 0.08182, 0.08190, 0.08199, 0.08206, 0.08212,
    ],
    [
        0.06771, 0.06250, 0.06894, 0.06771, 0.07549, 0.07292, 0.07846, 0.07614, 0.08003, 0.07813,
    ],
    [
        0.04167, 0.0, 0.02575, 0.04167, 0.05196, 0.04167, 0.06384, 0.06742, 0.07010, 0.06250,
    ],
];

/// The numbers of cells above eight of the smooth fans whose cap has a point of the wrong sign of the Gaussian curvature of
/// the surface, per curvature per cell in the order of [`SAMPLINGS`] and per shape in the order of [`SHAPES`], as measured.
/// The frames of these fans have such points too, so the cap does not lose the sign where its frames keep it; the other
/// fans of 9 to 12 cells keep it on the whole grid.
const SIGN_LOST_ABOVE_EIGHT: [[&[usize]; 3]; 3] = [
    [&[12], &[9, 10, 11, 12], &[12]],
    [&[12], &[9, 10, 11, 12], &[12]],
    [&[11, 12], &[9, 10, 11, 12], &[12]],
];

/// The darts and the crease sectors whose cap has the sign of the Gaussian curvature of the surface at every grid point
/// that is not on a sharp spoke, per shape in the order of [`SHAPES`], at every curvature per cell measured. The surfaces
/// are smooth, so the sharp spokes are not part of them; beside a sharp spoke the frames take the curvature of the
/// sphere and of the paraboloid, whose Gaussian curvature is positive, with the wrong sign within up to three quarters
/// of a cell, and the caps of some fans in cells away from the spoke as well. The saddle has no such points.
const SHARP_SIGN_KEPT: [&[(VertexKind, usize)]; 3] = [
    &[],
    &[(VertexKind::Dart, 4)],
    &[
        (VertexKind::Dart, 3),
        (VertexKind::Dart, 4),
        (VertexKind::Dart, 5),
        (VertexKind::Dart, 6),
        (VertexKind::Crease, 3),
        (VertexKind::Crease, 4),
        (VertexKind::Crease, 5),
    ],
];

/// What the patches of a cap and of its frames do over the grid of the unit square.
#[derive(Debug)]
struct Measure {
    /// The curvatures of the cap.
    cap: Curvatures,
    /// The curvatures of the frames.
    frames: Curvatures,
    /// Whether the kernel proves every patch of the cap regular.
    proven: bool,
    /// The largest distance of the cap from the surface.
    deviation: f64,
    /// The largest distance of the frames from the surface.
    frame_deviation: f64,
    /// The largest distance of the cap from the frames.
    gap: f64,
}

/// Measures the cap of the fan `fan` sampled from `shape` with the curvature `s`.
fn measure(shape: Shape, s: f64, fan: FanShape) -> Measure {
    let points = sampled_fan(shape, s, fan);
    let frames = Frames::new(&points);
    let cap = CapTable::of(fan).apply(&frames);
    let cap_nets: Vec<Net> = cap.iter().map(net_of).collect();
    let frame_nets: Vec<Net> = (0..fan.cells()).map(|cell| net_of(frames.cell(cell))).collect();
    let (gap, deviation) = distances(shape, s, &cap_nets, &frame_nets);
    let (_, frame_deviation) = distances(shape, s, &frame_nets, &frame_nets);
    Measure {
        cap: curvatures(shape, s, fan, &cap_nets),
        frames: curvatures(shape, s, fan, &frame_nets),
        proven: cap.iter().all(kernel_accepts_as_regular),
        deviation,
        frame_deviation,
        gap,
    }
}

/// Prints the measure of a fan on one line.
fn report(shape: Shape, s: f64, fan: FanShape, m: &Measure) {
    println!(
        "SHAPE {:?} {shape:?} s={s} k={:2}: regular {}/{}, K/K0 of the cap in [{:.3}, {:.3}] ({} points of the wrong sign), \
         of the frames in [{:.3}, {:.3}] ({}), distance from the surface {:.5} (frames {:.5}), from the frames {:.5}",
        fan.kind(),
        fan.cells(),
        m.cap.regular,
        m.proven,
        m.cap.gaussian.0,
        m.cap.gaussian.1,
        m.cap.wrong,
        m.frames.gaussian.0,
        m.frames.gaussian.1,
        m.frames.wrong,
        m.deviation,
        m.frame_deviation,
        m.gap
    );
}

/// The smooth fan of `cells` cells.
fn smooth(cells: usize) -> FanShape {
    FanShape::new(VertexKind::Smooth, cells)
}

/// The darts and crease sectors measured.
fn sharp_fans() -> Vec<FanShape> {
    let darts = MEASURED_DARTS.map(|k| FanShape::new(VertexKind::Dart, k));
    let creases = MEASURED_CREASES.map(|k| FanShape::new(VertexKind::Crease, k));
    darts.chain(creases).collect()
}

#[test]
fn every_patch_of_the_cap_of_a_sampled_fan_is_regular_and_turns_by_less_than_a_right_angle() {
    let fans: Vec<FanShape> = MEASURED_CELLS.map(smooth).chain(sharp_fans()).collect();
    for shape in SHAPES {
        for s in SAMPLINGS {
            for &fan in &fans {
                let m = measure(shape, s, fan);
                report(shape, s, fan, &m);
                // The normal does not vanish on the grid, and no patch turns away from the normal at V by a right
                // angle, so no normal flips.
                assert!(m.cap.regular, "{shape:?} {s} {fan:?}: {m:?}");
            }
        }
    }
}

#[test]
fn the_kernel_accepts_every_cap_patch_of_a_sampled_fan_as_a_regular_surface() {
    // A cap patch is a NurbsSurface of degree 5 × 5 with a single knot interval, whose regularity the surface proves
    // by the Bernstein coefficients of its normal, not by samples.
    let fans: Vec<FanShape> = MEASURED_CELLS.map(smooth).chain(sharp_fans()).collect();
    for shape in SHAPES {
        for &fan in &fans {
            let points = sampled_fan(shape, CELL_CURVATURE, fan);
            let cap = CapTable::of(fan).apply(&Frames::new(&points));
            for (cell, patch) in cap.iter().enumerate() {
                assert!(kernel_accepts_as_regular(patch), "{shape:?} {fan:?}, cell {cell}");
            }
        }
    }
}

#[test]
fn the_cap_lies_where_it_was_measured_to_lie() {
    for (index, shape) in SHAPES.into_iter().enumerate() {
        for (position, cells) in MEASURED_CELLS.enumerate() {
            let m = measure(shape, CELL_CURVATURE, smooth(cells));
            let gap = MEASURED_GAP[index][position];
            let deviation = MEASURED_DEVIATION[index][position];
            assert!(
                m.gap <= gap * MEASURED_MARGIN + MEASURED_ZERO,
                "{shape:?} {cells}: the cap lies {} from its frames, measured {gap}",
                m.gap
            );
            assert!(
                m.deviation <= deviation * MEASURED_MARGIN + MEASURED_ZERO,
                "{shape:?} {cells}: the cap lies {} from the surface, measured {deviation}",
                m.deviation
            );
        }
    }
}

#[test]
fn the_cap_has_the_sign_of_the_curvature_of_the_surface_for_the_smooth_fans_of_up_to_eight_cells() {
    for shape in SHAPES {
        for s in SAMPLINGS {
            for cells in SIGN_KEPT_CELLS {
                let m = measure(shape, s, smooth(cells));
                assert_eq!(
                    m.cap.wrong, 0,
                    "{shape:?} s={s} {cells} cells: {} points of the wrong sign, K/K0 in {:?}",
                    m.cap.wrong, m.cap.gaussian
                );
            }
        }
    }
}

#[test]
fn above_eight_cells_the_cap_has_points_of_the_wrong_sign_only_where_the_frames_have_them_too() {
    for (sampling, s) in SAMPLINGS.into_iter().enumerate() {
        for (index, shape) in SHAPES.into_iter().enumerate() {
            for cells in 9..=*MEASURED_CELLS.end() {
                let m = measure(shape, s, smooth(cells));
                let lost = SIGN_LOST_ABOVE_EIGHT[sampling][index].contains(&cells);
                assert_eq!(
                    m.cap.wrong > 0,
                    lost,
                    "{shape:?} s={s} {cells} cells: {} points of the wrong sign, K/K0 in {:?}",
                    m.cap.wrong,
                    m.cap.gaussian
                );
                assert!(
                    m.cap.wrong == 0 || m.frames.wrong > 0,
                    "{shape:?} s={s} {cells} cells: the cap loses the sign where the frames keep it"
                );
            }
        }
    }
}

#[test]
fn the_cap_of_a_fan_of_four_cells_sampled_from_a_surface_is_its_frames() {
    for shape in SHAPES {
        let m = measure(shape, CELL_CURVATURE, smooth(4));
        assert!(m.gap < MEASURED_ZERO, "{shape:?}: {}", m.gap);
    }
}

#[test]
fn the_second_derivative_of_a_frame_across_a_sharp_spoke_is_its_value_at_v_times_the_cube_of_the_distance_to_the_far_end()
 {
    // The frame beyond a sharp spoke is the phantom row 2 P₀ − P₁, so the second difference across the spoke of the
    // control net is zero in every row but the one at V, where the point beyond the corner is the limit point instead
    // of a reflection. In Bézier form the second derivative across the spoke is the sum of the second differences
    // across it at the four points b_{i,·} of the spoke, with the weights B³_i(t): of these only i = 0 remains, so the
    // vector is (1 − t)³ times its value at V: zero at the far end of the spoke only, not along it.
    for fan in sharp_fans() {
        for points in [
            random_points(fan, 11),
            sampled_fan(Shape::Sphere, CELL_CURVATURE, fan),
            sampled_fan(Shape::Saddle, CELL_CURVATURE, fan),
        ] {
            let frames = Frames::new(&points);
            for spoke in (0..fan.spokes()).filter(|&m| fan.is_sharp(m)) {
                let (after, before) = cells_of_spoke(fan, spoke);
                // Across the spoke is along v where the spoke is the u axis of its cell and along u where it is the v axis.
                let across = |t: f64| -> Vec<Vec3> {
                    let mut vectors = Vec::new();
                    if let Some(cell) = after {
                        vectors.push(evaluate(&net_of(frames.cell(cell)), t, 0.0, 0, 2));
                    }
                    if let Some(cell) = before {
                        vectors.push(evaluate(&net_of(frames.cell(cell)), 0.0, t, 2, 0));
                    }
                    vectors
                };
                let at_v = across(0.0);
                for &t in &parameters(GRID) {
                    let weight = (1.0 - t) * (1.0 - t) * (1.0 - t);
                    for (vector, start) in across(t).into_iter().zip(&at_v) {
                        let error = (vector - *start * weight).length();
                        assert!(
                            error < DERIVATIVE_ROUNDING,
                            "{fan:?} sharp spoke {spoke} t={t}: {error}"
                        );
                    }
                }
                assert!(
                    across(1.0).iter().all(|v| v.length() < DERIVATIVE_ROUNDING),
                    "{fan:?} spoke {spoke}"
                );
            }
        }
    }
    // Where the spoke is smooth the second derivative across it is not of this form, and with the frames of a curved
    // random fan it is not small anywhere along it.
    for fan in sharp_fans() {
        let frames = Frames::new(&random_points(fan, 11));
        for spoke in (0..fan.spokes()).filter(|&m| !fan.is_sharp(m)) {
            let (after, _) = cells_of_spoke(fan, spoke);
            let cell = after.expect("a smooth spoke of these fans has a cell after it");
            let net = net_of(frames.cell(cell));
            let at_v = evaluate(&net, 0.0, 0.0, 0, 2);
            let (far, near) = (evaluate(&net, 1.0, 0.0, 0, 2), evaluate(&net, 0.5, 0.0, 0, 2));
            assert!(
                far.length() > SMOOTH_SPOKE_CROSS_DERIVATIVE,
                "{fan:?} smooth spoke {spoke}: {far:?}"
            );
            assert!(
                (near - at_v * 0.125).length() > SMOOTH_SPOKE_CROSS_DERIVATIVE,
                "{fan:?} smooth spoke {spoke}"
            );
        }
    }
}

#[test]
fn the_cap_of_a_dart_or_a_crease_sector_has_the_sign_of_the_curvature_off_the_sharp_spokes_where_it_was_measured_to() {
    for (index, shape) in SHAPES.into_iter().enumerate() {
        for s in SAMPLINGS {
            for fan in sharp_fans() {
                let m = measure(shape, s, fan);
                let kept = SHARP_SIGN_KEPT[index].contains(&(fan.kind(), fan.cells()));
                assert_eq!(
                    m.cap.wrong_off_sharp == 0,
                    kept,
                    "{shape:?} s={s} {fan:?}: {} points of the wrong sign off the sharp spokes, K/K0 in {:?}",
                    m.cap.wrong_off_sharp,
                    m.cap.gaussian
                );
            }
        }
    }
}
