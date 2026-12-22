//! The survey of the objectives of the projection of a cap: which objective gives caps that keep the sign of the
//! curvature of the surface their fan is sampled from, and what else it does to the cap.
//!
//! For every fan, objective, surface and curvature per cell the survey measures
//!
//! 1. whether every patch of the cap is regular;
//! 2. the range of K / K₀ and of H / H₀ of the cap over a grid of 9 × 9 parameters per cell, K₀ and H₀ those of the
//!    surface at the place of the point in the layout (for the saddle, whose mean curvature vanishes at V, the
//!    difference (H − H₀) over the curvature s), and whether K / K₀ is above zero at every point;
//! 3. the same two ranges for the frames of the fan alone;
//! 4. the largest jump of the normal curvature across the outer sides of the cap, between the cap and its frame, in the
//!    direction across the side, over s;
//! 5. the largest jump of the normal curvature across the smooth spokes, between the two patches beside the spoke, in
//!    the direction across it, over s;
//! 6. the largest distance of the cap from its frames and from the surface, in cells (the distance of the end of a
//!    spoke from V is one cell).
//!
//! The survey prints its tables (run the ignored tests with `--no-capture`); the tests that are not ignored pin the
//! valences whose cap keeps the sign, so that a change of the objective or of the construction that moves them is seen.

use crate::cap::Projection;
use crate::fan::FanShape;
use crate::fan_test_support::{
    CELL_CURVATURE, COARSE_CELL_CURVATURE, FINE_CELL_CURVATURE, Forms, Net, SHAPES, Shape, evaluate,
    kernel_accepts_as_regular, layout_place, net_of, normal, sampled_fan,
};
use crate::frame::Frames;
use crate::kinds::VertexKind;
use crate::objective_survey::{OBJECTIVES, Objective, table};
use crate::test_support::symmetric_eigenvalues;

/// The number of parameters per direction of a cell at which the curvatures and the distances of a patch are measured,
/// ends included.
pub(crate) const GRID: usize = 9;

/// The number of parameters along a side of a patch at which the normal curvatures on the two sides of it are compared,
/// ends included.
const SIDE_SAMPLES: usize = 17;

/// The curvatures per cell of the survey: a flatter cage, the cage of the shape tests, and a more curved one.
pub(crate) const SAMPLINGS: [f64; 3] = [FINE_CELL_CURVATURE, CELL_CURVATURE, COARSE_CELL_CURVATURE];

/// The numbers of cells of the smooth fans surveyed: from the triangle to the dodecagon.
const SMOOTH_CELLS: std::ops::RangeInclusive<usize> = 3..=12;

/// The numbers of cells of the darts surveyed.
const DART_CELLS: std::ops::RangeInclusive<usize> = 3..=6;

/// The numbers of cells of the crease sectors surveyed.
const CREASE_CELLS: std::ops::RangeInclusive<usize> = 3..=5;

/// The numbers of cells of the large smooth fans surveyed beside the others.
const LARGE_CELLS: [usize; 3] = [16, 24, 32];

/// The objectives measured at the large valences: the squared distance of the cap, the norm of the second derivatives
/// of the difference from the frames, and the layered objective.
const LARGE_OBJECTIVES: [Objective; 3] = [Objective::Difference(0), Objective::Difference(2), Objective::Layered];

/// The valences of the smooth fans whose cap has a point of the wrong sign of the Gaussian curvature, per objective in
/// the order of [`OBJECTIVES`] and per surface in the order of [`SHAPES`], at [`CELL_CURVATURE`], as measured. The
/// fans of the valences not listed keep the sign at every point of the grid.
const SIGN_LOST: [[&[usize]; 3]; 7] = [
    [
        &[3, 7, 8, 9, 10, 11, 12],
        &[3, 6, 7, 8, 9, 10, 11, 12],
        &[9, 10, 11, 12],
    ],
    [&[9, 10, 11, 12], &[6, 7, 8, 9, 10, 11, 12], &[9, 10, 11, 12]],
    [&[12], &[9, 10, 11, 12], &[12]],
    [&[9, 10, 11, 12], &[8, 9, 10, 11, 12], &[7, 8, 9, 10, 11, 12]],
    [&[11, 12], &[7, 8, 9, 10, 11, 12], &[12]],
    [&[10, 11, 12], &[7, 8, 9, 10, 11, 12], &[11, 12]],
    [&[10, 11, 12], &[7, 8, 9, 10, 11, 12], &[12]],
];

/// The valences of the smooth fans whose frames have a point of the wrong sign, per surface, at [`CELL_CURVATURE`], as
/// measured.
const FRAMES_SIGN_LOST: [&[usize]; 3] = [&[11, 12], &[8, 9, 10, 11, 12], &[3, 11, 12]];

/// The fans of the survey: the smooth fans, the darts and the crease sectors.
fn surveyed_fans() -> Vec<FanShape> {
    let smooth = SMOOTH_CELLS.map(|k| FanShape::new(VertexKind::Smooth, k));
    let darts = DART_CELLS.map(|k| FanShape::new(VertexKind::Dart, k));
    let creases = CREASE_CELLS.map(|k| FanShape::new(VertexKind::Crease, k));
    smooth.chain(darts).chain(creases).collect()
}

/// The parameters 0, 1/(n − 1), …, 1.
pub(crate) fn parameters(n: usize) -> Vec<f64> {
    (0..n).map(|i| i as f64 / (n - 1) as f64).collect()
}

/// What a set of patches does with the curvature over the grid: regularity, the ranges of the Gaussian and mean
/// curvature over those of the surface, and the number of points at which the Gaussian curvature does not have the
/// sign of the surface.
#[derive(Clone, Debug)]
pub(crate) struct Curvatures {
    /// Whether the normal does not vanish at any point of the grid and is within a right angle of the normal at V.
    pub(crate) regular: bool,
    /// The smallest and the largest K / K₀.
    pub(crate) gaussian: (f64, f64),
    /// The smallest and the largest H / H₀, for the saddle (H − H₀) / s.
    pub(crate) mean: (f64, f64),
    /// The number of grid points at which K / K₀ is not above zero.
    pub(crate) wrong: usize,
    /// The same without the grid points on a sharp spoke.
    pub(crate) wrong_off_sharp: usize,
}

/// The curvatures of the patches `nets` of the fan `fan` sampled from `shape` with the curvature `s`.
pub(crate) fn curvatures(shape: Shape, s: f64, fan: FanShape, nets: &[Net]) -> Curvatures {
    let at_v = normal(&nets[0], 0.0, 0.0).0;
    let mut measure = Curvatures {
        regular: true,
        gaussian: (f64::INFINITY, f64::NEG_INFINITY),
        mean: (f64::INFINITY, f64::NEG_INFINITY),
        wrong: 0,
        wrong_off_sharp: 0,
    };
    for (cell, net) in nets.iter().enumerate() {
        for &u in &parameters(GRID) {
            for &v in &parameters(GRID) {
                // The spoke along u at v = 0 and the one along v at u = 0.
                let on_sharp_spoke =
                    (v == 0.0 && fan.is_sharp(fan.u_spoke(cell))) || (u == 0.0 && fan.is_sharp(fan.v_spoke(cell)));
                let (n, length) = normal(net, u, v);
                if !(length > 0.0 && n.dot(at_v) > 0.0) {
                    measure.regular = false;
                    measure.wrong += 1;
                    measure.wrong_off_sharp += usize::from(!on_sharp_spoke);
                    continue;
                }
                let forms = Forms::of(net, u, v);
                let (gaussian, mean) = shape.curvatures(s, layout_place(fan, cell, u, v));
                let k = forms.gaussian() / gaussian;
                let h = match shape {
                    Shape::Saddle => (forms.mean() - mean) / s,
                    Shape::Sphere | Shape::Paraboloid => forms.mean() / mean,
                };
                measure.gaussian = (measure.gaussian.0.min(k), measure.gaussian.1.max(k));
                measure.mean = (measure.mean.0.min(h), measure.mean.1.max(h));
                if k.is_nan() || k <= 0.0 {
                    measure.wrong += 1;
                    measure.wrong_off_sharp += usize::from(!on_sharp_spoke);
                }
            }
        }
    }
    measure
}

/// The largest jump of the normal curvature across the outer sides of the cap, between the cap and its frame, over `s`:
/// along the side u = 1 in the direction of ∂ᵤ, along the side v = 1 in the direction of ∂ᵥ.
pub(crate) fn outer_jump(s: f64, caps: &[Net], frames: &[Net]) -> f64 {
    let mut worst: f64 = 0.0;
    for (cap, frame) in caps.iter().zip(frames) {
        for &t in &parameters(SIDE_SAMPLES) {
            for along_u in [true, false] {
                let (u, v) = if along_u { (1.0, t) } else { (t, 1.0) };
                let across = |net: &Net| {
                    let forms = Forms::of(net, u, v);
                    let direction = if along_u { forms.su } else { forms.sv };
                    forms.normal_curvature(direction * (1.0 / direction.length()))
                };
                worst = worst.max((across(cap) - across(frame)).abs() / s);
            }
        }
    }
    worst
}

/// The largest jump of the normal curvature across the smooth spokes of the cap over `s`: between the patch that has the
/// spoke on its u axis and the one that has it on its v axis, in the direction across the spoke (the normal times the
/// tangent of the spoke).
pub(crate) fn spoke_jump(s: f64, fan: FanShape, caps: &[Net]) -> f64 {
    let mut worst: f64 = 0.0;
    for spoke in (0..fan.spokes()).filter(|&m| !fan.is_sharp(m)) {
        let (beyond, before) = (
            &caps[spoke % fan.cells()],
            &caps[(spoke + fan.cells() - 1) % fan.cells()],
        );
        for &t in &parameters(SIDE_SAMPLES) {
            let (along, against) = (Forms::of(beyond, t, 0.0), Forms::of(before, 0.0, t));
            let tangent = along.su * (1.0 / along.su.length());
            let across = along.n.cross(tangent);
            worst = worst.max((along.normal_curvature(across) - against.normal_curvature(across)).abs() / s);
        }
    }
    worst
}

/// The largest distances of a set of patches from another set of patches and from the surface, over the grid.
pub(crate) fn distances(shape: Shape, s: f64, nets: &[Net], others: &[Net]) -> (f64, f64) {
    let (mut between, mut from_surface): (f64, f64) = (0.0, 0.0);
    for (net, other) in nets.iter().zip(others) {
        for &u in &parameters(GRID) {
            for &v in &parameters(GRID) {
                let (p, q) = (evaluate(net, u, v, 0, 0), evaluate(other, u, v, 0, 0));
                between = between.max((p - q).length());
                from_surface = from_surface.max(shape.distance(s, p));
            }
        }
    }
    (between, from_surface)
}

/// One line of the survey: a fan, an objective, a surface and a curvature per cell.
#[derive(Clone, Debug)]
struct Row {
    fan: FanShape,
    objective: Objective,
    shape: Shape,
    s: f64,
    cap: Curvatures,
    frames: Curvatures,
    /// Whether the kernel proves every patch of the cap regular by the Bernstein coefficients of its normal.
    proven: bool,
    outer: f64,
    spoke: f64,
    gap: f64,
    deviation: f64,
    frame_deviation: f64,
    /// The smallest and the largest eigenvalue of the reduced Hessian of the objective.
    hessian: (f64, f64),
    /// The dimension of the freedom the first criterion leaves to the second.
    freedom: Option<usize>,
}

/// Measures the fans `fans` for the objectives `objectives` at the curvatures per cell `samplings`.
fn survey(fans: &[FanShape], objectives: &[Objective], samplings: &[f64]) -> Vec<Row> {
    let mut rows = Vec::new();
    for &fan in fans {
        let projection = Projection::new(fan);
        for &objective in objectives {
            let (cap_table, minimum) = table(&projection, objective);
            let eigenvalues = symmetric_eigenvalues(&minimum.hessian);
            let hessian = (eigenvalues[0], eigenvalues[eigenvalues.len() - 1]);
            for shape in SHAPES {
                for &s in samplings {
                    let frames = Frames::new(&sampled_fan(shape, s, fan));
                    let cap = cap_table.apply(&frames);
                    let (cap_nets, frame_nets): (Vec<Net>, Vec<Net>) = (
                        cap.iter().map(net_of).collect(),
                        (0..fan.cells()).map(|cell| net_of(frames.cell(cell))).collect(),
                    );
                    let (gap, deviation) = distances(shape, s, &cap_nets, &frame_nets);
                    let (_, frame_deviation) = distances(shape, s, &frame_nets, &frame_nets);
                    rows.push(Row {
                        fan,
                        objective,
                        shape,
                        s,
                        cap: curvatures(shape, s, fan, &cap_nets),
                        frames: curvatures(shape, s, fan, &frame_nets),
                        proven: cap.iter().all(kernel_accepts_as_regular),
                        outer: outer_jump(s, &cap_nets, &frame_nets),
                        spoke: spoke_jump(s, fan, &cap_nets),
                        gap,
                        deviation,
                        frame_deviation,
                        hessian,
                        freedom: minimum.freedom_after_first,
                    });
                }
            }
        }
    }
    rows
}

/// The label of an objective in the tables: J for the norms of the derivatives of the difference from the frames, E for
/// the energies of the patch, L for the layered objective.
fn label(objective: Objective) -> String {
    match objective {
        Objective::Difference(order) => format!("J{order}"),
        Objective::Energy(order) => format!("E{order}"),
        Objective::Layered => "L".to_string(),
    }
}

/// Prints one line per row, then, per kind of fan, objective, surface and curvature per cell, the worst values over the
/// fans of the kind.
fn print_survey(rows: &[Row]) {
    for row in rows {
        println!(
            "SURVEY {:?} k={:2} {:>2} {:?} s={}: regular {}/{} K/K0 [{:.3}, {:.3}] {} ({} wrong, {} off the sharp spokes) H [{:.3}, {:.3}] \
             frames K [{:.3}, {:.3}] H [{:.3}, {:.3}] outer {:.3} spoke {:.3} gap {:.4} dev {:.4} frames dev {:.4} \
             hessian [{:.2e}, {:.2e}] freedom {:?}",
            row.fan.kind(),
            row.fan.cells(),
            label(row.objective),
            row.shape,
            row.s,
            if row.cap.regular { "yes" } else { "NO" },
            if row.proven { "proven" } else { "unproven" },
            row.cap.gaussian.0,
            row.cap.gaussian.1,
            if row.cap.wrong == 0 { "ok" } else { "BAD" },
            row.cap.wrong,
            row.cap.wrong_off_sharp,
            row.cap.mean.0,
            row.cap.mean.1,
            row.frames.gaussian.0,
            row.frames.gaussian.1,
            row.frames.mean.0,
            row.frames.mean.1,
            row.outer,
            row.spoke,
            row.gap,
            row.deviation,
            row.frame_deviation,
            row.hessian.0,
            row.hessian.1,
            row.freedom,
        );
    }
    for kind in [VertexKind::Smooth, VertexKind::Dart, VertexKind::Crease] {
        for objective in OBJECTIVES {
            for shape in SHAPES {
                for s in SAMPLINGS {
                    let group: Vec<&Row> = rows
                        .iter()
                        .filter(|r| r.fan.kind() == kind && r.objective == objective && r.shape == shape && r.s == s)
                        .collect();
                    if group.is_empty() {
                        continue;
                    }
                    let wrong: Vec<usize> = group
                        .iter()
                        .filter(|r| r.cap.wrong > 0)
                        .map(|r| r.fan.cells())
                        .collect();
                    let irregular: Vec<usize> = group
                        .iter()
                        .filter(|r| !r.cap.regular || !r.proven)
                        .map(|r| r.fan.cells())
                        .collect();
                    let fold = |f: &dyn Fn(&Row) -> f64, start: f64, join: fn(f64, f64) -> f64| {
                        group.iter().map(|r| f(r)).fold(start, join)
                    };
                    println!(
                        "WORST {kind:?} {:>2} {shape:?} s={s}: K/K0 [{:.3}, {:.3}] H [{:.3}, {:.3}] outer {:.3} spoke {:.3} \
                         gap {:.4} dev {:.4}; wrong sign at k = {wrong:?}; not regular or not proven at k = {irregular:?}",
                        label(objective),
                        fold(&|r| r.cap.gaussian.0, f64::INFINITY, f64::min),
                        fold(&|r| r.cap.gaussian.1, f64::NEG_INFINITY, f64::max),
                        fold(&|r| r.cap.mean.0, f64::INFINITY, f64::min),
                        fold(&|r| r.cap.mean.1, f64::NEG_INFINITY, f64::max),
                        fold(&|r| r.outer, 0.0, f64::max),
                        fold(&|r| r.spoke, 0.0, f64::max),
                        fold(&|r| r.gap, 0.0, f64::max),
                        fold(&|r| r.deviation, 0.0, f64::max),
                    );
                }
            }
        }
        for shape in SHAPES {
            for s in SAMPLINGS {
                let group: Vec<&Row> = rows
                    .iter()
                    .filter(|r| r.fan.kind() == kind && r.objective == OBJECTIVES[0] && r.shape == shape && r.s == s)
                    .collect();
                if group.is_empty() {
                    continue;
                }
                let wrong: Vec<usize> = group
                    .iter()
                    .filter(|r| r.frames.wrong > 0)
                    .map(|r| r.fan.cells())
                    .collect();
                println!(
                    "FRAMES {kind:?} {shape:?} s={s}: K/K0 [{:.3}, {:.3}] H [{:.3}, {:.3}]; wrong sign at k = {wrong:?}",
                    group.iter().map(|r| r.frames.gaussian.0).fold(f64::INFINITY, f64::min),
                    group
                        .iter()
                        .map(|r| r.frames.gaussian.1)
                        .fold(f64::NEG_INFINITY, f64::max),
                    group.iter().map(|r| r.frames.mean.0).fold(f64::INFINITY, f64::min),
                    group.iter().map(|r| r.frames.mean.1).fold(f64::NEG_INFINITY, f64::max),
                );
            }
        }
    }
}

#[test]
#[ignore = "prints the survey of the objectives at the curvature per cell of the shape tests"]
fn print_the_survey_of_the_objectives_at_the_base_curvature() {
    print_survey(&survey(&surveyed_fans(), &OBJECTIVES, &[CELL_CURVATURE]));
}

#[test]
#[ignore = "prints the survey of the objectives at the flatter and at the more curved cage"]
fn print_the_survey_of_the_objectives_at_the_flatter_and_the_more_curved_cage() {
    print_survey(&survey(
        &surveyed_fans(),
        &OBJECTIVES,
        &[FINE_CELL_CURVATURE, COARSE_CELL_CURVATURE],
    ));
}

#[test]
#[ignore = "prints the survey of three objectives at the valences 16, 24 and 32"]
fn print_the_survey_of_the_objectives_at_large_valences() {
    let fans: Vec<FanShape> = LARGE_CELLS
        .iter()
        .map(|&k| FanShape::new(VertexKind::Smooth, k))
        .collect();
    print_survey(&survey(&fans, &LARGE_OBJECTIVES, &SAMPLINGS));
}

#[test]
fn the_cap_of_every_objective_keeps_the_sign_of_the_curvature_for_the_valences_where_it_was_measured_to() {
    let fans: Vec<FanShape> = SMOOTH_CELLS.map(|k| FanShape::new(VertexKind::Smooth, k)).collect();
    let rows = survey(&fans, &OBJECTIVES, &[CELL_CURVATURE]);
    for row in &rows {
        let objective = OBJECTIVES
            .iter()
            .position(|&o| o == row.objective)
            .expect("a surveyed objective");
        let shape = SHAPES.iter().position(|&s| s == row.shape).expect("a surveyed shape");
        let lost = SIGN_LOST[objective][shape].contains(&row.fan.cells());
        assert_eq!(
            row.cap.wrong > 0,
            lost,
            "{} {:?} k={}: {} points of the wrong sign, K/K0 in {:?}",
            label(row.objective),
            row.shape,
            row.fan.cells(),
            row.cap.wrong,
            row.cap.gaussian
        );
        assert!(
            row.cap.regular,
            "{} {:?} k={}",
            label(row.objective),
            row.shape,
            row.fan.cells()
        );
    }
    for row in rows.iter().filter(|r| r.objective == OBJECTIVES[0]) {
        let shape = SHAPES.iter().position(|&s| s == row.shape).expect("a surveyed shape");
        assert_eq!(
            row.frames.wrong > 0,
            FRAMES_SIGN_LOST[shape].contains(&row.fan.cells()),
            "frames {:?} k={}: {:?}",
            row.shape,
            row.fan.cells(),
            row.frames.gaussian
        );
    }
}
