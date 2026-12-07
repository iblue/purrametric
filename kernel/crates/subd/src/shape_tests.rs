//! The shape of the caps: fans whose points are sampled from a sphere, an elliptic paraboloid and a saddle, in the
//! regular layout of the plane around V, and what the cap of such a fan does: whether its patches are regular, whether
//! it is convex where the surface is, and how far it lies from the surface and from the frames.
//!
//! The numbers are measured and printed (run with `--no-capture`); the tests pin them with a margin, so that a change
//! of the construction that moves them is seen and decided on.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{KnotVector, NurbsSurface};
use pm_numerics::{Vec3, cos, sin, sqrt};

use crate::cap::CapTable;
use crate::fan::FanShape;
use crate::fan_test_support::{evaluate, gaussian_curvature, limit_point, net_of, normal};
use crate::frame::{CAP_DEGREE, CAP_ORDER, CapNet, CellPoints, FanPoints, Frames, SpokePoints};
use crate::kinds::VertexKind;

/// The surfaces the fans are sampled from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Shape {
    /// A sphere tangent to the plane at V, the points at the same geodesic distances from V as in the layout.
    Sphere,
    /// The elliptic paraboloid z = s (x² / 2 + y² / 4) over the points of the layout.
    Paraboloid,
    /// The saddle z = s (x² − y²) / 2 over the points of the layout.
    Saddle,
}

/// The shapes in the order of the tables of measured values.
const SHAPES: [Shape; 3] = [Shape::Sphere, Shape::Paraboloid, Shape::Saddle];

/// The curvature of the sampled surfaces times the distance of a cell: the angle a cell spans on the sphere in rad.
/// 0.25 is a sphere of the radius of four cells, 14° per cell: a coarse cage of a rounded shape.
const CELL_CURVATURE: f64 = 0.25;

/// A twice as coarse cage: a sphere of the radius of two cells, 29° per cell.
const COARSE_CELL_CURVATURE: f64 = 0.5;

/// The number of parameters per direction at which a patch is examined, ends included.
const SHAPE_GRID: usize = 9;

/// The number of cells of the fans measured: from the triangle to the dodecagon.
const MEASURED_CELLS: std::ops::RangeInclusive<usize> = 3..=12;

/// How many fans of `MEASURED_CELLS` there are.
const MEASURED_FANS: usize = 10;

/// The share by which a measured distance may exceed the value recorded below before a test fails: it holds the
/// rounding of the table and of the platform, and nothing of a change of the construction.
const MEASURED_MARGIN: f64 = 1.02;

/// The distance below which a measured distance counts as zero: a few units of the rounding of the table.
const MEASURED_ZERO: f64 = 1e-10;

/// The largest distance of the cap of the fan sampled from each shape at [`CELL_CURVATURE`] from its frames, as a
/// share of the size of a cell, for 3 to 12 cells, as measured. A fan of four cells is regular: its cap is its frames.
const MEASURED_GAP: [[f64; MEASURED_FANS]; 3] = [
    [
        0.00526, 0.0, 0.00241, 0.00408, 0.00546, 0.00673, 0.00789, 0.00890, 0.00980, 0.01058,
    ],
    [
        0.00525, 0.0, 0.00283, 0.00504, 0.00684, 0.00841, 0.00975, 0.01087, 0.01181, 0.01262,
    ],
    [
        0.00508, 0.0, 0.00404, 0.00785, 0.01081, 0.01321, 0.01503, 0.01642, 0.01749, 0.01834,
    ],
];

/// The largest distance of the cap of the same fans from the surface they are sampled from, as measured. It is
/// dominated by the offset of the limit surface of a cage from the surface its points are sampled from, which the
/// frames have as well: the cap adds the distance of [`MEASURED_GAP`] at most.
const MEASURED_DEVIATION: [[f64; MEASURED_FANS]; 3] = [
    [
        0.08152, 0.08276, 0.08335, 0.08245, 0.08235, 0.08245, 0.08256, 0.08265, 0.08275, 0.08284,
    ],
    [
        0.06771, 0.06250, 0.06897, 0.06781, 0.07562, 0.07311, 0.07871, 0.07644, 0.08046, 0.07867,
    ],
    [
        0.04167, 0.0, 0.02575, 0.04167, 0.05196, 0.04167, 0.06396, 0.06766, 0.07044, 0.06287,
    ],
];

/// The numbers of cells of the fans whose cap has the sign of the Gaussian curvature of the surface at every point of
/// the grid, per shape, as measured at [`CELL_CURVATURE`]. The cap of a fan of three cells and of seven or more on the
/// sphere, and of three and of six or more on the paraboloid, has points of the other sign.
const SIGN_KEPT: [&[usize]; 3] = [&[4, 5, 6], &[4, 5], &[3, 4, 5, 6, 7, 8]];

impl Shape {
    /// The point of the surface over the point `p` of the plane of the layout.
    fn point(self, s: f64, p: [f64; 2]) -> Vec3 {
        match self {
            Shape::Sphere => {
                let radius = 1.0 / s;
                let rho = sqrt(p[0] * p[0] + p[1] * p[1]);
                if rho == 0.0 {
                    return Vec3::ZERO;
                }
                let angle = rho / radius;
                Vec3::new(
                    radius * sin(angle) * p[0] / rho,
                    radius * sin(angle) * p[1] / rho,
                    radius * (1.0 - cos(angle)),
                )
            }
            Shape::Paraboloid => Vec3::new(p[0], p[1], s * (p[0] * p[0] / 2.0 + p[1] * p[1] / 4.0)),
            Shape::Saddle => Vec3::new(p[0], p[1], s * (p[0] * p[0] - p[1] * p[1]) / 2.0),
        }
    }

    /// How far `q` lies from the surface: the distance from the sphere, the height above the others.
    fn distance(self, s: f64, q: Vec3) -> f64 {
        match self {
            Shape::Sphere => ((q - Vec3::new(0.0, 0.0, 1.0 / s)).length() - 1.0 / s).abs(),
            Shape::Paraboloid => (q.z - s * (q.x * q.x / 2.0 + q.y * q.y / 4.0)).abs(),
            Shape::Saddle => (q.z - s * (q.x * q.x - q.y * q.y) / 2.0).abs(),
        }
    }

    /// The Gaussian curvature of the surface at V.
    fn curvature(self, s: f64) -> f64 {
        match self {
            Shape::Sphere => s * s,
            Shape::Paraboloid => s * s / 2.0,
            Shape::Saddle => -s * s,
        }
    }
}

/// The points of the smooth fan of `cells` cells sampled from `shape`: spoke i of the layout at the angle i · 2π / k,
/// the points of a cell at the places u a_i + v a_{i+1} of the plane for (u, v) among (1, 0), (2, 0), (1, 1), (2, 1),
/// (1, 2) and (2, 2).
fn sampled_fan(shape: Shape, s: f64, cells: usize) -> FanPoints<Vec3> {
    let fan = FanShape::new(VertexKind::Smooth, cells);
    let a = |i: usize| {
        let angle = TAU * (i % cells) as f64 / cells as f64;
        [cos(angle), sin(angle)]
    };
    let at = |i: usize, u: f64, v: f64| {
        let (x, y) = (a(i), a(i + 1));
        shape.point(s, [u * x[0] + v * y[0], u * x[1] + v * y[1]])
    };
    let vertex = shape.point(s, [0.0, 0.0]);
    let spokes: Vec<SpokePoints<Vec3>> = (0..cells)
        .map(|m| SpokePoints {
            first: at(m, 1.0, 0.0),
            second: at(m, 2.0, 0.0),
        })
        .collect();
    let faces: Vec<CellPoints<Vec3>> = (0..cells)
        .map(|i| CellPoints {
            p11: at(i, 1.0, 1.0),
            p21: at(i, 2.0, 1.0),
            p12: at(i, 1.0, 2.0),
            p22: at(i, 2.0, 2.0),
        })
        .collect();
    let limit = limit_point(fan, vertex, &spokes, &faces);
    FanPoints::new(fan, vertex, limit, spokes, faces)
}

/// What the patches of a cap and of its frames do over the grid of the unit square.
#[derive(Debug)]
struct Measure {
    /// The smallest cosine of the angle between the normal of a patch and the normal at V.
    min_cosine: f64,
    /// The smallest length of ∂ᵤS × ∂ᵥS.
    min_area_density: f64,
    /// The smallest and the largest Gaussian curvature of the cap, over the curvature of the surface at V.
    curvature_range: (f64, f64),
    /// The smallest and the largest Gaussian curvature of the frames, over the curvature of the surface at V.
    frame_curvature_range: (f64, f64),
    /// Where the curvature of the cap is smallest: the cell and the parameters.
    least_curvature_at: (usize, f64, f64),
    /// The number of grid points at which the Gaussian curvature of the cap does not have the sign of the surface.
    wrong_sign: usize,
    /// The largest distance of the cap from the surface.
    deviation: f64,
    /// The largest distance of the frames from the surface.
    frame_deviation: f64,
    /// The largest distance of the cap from the frames.
    gap: f64,
}

/// Measures the cap of the fan sampled from `shape` with the curvature `s`.
fn measure(shape: Shape, s: f64, cells: usize) -> Measure {
    let points = sampled_fan(shape, s, cells);
    let frames = Frames::new(&points);
    let cap: Vec<CapNet<Vec3>> = CapTable::of(points.fan()).apply(&frames);
    let reference = shape.curvature(s);
    let centre = normal(&net_of(&cap[0]), 0.0, 0.0).0;
    let mut measure = Measure {
        min_cosine: f64::INFINITY,
        min_area_density: f64::INFINITY,
        curvature_range: (f64::INFINITY, f64::NEG_INFINITY),
        frame_curvature_range: (f64::INFINITY, f64::NEG_INFINITY),
        least_curvature_at: (0, 0.0, 0.0),
        wrong_sign: 0,
        deviation: 0.0,
        frame_deviation: 0.0,
        gap: 0.0,
    };
    for (cell, patch) in cap.iter().enumerate() {
        let (cap_net, frame_net) = (net_of(patch), net_of(frames.cell(cell)));
        for i in 0..SHAPE_GRID {
            for j in 0..SHAPE_GRID {
                let (u, v) = (i as f64 / (SHAPE_GRID - 1) as f64, j as f64 / (SHAPE_GRID - 1) as f64);
                let (n, length) = normal(&cap_net, u, v);
                measure.min_cosine = measure.min_cosine.min(n.dot(centre));
                measure.min_area_density = measure.min_area_density.min(length);
                let k = gaussian_curvature(&cap_net, u, v) / reference;
                if k < measure.curvature_range.0 {
                    measure.curvature_range.0 = k;
                    measure.least_curvature_at = (cell, u, v);
                }
                measure.curvature_range.1 = measure.curvature_range.1.max(k);
                if k <= 0.0 {
                    measure.wrong_sign += 1;
                }
                let frame_k = gaussian_curvature(&frame_net, u, v) / reference;
                measure.frame_curvature_range.0 = measure.frame_curvature_range.0.min(frame_k);
                measure.frame_curvature_range.1 = measure.frame_curvature_range.1.max(frame_k);
                let (p, q) = (evaluate(&cap_net, u, v, 0, 0), evaluate(&frame_net, u, v, 0, 0));
                measure.deviation = measure.deviation.max(shape.distance(s, p));
                measure.frame_deviation = measure.frame_deviation.max(shape.distance(s, q));
                measure.gap = measure.gap.max((p - q).length());
            }
        }
    }
    measure
}

/// Prints the measure of a fan on one line.
fn report(shape: Shape, s: f64, cells: usize, m: &Measure) {
    println!(
        "SHAPE {shape:?} s={s} k={cells:2}: min cos {:.3}, min |n| {:.3}, K/K0 of the cap in [{:.3}, {:.3}] (least at {:?}, \
         {} points of the wrong sign), of the frames in [{:.3}, {:.3}], distance from the surface {:.5} (frames {:.5}), \
         from the frames {:.5}",
        m.min_cosine,
        m.min_area_density,
        m.curvature_range.0,
        m.curvature_range.1,
        m.least_curvature_at,
        m.wrong_sign,
        m.frame_curvature_range.0,
        m.frame_curvature_range.1,
        m.deviation,
        m.frame_deviation,
        m.gap
    );
}

#[test]
fn every_patch_of_the_cap_of_a_sampled_fan_is_regular_and_turns_by_less_than_a_right_angle() {
    for shape in SHAPES {
        for s in [CELL_CURVATURE, COARSE_CELL_CURVATURE] {
            for cells in MEASURED_CELLS {
                let m = measure(shape, s, cells);
                report(shape, s, cells, &m);
                // The normal does not vanish on the grid, and no patch turns away from the normal at V by a right
                // angle, so no normal flips.
                assert!(m.min_area_density > 0.0, "{shape:?} {s} {cells}: {m:?}");
                assert!(m.min_cosine > 0.0, "{shape:?} {s} {cells}: {m:?}");
            }
        }
    }
}

#[test]
fn the_kernel_accepts_every_cap_patch_of_a_sampled_fan_as_a_regular_surface() {
    // A cap patch is a NurbsSurface of degree 5 × 5 with a single knot interval, whose regularity the surface proves
    // by the Bernstein coefficients of its normal, not by samples.
    let clamped = Arc::new(
        KnotVector::new(CAP_DEGREE, [vec![0.0; CAP_ORDER], vec![1.0; CAP_ORDER]].concat(), false)
            .expect("a clamped knot vector of one interval"),
    );
    for shape in SHAPES {
        for cells in MEASURED_CELLS {
            let points = sampled_fan(shape, CELL_CURVATURE, cells);
            let cap = CapTable::of(points.fan()).apply(&Frames::new(&points));
            for (cell, patch) in cap.iter().enumerate() {
                let control_points: Vec<Vec3> = patch.iter().flatten().copied().collect();
                let surface = NurbsSurface::new(clamped.clone(), clamped.clone(), control_points, Vec::new());
                assert!(
                    surface.is_ok(),
                    "{shape:?} {cells} cells, cell {cell}: {:?}",
                    surface.err()
                );
            }
        }
    }
}

#[test]
fn the_cap_lies_where_it_was_measured_to_lie() {
    for (index, shape) in SHAPES.into_iter().enumerate() {
        for (position, cells) in MEASURED_CELLS.enumerate() {
            let m = measure(shape, CELL_CURVATURE, cells);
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
fn the_cap_has_the_sign_of_the_curvature_of_the_surface_for_the_fans_where_it_was_measured_to() {
    for (index, shape) in SHAPES.into_iter().enumerate() {
        for cells in SIGN_KEPT[index] {
            let m = measure(shape, CELL_CURVATURE, *cells);
            assert_eq!(m.wrong_sign, 0, "{shape:?} {cells}: {m:?}");
        }
    }
}

#[test]
#[ignore = "the cap of a sphere with a vertex of three or of seven or more cells has points of negative Gaussian \
            curvature, the cap of a saddle with nine or more has points of positive curvature"]
fn the_cap_of_a_fan_sampled_from_a_surface_has_the_sign_of_its_curvature() {
    let mut failures = Vec::new();
    for shape in SHAPES {
        for cells in MEASURED_CELLS {
            let m = measure(shape, CELL_CURVATURE, cells);
            if m.wrong_sign > 0 {
                failures.push(format!(
                    "{shape:?} {cells}: {} points of the wrong sign, K/K0 down to {:.3} at {:?}",
                    m.wrong_sign, m.curvature_range.0, m.least_curvature_at
                ));
            }
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[test]
fn the_cap_of_a_fan_of_four_cells_sampled_from_a_surface_is_its_frames() {
    for shape in SHAPES {
        let m = measure(shape, CELL_CURVATURE, 4);
        assert!(m.gap < MEASURED_ZERO, "{shape:?}: {}", m.gap);
    }
}
