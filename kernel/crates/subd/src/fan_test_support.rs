//! What the tests of frames and caps share: fans of random points, the turned and the mirrored fan, the evaluation of
//! the Bernstein form of a patch with its derivatives, and the fans sampled from a surface.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_geometry::{KnotVector, NurbsSurface};

use pm_numerics::{SplitMix64, Vec3, bernstein_value_and_slope, cos, sin, sqrt};

use crate::fan::FanShape;
use crate::frame::{CAP_DEGREE, CAP_ORDER, CapNet, CellPoints, FanPoints, SpokePoints};
use crate::kinds::VertexKind;

/// How far a random point lies from its place in the regular layout of the fan, in the unit of the layout (the
/// distance of the end of a spoke from V): a fan with these deviations is far from planar and from symmetric, and its
/// patches do not fold.
pub(crate) const RANDOM_DEVIATION: f64 = 0.2;

/// The distance of the points of the layout from V in units of the distance of the end of a spoke, for the points
/// (1, 1), (2, 1), (1, 2) and (2, 2) of a cell: the diagonal of a quadrilateral cell lies a little beyond the end of a
/// spoke, the others at multiples of the step.
pub(crate) const CELL_RADII: [f64; 4] = [1.4, 2.2, 2.2, 2.9];

/// A bicubic or biquintic control net as rows of points, entry `[j][l]` along u and v.
pub(crate) type Net = Vec<Vec<Vec3>>;

/// The control net of an array net.
pub(crate) fn net_of<const N: usize>(net: &[[Vec3; N]; N]) -> Net {
    net.iter().map(|row| row.to_vec()).collect()
}

/// The control net of the derivative of a patch in u (`along_u`) or in v: n times the differences of consecutive
/// control points, one degree lower.
fn derivative(net: &Net, along_u: bool) -> Net {
    if along_u {
        let n = (net.len() - 1) as f64;
        (0..net.len() - 1)
            .map(|j| (0..net[0].len()).map(|l| (net[j + 1][l] - net[j][l]) * n).collect())
            .collect()
    } else {
        let n = (net[0].len() - 1) as f64;
        net.iter()
            .map(|row| (0..row.len() - 1).map(|l| (row[l + 1] - row[l]) * n).collect())
            .collect()
    }
}

/// The partial derivative of order (`du`, `dv`) of the patch with the control net `net`, at (u, v) in the unit square.
pub(crate) fn evaluate(net: &Net, u: f64, v: f64, du: usize, dv: usize) -> Vec3 {
    let mut net = net.clone();
    for _ in 0..du {
        net = derivative(&net, true);
    }
    for _ in 0..dv {
        net = derivative(&net, false);
    }
    let rows: Vec<Vec3> = net.iter().map(|row| bernstein_value_and_slope(row, v).0).collect();
    bernstein_value_and_slope(&rows, u).0
}

/// The unit normal ∂ᵤS × ∂ᵥS of the patch at (u, v), with the length of the cross product before it is normalized.
pub(crate) fn normal(net: &Net, u: f64, v: f64) -> (Vec3, f64) {
    let cross = evaluate(net, u, v, 1, 0).cross(evaluate(net, u, v, 0, 1));
    let length = cross.length();
    (cross * (1.0 / length), length)
}

/// The fundamental forms of a regular patch at one point, with the unit normal ∂ᵤS × ∂ᵥS / |∂ᵤS × ∂ᵥS|.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Forms {
    /// The partial derivative in u.
    pub(crate) su: Vec3,
    /// The partial derivative in v.
    pub(crate) sv: Vec3,
    /// The unit normal.
    pub(crate) n: Vec3,
    /// The coefficients E, F, G of the first fundamental form.
    pub(crate) first: [f64; 3],
    /// The coefficients L, M, N of the second fundamental form.
    pub(crate) second: [f64; 3],
}

impl Forms {
    /// The fundamental forms of the patch with the control net `net` at (u, v) in the unit square.
    ///
    /// # Preconditions
    /// The patch is regular at (u, v): ∂ᵤS × ∂ᵥS is not zero.
    pub(crate) fn of(net: &Net, u: f64, v: f64) -> Forms {
        let (su, sv) = (evaluate(net, u, v, 1, 0), evaluate(net, u, v, 0, 1));
        let (suu, suv, svv) = (
            evaluate(net, u, v, 2, 0),
            evaluate(net, u, v, 1, 1),
            evaluate(net, u, v, 0, 2),
        );
        let n = su.cross(sv).normalized().expect("a regular patch");
        Forms {
            su,
            sv,
            n,
            first: [su.dot(su), su.dot(sv), sv.dot(sv)],
            second: [suu.dot(n), suv.dot(n), svv.dot(n)],
        }
    }

    /// The Gaussian curvature (L N − M²) / (E G − F²).
    pub(crate) fn gaussian(&self) -> f64 {
        let ([e, f, g], [l, m, n]) = (self.first, self.second);
        (l * n - m * m) / (e * g - f * f)
    }

    /// The mean curvature (E N − 2 F M + G L) / (2 (E G − F²)), positive where the surface bends towards the normal.
    pub(crate) fn mean(&self) -> f64 {
        let ([e, f, g], [l, m, n]) = (self.first, self.second);
        (e * n - 2.0 * f * m + g * l) / (2.0 * (e * g - f * f))
    }

    /// The normal curvature in the direction `direction` of the tangent plane: with direction = a ∂ᵤS + b ∂ᵥS of
    /// length 1, a² L + 2 a b M + b² N.
    ///
    /// # Preconditions
    /// `direction` is a unit vector of the tangent plane.
    pub(crate) fn normal_curvature(&self, direction: Vec3) -> f64 {
        let ([e, f, g], [l, m, n]) = (self.first, self.second);
        let (du, dv) = (direction.dot(self.su), direction.dot(self.sv));
        let determinant = e * g - f * f;
        let (a, b) = ((g * du - f * dv) / determinant, (e * dv - f * du) / determinant);
        a * a * l + 2.0 * a * b * m + b * b * n
    }
}

/// The limit point of V for random points: the closed form (n² V + 4 Σ aᵢ + Σ dᵢ) / (n (n + 5)) of a smooth vertex of
/// valence n, which a dart takes as well (its table does not depend on the limit point beyond the centre of the cap);
/// at a crease (a + 4 V + b) / 6 with the ends of the two sharp spokes; at a corner V.
pub(crate) fn limit_point(
    fan: FanShape,
    vertex: Vec3,
    spokes: &[SpokePoints<Vec3>],
    cells: &[CellPoints<Vec3>],
) -> Vec3 {
    let k = fan.cells();
    match fan.kind() {
        VertexKind::Smooth | VertexKind::Dart => {
            let n = k as f64;
            let edges = spokes.iter().take(k).fold(Vec3::ZERO, |sum, spoke| sum + spoke.first);
            let faces = cells.iter().fold(Vec3::ZERO, |sum, cell| sum + cell.p11);
            (vertex * (n * n) + edges * 4.0 + faces) * (1.0 / (n * (n + 5.0)))
        }
        VertexKind::Crease => (spokes[0].first + vertex * 4.0 + spokes[k].first) * (1.0 / 6.0),
        VertexKind::Corner | VertexKind::AutomaticCorner => vertex,
    }
}

/// The step of the angle between neighbouring spokes of the regular layout of a fan: its angle if it has one, else a
/// full turn over the cells of a closed fan and a half turn over those of an open one.
pub(crate) fn layout_step(fan: FanShape) -> f64 {
    let turn = if fan.is_closed() { 2.0 * PI } else { PI };
    fan.angle().unwrap_or(turn / fan.cells() as f64)
}

/// The points of a random fan: the regular layout of the fan in a plane (the ends of the spokes at distance 1 and 2
/// from V, the cells at [`CELL_RADII`] on the bisector of their spokes), every coordinate moved by up to
/// [`RANDOM_DEVIATION`] (the points of a spoke by less), with the limit point of [`limit_point`].
pub(crate) fn random_points(fan: FanShape, seed: u64) -> FanPoints<Vec3> {
    let mut rng = SplitMix64::new(seed);
    let mut jitter = |scale: f64| {
        Vec3::new(
            rng.between(-scale, scale),
            rng.between(-scale, scale),
            rng.between(-scale, scale),
        )
    };
    let step = layout_step(fan);
    let direction = |angle: f64| Vec3::new(cos(angle), sin(angle), 0.0);
    let vertex = jitter(RANDOM_DEVIATION * 0.5);
    let spokes: Vec<SpokePoints<Vec3>> = (0..fan.spokes())
        .map(|m| {
            let base = direction(m as f64 * step);
            SpokePoints {
                first: vertex + base + jitter(RANDOM_DEVIATION),
                second: vertex + base * 2.0 + jitter(RANDOM_DEVIATION),
            }
        })
        .collect();
    let cells: Vec<CellPoints<Vec3>> = (0..fan.cells())
        .map(|i| {
            let base = direction((i as f64 + 0.5) * step);
            let [d, e, f, g] = CELL_RADII.map(|radius| vertex + base * radius + jitter(RANDOM_DEVIATION));
            CellPoints {
                p11: d,
                p21: e,
                p12: f,
                p22: g,
            }
        })
        .collect();
    let limit = limit_point(fan, vertex, &spokes, &cells);
    FanPoints::new(fan, vertex, limit, spokes, cells)
}

/// The same fan seen in a mirror: the spokes in the other order and every cell with its u and v axes exchanged. The
/// cap of the mirrored fan is the cap of the fan with the patches in the other order and each transposed.
pub(crate) fn mirrored(points: &FanPoints<Vec3>) -> FanPoints<Vec3> {
    let fan = points.fan();
    let k = fan.cells();
    let spoke = |m: usize| if fan.is_closed() { (k - m) % k } else { k - m };
    let spokes = (0..fan.spokes()).map(|m| *points.spoke(spoke(m))).collect();
    let cells = (0..k)
        .map(|i| {
            let own = points.cell(k - 1 - i);
            CellPoints {
                p11: own.p11,
                p21: own.p12,
                p12: own.p21,
                p22: own.p22,
            }
        })
        .collect();
    FanPoints::new(fan, *points.vertex(), *points.limit(), spokes, cells)
}

/// The same closed fan with its cells numbered from cell `by`: the spoke and the cell `by` become number 0.
///
/// # Preconditions
/// The fan is closed.
pub(crate) fn turned(points: &FanPoints<Vec3>, by: usize) -> FanPoints<Vec3> {
    let fan = points.fan();
    assert!(fan.is_closed(), "only a closed fan can be turned");
    let k = fan.cells();
    let spokes = (0..k).map(|m| *points.spoke((m + by) % k)).collect();
    let cells = (0..k).map(|i| *points.cell((i + by) % k)).collect();
    FanPoints::new(fan, *points.vertex(), *points.limit(), spokes, cells)
}

/// The map p ↦ A p + t of space, with an invertible A that is not a similarity.
pub(crate) fn affine(p: Vec3) -> Vec3 {
    Vec3::new(
        1.3 * p.x - 0.4 * p.y + 0.1 * p.z + 2.0,
        0.2 * p.x + 0.9 * p.y - 0.3 * p.z - 1.0,
        -0.5 * p.x + 0.6 * p.y + 1.7 * p.z + 0.5,
    )
}

/// The points of the fan mapped by `map`, which must be affine (then the frames and the cap map the same way).
pub(crate) fn mapped(points: &FanPoints<Vec3>, map: impl Fn(Vec3) -> Vec3) -> FanPoints<Vec3> {
    let fan = points.fan();
    let spokes = (0..fan.spokes())
        .map(|m| SpokePoints {
            first: map(points.spoke(m).first),
            second: map(points.spoke(m).second),
        })
        .collect();
    let cells = (0..fan.cells())
        .map(|i| {
            let own = points.cell(i);
            CellPoints {
                p11: map(own.p11),
                p21: map(own.p21),
                p12: map(own.p12),
                p22: map(own.p22),
            }
        })
        .collect();
    FanPoints::new(fan, map(*points.vertex()), map(*points.limit()), spokes, cells)
}

/// The cell that has `spoke` on its u axis and the one that has it on its v axis, where they exist.
pub(crate) fn cells_of_spoke(fan: FanShape, spoke: usize) -> (Option<usize>, Option<usize>) {
    let after = (spoke < fan.cells()).then_some(spoke);
    let before = if spoke == 0 {
        fan.is_closed().then(|| fan.cells() - 1)
    } else {
        Some(spoke - 1)
    };
    (after, before)
}

/// The fans of the tests of the cap tables: per kind and number of cells as the plan lists them.
pub(crate) fn cap_fans() -> Vec<FanShape> {
    let mut fans = Vec::new();
    for k in [3, 4, 5, 6, 7, 8, 12, 32] {
        fans.push(FanShape::new(VertexKind::Smooth, k));
    }
    for k in [3, 4, 5, 6] {
        fans.push(FanShape::new(VertexKind::Dart, k));
    }
    for k in [2, 3, 4, 5] {
        fans.push(FanShape::new(VertexKind::Crease, k));
    }
    fans.push(FanShape::new(VertexKind::Corner, 3));
    fans
}

/// A grid of points that is nowhere planar or regular: the point at (x, y) of the grid.
pub(crate) fn grid_point(x: i32, y: i32) -> Vec3 {
    let (fx, fy) = (f64::from(x), f64::from(y));
    Vec3::new(
        fx + 0.15 * fy * fy - 0.1 * fx * fy,
        fy + 0.12 * fx * fx + 0.05 * fx,
        0.3 * fx * fy + 0.2 * fx * fx - 0.15 * fy,
    )
}

/// The cell of a regular grid around V = (0, 0) turned by `quarter` quarter turns: its chart (r, s) takes the grid
/// point (r, s) turned about V, so that cell i has the u axis along the spoke i of a fan of four.
pub(crate) fn turned_grid(quarter: usize, at: &dyn Fn(i32, i32) -> Vec3) -> impl Fn(i32, i32) -> Vec3 + '_ {
    move |r, s| match quarter % 4 {
        0 => at(r, s),
        1 => at(-s, r),
        2 => at(-r, -s),
        _ => at(s, -r),
    }
}

/// The points of the fan of four cells around V = (0, 0) of the grid `at`, with the limit point of a regular vertex.
pub(crate) fn regular_fan(at: &dyn Fn(i32, i32) -> Vec3) -> FanPoints<Vec3> {
    let fan = FanShape::new(VertexKind::Smooth, 4);
    let spokes: Vec<SpokePoints<Vec3>> = (0..4)
        .map(|m| {
            let chart = turned_grid(m, at);
            SpokePoints {
                first: chart(1, 0),
                second: chart(2, 0),
            }
        })
        .collect();
    let cells: Vec<CellPoints<Vec3>> = (0..4)
        .map(|i| {
            let chart = turned_grid(i, at);
            CellPoints {
                p11: chart(1, 1),
                p21: chart(2, 1),
                p12: chart(1, 2),
                p22: chart(2, 2),
            }
        })
        .collect();
    let vertex = at(0, 0);
    // (n² V + 4 Σ a + Σ d) / (n (n + 5)) for n = 4.
    let edges = spokes.iter().fold(Vec3::ZERO, |sum, s| sum + s.first);
    let faces = cells.iter().fold(Vec3::ZERO, |sum, c| sum + c.p11);
    let limit = (vertex * 16.0 + edges * 4.0 + faces) * (1.0 / 36.0);
    FanPoints::new(fan, vertex, limit, spokes, cells)
}

/// The grid of the half plane y ≥ 0 bounded by a crease along the x axis, whose rows below the crease are the phantom
/// rows 2 P₀ − P₁.
pub(crate) fn crease_grid(x: i32, y: i32) -> Vec3 {
    if y >= 0 {
        grid_point(x, y)
    } else {
        grid_point(x, 0) * 2.0 - grid_point(x, -y)
    }
}

/// The points of the regular sector of two cells at a crease vertex V = (0, 0) of [`crease_grid`], with the limit
/// point (a + 4 V + b) / 6 of a crease vertex.
pub(crate) fn regular_crease_fan() -> FanPoints<Vec3> {
    let fan = FanShape::new(VertexKind::Crease, 2);
    let spokes: Vec<SpokePoints<Vec3>> = (0..3)
        .map(|m| {
            let chart = turned_grid(m, &crease_grid);
            SpokePoints {
                first: chart(1, 0),
                second: chart(2, 0),
            }
        })
        .collect();
    let cells: Vec<CellPoints<Vec3>> = (0..2)
        .map(|i| {
            let chart = turned_grid(i, &crease_grid);
            CellPoints {
                p11: chart(1, 1),
                p21: chart(2, 1),
                p12: chart(1, 2),
                p22: chart(2, 2),
            }
        })
        .collect();
    let vertex = crease_grid(0, 0);
    let limit = (spokes[0].first + vertex * 4.0 + spokes[2].first) * (1.0 / 6.0);
    FanPoints::new(fan, vertex, limit, spokes, cells)
}

/// The Bézier point of a uniform cubic B-spline segment, by the explicit weights of the conversion.
fn bezier_of_uniform(points: [Vec3; 4]) -> [Vec3; 4] {
    let [p0, p1, p2, p3] = points;
    [
        (p0 + p1 * 4.0 + p2) * (1.0 / 6.0),
        (p1 * 2.0 + p2) * (1.0 / 3.0),
        (p1 + p2 * 2.0) * (1.0 / 3.0),
        (p1 + p2 * 4.0 + p3) * (1.0 / 6.0),
    ]
}

/// The Bézier net of the uniform bicubic B-spline patch with the 4 × 4 net `net`: the conversion of each row and then
/// of each column, written out.
pub(crate) fn bezier_of_net(net: [[Vec3; 4]; 4]) -> [[Vec3; 4]; 4] {
    let rows = net.map(bezier_of_uniform);
    let mut patch = [[Vec3::ZERO; 4]; 4];
    for l in 0..4 {
        let column = bezier_of_uniform(std::array::from_fn(|r| rows[r][l]));
        for j in 0..4 {
            patch[j][l] = column[j];
        }
    }
    patch
}

/// The curvature of the sampled surfaces times the distance of a cell: the angle a cell spans on the sphere in rad.
/// 0.25 is a sphere of the radius of four cells, 14° per cell: a coarse cage of a rounded shape.
pub(crate) const CELL_CURVATURE: f64 = 0.25;

/// A twice as coarse cage: a sphere of the radius of two cells, 29° per cell.
pub(crate) const COARSE_CELL_CURVATURE: f64 = 0.5;

/// A twice as fine cage: a sphere of the radius of eight cells, 7° per cell.
pub(crate) const FINE_CELL_CURVATURE: f64 = 0.125;

/// The surfaces the fans are sampled from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Shape {
    /// A sphere tangent to the plane at V, the points at the same geodesic distances from V as in the layout.
    Sphere,
    /// The elliptic paraboloid z = s (x² / 2 + y² / 4) over the points of the layout.
    Paraboloid,
    /// The saddle z = s (x² − y²) / 2 over the points of the layout.
    Saddle,
}

/// The shapes in the order of the tables of measured values.
pub(crate) const SHAPES: [Shape; 3] = [Shape::Sphere, Shape::Paraboloid, Shape::Saddle];

impl Shape {
    /// The point of the surface over the point `p` of the plane of the layout.
    pub(crate) fn point(self, s: f64, p: [f64; 2]) -> Vec3 {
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
    pub(crate) fn distance(self, s: f64, q: Vec3) -> f64 {
        match self {
            Shape::Sphere => ((q - Vec3::new(0.0, 0.0, 1.0 / s)).length() - 1.0 / s).abs(),
            Shape::Paraboloid => (q.z - s * (q.x * q.x / 2.0 + q.y * q.y / 4.0)).abs(),
            Shape::Saddle => (q.z - s * (q.x * q.x - q.y * q.y) / 2.0).abs(),
        }
    }

    /// The Gaussian and the mean curvature of the surface over the place `p` of the plane of the layout, with the normal
    /// towards positive z (towards the centre of the sphere), from the heights z of the paraboloid and the saddle (the
    /// sphere has the curvature s and the mean curvature s everywhere).
    pub(crate) fn curvatures(self, s: f64, p: [f64; 2]) -> (f64, f64) {
        let (zx, zy, zxx, zyy) = match self {
            Shape::Sphere => return (s * s, s),
            Shape::Paraboloid => (s * p[0], s * p[1] / 2.0, s, s / 2.0),
            Shape::Saddle => (s * p[0], -s * p[1], s, -s),
        };
        let slope = 1.0 + zx * zx + zy * zy;
        let gaussian = zxx * zyy / (slope * slope);
        let mean = ((1.0 + zy * zy) * zxx + (1.0 + zx * zx) * zyy) / (2.0 * slope * sqrt(slope));
        (gaussian, mean)
    }
}

/// The unit vector of spoke `spoke` of the regular layout of `fan` in the plane: the angle `spoke` · φ from the first
/// spoke, φ the angle of the fan (a half turn over the cells for a crease sector), the spokes of a closed fan modulo the
/// cells.
pub(crate) fn layout_direction(fan: FanShape, spoke: usize) -> [f64; 2] {
    let spoke = if fan.is_closed() { spoke % fan.cells() } else { spoke };
    let angle = layout_step(fan) * spoke as f64;
    [cos(angle), sin(angle)]
}

/// The place u a_i + v a_{i+1} of the plane of the layout of `fan`, a_i the direction of spoke i: the place of the point
/// (u, v) of the cell `cell` in coordinates along its two spokes.
pub(crate) fn layout_place(fan: FanShape, cell: usize, u: f64, v: f64) -> [f64; 2] {
    let (x, y) = (layout_direction(fan, cell), layout_direction(fan, cell + 1));
    [u * x[0] + v * y[0], u * x[1] + v * y[1]]
}

/// The points of the fan `fan` sampled from `shape` with the curvature `s`: the points of spoke m at the places
/// a_m and 2 a_m of the layout ([`layout_place`]), those of cell i at the places u a_i + v a_{i+1} for (u, v) among
/// (1, 1), (2, 1), (1, 2), (2, 2), V at the origin.
///
/// # Preconditions
/// The fan has frames from points of this layout: not a corner.
pub(crate) fn sampled_fan(shape: Shape, s: f64, fan: FanShape) -> FanPoints<Vec3> {
    let cells = fan.cells();
    let at = |i: usize, u: f64, v: f64| shape.point(s, layout_place(fan, i, u, v));
    let vertex = shape.point(s, [0.0, 0.0]);
    let spokes: Vec<SpokePoints<Vec3>> = (0..fan.spokes())
        .map(|m| {
            let end = layout_direction(fan, m);
            SpokePoints {
                first: shape.point(s, end),
                second: shape.point(s, [2.0 * end[0], 2.0 * end[1]]),
            }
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

/// Whether the kernel proves the patch of a cap regular: the biquintic surface with one knot interval per direction is
/// accepted by [`NurbsSurface::new`], which decides it by the Bernstein coefficients of the normal and not by samples.
pub(crate) fn kernel_accepts_as_regular(patch: &CapNet<Vec3>) -> bool {
    let clamped = Arc::new(
        KnotVector::new(CAP_DEGREE, [vec![0.0; CAP_ORDER], vec![1.0; CAP_ORDER]].concat(), false)
            .expect("a clamped knot vector of one interval"),
    );
    let control_points: Vec<Vec3> = patch.iter().flatten().copied().collect();
    NurbsSurface::new(clamped.clone(), clamped, control_points, Vec::new()).is_ok()
}
