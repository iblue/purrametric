//! The map of least strain of a patch that cannot be unrolled (the flattening of a Surface Sketch on Faces of double
//! curvature): Φ minimizes E(Φ) = ∫∫ tr(ε²) dA over the patch, ε = (g⁻¹ JᵀJ − I) / 2 the Green–Lagrange strain, g the
//! first fundamental form of the surface and J the Jacobian of Φ, both in the parameters, dA the element of area. The
//! map is a bicubic B-spline ([`SplineMap`]), its control points the unknowns, and the flat takes it as the Hermite map
//! on its knot lines ([`GridMap`]), which it is exactly.
//!
//! 1. **Residuals.** At the points of a quadrature of the knot spans on the patch, with g = L Lᵀ (its Cholesky
//!    factor), S = (L⁻¹ JᵀJ L⁻ᵀ − I) / 2 is the strain in an orthonormal frame of the tangent plane, with
//!    tr(S²) = tr(ε²). The residuals are √w · (S₁₁, √2 S₁₂, S₂₂), w the weight of the point times √det g: quadratic in
//!    the control points (J is linear in them, [`SplineMap::weights`]), their squares summing to E within the
//!    quadrature. Beyond the patch the surface does not shape the flat, also where it is no surface of the Face but its
//!    extrapolation: the map continues the patch as smoothly as it can, the residuals at a point there its second
//!    derivatives scaled by the extent (Δu, Δv) of the patch to lengths, (Δu² P_uu, √2 Δu Δv P_uv, Δv² P_vv),
//!    weighted by [`STRAIN_BEYOND_WEIGHT`] times the share of the point's weight in the area of the patch. They are
//!    linear in the control points.
//!
//!    **The quadrature** integrates over the patch the same at every grid: a knot span the boundary of the patch does
//!    not cross ([`PatchRegion::crosses`]) takes the Gauss–Legendre rule of [`STRAIN_RULE_POINTS`] points per
//!    direction; one it crosses is halved, and its parts the boundary does not cross take the rule of
//!    [`PART_RULE_POINTS`], down to parts [`DOMAIN_HALVINGS`] halvings below the spans of the first grid. Such a
//!    smallest part counts by the piece of the patch in it, at its centroid with its area ([`PatchRegion::clipped`]),
//!    and by the rest beyond. These parts lie on one lattice at every grid, so every grid minimizes the same E and the
//!    refinement converges; the patch is taken with its boundary as it is, without steps along the lattice.
//! 2. **The solve.** Gauss–Newton damped as Levenberg and Marquardt damp it: the normal equations, banded along the
//!    grid, in unknowns scaled to a unit diagonal, with every diagonal entry raised by μ; a step is kept where E falls,
//!    μ grows where it does not. E does not change under rigid motions of the plane: the control point nearest the
//!    middle keeps its place, and its neighbour along u the coordinate across the direction between them, which holds
//!    the motion. The solve ends where a step moves the map on the patch by less than a tenth of [`LINEAR_RESOLUTION`],
//!    taken where it lowers E and left where it does not, since at the least E changes within its rounding.
//! 3. **Refinement.** The solve starts from the start's points at the Greville abscissae of its grid coarsened to about
//!    [`DEVELOPMENT_START_CELLS`] cells per direction, keeping the spans of the surface ([`GridMap::coarsened`],
//!    [`SplineMap::on_lines`]). The spans are halved, which keeps the map, and solved again: first every span, then at
//!    every node on the patch where the map changed by more than [`LINEAR_RESOLUTION`] the two spans about it in the
//!    direction the map resolves worse there ([`SplineMap::refined_lines`]): where its third derivative jumps more across
//!    the knot line, times the cube of the span, the bound of what a cubic leaves of the fourth derivative. This goes on
//!    until the map changes by less at every node on the patch. The grid so grows only where and how the map needs it,
//!    as across a side of the patch, along which the least strain bends most.
//! 4. **Folds.** On every cell that meets the patch, det J is a polynomial of degree 5 in u and in v. Its Bernstein
//!    coefficients prove it positive; where they do not, the cell is halved, down to [`FOLD_HALVINGS`] times, and a part
//!    whose corner has det J ≤ 0 on the patch folds the flat there.
//! 5. **The largest strain**: the largest |λ − 1| over the points of the quadrature on the patch, λ the principal
//!    stretches (the square roots of the eigenvalues of L⁻¹ JᵀJ L⁻ᵀ).

use std::cmp::Ordering;

use pm_geometry::{DEVELOPMENT_START_CELLS, GridMap, SplineMap, SplineWeights, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, SymmetricEnvelope, TENTH, Vec2, Vector,
    bernstein_product_over, bernstein_split_left, bernstein_split_right, classify, compare_exact, gauss_legendre,
    larger_exact, sqrt,
};

use super::region::PatchRegion;

/// The points per direction of the Gauss–Legendre rule per knot span: 3 · 4² = 48 residuals per span, more than the 32
/// coordinates of the control points that act on it, so that the strain determines the map on a span the patch only
/// touches; the rule is exact for polynomials of degree 7 in each direction. Depends on nothing else.
pub const STRAIN_RULE_POINTS: usize = 4;

/// The points per direction of the Gauss–Legendre rule on a part of a span crossed by the boundary of the patch: the
/// span has many parts, which determine its control points together, and a part is small against the variation of the
/// strain, which a rule exact for cubics in each direction integrates within the rounding. Depends on nothing else.
pub const PART_RULE_POINTS: usize = 2;

/// The halvings of the spans of the first grid down to which the quadrature follows the boundary of the patch (module
/// doc), and the most a column or row of spans is halved: the smallest parts lie within the spans of every grid, and
/// take the patch to within 1/64 of a span of the first grid. Depends on nothing else.
pub const DOMAIN_HALVINGS: u32 = 6;

/// The Gauss–Newton steps per grid at most. From a start one refinement away, a few steps converge; from the
/// quasi-interpolated start, tens. Depends on nothing else.
pub const STRAIN_MAX_STEPS: usize = 60;

/// The most control points of a map of least strain: 160 by 160, whose normal equations (two unknowns per control
/// point, banded by three rows of them) factor in seconds. A patch that needs more is not smooth enough to be
/// flattened within the accuracy.
pub const STRAIN_MAX_POINTS: usize = 160 * 160;

/// The halvings of a cell at most where the Bernstein coefficients of det J do not prove it positive: a part 1/64 of a
/// cell wide, far below the curvature a grid of the accuracy resolves. Depends on nothing else.
pub const FOLD_HALVINGS: u32 = 6;

/// The weight of the continuation beyond the patch against the strain on it (module doc): small enough that it does not
/// shape the flat on the patch within the accuracy, the bending of the flat of a patch costing about as much as its
/// strain; the unknowns it alone determines are scaled to a unit diagonal in the solve, so their smallness costs
/// nothing there. Depends on nothing else.
pub const STRAIN_BEYOND_WEIGHT: f64 = 1e-12;

/// The first damping μ of a solve, against the unit diagonal of the scaled normal equations: small, so that the first
/// steps are nearly those of Gauss–Newton. Depends on nothing else.
const DAMPING_START: f64 = 1e-6;

/// The factor by which μ grows after a step that does not lower E, and by which it falls after one that does.
const DAMPING_GROWTH: f64 = 4.0;

/// The largest damping before a solve gives up: μ this large takes steps of nearly nothing, so that a solve reaching it
/// without a step that lowers E or one within the accuracy does not converge.
const DAMPING_LIMIT: f64 = 1e12;

/// The map of least strain of a patch with its largest strain.
#[derive(Clone, Debug, PartialEq)]
pub struct Strained {
    /// The map, as the Hermite map on its knot lines.
    pub map: GridMap,
    /// The largest relative change of a length from the patch to the flat: max |λ − 1| over the principal stretches λ.
    pub largest: f64,
}

/// Why a patch has no map of least strain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StrainError {
    /// The surface is not regular on the patch, or the solve or its refinement does not converge within its limits.
    NotComputed,
    /// The map folds the patch: det J is not positive somewhere on it.
    Folds,
}

/// A point of the quadrature: how the map at it depends on the control points, its weight in the parameters, the factor
/// of its residuals, and on the patch L⁻¹ = [[p, 0], [q, r]] of the first fundamental form there, none beyond it.
#[derive(Clone, Copy, Debug)]
struct Sample {
    weights: SplineWeights,
    area: f64,
    scale: f64,
    linv: Option<[f64; 3]>,
}

/// The residuals of a sample: three of the strain on the patch and three per component of the continuation beyond it;
/// unused places are zero.
type Residuals = [f64; 6];

/// The halvings since the first grid of every column (in u) and row (in v) of knot spans.
#[derive(Clone, Debug)]
struct Levels {
    columns: Vec<u32>,
    rows: Vec<u32>,
}

impl Levels {
    /// The levels after the columns `columns` and the rows `rows` are halved ([`SplineMap::refined_lines`]): each halved
    /// one becomes two one level deeper.
    fn refined(&self, columns: &[bool], rows: &[bool]) -> Levels {
        let split = |levels: &[u32], flags: &[bool]| -> Vec<u32> {
            levels
                .iter()
                .zip(flags)
                .flat_map(|(&level, &halved)| if halved { vec![level + 1; 2] } else { vec![level] })
                .collect()
        };
        Levels {
            columns: split(&self.columns, columns),
            rows: split(&self.rows, rows),
        }
    }
}

/// The map of least strain of `surface` over the patch `region`, started from `start`, a map of the grid into the plane
/// that keeps its orientation, e.g. the development integrated along the parameter lines (module doc).
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at a point of the quadrature, or the solve or the
/// refinement does not converge within [`STRAIN_MAX_STEPS`], [`STRAIN_MAX_POINTS`] and [`DOMAIN_HALVINGS`];
/// [`StrainError::Folds`] where the map folds the patch.
///
/// # Preconditions
/// `start` covers the patch and keeps the orientation of the parameter plane; it has no period.
///
/// # Cost
/// Per grid and step the normal equations, O(points · (three rows of points)²) to factor them; per grid an evaluation
/// of the first derivatives of the surface per point of the quadrature on the patch, and a test of the boundary per
/// part of a span it crosses; per cell on the patch a proof of det J.
pub(super) fn least_strain(surface: &Surface, start: &GridMap, region: &PatchRegion) -> Result<Strained, StrainError> {
    assert!(
        start.period().is_none(),
        "a map of least strain on a patch that closes around is not formed here"
    );
    // The lines of the first grid: those of the start with every other one left out while more than
    // DEVELOPMENT_START_CELLS cells remain in an even number, which keeps the spans of the surface the start follows.
    let mut lines = start.clone();
    loop {
        let fewer = lines.coarsened(DEVELOPMENT_START_CELLS);
        if fewer.nodes().len() == lines.nodes().len() {
            break;
        }
        lines = fewer;
    }
    let first = SplineMap::on_lines(lines.us(), lines.vs(), |uv| start.point(uv));
    let mut levels = Levels {
        columns: vec![0; lines.us().len() - 1],
        rows: vec![0; lines.vs().len() - 1],
    };
    let mut spline = solved(surface, first, region, &levels)?;
    let mut map = spline.grid_map();
    // The first refinement halves every span; each further one the columns and rows where the map still changed.
    let mut marked = (vec![true; levels.columns.len()], vec![true; levels.rows.len()]);
    loop {
        let finer = spline.refined_lines(&marked.0, &marked.1);
        levels = levels.refined(&marked.0, &marked.1);
        let deepest = levels.columns.iter().chain(&levels.rows).copied().max().unwrap_or(0);
        if finer.points().len() > STRAIN_MAX_POINTS || deepest > DOMAIN_HALVINGS {
            return Err(StrainError::NotComputed);
        }
        let finer = solved(surface, finer, region, &levels)?;
        let finer_map = finer.grid_map();
        marked = (vec![false; levels.columns.len()], vec![false; levels.rows.len()]);
        let mut converged = true;
        for (a, &u) in finer_map.us().iter().enumerate() {
            for (b, &v) in finer_map.vs().iter().enumerate() {
                let uv = Vec2::new(u, v);
                if !region.holds(uv) {
                    continue;
                }
                let moved = (finer_map.nodes()[finer_map.index(a, b)].point - map.point(uv)).length();
                if compare_with(moved, LINEAR_RESOLUTION) == Comparison::Greater {
                    converged = false;
                    // The spans about the node in the direction the map resolves worse there.
                    let (column, row) = (a.min(marked.0.len() - 1), b.min(marked.1.len() - 1));
                    match unresolved(&finer, a, b) {
                        Some(0) => {
                            marked.0[a.saturating_sub(1)] = true;
                            marked.0[column] = true;
                        }
                        Some(_) => {
                            marked.1[b.saturating_sub(1)] = true;
                            marked.1[row] = true;
                        }
                        None => {
                            for k in [a.saturating_sub(1), column] {
                                marked.0[k] = true;
                            }
                            for k in [b.saturating_sub(1), row] {
                                marked.1[k] = true;
                            }
                        }
                    }
                }
            }
        }
        spline = finer;
        map = finer_map;
        if converged {
            break;
        }
    }
    if folds(&map, region) {
        return Err(StrainError::Folds);
    }
    let largest = largest_strain(&spline, &samples(surface, &spline, region, &levels)?);
    Ok(Strained { map, largest })
}

/// The direction (0 for u, 1 for v) in which `spline` resolves the map worse at the knot node (a, b): the larger of the
/// jumps of its third derivatives by u across the knot line u_a and by v across v_b, each times the cube of the wider
/// span beside the line, which bounds what a cubic leaves of the fourth derivative (step 3 of the module doc). None at a
/// node on the edge of the grid, which has a span on one side only, and where both are equal.
fn unresolved(spline: &SplineMap, a: usize, b: usize) -> Option<usize> {
    let (us, vs) = (spline.us(), spline.vs());
    if a == 0 || b == 0 || a + 1 == us.len() || b + 1 == vs.len() {
        return None;
    }
    // The third derivative by u is constant along u within a span: taken at the middles of the spans on either side.
    let (left, right) = ((us[a - 1] + us[a]) / 2.0, (us[a] + us[a + 1]) / 2.0);
    let (below, above) = ((vs[b - 1] + vs[b]) / 2.0, (vs[b] + vs[b + 1]) / 2.0);
    let jump_u = (spline.third_derivatives(Vec2::new(right, vs[b])).0
        - spline.third_derivatives(Vec2::new(left, vs[b])).0)
        .length();
    let jump_v = (spline.third_derivatives(Vec2::new(us[a], above)).1
        - spline.third_derivatives(Vec2::new(us[a], below)).1)
        .length();
    let wider = |x: f64, y: f64| larger_exact(x, y, "widths of two spans, the wider of which bounds the error");
    let hu = wider(us[a] - us[a - 1], us[a + 1] - us[a]);
    let hv = wider(vs[b] - vs[b - 1], vs[b + 1] - vs[b]);
    match compare_exact(
        jump_u * hu * hu * hu,
        jump_v * hv * hv * hv,
        "two bounds of the error, the larger of which picks the direction",
    ) {
        Ordering::Greater => Some(0),
        Ordering::Less => Some(1),
        Ordering::Equal => None,
    }
}

/// `value` against zero within `tol`.
fn compare_with(value: f64, tol: f64) -> Comparison {
    classify(value, tol)
}

/// The rule of `points` Gauss–Legendre points on [0, 1]: (point, weight).
fn rule(points: usize) -> Vec<(f64, f64)> {
    let (xs, ws) = gauss_legendre(points);
    xs.iter().zip(&ws).map(|(x, w)| ((x + 1.0) / 2.0, w / 2.0)).collect()
}

/// The points of the quadrature of the knot spans of `spline` over `region` (module doc), a span crossed by the
/// boundary halved in each direction down to the lattice [`DOMAIN_HALVINGS`] halvings below the first grid, its levels
/// `levels`.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at one of them on the patch.
fn samples(
    surface: &Surface,
    spline: &SplineMap,
    region: &PatchRegion,
    levels: &Levels,
) -> Result<Vec<Sample>, StrainError> {
    let (cell_rule, part_rule) = (rule(STRAIN_RULE_POINTS), rule(PART_RULE_POINTS));
    let (us, vs) = (spline.us(), spline.vs());
    let mut found = Vec::new();
    // Parts with the halvings still allowed in u and in v, and whether a part is a whole span.
    let mut parts: Vec<(Box2, u32, u32, bool)> = Vec::new();
    for i in 0..us.len() - 1 {
        for j in 0..vs.len() - 1 {
            let span = Box2::new(Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            let allowed = |level: u32| DOMAIN_HALVINGS.saturating_sub(level);
            parts.push((span, allowed(levels.columns[i]), allowed(levels.rows[j]), true));
            while let Some((part, in_u, in_v, whole)) = parts.pop() {
                let size = part.max - part.min;
                if region.crosses(&part) {
                    let middle = part.center();
                    match (in_u > 0, in_v > 0) {
                        (true, true) => parts.extend(part.quarters().map(|q| (q, in_u - 1, in_v - 1, false))),
                        (true, false) => {
                            let (a, b) = part.split(0, middle.x);
                            parts.extend([(a, in_u - 1, 0, false), (b, in_u - 1, 0, false)]);
                        }
                        (false, true) => {
                            let (a, b) = part.split(1, middle.y);
                            parts.extend([(a, 0, in_v - 1, false), (b, 0, in_v - 1, false)]);
                        }
                        (false, false) => {
                            // The piece of the patch in the part at its centroid, the rest beyond it at its own.
                            let all = size.x * size.y;
                            let (on, centroid) = region.clipped(&part);
                            let beyond = all - on;
                            let positive = |area: f64| {
                                compare_exact(area, 0.0, "an area of a piece of a part, zero where it is empty")
                                    == Ordering::Greater
                            };
                            // A centroid of a piece of the part lies in it; one computed beyond is rounding, most
                            // of all that of a remnant whose area is a difference of nearly equal ones.
                            if positive(on) {
                                found.push(on_patch(surface, spline, part.held(centroid), on)?);
                            }
                            if positive(beyond) {
                                let rest = (middle * all - centroid * on) * (1.0 / beyond);
                                found.push(continued(spline, part.held(rest), beyond));
                            }
                        }
                    }
                    continue;
                }
                let inside = region.holds(part.center());
                let points = if whole { &cell_rule } else { &part_rule };
                for &(a, wa) in points {
                    for &(b, wb) in points {
                        let (uv, area) = (part.min + Vec2::new(a * size.x, b * size.y), wa * wb * size.x * size.y);
                        found.push(if inside {
                            on_patch(surface, spline, uv, area)?
                        } else {
                            continued(spline, uv, area)
                        });
                    }
                }
            }
        }
    }
    // The continuation beyond the patch weighs [`STRAIN_BEYOND_WEIGHT`] per share of the area of the patch.
    let patch_area: f64 = found.iter().filter(|s| s.linv.is_some()).map(|s| s.area).sum();
    assert!(
        compare_exact(patch_area, 0.0, "a sum of areas, positive where the patch has any") == Ordering::Greater,
        "a patch of least strain has an area"
    );
    for beyond in found.iter_mut().filter(|s| s.linv.is_none()) {
        beyond.scale = sqrt(STRAIN_BEYOND_WEIGHT * beyond.area / patch_area);
    }
    Ok(found)
}

/// The point of the quadrature at `uv` on the patch, with the weight `area` in the parameters: its strain counts.
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at `uv`: S_u or S_v vanishes, or the angle between
/// them is within [`ANGULAR_RESOLUTION`] of zero.
fn on_patch(surface: &Surface, spline: &SplineMap, uv: Vec2, area: f64) -> Result<Sample, StrainError> {
    let d = surface.derivatives(uv.x, uv.y, 1);
    let (su, sv) = (d.at(1, 0), d.at(0, 1));
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = e * g - f * f;
    let (lu, lv) = (sqrt(e), sqrt(g));
    let moving =
        |speed: f64| compare_exact(speed, 0.0, "a speed of a surface, zero exactly at a pole") == Ordering::Greater;
    if !moving(lu) || !moving(lv) || classify(sqrt(det) / (lu * lv), ANGULAR_RESOLUTION) != Comparison::Greater {
        return Err(StrainError::NotComputed);
    }
    let (l11, l22) = (lu, sqrt(det / e));
    let l21 = f / l11;
    Ok(Sample {
        weights: spline.weights(uv),
        area,
        scale: sqrt(area * sqrt(det)),
        linv: Some([1.0 / l11, -l21 / (l11 * l22), 1.0 / l22]),
    })
}

/// The point of the quadrature at `uv` beyond the patch, with the weight `area` in the parameters: the continuation of
/// the map counts there, its factor set once the area of the patch is known ([`samples`]).
fn continued(spline: &SplineMap, uv: Vec2, area: f64) -> Sample {
    Sample {
        weights: spline.weights(uv),
        area,
        scale: 0.0,
        linv: None,
    }
}

/// The control points of `spline` that act on `sample`, by their offset in u and v, with their index.
fn acting<'a>(spline: &'a SplineMap, sample: &'a Sample) -> impl Iterator<Item = (usize, usize, usize)> + 'a {
    let (i0, j0) = sample.weights.first;
    (0..4).flat_map(move |a| (0..4).map(move |b| (a, b, spline.index(i0 + a, j0 + b))))
}

/// The derivatives by u and v of `spline` at `sample`.
fn jacobian_at(spline: &SplineMap, sample: &Sample) -> (Vec2, Vec2) {
    let (mut du, mut dv) = (Vec2::ZERO, Vec2::ZERO);
    for (a, b, at) in acting(spline, sample) {
        let (p, w) = (spline.points()[at], sample.weights.values[a][b]);
        du = du + p * w[1];
        dv = dv + p * w[2];
    }
    (du, dv)
}

/// M = L⁻¹ JᵀJ L⁻ᵀ as (M₁₁, M₁₂, M₂₂) for L⁻¹ = [[p, 0], [q, r]] (`linv`), from the derivatives of the map there.
fn stretch(linv: [f64; 3], du: Vec2, dv: Vec2) -> [f64; 3] {
    let [p, q, r] = linv;
    let (c11, c12, c22) = (du.dot(du), du.dot(dv), dv.dot(dv));
    [
        p * p * c11,
        p * (q * c11 + r * c12),
        q * q * c11 + 2.0 * q * r * c12 + r * r * c22,
    ]
}

/// The weights of a control point in the second derivatives of the map scaled by the extent of the patch `extent` =
/// (Δu, Δv) to lengths, (Δu² P_uu, √2 Δu Δv P_uv, Δv² P_vv), from its weights `w` in the derivatives.
fn bending_weights(w: &[f64; 6], extent: Vec2) -> [f64; 3] {
    [
        w[4] * extent.x * extent.x,
        std::f64::consts::SQRT_2 * w[3] * extent.x * extent.y,
        w[5] * extent.y * extent.y,
    ]
}

/// The residuals of `sample` for `spline` (module doc): on the patch √w · (S₁₁, √2 S₁₂, S₂₂) with S = (M − I) / 2;
/// beyond it the scaled second derivatives of the map ([`bending_weights`]), x components first, times the factor of
/// the sample.
fn residuals(spline: &SplineMap, sample: &Sample, extent: Vec2) -> Residuals {
    let s = sample.scale;
    match sample.linv {
        Some(linv) => {
            let (du, dv) = jacobian_at(spline, sample);
            let m = stretch(linv, du, dv);
            [
                s * (m[0] - 1.0) / 2.0,
                s * std::f64::consts::SQRT_2 * m[1] / 2.0,
                s * (m[2] - 1.0) / 2.0,
                0.0,
                0.0,
                0.0,
            ]
        }
        None => {
            let mut bend = [Vec2::ZERO; 3];
            for (a, b, at) in acting(spline, sample) {
                let p = spline.points()[at];
                for (slot, w) in bend
                    .iter_mut()
                    .zip(bending_weights(&sample.weights.values[a][b], extent))
                {
                    *slot = *slot + p * w;
                }
            }
            [
                s * bend[0].x,
                s * bend[1].x,
                s * bend[2].x,
                s * bend[0].y,
                s * bend[1].y,
                s * bend[2].y,
            ]
        }
    }
}

/// The derivatives of the residuals of `sample` by the coordinates of every control point acting on it, the unknown of
/// coordinate `component` of the control point of index k being `unknown(k, component)`, for `spline`, appended to
/// `rows`.
fn rows_of(
    spline: &SplineMap,
    sample: &Sample,
    extent: Vec2,
    unknown: impl Fn(usize, usize) -> usize,
    rows: &mut Vec<(usize, Residuals)>,
) {
    let s = sample.scale;
    let (du, dv) = jacobian_at(spline, sample);
    for (a, b, at) in acting(spline, sample) {
        let w = &sample.weights.values[a][b];
        for component in 0..2 {
            let row = match sample.linv {
                Some([p, q, r]) => {
                    // M is quadratic in J: its derivative by the coordinate of the control point.
                    let (wu, wv) = (w[1], w[2]);
                    let (fu, fv) = if component == 0 { (du.x, dv.x) } else { (du.y, dv.y) };
                    let (d11, d12, d22) = (2.0 * wu * fu, wu * fv + wv * fu, 2.0 * wv * fv);
                    let m = [
                        p * p * d11,
                        p * (q * d11 + r * d12),
                        q * q * d11 + 2.0 * q * r * d12 + r * r * d22,
                    ];
                    [
                        s * m[0] / 2.0,
                        s * std::f64::consts::SQRT_2 * m[1] / 2.0,
                        s * m[2] / 2.0,
                        0.0,
                        0.0,
                        0.0,
                    ]
                }
                None => {
                    let b = bending_weights(w, extent).map(|x| s * x);
                    if component == 0 {
                        [b[0], b[1], b[2], 0.0, 0.0, 0.0]
                    } else {
                        [0.0, 0.0, 0.0, b[0], b[1], b[2]]
                    }
                }
            };
            rows.push((unknown(at, component), row));
        }
    }
}

/// E of `spline` over `samples`: the sum of the squares of the residuals.
fn energy(spline: &SplineMap, samples: &[Sample], extent: Vec2) -> f64 {
    samples
        .iter()
        .map(|sample| residuals(spline, sample, extent).iter().map(|r| r * r).sum::<f64>())
        .sum()
}

/// The order of the unknowns: per control point, in rows along the shorter direction, its x and its y coordinate. Two
/// unknowns of one sample lie at most the half bandwidth apart.
struct Unknowns {
    nu: usize,
    nv: usize,
    by_v: bool,
}

impl Unknowns {
    fn of(spline: &SplineMap) -> Unknowns {
        let (nu, nv) = spline.count();
        Unknowns { nu, nv, by_v: nv <= nu }
    }

    /// The number of unknowns.
    fn count(&self) -> usize {
        2 * self.nu * self.nv
    }

    /// The unknown of coordinate `component` of the control point of index k ([`SplineMap::index`]).
    fn of_point(&self, k: usize, component: usize) -> usize {
        let (i, j) = (k / self.nv, k % self.nv);
        2 * if self.by_v { i * self.nv + j } else { j * self.nu + i } + component
    }

    /// The half bandwidth: the farthest two unknowns of one sample lie apart, its control points spanning four rows.
    fn half_bandwidth(&self) -> usize {
        let inner = if self.by_v { self.nv } else { self.nu };
        2 * (3 * inner + 3) + 1
    }
}

/// `spline` solved for least strain over `region`, the levels of its spans `levels` (step 2 of the module doc).
///
/// # Errors
/// [`StrainError::NotComputed`] where the surface is not regular at a point of the quadrature on the patch, or the solve
/// does not converge.
fn solved(
    surface: &Surface,
    mut spline: SplineMap,
    region: &PatchRegion,
    levels: &Levels,
) -> Result<SplineMap, StrainError> {
    let samples = samples(surface, &spline, region, levels)?;
    let bounds = region.bounds();
    let extent = bounds.max - bounds.min;
    let unknowns = Unknowns::of(&spline);
    let n = unknowns.count();
    let half = unknowns.half_bandwidth();
    // The gauge: the control point nearest the middle, and its neighbour along u across the direction between them.
    let (nu, nv) = spline.count();
    let (middle, beside) = (spline.index(nu / 2, nv / 2), spline.index(nu / 2 + 1, nv / 2));
    let between = spline.points()[beside] - spline.points()[middle];
    let across = match compare_exact(between.x.abs(), between.y.abs(), "the larger coordinate of a vector") {
        Ordering::Less => 0,
        Ordering::Greater | Ordering::Equal => 1,
    };
    let gauge = [
        unknowns.of_point(middle, 0),
        unknowns.of_point(middle, 1),
        unknowns.of_point(beside, across),
    ];
    let held = |unknown: usize| gauge.contains(&unknown);
    let mut current = energy(&spline, &samples, extent);
    let mut damping = DAMPING_START;
    let mut rows: Vec<(usize, Residuals)> = Vec::with_capacity(32);
    for _ in 0..STRAIN_MAX_STEPS {
        // The normal equations JᵀJ δ = −Jᵀr of the residuals.
        let mut normal = SymmetricEnvelope::zeros((0..n).map(|i| i.saturating_sub(half)).collect());
        let mut gradient = vec![0.0; n];
        for sample in &samples {
            let r = residuals(&spline, sample, extent);
            rows.clear();
            rows_of(
                &spline,
                sample,
                extent,
                |k, component| unknowns.of_point(k, component),
                &mut rows,
            );
            rows.retain(|&(unknown, _)| !held(unknown));
            let dot = |a: &Residuals, b: &Residuals| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
            for (x, &(ix, dx)) in rows.iter().enumerate() {
                gradient[ix] += dot(&dx, &r);
                for &(iy, dy) in &rows[..=x] {
                    // Every unknown of the sample occurs once among the rows: each pair, and the diagonal, once.
                    let (hi, lo) = if ix >= iy { (ix, iy) } else { (iy, ix) };
                    normal.add(hi, lo, dot(&dx, &dy));
                }
            }
        }
        // Solved in unknowns scaled to a unit diagonal: those beyond the patch weigh many orders less than those on it,
        // and the decomposition judges a pivot against the largest. An unknown nothing depends on, and the gauge, keep
        // their value.
        let scale: Vec<f64> = (0..n)
            .map(|i| {
                match compare_exact(
                    normal.at(i, i),
                    0.0,
                    "a sum of squares, zero only where nothing depends on it",
                ) {
                    Ordering::Greater if !held(i) => sqrt(normal.at(i, i)),
                    Ordering::Greater | Ordering::Less | Ordering::Equal => 1.0,
                }
            })
            .collect();
        let mut scaled = SymmetricEnvelope::zeros((0..n).map(|i| i.saturating_sub(half)).collect());
        for i in 0..n {
            for j in normal.first(i)..=i {
                scaled.add(i, j, normal.at(i, j) / (scale[i] * scale[j]));
            }
            if compare_exact(scaled.at(i, i), 0.0, "a scaled diagonal, one or zero") == Ordering::Equal {
                scaled.add(i, i, 1.0);
            }
        }
        let rhs = Vector::from_values((0..n).map(|i| -gradient[i] / scale[i]).collect());
        loop {
            let mut damped = scaled.clone();
            for i in 0..n {
                damped.add(i, i, damping);
            }
            let solution = damped.cholesky().map_err(|_| StrainError::NotComputed)?.solve(&rhs);
            let step = |k: usize| {
                let at = |component: usize| {
                    let i = unknowns.of_point(k, component);
                    solution.values()[i] / scale[i]
                };
                Vec2::new(at(0), at(1))
            };
            let trial = spline.with_points(spline.points().iter().enumerate().map(|(k, &p)| p + step(k)).collect());
            let trial_energy = energy(&trial, &samples, extent);
            // How far the step moves the map on the patch: at the points of the quadrature there, linear in the step.
            let moved = samples
                .iter()
                .filter(|sample| sample.linv.is_some())
                .map(|sample| {
                    let mut shift = Vec2::ZERO;
                    for (a, b, at) in acting(&spline, sample) {
                        shift = shift + step(at) * sample.weights.values[a][b][0];
                    }
                    shift.length()
                })
                .fold(0.0, |m: f64, d| {
                    larger_exact(m, d, "moves, the largest of which bounds the step")
                });
            let lower = compare_exact(
                trial_energy,
                current,
                "energies of one rule, the lower of which is kept",
            ) == Ordering::Less;
            if lower {
                spline = trial;
                current = trial_energy;
                damping /= DAMPING_GROWTH;
            }
            if compare_with(moved, LINEAR_RESOLUTION * TENTH) != Comparison::Greater {
                return Ok(spline);
            }
            if lower {
                break;
            }
            damping *= DAMPING_GROWTH;
            if compare_exact(damping, DAMPING_LIMIT, "a damping against its limit") == Ordering::Greater {
                return Err(StrainError::NotComputed);
            }
        }
    }
    Err(StrainError::NotComputed)
}

/// The largest |λ − 1| over `samples` on the patch, λ the principal stretches of `spline` there.
fn largest_strain(spline: &SplineMap, samples: &[Sample]) -> f64 {
    samples
        .iter()
        .filter_map(|sample| sample.linv.map(|linv| (sample, linv)))
        .map(|(sample, linv)| {
            let (du, dv) = jacobian_at(spline, sample);
            let [m11, m12, m22] = stretch(linv, du, dv);
            let (half, det) = ((m11 + m22) / 2.0, m11 * m22 - m12 * m12);
            let spread = sqrt(larger_exact(
                half * half - det,
                0.0,
                "a discriminant of a symmetric matrix, not negative but for rounding",
            ));
            let stretches = [
                sqrt(larger_exact(half + spread, 0.0, "an eigenvalue of JᵀJ, not negative")),
                sqrt(larger_exact(half - spread, 0.0, "an eigenvalue of JᵀJ, not negative")),
            ];
            stretches.iter().map(|l| (l - 1.0).abs()).fold(0.0, |m: f64, d| {
                larger_exact(m, d, "changes, the largest of which is asked for")
            })
        })
        .fold(0.0, |m: f64, d| {
            larger_exact(m, d, "changes, the largest of which is asked for")
        })
}

/// The Bézier control points of the cell (i, j) of `map`, 4 by 4, row by row in u: from the Hermite data of its
/// corners, a point and its neighbours along u and v at a third of the scaled derivatives, and the twist.
fn bezier_net(map: &GridMap, i: usize, j: usize) -> [Vec2; 16] {
    let hu = map.us()[i + 1] - map.us()[i];
    let hv = map.vs()[j + 1] - map.vs()[j];
    let mut net = [Vec2::ZERO; 16];
    for a in 0..2 {
        for b in 0..2 {
            let node = map.nodes()[map.index(i + a, j + b)];
            let (su, sv) = (if a == 0 { 1.0 } else { -1.0 }, if b == 0 { 1.0 } else { -1.0 });
            let (du, dv, duv) = (node.du * (hu / 3.0), node.dv * (hv / 3.0), node.duv * (hu * hv / 9.0));
            let (ia, jb) = (3 * a, 3 * b);
            let (inner_u, inner_v) = ((ia as f64 + su) as usize, (jb as f64 + sv) as usize);
            net[4 * ia + jb] = node.point;
            net[4 * inner_u + jb] = node.point + du * su;
            net[4 * ia + inner_v] = node.point + dv * sv;
            net[4 * inner_u + inner_v] = node.point + du * su + dv * sv + duv * (su * sv);
        }
    }
    net
}

/// The Bernstein coefficients of det J of `map` over the cell (i, j), 6 by 6, row by row in u, in the parameters of
/// the cell (times hu · hv, which does not change the sign).
fn det_coefficients(map: &GridMap, i: usize, j: usize) -> [f64; 36] {
    let net = bezier_net(map, i, j);
    // The nets of the derivatives by the cell's coordinates: by s 3 rows of 4, by t 4 rows of 3.
    let mut by_s = [[0.0; 12]; 2];
    let mut by_t = [[0.0; 12]; 2];
    for r in 0..3 {
        for c in 0..4 {
            let d = (net[4 * (r + 1) + c] - net[4 * r + c]) * 3.0;
            by_s[0][4 * r + c] = d.x;
            by_s[1][4 * r + c] = d.y;
        }
    }
    for r in 0..4 {
        for c in 0..3 {
            let d = (net[4 * r + c + 1] - net[4 * r + c]) * 3.0;
            by_t[0][3 * r + c] = d.x;
            by_t[1][3 * r + c] = d.y;
        }
    }
    let (mut xy, mut yx) = ([0.0; 36], [0.0; 36]);
    bernstein_product_over(&by_s[0], 4, &by_t[1], 3, &mut xy);
    bernstein_product_over(&by_s[1], 4, &by_t[0], 3, &mut yx);
    let mut det = [0.0; 36];
    for (k, d) in det.iter_mut().enumerate() {
        *d = xy[k] - yx[k];
    }
    det
}

/// True if `map` folds the patch: on a cell that meets it, det J is not positive at a point of the patch, or its
/// Bernstein coefficients do not prove it positive after [`FOLD_HALVINGS`] halvings (step 4 of the module doc).
pub(super) fn folds(map: &GridMap, region: &PatchRegion) -> bool {
    let (us, vs) = (map.us(), map.vs());
    for i in 0..us.len() - 1 {
        for j in 0..vs.len() - 1 {
            let cell = (Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            if !meets(cell, region) {
                continue;
            }
            if !positive(det_coefficients(map, i, j), cell, region, FOLD_HALVINGS) {
                return true;
            }
        }
    }
    false
}

/// True if the part `part` (its corners in the parameters) meets the patch `region`: the boundary crosses it, or it
/// lies wholly on the patch.
fn meets(part: (Vec2, Vec2), region: &PatchRegion) -> bool {
    let part = Box2::new(part.0, part.1);
    region.crosses(&part) || region.holds(part.center())
}

/// True if the polynomial with the Bernstein coefficients `c` (6 by 6, row by row in u) over `part` is positive where
/// the part meets the patch: all coefficients positive, or after halving in both directions each quarter that meets
/// the patch is; false where a corner of a part on the patch is not positive, or `halvings` run out.
fn positive(c: [f64; 36], part: (Vec2, Vec2), region: &PatchRegion, halvings: u32) -> bool {
    let sign = |value: f64| compare_exact(value, 0.0, "a coefficient of det J, whose sign proves orientation");
    if c.iter().all(|&value| sign(value) == Ordering::Greater) {
        return true;
    }
    let (lo, hi) = part;
    // A corner coefficient is the value there.
    for (k, corner) in [
        (0, lo),
        (5, Vec2::new(lo.x, hi.y)),
        (30, Vec2::new(hi.x, lo.y)),
        (35, hi),
    ] {
        if sign(c[k]) != Ordering::Greater && region.holds(corner) {
            return false;
        }
    }
    if halvings == 0 {
        return false;
    }
    let middle = (lo + hi) * 0.5;
    let quarters = [
        (lo, middle, false, false),
        (Vec2::new(middle.x, lo.y), Vec2::new(hi.x, middle.y), true, false),
        (Vec2::new(lo.x, middle.y), Vec2::new(middle.x, hi.y), false, true),
        (middle, hi, true, true),
    ];
    quarters.into_iter().all(|(qlo, qhi, upper_u, upper_v)| {
        if !meets((qlo, qhi), region) {
            return true;
        }
        positive(half(c, upper_u, upper_v), (qlo, qhi), region, halvings - 1)
    })
}

/// The Bernstein coefficients of the quarter of `c` (6 by 6, row by row in u) on the upper half in u where `upper_u`
/// and in v where `upper_v`.
fn half(c: [f64; 36], upper_u: bool, upper_v: bool) -> [f64; 36] {
    let mut out = c;
    // Along v: each row.
    for row in out.as_chunks_mut::<6>().0 {
        if upper_v {
            bernstein_split_right(row, 0.5);
        } else {
            bernstein_split_left(row, 0.5);
        }
    }
    // Along u: each column.
    for col in 0..6 {
        let mut column: [f64; 6] = std::array::from_fn(|r| out[6 * r + col]);
        if upper_u {
            bernstein_split_right(&mut column, 0.5);
        } else {
            bernstein_split_left(&mut column, 0.5);
        }
        for (r, value) in column.into_iter().enumerate() {
            out[6 * r + col] = value;
        }
    }
    out
}
