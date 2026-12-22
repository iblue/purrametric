//! Whether a map of the parameters of a patch into the flat, given on a grid ([`GridMap`]), folds the patch: whether
//! its Jacobian turns over somewhere on it.
//!
//! On a cell of the grid the map is a bicubic polynomial and det J one of degree 5 in u and in v. Its Bernstein
//! coefficients over the cell prove it positive where all of them are; where they do not, the cell is halved in both
//! directions, down to [`FOLD_HALVINGS`] times, and the parts that meet the patch are asked again. A corner of a part
//! on the patch where det J is not positive is a fold.

use std::cmp::Ordering;

use pm_geometry::GridMap;
use pm_numerics::{Box2, Vec2, bernstein_product_over, bernstein_split_left, bernstein_split_right, compare_exact};

use super::region::{PatchRegion, RegionNear};
use super::strain::PoleRow;

/// The halvings of a cell at most where the Bernstein coefficients of det J do not prove it positive: a part 1/64 of a
/// cell wide, far below the curvature a grid of the accuracy resolves. Depends on nothing else.
const FOLD_HALVINGS: u32 = 6;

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
/// Bernstein coefficients do not prove it positive after [`FOLD_HALVINGS`] halvings (module doc). On a
/// side of a cell on a pole row of `poles` the map is one point, so det J vanishes there by the coordinates: its linear
/// factor is divided out ([`without_pole`]), and the quotient proved positive keeps the orientation up to the pole.
pub(super) fn folds(map: &GridMap, region: &PatchRegion, poles: &[PoleRow]) -> bool {
    let (us, vs) = (map.us(), map.vs());
    let (last_u, last_v) = (us.len() - 2, vs.len() - 2);
    for i in 0..us.len() - 1 {
        // The region near the column of cells, which tells the cells and their parts.
        let column = region.near(&Box2::new(
            Vec2::new(us[i], vs[0]),
            Vec2::new(us[i + 1], vs[vs.len() - 1]),
        ));
        for j in 0..vs.len() - 1 {
            let cell = (Vec2::new(us[i], vs[j]), Vec2::new(us[i + 1], vs[j + 1]));
            if !meets(cell, &column) {
                continue;
            }
            let mut c = det_coefficients(map, i, j);
            for row in poles {
                let (index, last_cell) = if row.axis == 0 { (j, last_v) } else { (i, last_u) };
                if index == if row.last { last_cell } else { 0 } {
                    c = without_pole(c, row.axis == 0, row.last);
                }
            }
            if !positive(c, cell, region, &column, FOLD_HALVINGS) {
                return true;
            }
        }
    }
    false
}

/// The Bernstein coefficients of det J over a cell with a side on a pole line (6 by 6, row by row in u) divided by the
/// linear factor that vanishes there, raised back to degree 5: along v where `along_v`, else along u; the factor 1 − t
/// at the upper side (`upper`), t at the lower. With B = (1 − t) Q, Q has the coefficients q_k = 5 b_k / (5 − k) for
/// k < 5; with B = t Q, q_(k−1) = 5 b_k / k for k > 0; the coefficient of B on the side, which vanishes but for
/// rounding, is dropped. Raised: e_k = k/5 q_(k−1) + (5 − k)/5 q_k.
fn without_pole(c: [f64; 36], along_v: bool, upper: bool) -> [f64; 36] {
    let degree = 5.0;
    let divided = |b: [f64; 6]| -> [f64; 6] {
        let q: [f64; 5] = std::array::from_fn(|k| {
            if upper {
                b[k] * degree / (degree - k as f64)
            } else {
                b[k + 1] * degree / (k + 1) as f64
            }
        });
        std::array::from_fn(|k| {
            let before = if k == 0 { 0.0 } else { q[k - 1] * k as f64 / degree };
            let here = if k == 5 {
                0.0
            } else {
                q[k] * (degree - k as f64) / degree
            };
            before + here
        })
    };
    let mut out = c;
    for line in 0..6 {
        let at = |k: usize| if along_v { 6 * line + k } else { 6 * k + line };
        let b: [f64; 6] = std::array::from_fn(|k| c[at(k)]);
        for (k, value) in divided(b).into_iter().enumerate() {
            out[at(k)] = value;
        }
    }
    out
}

/// True if the part `part` (its corners in the parameters) meets the patch, as the region near it `near` tells: the
/// boundary crosses it, or it lies wholly on the patch.
fn meets(part: (Vec2, Vec2), near: &RegionNear) -> bool {
    let part = Box2::new(part.0, part.1);
    near.crosses(&part) || near.covers(&part)
}

/// True if the polynomial with the Bernstein coefficients `c` (6 by 6, row by row in u) over `part` is positive where
/// the part meets the patch `region`, seen near the part in `near`: all coefficients positive, or after halving in
/// both directions each quarter that meets the patch is; false where a corner of a part on the patch is not positive,
/// or `halvings` run out.
fn positive(c: [f64; 36], part: (Vec2, Vec2), region: &PatchRegion, near: &RegionNear, halvings: u32) -> bool {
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
        if !meets((qlo, qhi), near) {
            return true;
        }
        positive(half(c, upper_u, upper_v), (qlo, qhi), region, near, halvings - 1)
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
