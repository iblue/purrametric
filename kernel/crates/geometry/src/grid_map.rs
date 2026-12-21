//! A bicubic Hermite map of a region of a parameter plane into a plane, on a grid: per node its point and its
//! derivatives by u, by v and by u and v; per cell the bicubic that takes them at its four corners, C1 across the
//! cells. E.g. the computed development of a surface ([`crate::Development::Computed`]) and the map of least strain of a
//! Face that cannot be unrolled ([`crate::Development::Strained`]). The map is linear in the data of its nodes
//! ([`GridMap::weights`]), which a least-squares solve for them uses; halving its cells keeps it exactly
//! ([`GridMap::refined`]).
//!
//! Where the grid closes around a periodic surface in one direction, it spans exactly one period there, and a point
//! beyond it is the point a whole number of periods back moved by the motion once around as often.

use std::cmp::Ordering;

use pm_numerics::{
    Comparison, FIT_ACCURACY, Motion2, NEWTON_MAX_STEPS, TENTH, Vec2, atan2, clamp_exact, compare_exact,
    compare_with_tolerance, same_parameter,
};

use crate::periodic::periods_between;

/// A node of a [`GridMap`]: the point of the map and its derivatives there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridNode {
    /// The point.
    pub point: Vec2,
    /// The derivative by u.
    pub du: Vec2,
    /// The derivative by v.
    pub dv: Vec2,
    /// The second derivative by u and v.
    pub duv: Vec2,
}

impl GridNode {
    /// The data of the node in the order of [`GridMap::weights`]: the point, du, dv and duv.
    pub fn data(&self) -> [Vec2; 4] {
        [self.point, self.du, self.dv, self.duv]
    }

    /// The node of the data `data` in the order of [`GridNode::data`].
    pub fn of(data: [Vec2; 4]) -> GridNode {
        GridNode {
            point: data[0],
            du: data[1],
            dv: data[2],
            duv: data[3],
        }
    }
}

/// How the point and the derivatives of a [`GridMap`] at a parameter point depend on the data of the nodes of its cell:
/// `weights[c][k][w]` is the weight of datum k (the point, du, dv, duv: [`GridNode::data`]) of corner c in the point
/// (w = 0), the derivative by u (1), by v (2) and by u and v (3). The corners are (i, j), (i + 1, j), (i, j + 1),
/// (i + 1, j + 1) for the cell (i, j).
#[derive(Clone, Copy, Debug, PartialEq)]
struct CellWeights {
    /// The cell: the indices of its first lines in u and v.
    cell: (usize, usize),
    /// The weights, by corner, datum and derivative.
    weights: [[[f64; 4]; 4]; 4],
}

impl CellWeights {
    /// The grid indices (i, j) of corner `c` of the cell.
    fn corner(&self, c: usize) -> (usize, usize) {
        (self.cell.0 + c % 2, self.cell.1 + c / 2)
    }
}

/// A bicubic Hermite map on a grid (module doc).
///
/// Invariant: `us` and `vs` strictly increasing, at least two each; `nodes` holds us.len() · vs.len() nodes, row by
/// row in v ([`GridMap::index`]); where `period` is set, the grid spans exactly one period in its direction, the motion
/// a proper rigid motion. Established by [`GridMap::new`].
///
/// # Cost
/// 64 bytes per node and the lines of the grid.
#[derive(Clone, Debug, PartialEq)]
pub struct GridMap {
    us: Vec<f64>,
    vs: Vec<f64>,
    nodes: Vec<GridNode>,
    period: Option<(usize, f64, Motion2)>,
}

impl GridMap {
    /// The map on the lines `us` and `vs` with the data `nodes`, row by row in v; where `period` = (axis, p, motion),
    /// the grid closes around in direction `axis` (0 for u, 1 for v) with the period p, and going once around moves
    /// the map by `motion`.
    ///
    /// # Preconditions
    /// The lines strictly increasing, at least two each, finite; one node per line pair; with a period, the grid spans
    /// it exactly in its direction.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{GridMap, GridNode};
    /// use pm_numerics::Vec2;
    ///
    /// // The identity on the unit square, as one cell.
    /// let node = |u: f64, v: f64| GridNode { point: Vec2::new(u, v), du: Vec2::X, dv: Vec2::Y, duv: Vec2::ZERO };
    /// let lines = vec![0.0, 1.0];
    /// let map = GridMap::new(lines.clone(), lines, vec![node(0.0, 0.0), node(0.0, 1.0), node(1.0, 0.0), node(1.0, 1.0)], None);
    /// assert!((map.point(Vec2::new(0.3, 0.6)) - Vec2::new(0.3, 0.6)).length() < 1e-15);
    /// ```
    pub fn new(us: Vec<f64>, vs: Vec<f64>, nodes: Vec<GridNode>, period: Option<(usize, f64, Motion2)>) -> GridMap {
        let increasing = |lines: &[f64]| {
            lines.len() >= 2
                && lines.iter().all(|l| l.is_finite())
                && lines
                    .windows(2)
                    .all(|w| compare_exact(w[0], w[1], "lines of a grid as given") == Ordering::Less)
        };
        assert!(
            increasing(&us) && increasing(&vs),
            "the lines of a grid increase strictly, at least two each: {us:?}, {vs:?}"
        );
        assert_eq!(nodes.len(), us.len() * vs.len(), "one node per pair of lines");
        GridMap { us, vs, nodes, period }
    }

    /// The lines of the grid in u.
    pub fn us(&self) -> &[f64] {
        &self.us
    }

    /// The lines of the grid in v.
    pub fn vs(&self) -> &[f64] {
        &self.vs
    }

    /// The nodes, row by row in v ([`GridMap::index`]).
    pub fn nodes(&self) -> &[GridNode] {
        &self.nodes
    }

    /// The direction the grid closes around in, its period and the motion once around; none where it does not.
    pub fn period(&self) -> Option<(usize, f64, Motion2)> {
        self.period
    }

    /// The index of the node (i, j) in [`GridMap::nodes`].
    pub fn index(&self, i: usize, j: usize) -> usize {
        i * self.vs.len() + j
    }

    /// The parameters `uv` brought into the grid across the period, and how many periods that took.
    pub fn reduced(&self, uv: Vec2) -> (Vec2, i32) {
        match self.period {
            Some((axis, p, _)) => {
                let lo = if axis == 0 { self.us[0] } else { self.vs[0] };
                let t = if axis == 0 { uv.x } else { uv.y };
                let k = periods_between(lo + p / 2.0, t, p);
                let moved = if axis == 0 {
                    Vec2::new(uv.x - k * p, uv.y)
                } else {
                    Vec2::new(uv.x, uv.y - k * p)
                };
                (moved, k as i32)
            }
            None => (uv, 0),
        }
    }

    /// The cell holding `uv` (in the grid, not reduced) and its local coordinates in [0, 1]²; the outermost cell beyond
    /// the grid.
    pub fn cell(&self, uv: Vec2) -> (usize, usize, f64, f64) {
        let locate = |lines: &[f64], t: f64| -> (usize, f64) {
            let after = lines.partition_point(|&l| {
                compare_exact(
                    l,
                    t,
                    "lines of the grid against a parameter; at a line either cell gives the same",
                ) != Ordering::Greater
            });
            let i = after.clamp(1, lines.len() - 1) - 1;
            (i, (t - lines[i]) / (lines[i + 1] - lines[i]))
        };
        let (i, s) = locate(&self.us, uv.x);
        let (j, t) = locate(&self.vs, uv.y);
        (i, j, s, t)
    }

    /// How the map and its derivatives at `uv` (in the grid, not reduced) depend on the data of the nodes of its cell
    /// ([`CellWeights`]): the products of the cubic Hermite bases in u and v, with the slopes of the nodes scaled by
    /// the widths of the cell and the derivatives by their inverses.
    ///
    /// # Cost
    /// O(1).
    fn weights(&self, uv: Vec2) -> CellWeights {
        let (i, j, s, t) = self.cell(uv);
        let hu = self.us[i + 1] - self.us[i];
        let hv = self.vs[j + 1] - self.vs[j];
        // The cubic Hermite basis at x for the value and the slope at 0 and at 1, and its derivative.
        let basis = |x: f64| {
            let (x2, x3) = (x * x, x * x * x);
            [
                2.0 * x3 - 3.0 * x2 + 1.0,
                x3 - 2.0 * x2 + x,
                -2.0 * x3 + 3.0 * x2,
                x3 - x2,
            ]
        };
        let slope = |x: f64| {
            let x2 = x * x;
            [
                6.0 * x2 - 6.0 * x,
                3.0 * x2 - 4.0 * x + 1.0,
                -6.0 * x2 + 6.0 * x,
                3.0 * x2 - 2.0 * x,
            ]
        };
        let (bu, bv, du, dv) = (basis(s), basis(t), slope(s), slope(t));
        let mut weights = [[[0.0; 4]; 4]; 4];
        for (c, corner) in weights.iter_mut().enumerate() {
            let (a, b) = (c % 2, c / 2);
            // The weights of the value and of the slope of side a in u, side b in v, and their derivatives.
            let value_u = [bu[2 * a], du[2 * a] / hu];
            let slope_u = [bu[2 * a + 1] * hu, du[2 * a + 1]];
            let value_v = [bv[2 * b], dv[2 * b] / hv];
            let slope_v = [bv[2 * b + 1] * hv, dv[2 * b + 1]];
            let of = |fu: [f64; 2], fv: [f64; 2]| [fu[0] * fv[0], fu[1] * fv[0], fu[0] * fv[1], fu[1] * fv[1]];
            *corner = [
                of(value_u, value_v),
                of(slope_u, value_v),
                of(value_u, slope_v),
                of(slope_u, slope_v),
            ];
        }
        CellWeights { cell: (i, j), weights }
    }

    /// The point of the map at `uv` (in the grid, not reduced) and its derivatives by u, by v and by u and v.
    ///
    /// # Cost
    /// O(1).
    pub fn derivatives(&self, uv: Vec2) -> [Vec2; 4] {
        let w = self.weights(uv);
        let mut found = [Vec2::ZERO; 4];
        for (c, corner) in w.weights.iter().enumerate() {
            let (i, j) = w.corner(c);
            let data = self.nodes[self.index(i, j)].data();
            for (k, datum) in corner.iter().enumerate() {
                for (slot, weight) in found.iter_mut().zip(datum) {
                    *slot = *slot + data[k] * *weight;
                }
            }
        }
        found
    }

    /// The second derivatives of the map at `uv` (in the grid, not reduced): by u twice, by u and v, by v twice, from
    /// the second derivatives of the cubic Hermite bases of its cell.
    ///
    /// # Cost
    /// O(1).
    pub fn second_derivatives_in_grid(&self, uv: Vec2) -> [Vec2; 3] {
        let (i, j, s, t) = self.cell(uv);
        let hu = self.us[i + 1] - self.us[i];
        let hv = self.vs[j + 1] - self.vs[j];
        // The bases for the value and the slope at 0 and at 1, and their first and second derivatives, at x.
        let bases = |x: f64| {
            let (x2, x3) = (x * x, x * x * x);
            [
                [
                    2.0 * x3 - 3.0 * x2 + 1.0,
                    x3 - 2.0 * x2 + x,
                    -2.0 * x3 + 3.0 * x2,
                    x3 - x2,
                ],
                [
                    6.0 * x2 - 6.0 * x,
                    3.0 * x2 - 4.0 * x + 1.0,
                    -6.0 * x2 + 6.0 * x,
                    3.0 * x2 - 2.0 * x,
                ],
                [12.0 * x - 6.0, 6.0 * x - 4.0, -12.0 * x + 6.0, 6.0 * x - 2.0],
            ]
        };
        let (bu, bv) = (bases(s), bases(t));
        // The weight of the value and of the slope of side a along an axis of width h at the derivative of order k:
        // the bases by x, scaled to the parameter, the slopes by the width.
        let along = |b: &[[f64; 4]; 3], a: usize, h: f64, k: usize| {
            let scale = [1.0, 1.0 / h, 1.0 / (h * h)][k];
            [b[k][2 * a] * scale, b[k][2 * a + 1] * h * scale]
        };
        let mut found = [Vec2::ZERO; 3];
        for c in 0..4 {
            let (a, b) = (c % 2, c / 2);
            let data = self.nodes[self.index(i + a, j + b)].data();
            for (slot, (ku, kv)) in found.iter_mut().zip([(2, 0), (1, 1), (0, 2)]) {
                let (wu, wv) = (along(&bu, a, hu, ku), along(&bv, b, hv, kv));
                // The data of a node: the point, the slope by u, by v, and by u and v.
                let weights = [wu[0] * wv[0], wu[1] * wv[0], wu[0] * wv[1], wu[1] * wv[1]];
                for (datum, weight) in data.iter().zip(weights) {
                    *slot = *slot + *datum * weight;
                }
            }
        }
        found
    }

    /// The second derivatives by u twice, by u and v and by v twice at `uv`, continued across the period as
    /// [`GridMap::jacobian`].
    pub fn second_derivatives(&self, uv: Vec2) -> [Vec2; 3] {
        let (reduced, k) = self.reduced(uv);
        let found = self.second_derivatives_in_grid(reduced);
        match self.period {
            Some((_, _, t)) => found.map(|d| t.power(k).apply_vector(d)),
            None => found,
        }
    }

    /// The point at `uv`, continued across the period by the motion once around.
    pub fn point(&self, uv: Vec2) -> Vec2 {
        self.value_and_jacobian(uv).0
    }

    /// The derivatives by u and v at `uv`, continued across the period.
    pub fn jacobian(&self, uv: Vec2) -> [Vec2; 2] {
        self.value_and_jacobian(uv).1
    }

    /// The image and both columns from one cell evaluation and one continuation.
    #[inline]
    fn value_and_jacobian(&self, uv: Vec2) -> (Vec2, [Vec2; 2]) {
        let (reduced, k) = self.reduced(uv);
        let [point, du, dv, _] = self.derivatives(reduced);
        match self.period {
            Some((_, _, t)) => {
                let turn = t.power(k);
                (turn.apply(point), [turn.apply_vector(du), turn.apply_vector(dv)])
            }
            None => (point, [du, dv]),
        }
    }

    /// The parameters of `p` by Newton on the grid, starting at `near`, then at
    /// the nearest node that reaches `p` or has a resolved inverse. Returns none
    /// where Newton does not reach `p` within a tenth of [`FIT_ACCURACY`] on the grid. A step that would leave the grid
    /// stops at its edge in a direction in which the grid does not close (Newton projected onto the grid), so that a
    /// start near the edge of a map much narrower one way than the other reaches a point inside.
    /// A step whose uncertainty spans the grid ends the attempt.
    ///
    /// # Cost
    /// One evaluation of the point and both derivatives per iteration. At most
    /// [`NEWTON_MAX_STEPS`] iterations per start and O(nodes) to find the second start.
    pub fn parameters(&self, p: Vec2, near: Vec2) -> Option<Vec2> {
        let du = self.us[self.us.len() - 1] - self.us[0];
        let dv = self.vs[self.vs.len() - 1] - self.vs[0];
        let target = FIT_ACCURACY / TENTH;
        let resolved = |ju: Vec2, jv: Vec2| {
            let det = ju.cross(jv);
            // The inverse maps an error of target to at most target · |jv| / |det| in u and
            // target · |ju| / |det| in v. Stop where the sum in units of grid spans reaches one.
            let uncertainty = target * (jv.length() / du + ju.length() / dv);
            match pm_numerics::classify(det, uncertainty) {
                Comparison::Within => None,
                Comparison::Less | Comparison::Greater => Some(det),
            }
        };
        let newton = |start: Vec2| -> Option<Vec2> {
            let mut uv = start;
            for _ in 0..NEWTON_MAX_STEPS {
                let (point, [ju, jv]) = self.value_and_jacobian(uv);
                let residual = p - point;
                if compare_with_tolerance(residual.length(), 0.0, target) != Comparison::Greater {
                    return Some(uv);
                }
                let det = resolved(ju, jv)?;
                let step = Vec2::new(residual.cross(jv) / det, ju.cross(residual) / det);
                if !step.is_finite() {
                    return None;
                }
                uv = self.clamped(uv + step);
            }
            None
        };
        newton(near).or_else(|| {
            let nearest = self
                .nodes
                .iter()
                .enumerate()
                .map(|(k, n)| (k, (n.point - p).length()))
                .fold(None, |best: Option<(usize, f64)>, (k, d)| match best {
                    Some((_, b))
                        if compare_exact(b, d, "distances to nodes, the nearest of which starts Newton")
                            != Ordering::Greater =>
                    {
                        best
                    }
                    _ => {
                        let node = &self.nodes[k];
                        if pm_numerics::classify(d, target) == Comparison::Within
                            || resolved(node.du, node.dv).is_some()
                        {
                            Some((k, d))
                        } else {
                            best
                        }
                    }
                })?
                .0;
            let start = Vec2::new(self.us[nearest / self.vs.len()], self.vs[nearest % self.vs.len()]);
            newton(start)
        })
    }

    /// The angle by which the derivative along `axis` (0 for u, 1 for v) turns along the line of the grid where the
    /// other parameter is `across`, from its first line to its last: the angles between the derivatives at the nodes
    /// and the middles of the cells, each the smaller one, summed. Unlike the angle of a motion it is not reduced to a
    /// half turn either way: e.g. the angle by which a band laid flat turns once around, which picks the twist of the
    /// motion once around ([`pm_numerics::Twist2::of`]).
    ///
    /// # Preconditions
    /// The derivative along `axis` does not vanish on the line and turns by less than half a turn over half a cell.
    ///
    /// # Cost
    /// Two evaluations per cell along the line.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineMap;
    /// use pm_numerics::Vec2;
    ///
    /// // A straight map does not turn.
    /// let map = SplineMap::through(&[0.0, 1.0, 2.0], &[0.0, 1.0], None, |p| Vec2::new(3.0 * p.x, p.y)).grid_map();
    /// assert!(map.turning(0, 0.5).abs() < 1e-15);
    /// ```
    pub fn turning(&self, axis: usize, across: f64) -> f64 {
        let lines = if axis == 0 { &self.us } else { &self.vs };
        let at = |t: f64| Vec2::ZERO.with_component(axis, t).with_component(1 - axis, across);
        let along = |t: f64| {
            let direction = self.jacobian(at(t))[axis];
            assert!(
                compare_exact(
                    direction.length(),
                    0.0,
                    "a derivative, zero only where the map is singular"
                ) == Ordering::Greater,
                "a map turning along a line has a derivative along it"
            );
            direction
        };
        let mut turned = 0.0;
        let mut before = along(lines[0]);
        for pair in lines.windows(2) {
            for t in [(pair[0] + pair[1]) / 2.0, pair[1]] {
                let next = along(t);
                turned += atan2(before.cross(next), before.dot(next));
                before = next;
            }
        }
        turned
    }

    /// `uv` brought onto the grid: each coordinate in a direction in which the grid does not close clamped to its
    /// lines.
    fn clamped(&self, uv: Vec2) -> Vec2 {
        let closing = self.period.map(|(axis, _, _)| axis);
        let onto = |axis: usize, lines: &[f64]| {
            let t = uv.component(axis);
            if closing == Some(axis) {
                t
            } else {
                clamp_exact(
                    t,
                    lines[0],
                    lines[lines.len() - 1],
                    "a parameter brought onto the lines of the grid",
                )
            }
        };
        Vec2::new(onto(0, &self.us), onto(1, &self.vs))
    }

    /// True if `uv` lies on the grid, in a closing direction in any of its copies.
    pub fn holds(&self, uv: Vec2) -> bool {
        let (reduced, _) = self.reduced(uv);
        let within = |lines: &[f64], t: f64| {
            let (lo, hi) = (lines[0], lines[lines.len() - 1]);
            compare_exact(t, lo, "parameters against the lines of the grid") != Ordering::Less
                && compare_exact(t, hi, "parameters against the lines of the grid") != Ordering::Greater
                || same_parameter(t, lo)
                || same_parameter(t, hi)
        };
        within(&self.us, reduced.x) && within(&self.vs, reduced.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A grid over [0, 2] × [0, 1] with 2 by 1 cells whose nodes take the map (u, v) ↦ (u² v, u + v³) and its
    /// derivatives: within one cell a bicubic, so the Hermite map is exact on it.
    fn polynomial() -> GridMap {
        polynomial_on(2, 1)
    }

    /// The map of [`polynomial`] on `nu` by `nv` equal cells over [0, 2] × [0, 1].
    fn polynomial_on(nu: usize, nv: usize) -> GridMap {
        let f = |u: f64, v: f64| {
            GridNode::of([
                Vec2::new(u * u * v, u + v * v * v),
                Vec2::new(2.0 * u * v, 1.0),
                Vec2::new(u * u, 3.0 * v * v),
                Vec2::new(2.0 * u, 0.0),
            ])
        };
        let lines = |n: usize, width: f64| -> Vec<f64> { (0..=n).map(|k| width * k as f64 / n as f64).collect() };
        let (us, vs) = (lines(nu, 2.0), lines(nv, 1.0));
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| f(u, v))).collect();
        GridMap::new(us, vs, nodes, None)
    }

    #[test]
    fn a_bicubic_is_taken_exactly_with_its_derivatives() {
        let map = polynomial();
        for &(u, v) in &[(0.3, 0.7), (1.5, 0.2), (1.0, 0.5), (2.0, 1.0)] {
            let [p, du, dv, duv] = map.derivatives(Vec2::new(u, v));
            assert!(
                (p - Vec2::new(u * u * v, u + v * v * v)).length() < 1e-12,
                "{p:?} at {u}, {v}"
            );
            assert!((du - Vec2::new(2.0 * u * v, 1.0)).length() < 1e-12);
            assert!((dv - Vec2::new(u * u, 3.0 * v * v)).length() < 1e-12);
            assert!((duv - Vec2::new(2.0 * u, 0.0)).length() < 1e-12);
            assert_eq!(map.jacobian(Vec2::new(u, v)), [du, dv]);
        }
    }

    #[test]
    fn the_parameters_of_a_point_are_found_where_the_map_is_regular() {
        let map = polynomial();
        let uv = Vec2::new(1.2, 0.6);
        let found = map
            .parameters(map.point(uv), Vec2::new(1.0, 0.5))
            .expect("regular there");
        assert!((found - uv).length() < 1e-6);
        assert!(map.holds(uv) && !map.holds(Vec2::new(2.5, 0.5)));
    }

    #[test]
    fn the_second_derivatives_of_a_bicubic_are_taken_exactly_and_turn_across_the_period() {
        // (u, v) ↦ (u² v, u + v³): by u twice (2v, 0), by u and v (2u, 0), by v twice (0, 6v).
        let map = polynomial();
        for &(u, v) in &[(0.3, 0.7), (1.5, 0.2), (1.0, 0.5)] {
            let [uu, uv, vv] = map.second_derivatives(Vec2::new(u, v));
            assert!((uu - Vec2::new(2.0 * v, 0.0)).length() < 1e-12, "{uu:?} at {u}, {v}");
            assert!((uv - Vec2::new(2.0 * u, 0.0)).length() < 1e-12, "{uv:?} at {u}, {v}");
            assert!((vv - Vec2::new(0.0, 6.0 * v)).length() < 1e-12, "{vv:?} at {u}, {v}");
            assert!(uv.coincides(map.derivatives(Vec2::new(u, v))[3], 1e-12));
        }
        // On a map whose copies turn by a quarter, the second derivatives of the next period are those turned.
        let node = |u: f64, v: f64| {
            GridNode::of([
                Vec2::new(1.5 * u, v + u * v),
                Vec2::new(1.5, v),
                Vec2::new(0.0, 1.0 + u),
                Vec2::Y,
            ])
        };
        let (us, vs) = (vec![0.0, 1.0, 2.0], vec![0.0, 1.0]);
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| node(u, v))).collect();
        let turn = Motion2::new(std::f64::consts::FRAC_PI_2, Vec2::ZERO);
        let map = GridMap::new(us, vs, nodes, Some((0, 2.0, turn)));
        let (main, next) = (
            map.second_derivatives(Vec2::new(0.5, 0.5)),
            map.second_derivatives(Vec2::new(2.5, 0.5)),
        );
        for (a, b) in main.iter().zip(&next) {
            assert!(b.coincides(turn.apply_vector(*a), 1e-12));
        }
    }

    #[test]
    fn across_the_period_the_map_moves_once_around() {
        // A strip over one period 2 in u that moves by 3 along x once around.
        let node = |u: f64, v: f64| GridNode::of([Vec2::new(1.5 * u, v), Vec2::new(1.5, 0.0), Vec2::Y, Vec2::ZERO]);
        let (us, vs) = (vec![0.0, 1.0, 2.0], vec![0.0, 1.0]);
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| node(u, v))).collect();
        let map = GridMap::new(us, vs, nodes, Some((0, 2.0, Motion2::translation(Vec2::new(3.0, 0.0)))));
        let at = map.point(Vec2::new(2.5, 0.5));
        assert!((at - Vec2::new(3.75, 0.5)).length() < 1e-12, "{at:?}");
        assert_eq!(map.reduced(Vec2::new(2.5, 0.5)).1, 1);
    }

    #[test]
    fn the_turning_of_an_arc_is_its_whole_angle_beyond_a_half_turn() {
        // (u, v) ↦ (1 + v) (cos u, sin u) over u in [0, 5]: the derivative along u turns by 5, along v not at all.
        let node = |u: f64, v: f64| {
            let (s, c) = pm_numerics::sin_cos(u);
            GridNode::of([
                Vec2::new(c, s) * (1.0 + v),
                Vec2::new(-s, c) * (1.0 + v),
                Vec2::new(c, s),
                Vec2::new(-s, c),
            ])
        };
        let us: Vec<f64> = (0..=10).map(|k| 0.5 * f64::from(k)).collect();
        let vs = vec![0.0, 1.0];
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| node(u, v))).collect();
        let map = GridMap::new(us, vs, nodes, None);
        assert!((map.turning(0, 0.5) - 5.0).abs() < 1e-9);
        assert!(map.turning(1, 2.0).abs() < 1e-12);
        // Mirrored, the arc turns the other way.
        let mirrored = |n: &GridNode| GridNode::of(n.data().map(|d| Vec2::new(d.x, -d.y)));
        let other = GridMap::new(
            map.us().to_vec(),
            map.vs().to_vec(),
            map.nodes().iter().map(mirrored).collect(),
            None,
        );
        assert!((other.turning(0, 0.5) + 5.0).abs() < 1e-9);
    }

    #[test]
    fn inverse_at_a_collapsed_rim_does_not_jump_to_a_remote_turn() {
        // Four quarter turns. At the inner rim the angular derivative is
        // below the inverse resolution. Dividing by it for the point on +y
        // would step a whole number of periods plus one quarter turn.
        const TURNS: f64 = 1.0 / (FIT_ACCURACY / TENTH) * TENTH;
        const INNER: f64 = 1.0 / (4.0 * TURNS + 1.0);
        let mut nodes = Vec::new();
        for radial in [Vec2::X, Vec2::Y, -Vec2::X, -Vec2::Y, Vec2::X] {
            let tangent = radial.perpendicular();
            for radius in [INNER, 1.0] {
                nodes.push(GridNode::of([radial * radius, tangent * radius, radial, tangent]));
            }
        }
        let map = GridMap::new(
            vec![0.0, 1.0, 2.0, 3.0, 4.0],
            vec![INNER, 1.0],
            nodes,
            Some((0, 4.0, Motion2::IDENTITY)),
        );
        let at = map
            .parameters(Vec2::Y, Vec2::new(0.0, INNER))
            .expect("a regular outer node");
        assert!(at.coincides(Vec2::new(1.0, 1.0), FIT_ACCURACY), "{at:?}");
        let inner = Vec2::new(0.0, INNER);
        assert_eq!(map.parameters(map.point(inner), inner), Some(inner));
    }

    #[test]
    fn a_collapsed_node_nearest_the_target_cannot_start_the_inverse() {
        // (u,v) maps to (uv,v). Every node along the bottom has the same
        // image and neither can start Newton for a point just above it.
        let mut nodes = Vec::new();
        for u in [0.0, 1.0] {
            for v in [0.0, 1.0] {
                nodes.push(GridNode::of([
                    Vec2::new(u * v, v),
                    Vec2::X * v,
                    Vec2::new(u, 1.0),
                    Vec2::X,
                ]));
            }
        }
        let map = GridMap::new(vec![0.0, 1.0], vec![0.0, 1.0], nodes, None);
        let target = Vec2::new(0.5, 0.25);
        let uv = map
            .parameters(map.point(target), Vec2::ZERO)
            .expect("a regular point near the collapsed rim");
        assert!(uv.coincides(target, FIT_ACCURACY));
        assert_eq!(map.parameters(Vec2::ZERO, Vec2::ZERO), Some(Vec2::ZERO));
    }

    #[test]
    fn newton_stopped_at_the_edge_of_a_narrow_map_reaches_a_point_inside() {
        // (u, v) ↦ (60 u, v / 60 + u²): sixty times longer along u than across, and bent, so that from a node at the
        // edge a plain step of Newton across overshoots the grid.
        let node = |u: f64, v: f64| {
            GridNode::of([
                Vec2::new(60.0 * u, v / 60.0 + u * u),
                Vec2::new(60.0, 2.0 * u),
                Vec2::new(0.0, 1.0 / 60.0),
                Vec2::ZERO,
            ])
        };
        let us: Vec<f64> = (0..=20).map(|k| 0.1 * f64::from(k)).collect();
        let vs = vec![-1.0, -0.5, 0.0, 0.5, 1.0];
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| node(u, v))).collect();
        let map = GridMap::new(us, vs, nodes, None);
        let target = Vec2::new(1.234, 0.9);
        let p = map.point(target);
        let found = map
            .parameters(p, Vec2::new(0.1, -1.0))
            .expect("a point inside is reached");
        assert!(found.coincides(target, 1e-6), "{found:?}");
        // A point beyond the grid has no parameters on it.
        assert!(map.parameters(Vec2::new(60.0, 3.0), Vec2::new(1.0, 0.0)).is_none());
    }
}
