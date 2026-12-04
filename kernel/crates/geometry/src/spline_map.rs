//! A bicubic B-spline map of a box of a parameter plane into a plane, clamped at the sides of the box: C2 across its
//! knot lines, linear in its control points. E.g. the unknowns of the map of least strain of a Face that cannot be
//! unrolled, two per control point. On every knot span it is one bicubic, so it is exactly the Hermite map on the grid
//! of its knot lines ([`SplineMap::grid_map`]), in which it is evaluated, inverted and proven not to fold. Halving knot
//! spans keeps the map ([`SplineMap::refined_lines`]).

use pm_numerics::Vec2;

use crate::grid_map::{GridMap, GridNode};
use crate::knots::{KnotVector, insert_knot};

/// The degree of a spline map in each direction: cubic, the lowest whose Jacobian is C1 and whose strain, a quadratic
/// of the Jacobian, is smooth across the knot lines up to its first derivatives.
pub const SPLINE_MAP_DEGREE: usize = 3;

/// The control points a point of a spline map depends on in each direction: the degree and one.
const SUPPORT: usize = SPLINE_MAP_DEGREE + 1;

/// How the point and the derivatives of a [`SplineMap`] at a parameter point depend on its control points:
/// `values[a][b][w]` is the weight of the control point (first.0 + a, first.1 + b) in the point (w = 0), the
/// derivative by u (1), by v (2), by u and v (3), the second by u (4) and the second by v (5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplineWeights {
    /// The first control point that acts, by its indices in u and v.
    pub first: (usize, usize),
    /// The weights, by the offset of the control point in u and in v, and the derivative.
    pub values: [[[f64; 6]; SUPPORT]; SUPPORT],
}

/// A bicubic B-spline map (module doc).
///
/// Invariant: both knot vectors are open, cubic and clamped (the first and the last knot four times, every other once);
/// `points` holds one control point per pair of indices, row by row in v ([`SplineMap::index`]). Established by
/// [`SplineMap::on_lines`] and kept by [`SplineMap::refined_lines`] and [`SplineMap::with_points`].
///
/// # Cost
/// 16 bytes per control point, about one per node of its grid, and the knots.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineMap {
    u: KnotVector,
    v: KnotVector,
    points: Vec<Vec2>,
}

/// The clamped cubic knots on the lines `lines`: the first and the last four times, every other once.
fn clamped(lines: &[f64]) -> Vec<f64> {
    let (first, last) = (lines[0], lines[lines.len() - 1]);
    let mut knots = vec![first; SPLINE_MAP_DEGREE];
    knots.extend_from_slice(lines);
    knots.extend(std::iter::repeat_n(last, SPLINE_MAP_DEGREE));
    knots
}

/// The Greville abscissae of `knots` (cubic): per control point the mean of the three knots after its first one, where
/// it acts most.
fn greville(knots: &[f64]) -> Vec<f64> {
    (0..knots.len() - SUPPORT)
        .map(|i| (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0)
        .collect()
}

impl SplineMap {
    /// The spline map whose knot spans are the cells of the lines `us` and `vs`, its control points those of `at`
    /// at the Greville abscissae (Schoenberg's quasi-interpolation): within the square of the size of a cell of `at`,
    /// and exact for a linear one. E.g. the start of a solve from a map known on the grid.
    ///
    /// # Preconditions
    /// The lines strictly increasing, at least two each.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineMap;
    /// use pm_numerics::Vec2;
    ///
    /// // A linear map is taken exactly.
    /// let map = SplineMap::on_lines(&[0.0, 1.0, 2.0], &[0.0, 1.0], |p| Vec2::new(2.0 * p.x + p.y, p.y));
    /// assert!((map.point(Vec2::new(1.5, 0.25)) - Vec2::new(3.25, 0.25)).length() < 1e-12);
    /// ```
    pub fn on_lines(us: &[f64], vs: &[f64], at: impl Fn(Vec2) -> Vec2) -> SplineMap {
        let (ku, kv) = (clamped(us), clamped(vs));
        let (gu, gv) = (greville(&ku), greville(&kv));
        let points = gu
            .iter()
            .flat_map(|&u| gv.iter().map(move |&v| Vec2::new(u, v)))
            .map(at)
            .collect();
        SplineMap {
            u: KnotVector::new(SPLINE_MAP_DEGREE, ku, false).expect("clamped cubic knots on increasing lines"),
            v: KnotVector::new(SPLINE_MAP_DEGREE, kv, false).expect("clamped cubic knots on increasing lines"),
            points,
        }
    }

    /// The control points in u and in v.
    pub fn count(&self) -> (usize, usize) {
        (self.u.count(), self.v.count())
    }

    /// The index of the control point (i, j) in [`SplineMap::points`].
    pub fn index(&self, i: usize, j: usize) -> usize {
        i * self.v.count() + j
    }

    /// The control points, row by row in v.
    pub fn points(&self) -> &[Vec2] {
        &self.points
    }

    /// The same knots with the control points `points`, in the order of [`SplineMap::points`].
    ///
    /// # Preconditions
    /// One point per control point of this map.
    pub fn with_points(&self, points: Vec<Vec2>) -> SplineMap {
        assert_eq!(points.len(), self.points.len(), "one point per control point");
        SplineMap { points, ..self.clone() }
    }

    /// The knot lines in u: the distinct knots.
    pub fn us(&self) -> Vec<f64> {
        let k = self.u.knots();
        k[SPLINE_MAP_DEGREE..k.len() - SPLINE_MAP_DEGREE].to_vec()
    }

    /// The knot lines in v: the distinct knots.
    pub fn vs(&self) -> Vec<f64> {
        let k = self.v.knots();
        k[SPLINE_MAP_DEGREE..k.len() - SPLINE_MAP_DEGREE].to_vec()
    }

    /// How the map at `uv` depends on its control points ([`SplineWeights`]).
    ///
    /// # Preconditions
    /// `uv` lies in the box of the map, within the parameter resolution.
    ///
    /// # Cost
    /// Two bases with their second derivatives, O(1).
    pub fn weights(&self, uv: Vec2) -> SplineWeights {
        let (bu, bv) = (self.u.basis(uv.x, 2), self.v.basis(uv.y, 2));
        let mut values = [[[0.0; 6]; SUPPORT]; SUPPORT];
        for (a, row) in values.iter_mut().enumerate() {
            let fu = [bu.at(0, a), bu.at(1, a), bu.at(2, a)];
            for (b, slot) in row.iter_mut().enumerate() {
                let fv = [bv.at(0, b), bv.at(1, b), bv.at(2, b)];
                *slot = [
                    fu[0] * fv[0],
                    fu[1] * fv[0],
                    fu[0] * fv[1],
                    fu[1] * fv[1],
                    fu[2] * fv[0],
                    fu[0] * fv[2],
                ];
            }
        }
        let first = |b: isize| usize::try_from(b).expect("a clamped spline has no control point before its first");
        SplineWeights {
            first: (first(bu.first()), first(bv.first())),
            values,
        }
    }

    /// The point of the map at `uv` and its derivatives by u, by v and by u and v.
    ///
    /// # Preconditions
    /// As for [`SplineMap::weights`].
    pub fn derivatives(&self, uv: Vec2) -> [Vec2; 4] {
        let w = self.weights(uv);
        let mut found = [Vec2::ZERO; 4];
        for (a, row) in w.values.iter().enumerate() {
            for (b, weights) in row.iter().enumerate() {
                let p = self.points[self.index(w.first.0 + a, w.first.1 + b)];
                for (slot, weight) in found.iter_mut().zip(weights) {
                    *slot = *slot + p * *weight;
                }
            }
        }
        found
    }

    /// The point of the map at `uv`.
    ///
    /// # Preconditions
    /// As for [`SplineMap::weights`].
    pub fn point(&self, uv: Vec2) -> Vec2 {
        self.derivatives(uv)[0]
    }

    /// The third derivatives of the map by u and by v at `uv`: constant along their direction within a knot span, they
    /// jump across a knot line by about the width of the span times the fourth derivative of what the map resolves
    /// there.
    ///
    /// # Preconditions
    /// As for [`SplineMap::weights`].
    ///
    /// # Cost
    /// Two bases with their third derivatives.
    pub fn third_derivatives(&self, uv: Vec2) -> (Vec2, Vec2) {
        let (bu, bv) = (
            self.u.basis(uv.x, SPLINE_MAP_DEGREE),
            self.v.basis(uv.y, SPLINE_MAP_DEGREE),
        );
        let first = |b: isize| usize::try_from(b).expect("a clamped spline has no control point before its first");
        let (i0, j0) = (first(bu.first()), first(bv.first()));
        let (mut uuu, mut vvv) = (Vec2::ZERO, Vec2::ZERO);
        for a in 0..SUPPORT {
            for b in 0..SUPPORT {
                let p = self.points[self.index(i0 + a, j0 + b)];
                uuu = uuu + p * (bu.at(SPLINE_MAP_DEGREE, a) * bv.at(0, b));
                vvv = vvv + p * (bu.at(0, a) * bv.at(SPLINE_MAP_DEGREE, b));
            }
        }
        (uuu, vvv)
    }

    /// The same map as the Hermite map on the grid of its knot lines: per node the point and the derivatives there.
    /// Exact, since the map is one bicubic per knot span.
    ///
    /// # Cost
    /// An evaluation per node.
    pub fn grid_map(&self) -> GridMap {
        let (us, vs) = (self.us(), self.vs());
        let nodes = us
            .iter()
            .flat_map(|&u| vs.iter().map(move |&v| Vec2::new(u, v)))
            .map(|uv| GridNode::of(self.derivatives(uv)))
            .collect();
        GridMap::new(us, vs, nodes, None)
    }

    /// The same map with the knot spans `columns` halved in u and `rows` in v (span k lies between the knot lines k and
    /// k + 1): each gains the knot at its middle ([`insert_knot`]).
    ///
    /// # Preconditions
    /// One flag per knot span in u and in v.
    ///
    /// # Cost
    /// Per new knot O(control points) for the insertion.
    pub fn refined_lines(&self, columns: &[bool], rows: &[bool]) -> SplineMap {
        let (us, vs) = (self.us(), self.vs());
        assert!(
            columns.len() == us.len() - 1 && rows.len() == vs.len() - 1,
            "a flag per knot span"
        );
        let (nu, nv) = self.count();
        let middles = |lines: &[f64], flags: &[bool]| -> Vec<f64> {
            lines
                .windows(2)
                .zip(flags)
                .filter(|(_, halved)| **halved)
                .map(|(w, _)| (w[0] + w[1]) / 2.0)
                .collect()
        };
        // Along u: one line of control points per index in v.
        let mut ku = self.u.knots().to_vec();
        let mut along_u: Vec<Vec<(Vec2, f64)>> = (0..nv)
            .map(|j| (0..nu).map(|i| (self.points[self.index(i, j)], 1.0)).collect())
            .collect();
        for u in middles(&us, columns) {
            insert_knot(SPLINE_MAP_DEGREE, &mut ku, &mut along_u, u);
        }
        let nu = along_u[0].len();
        // Along v: one line per index in u.
        let mut kv = self.v.knots().to_vec();
        let mut along_v: Vec<Vec<(Vec2, f64)>> = (0..nu).map(|i| (0..nv).map(|j| along_u[j][i]).collect()).collect();
        for v in middles(&vs, rows) {
            insert_knot(SPLINE_MAP_DEGREE, &mut kv, &mut along_v, v);
        }
        SplineMap {
            u: KnotVector::new(SPLINE_MAP_DEGREE, ku, false).expect("knots inserted at the middles of spans"),
            v: KnotVector::new(SPLINE_MAP_DEGREE, kv, false).expect("knots inserted at the middles of spans"),
            points: along_v.into_iter().flatten().map(|(p, _)| p).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A map that is no polynomial: its spline is one in general.
    fn curved(p: Vec2) -> Vec2 {
        Vec2::new(p.x + 0.1 * (p.y * p.y), p.y + 0.2 * p.x * p.y)
    }

    fn spline() -> SplineMap {
        SplineMap::on_lines(&[0.0, 0.5, 1.0, 2.0], &[0.0, 1.0, 1.5], curved)
    }

    #[test]
    fn the_weights_and_the_derivatives_are_those_of_the_control_points() {
        let map = spline();
        assert_eq!(map.count(), (6, 5), "two more control points than lines");
        let uv = Vec2::new(0.7, 1.2);
        let w = map.weights(uv);
        // Moving one control point by d moves the point and each derivative by its weight times d.
        let d = Vec2::new(0.3, -0.2);
        let before = map.derivatives(uv);
        for a in 0..SUPPORT {
            for b in 0..SUPPORT {
                let mut points = map.points().to_vec();
                let at = map.index(w.first.0 + a, w.first.1 + b);
                points[at] = points[at] + d;
                let after = map.with_points(points).derivatives(uv);
                for k in 0..4 {
                    assert!((after[k] - before[k] - d * w.values[a][b][k]).length() < 1e-12);
                }
            }
        }
        // The second derivatives against differences of the first.
        let h = 1e-6;
        let du = |t: f64| map.derivatives(Vec2::new(t, uv.y))[1];
        let dv = |t: f64| map.derivatives(Vec2::new(uv.x, t))[2];
        let (mut uu, mut vv) = (Vec2::ZERO, Vec2::ZERO);
        for a in 0..SUPPORT {
            for b in 0..SUPPORT {
                let p = map.points()[map.index(w.first.0 + a, w.first.1 + b)];
                uu = uu + p * w.values[a][b][4];
                vv = vv + p * w.values[a][b][5];
            }
        }
        assert!((uu - (du(uv.x + h) - du(uv.x - h)) * (0.5 / h)).length() < 1e-6);
        assert!((vv - (dv(uv.y + h) - dv(uv.y - h)) * (0.5 / h)).length() < 1e-6);
    }

    #[test]
    fn the_third_derivatives_are_those_of_the_second_by_differences() {
        let map = spline();
        let uv = Vec2::new(0.7, 1.2);
        let h = 1e-6;
        let second = |p: Vec2| {
            let w = map.weights(p);
            let (mut uu, mut vv) = (Vec2::ZERO, Vec2::ZERO);
            for a in 0..SUPPORT {
                for b in 0..SUPPORT {
                    let q = map.points()[map.index(w.first.0 + a, w.first.1 + b)];
                    uu = uu + q * w.values[a][b][4];
                    vv = vv + q * w.values[a][b][5];
                }
            }
            (uu, vv)
        };
        let (uuu, vvv) = map.third_derivatives(uv);
        let by_u = (second(uv + Vec2::new(h, 0.0)).0 - second(uv - Vec2::new(h, 0.0)).0) * (0.5 / h);
        let by_v = (second(uv + Vec2::new(0.0, h)).1 - second(uv - Vec2::new(0.0, h)).1) * (0.5 / h);
        assert!((uuu - by_u).length() < 1e-5 && (vvv - by_v).length() < 1e-5);
    }

    #[test]
    fn the_grid_map_of_the_knot_lines_is_the_same_map() {
        let map = spline();
        let grid = map.grid_map();
        assert_eq!(
            (grid.us(), grid.vs()),
            (&[0.0, 0.5, 1.0, 2.0][..], &[0.0, 1.0, 1.5][..])
        );
        for &(u, v) in &[(0.1, 0.2), (0.7, 1.2), (1.9, 1.45), (1.0, 1.0)] {
            let uv = Vec2::new(u, v);
            for (a, b) in map.derivatives(uv).iter().zip(grid.derivatives(uv)) {
                assert!((*a - b).length() < 1e-12, "at {uv:?}");
            }
        }
    }

    #[test]
    fn halving_spans_keeps_the_map() {
        let map = spline();
        let finer = map.refined_lines(&[false, true, true], &[true, false]);
        assert_eq!(finer.us(), vec![0.0, 0.5, 0.75, 1.0, 1.5, 2.0]);
        assert_eq!(finer.vs(), vec![0.0, 0.5, 1.0, 1.5]);
        assert_eq!(finer.count(), (8, 6), "two more control points than lines");
        for &(u, v) in &[(0.1, 0.2), (0.7, 1.2), (1.9, 1.45)] {
            let uv = Vec2::new(u, v);
            assert!((finer.point(uv) - map.point(uv)).length() < 1e-12);
        }
        assert_eq!(map.refined_lines(&[false; 3], &[false; 2]), map);
    }

    #[test]
    fn the_quasi_interpolation_of_a_smooth_map_is_close_and_a_linear_one_exact() {
        // Within the square of the size of a cell: a hundredth of a cell of a tenth.
        let lines: Vec<f64> = (0..=10).map(|k| f64::from(k) / 10.0).collect();
        let map = SplineMap::on_lines(&lines, &lines, curved);
        for &(u, v) in &[(0.13, 0.27), (0.55, 0.91)] {
            let uv = Vec2::new(u, v);
            assert!((map.point(uv) - curved(uv)).length() < 0.01, "at {uv:?}");
        }
    }
}
