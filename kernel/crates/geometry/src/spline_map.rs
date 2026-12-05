//! A bicubic B-spline map of a box of a parameter plane into a plane, clamped at the sides of the box: C2 across its
//! knot lines, linear in its control points. E.g. the unknowns of the map of least strain of a Face that cannot be
//! unrolled, two per control point. Along one axis it may be periodic instead: its knots one period, its control points
//! running around, C2 across the end of the period too, e.g. the map Ψ of a Face that winds around its surface. On
//! every knot span it is one bicubic, so it is exactly the Hermite map on the grid of its knot lines
//! ([`SplineMap::grid_map`]), in which it is evaluated, inverted and proven not to fold. Halving knot spans keeps the
//! map ([`SplineMap::refined_lines`]).

use pm_numerics::Vec2;

use crate::grid_map::{GridMap, GridNode};
use crate::interpolation::{CubicEnds, free_end_slopes, spline_points};
use crate::knots::{KnotVector, insert_knot, insert_periodic_knot};

/// The degree of a spline map in each direction: cubic, the lowest whose Jacobian is C1 and whose strain, a quadratic
/// of the Jacobian, is smooth across the knot lines up to its first derivatives.
pub const SPLINE_MAP_DEGREE: usize = 3;

/// The control points a point of a spline map depends on in each direction: the degree and one.
pub const SPLINE_MAP_SUPPORT: usize = SPLINE_MAP_DEGREE + 1;

/// How the point and the derivatives of a [`SplineMap`] at a parameter point depend on its control points: the
/// weight of the control point (first.0 + a, first.1 + b) is the product of the weights of its basis functions in u
/// and in v ([`SplineWeights::at`]).
///
/// Invariant: `along_u[a]` holds the basis function of offset a in u at the point with its first and second derivative,
/// `along_v[b]` likewise in v. Established by [`SplineMap::weights`].
///
/// # Cost
/// 208 bytes: the two bases, not their 96 products.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplineWeights {
    /// The first control point that acts, by its indices in u and v.
    pub first: (usize, usize),
    along_u: [[f64; 3]; SPLINE_MAP_SUPPORT],
    along_v: [[f64; 3]; SPLINE_MAP_SUPPORT],
}

impl SplineWeights {
    /// The weights of the control point at the offset (`a`, `b`) from the first in the point (0), the derivative by u
    /// (1), by v (2), by u and v (3), the second by u (4) and the second by v (5).
    ///
    /// # Preconditions
    /// `a` and `b` are below [`SPLINE_MAP_SUPPORT`].
    ///
    /// # Cost
    /// Six multiplications.
    pub fn at(&self, a: usize, b: usize) -> [f64; 6] {
        let (fu, fv) = (self.along_u[a], self.along_v[b]);
        [
            fu[0] * fv[0],
            fu[1] * fv[0],
            fu[0] * fv[1],
            fu[1] * fv[1],
            fu[2] * fv[0],
            fu[0] * fv[2],
        ]
    }
}

/// A bicubic B-spline map (module doc).
///
/// Invariant: both knot vectors are cubic with every knot once; each is open and clamped (the first and the last knot
/// four times), or periodic over one period with at least four spans, at most one of them periodic; `points` holds one
/// control point per pair of indices, row by row in v ([`SplineMap::index`]). Established by [`SplineMap::through`]
/// and kept by [`SplineMap::refined_lines`] and [`SplineMap::with_points`].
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

/// The cubic knots on the lines `lines`, periodic over them as one period if `periodic`, else clamped.
fn knots_on(lines: &[f64], periodic: bool) -> KnotVector {
    let knots = if periodic { lines.to_vec() } else { clamped(lines) };
    KnotVector::new(SPLINE_MAP_DEGREE, knots, periodic)
        .expect("cubic knots on increasing lines, a period of at least four spans")
}

/// The knot lines of `knots`: periodic its knots, clamped without the repeated ends.
fn lines_of(knots: &KnotVector) -> Vec<f64> {
    let k = knots.knots();
    if knots.is_periodic() {
        k.to_vec()
    } else {
        k[SPLINE_MAP_DEGREE..k.len() - SPLINE_MAP_DEGREE].to_vec()
    }
}

/// The index of the first control point of `basis` in a direction of `count` control points: along a periodic one
/// taken around the period.
fn first_of(basis: &crate::knots::Basis, count: usize) -> usize {
    usize::try_from(basis.first().rem_euclid(count as isize)).expect("an index taken around a period is not negative")
}

impl SplineMap {
    /// The spline map whose knot spans are the cells of the lines `us` and `vs`, periodic along the axis `periodic`
    /// (0 for u, 1 for v) with its lines there one period, through `at`: the bicubic spline that takes the points of
    /// `at` at every node of the lines, and nothing else of it. Along a direction that is not periodic its third
    /// derivative is continuous across the second and the second to last line (the spline without a knot there);
    /// line by line in u, then in v through the control points. It keeps a smooth `at` within the fourth power of the
    /// size of a cell, and is `at` where that is one bicubic. E.g. the start of a solve from a map whose points are
    /// known on a grid.
    ///
    /// # Parameters
    /// - `us`, `vs`: the knot lines.
    /// - `periodic`: the axis along which the map is periodic, if any.
    /// - `at`: the map to take, asked at the nodes of the lines; along a periodic axis not on the last line, which is
    ///   the first again.
    ///
    /// # Preconditions
    /// The lines strictly increasing, at least two each; along a periodic axis at least five, four spans, and `at`
    /// repeats with the period.
    ///
    /// # Cost
    /// An evaluation of `at` per node; a cubic spline through the nodes of every line in u and of every line of
    /// control points in v, each linear in its nodes.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SplineMap;
    /// use pm_numerics::Vec2;
    ///
    /// // A map that is one bicubic is taken exactly: (u, v) ↦ (u² v, u + v).
    /// let lines = [0.0, 1.0, 2.0, 3.0];
    /// let map = SplineMap::through(&lines, &lines, None, |p| Vec2::new(p.x * p.x * p.y, p.x + p.y));
    /// assert!((map.point(Vec2::new(1.5, 0.25)) - Vec2::new(0.5625, 1.75)).length() < 1e-12);
    /// // Periodic in u over [0, 4], with a map that does not depend on u: it repeats beyond the period.
    /// let ring = SplineMap::through(&[0.0, 1.0, 2.0, 3.0, 4.0], &[0.0, 1.0], Some(0), |p| Vec2::new(p.y, 1.0));
    /// assert!((ring.point(Vec2::new(5.5, 0.5)) - Vec2::new(0.5, 1.0)).length() < 1e-12);
    /// ```
    pub fn through(us: &[f64], vs: &[f64], periodic: Option<usize>, at: impl Fn(Vec2) -> Vec2) -> SplineMap {
        let (around_u, around_v) = (periodic == Some(0), periodic == Some(1));
        let (u, v) = (knots_on(us, around_u), knots_on(vs, around_v));
        // The nodes that carry points: along a periodic axis the last line is the first again.
        let (nu, nv) = (us.len() - usize::from(around_u), vs.len() - usize::from(around_v));
        // The control points of the spline through `values` at the nodes of `lines` on `knots`.
        let line = |knots: &KnotVector, lines: &[f64], values: &[Vec2]| -> Vec<Vec2> {
            let ends = if knots.is_periodic() {
                CubicEnds::Closed
            } else {
                let [first, last] = free_end_slopes(lines, values);
                CubicEnds::Open([Some(first), Some(last)])
            };
            spline_points(knots, lines, values, ends)
        };
        // Along u, through the nodes of every line in v.
        let along_u: Vec<Vec<Vec2>> = vs[..nv]
            .iter()
            .map(|&t| {
                let values: Vec<Vec2> = us[..nu].iter().map(|&s| at(Vec2::new(s, t))).collect();
                line(&u, us, &values)
            })
            .collect();
        // Along v, per control point in u, through its values on those lines.
        let points = (0..u.count())
            .flat_map(|a| {
                let values: Vec<Vec2> = along_u.iter().map(|points| points[a]).collect();
                line(&v, vs, &values)
            })
            .collect();
        SplineMap { u, v, points }
    }

    /// The axis along which the map is periodic, 0 for u and 1 for v, if any.
    pub fn periodic(&self) -> Option<usize> {
        if self.u.is_periodic() {
            Some(0)
        } else if self.v.is_periodic() {
            Some(1)
        } else {
            None
        }
    }

    /// The control points in u and in v.
    pub fn count(&self) -> (usize, usize) {
        (self.u.count(), self.v.count())
    }

    /// The index of the control point (i, j) in [`SplineMap::points`]; along a periodic axis that of the index taken
    /// around the period, so that the control points after the last are the first again.
    pub fn index(&self, i: usize, j: usize) -> usize {
        let (nu, nv) = self.count();
        let around = |k: usize, n: usize, periodic: bool| if periodic { k % n } else { k };
        around(i, nu, self.u.is_periodic()) * nv + around(j, nv, self.v.is_periodic())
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

    /// The knot lines in u: the distinct knots; along a periodic axis one period, its end included.
    pub fn us(&self) -> Vec<f64> {
        lines_of(&self.u)
    }

    /// The knot lines in v: the distinct knots; along a periodic axis one period, its end included.
    pub fn vs(&self) -> Vec<f64> {
        lines_of(&self.v)
    }

    /// How the map at `uv` depends on its control points ([`SplineWeights`]).
    ///
    /// # Preconditions
    /// `uv` lies in the box of the map, within the parameter resolution.
    ///
    /// # Cost
    /// Two bases with their second derivatives, O(1).
    pub fn weights(&self, uv: Vec2) -> SplineWeights {
        let (bu, bv) = (
            self.u.basis(self.u.reduce(uv.x), 2),
            self.v.basis(self.v.reduce(uv.y), 2),
        );
        let (nu, nv) = self.count();
        SplineWeights {
            first: (first_of(&bu, nu), first_of(&bv, nv)),
            along_u: std::array::from_fn(|a| [bu.at(0, a), bu.at(1, a), bu.at(2, a)]),
            along_v: std::array::from_fn(|b| [bv.at(0, b), bv.at(1, b), bv.at(2, b)]),
        }
    }

    /// The point of the map at `uv` and its derivatives by u, by v and by u and v.
    ///
    /// # Preconditions
    /// As for [`SplineMap::weights`].
    pub fn derivatives(&self, uv: Vec2) -> [Vec2; 4] {
        let w = self.weights(uv);
        let mut found = [Vec2::ZERO; 4];
        for a in 0..SPLINE_MAP_SUPPORT {
            for b in 0..SPLINE_MAP_SUPPORT {
                let p = self.points[self.index(w.first.0 + a, w.first.1 + b)];
                for (slot, weight) in found.iter_mut().zip(w.at(a, b)) {
                    *slot = *slot + p * weight;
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
            self.u.basis(self.u.reduce(uv.x), SPLINE_MAP_DEGREE),
            self.v.basis(self.v.reduce(uv.y), SPLINE_MAP_DEGREE),
        );
        let (nu, nv) = self.count();
        let (i0, j0) = (first_of(&bu, nu), first_of(&bv, nv));
        let (mut uuu, mut vvv) = (Vec2::ZERO, Vec2::ZERO);
        for a in 0..SPLINE_MAP_SUPPORT {
            for b in 0..SPLINE_MAP_SUPPORT {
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
    /// k + 1): each gains the knot at its middle ([`insert_knot`], along a periodic axis [`insert_periodic_knot`]).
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
        let insert = |periodic: bool| if periodic { insert_periodic_knot } else { insert_knot };
        for u in middles(&us, columns) {
            insert(self.u.is_periodic())(SPLINE_MAP_DEGREE, &mut ku, &mut along_u, u);
        }
        let nu = along_u[0].len();
        // Along v: one line per index in u.
        let mut kv = self.v.knots().to_vec();
        let mut along_v: Vec<Vec<(Vec2, f64)>> = (0..nu).map(|i| (0..nv).map(|j| along_u[j][i]).collect()).collect();
        for v in middles(&vs, rows) {
            insert(self.v.is_periodic())(SPLINE_MAP_DEGREE, &mut kv, &mut along_v, v);
        }
        let refined = |knots: Vec<f64>, periodic: bool| {
            KnotVector::new(SPLINE_MAP_DEGREE, knots, periodic).expect("knots inserted at the middles of spans")
        };
        SplineMap {
            u: refined(ku, self.u.is_periodic()),
            v: refined(kv, self.v.is_periodic()),
            points: along_v.into_iter().flatten().map(|(p, _)| p).collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A map that is no bicubic: its spline is another map in general.
    fn curved(p: Vec2) -> Vec2 {
        let (sin, _) = pm_numerics::sin_cos(p.x);
        Vec2::new(sin + 0.1 * (p.y * p.y), p.y + 0.2 * p.x * p.y)
    }

    fn spline() -> SplineMap {
        SplineMap::through(&[0.0, 0.5, 1.0, 2.0], &[0.0, 1.0, 1.5], None, curved)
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
        for a in 0..SPLINE_MAP_SUPPORT {
            for b in 0..SPLINE_MAP_SUPPORT {
                let mut points = map.points().to_vec();
                let at = map.index(w.first.0 + a, w.first.1 + b);
                points[at] = points[at] + d;
                let after = map.with_points(points).derivatives(uv);
                for k in 0..4 {
                    assert!((after[k] - before[k] - d * w.at(a, b)[k]).length() < 1e-12);
                }
            }
        }
        // The second derivatives against differences of the first.
        let h = 1e-6;
        let du = |t: f64| map.derivatives(Vec2::new(t, uv.y))[1];
        let dv = |t: f64| map.derivatives(Vec2::new(uv.x, t))[2];
        let (mut uu, mut vv) = (Vec2::ZERO, Vec2::ZERO);
        for a in 0..SPLINE_MAP_SUPPORT {
            for b in 0..SPLINE_MAP_SUPPORT {
                let p = map.points()[map.index(w.first.0 + a, w.first.1 + b)];
                uu = uu + p * w.at(a, b)[4];
                vv = vv + p * w.at(a, b)[5];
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
            for a in 0..SPLINE_MAP_SUPPORT {
                for b in 0..SPLINE_MAP_SUPPORT {
                    let q = map.points()[map.index(w.first.0 + a, w.first.1 + b)];
                    uu = uu + q * w.at(a, b)[4];
                    vv = vv + q * w.at(a, b)[5];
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
    fn the_spline_through_a_bicubic_is_that_bicubic() {
        // The general case against the special case it must reproduce: a bicubic, on uneven lines.
        let at = |p: Vec2| {
            let (u, v) = (p.x, p.y);
            Vec2::new(u * u * u * v - 2.0 * v * v, u + u * v * v * v)
        };
        let by_u = |p: Vec2| Vec2::new(3.0 * p.x * p.x * p.y, 1.0 + p.y * p.y * p.y);
        let map = SplineMap::through(&[0.0, 0.3, 1.0, 1.2, 2.0], &[-1.0, -0.2, 0.1, 0.5], None, at);
        for &(u, v) in &[(0.0, -1.0), (0.1, -0.7), (0.65, 0.1), (1.9, 0.45), (2.0, 0.5)] {
            let uv = Vec2::new(u, v);
            let found = map.derivatives(uv);
            assert!((found[0] - at(uv)).length() < 1e-11, "at {uv:?}");
            assert!((found[1] - by_u(uv)).length() < 1e-10, "by u at {uv:?}");
        }
    }

    #[test]
    fn the_spline_through_a_map_takes_its_points_at_the_nodes() {
        let map = spline();
        for u in [0.0, 0.5, 1.0, 2.0] {
            for v in [0.0, 1.0, 1.5] {
                let uv = Vec2::new(u, v);
                assert!((map.point(uv) - curved(uv)).length() < 1e-12, "at {uv:?}");
            }
        }
        // Along a period as well, in either direction, also on the last line, which the map is not asked at.
        for axis in 0..2 {
            let map = ring(axis);
            for t in RING_LINES {
                for s in RING_OTHER {
                    let uv = if axis == 0 { Vec2::new(t, s) } else { Vec2::new(s, t) };
                    assert!(
                        (map.point(uv) - ring_at(axis, uv)).length() < 1e-12,
                        "axis {axis} at {uv:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_spline_through_a_line_of_one_point_stays_at_that_point() {
        // A line of nodes that the map takes to one point, as the pole of a surface: its control points are the point.
        let pole = Vec2::new(0.3, -0.7);
        let at = |p: Vec2| if p.y == 1.5 { pole } else { curved(p) };
        let map = SplineMap::through(&[0.0, 0.5, 1.0, 2.0], &[0.0, 1.0, 1.5], None, at);
        let (nu, nv) = map.count();
        for i in 0..nu {
            assert!(
                (map.points()[map.index(i, nv - 1)] - pole).length() < 1e-14,
                "control point {i}"
            );
        }
        assert!((map.point(Vec2::new(0.77, 1.5)) - pole).length() < 1e-14);
    }

    /// The largest distance between the points of the circle of radius 1 about the origin, the angle its parameter in
    /// u, and its spline on `spans` equal spans over three quarters of a turn, at the middles of the spans.
    fn miss_of_an_arc(spans: usize) -> f64 {
        let arc = |p: Vec2| {
            let (sin, cos) = pm_numerics::sin_cos(p.x);
            Vec2::new(cos, sin) * (1.0 + p.y)
        };
        let sweep = 1.5 * std::f64::consts::PI;
        let us: Vec<f64> = (0..=spans).map(|k| sweep * k as f64 / spans as f64).collect();
        let map = SplineMap::through(&us, &[0.0, 1.0], None, arc);
        us.windows(2)
            .map(|pair| {
                let uv = Vec2::new((pair[0] + pair[1]) / 2.0, 0.0);
                (map.point(uv) - arc(uv)).length()
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn the_spline_through_an_arc_keeps_it_within_the_fourth_power_of_its_spans() {
        // Spans of an eighth of a turn miss the arc by a hundredth of its radius; halving the spans lowers the miss by
        // 16.
        let coarse = miss_of_an_arc(6);
        assert!(
            coarse > 5e-3 && coarse < 2e-2,
            "spans of an eighth of a turn miss by {coarse}"
        );
        let (wide, narrow) = (miss_of_an_arc(12), miss_of_an_arc(24));
        assert!(narrow < wide / 14.0 && narrow > wide / 18.0, "{wide} against {narrow}");
    }

    /// A periodic map along `axis` over [0, 3] with five spans, not periodic in itself: a smooth function of the angle
    /// of the period and of the other parameter.
    fn ring(axis: usize) -> SplineMap {
        if axis == 0 {
            SplineMap::through(&RING_LINES, &RING_OTHER, Some(0), |p| ring_at(axis, p))
        } else {
            SplineMap::through(&RING_OTHER, &RING_LINES, Some(1), |p| ring_at(axis, p))
        }
    }

    /// The lines of [`ring`] along its period.
    const RING_LINES: [f64; 6] = [0.0, 0.5, 1.2, 1.8, 2.4, 3.0];

    /// The lines of [`ring`] across its period.
    const RING_OTHER: [f64; 3] = [0.0, 0.4, 1.0];

    /// The map [`ring`] goes through, periodic along `axis`.
    fn ring_at(axis: usize, p: Vec2) -> Vec2 {
        let (t, s) = if axis == 0 { (p.x, p.y) } else { (p.y, p.x) };
        let (sin, cos) = pm_numerics::sin_cos(t * std::f64::consts::TAU / 3.0);
        Vec2::new(cos * (2.0 + s), sin * (2.0 + s) + s * s)
    }

    #[test]
    fn a_periodic_map_repeats_and_is_c2_across_the_end_of_its_period() {
        for axis in [0, 1] {
            let map = ring(axis);
            assert_eq!(map.periodic(), Some(axis));
            let (nu, nv) = map.count();
            assert_eq!(
                if axis == 0 { (nu, nv) } else { (nv, nu) },
                (5, 5),
                "one control point per span around, two more than the lines across"
            );
            let along = |t: f64, s: f64| {
                if axis == 0 { Vec2::new(t, s) } else { Vec2::new(s, t) }
            };
            // A period on, the same point and derivatives.
            for (t, s) in [(0.2, 0.3), (2.9, 0.7), (1.0, 0.0)] {
                let (here, there) = (map.derivatives(along(t, s)), map.derivatives(along(t + 3.0, s)));
                for k in 0..4 {
                    assert!((here[k] - there[k]).length() < 1e-12, "axis {axis} at {t}, {s}: {k}");
                }
            }
            // At the end of the period the second derivative along it is continuous.
            let h = 1e-4;
            let second = |t: f64| {
                let w = map.weights(along(t, 0.5));
                let slot = if axis == 0 { 4 } else { 5 };
                let mut found = Vec2::ZERO;
                for a in 0..SPLINE_MAP_SUPPORT {
                    for b in 0..SPLINE_MAP_SUPPORT {
                        found = found + map.points()[map.index(w.first.0 + a, w.first.1 + b)] * w.at(a, b)[slot];
                    }
                }
                found
            };
            assert!((second(3.0 - h) - second(h)).length() < 1e-2, "axis {axis}");
        }
    }

    #[test]
    fn the_weights_of_a_periodic_map_run_around() {
        let map = ring(0);
        // Near the end of the period the control points that act run over its start.
        let uv = Vec2::new(2.9, 0.5);
        let w = map.weights(uv);
        let before = map.derivatives(uv);
        let d = Vec2::new(0.25, -0.5);
        for a in 0..SPLINE_MAP_SUPPORT {
            for b in 0..SPLINE_MAP_SUPPORT {
                let mut points = map.points().to_vec();
                let at = map.index(w.first.0 + a, w.first.1 + b);
                points[at] = points[at] + d;
                let after = map.with_points(points).derivatives(uv);
                for k in 0..4 {
                    assert!((after[k] - before[k] - d * w.at(a, b)[k]).length() < 1e-12);
                }
            }
        }
        assert_eq!(map.index(5, 1), map.index(0, 1), "after the last the first again");
    }

    #[test]
    fn halving_spans_of_a_periodic_map_keeps_it() {
        for axis in [0, 1] {
            let map = ring(axis);
            let around = [true, false, false, true, true];
            let across = [true, false];
            let finer = if axis == 0 {
                map.refined_lines(&around, &across)
            } else {
                map.refined_lines(&across, &around)
            };
            assert_eq!(finer.periodic(), Some(axis));
            for &(t, s) in &[(0.1, 0.2), (1.5, 0.9), (2.95, 0.5), (4.2, 0.1)] {
                let uv = if axis == 0 { Vec2::new(t, s) } else { Vec2::new(s, t) };
                assert!(
                    (finer.point(uv) - map.point(uv)).length() < 1e-12,
                    "axis {axis} at {uv:?}"
                );
            }
        }
    }

    #[test]
    fn the_grid_map_of_a_periodic_map_closes_on_its_first_line() {
        let map = ring(0);
        let grid = map.grid_map();
        let (first, last) = (grid.index(0, 1), grid.index(grid.us().len() - 1, 1));
        assert_eq!(grid.nodes()[first], grid.nodes()[last]);
        let uv = Vec2::new(2.7, 0.6);
        for (a, b) in map.derivatives(uv).iter().zip(grid.derivatives(uv)) {
            assert!((*a - b).length() < 1e-12);
        }
    }
}
