//! A NURBS surface evaluated on a grid of parameters: the bases of each direction are computed once per parameter of
//! the grid, not once per point, and the rows of control points that the points of a run of parameters in u share are
//! weighed by the basis in v once per run, not once per point. Every point is what
//! [`SurfaceEval::derivatives`](crate::SurfaceEval::derivatives) gives at its parameters, to the bit: the same sums of
//! the same products in the same order.

use crate::derivatives::{MAX_DERIVATIVE_ORDER, SurfaceDerivatives};
use crate::domain::ParameterAxis;
use crate::knots::MAX_NURBS_DEGREE;
use crate::nurbs_axis::Place;
use crate::nurbs_surface::{AxisSample, NurbsSurface, Orders, derivatives_of};
use pm_numerics::Vec3;

/// The bases of a surface at the parameters of a grid, to evaluate it at every pair of them.
///
/// Invariant: `u` and `v` hold the bases of the surface (with the derivatives up to `order`) at the parameters the grid
/// was made for, in their order. Established by [`NurbsSurface::grid`].
///
/// # Cost
/// About 500 bytes per parameter of either direction; evaluating a point allocates nothing.
#[derive(Clone, Debug)]
pub struct SurfaceGrid<'a> {
    surface: &'a NurbsSurface,
    order: usize,
    u: Vec<AxisSample>,
    v: Vec<AxisSample>,
}

impl NurbsSurface {
    /// The surface prepared for evaluation at every pair of the parameters `us` and `vs`.
    ///
    /// # Parameters
    /// - `us`: the parameters in u, each in the range of the knots (a periodic direction: any, reduced).
    /// - `vs`: the parameters in v, likewise.
    /// - `order`: the order of the derivatives the points of the grid are asked for.
    ///
    /// # Returns
    /// A grid whose point (i, j) is the surface at (`us[i]`, `vs[j]`).
    ///
    /// # Preconditions
    /// Every parameter lies in the range of its direction within the parameter resolution; `order` ≤
    /// [`MAX_DERIVATIVE_ORDER`]. The extension beyond the range is not evaluated on a grid.
    ///
    /// # Cost
    /// One basis per parameter, `us.len()` + `vs.len()` in all, and the allocation of both lists.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 1]².
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    /// let grid = patch.grid(&[0.0, 0.5, 1.0], &[0.25, 0.75], 1);
    /// // The point (1, 0) of the grid is the surface at (0.5, 0.25), the same to the bit.
    /// assert_eq!(grid.derivatives(1, 0), patch.derivatives(0.5, 0.25, 1));
    /// ```
    pub fn grid(&self, us: &[f64], vs: &[f64], order: usize) -> SurfaceGrid<'_> {
        assert!(
            order <= MAX_DERIVATIVE_ORDER,
            "derivatives are delivered up to the order {MAX_DERIVATIVE_ORDER}, asked for {order}"
        );
        let axes = self.axes();
        let sampled = |axis: ParameterAxis, parameters: &[f64]| -> Vec<AxisSample> {
            parameters
                .iter()
                .map(|&t| match axes[axis.index()].place(t) {
                    Place::Inside(inside) => self.sample(axis, inside, order),
                    Place::Beyond(..) => panic!("a grid lies in the range of the knots, got the parameter {t}"),
                })
                .collect()
        };
        SurfaceGrid {
            surface: self,
            order,
            u: sampled(ParameterAxis::U, us),
            v: sampled(ParameterAxis::V, vs),
        }
    }
}

impl SurfaceGrid<'_> {
    /// The point (i, j) of the grid with its derivatives up to the order of the grid: what
    /// [`SurfaceEval::derivatives`](crate::SurfaceEval::derivatives) gives at (`us[i]`, `vs[j]`).
    ///
    /// # Parameters
    /// - `i`: the index of the parameter in u.
    /// - `j`: the index of the parameter in v.
    ///
    /// # Returns
    /// The point and its derivatives up to the order the grid was made for.
    ///
    /// # Preconditions
    /// i and j are indices of the parameters the grid was made for.
    ///
    /// # Cost
    /// One combination of the two bases with the control points they weigh: (p + 1)(q + 1) weighed points per
    /// derivative, no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface};
    /// use pm_numerics::Vec3;
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 1]²: at (0.5, 0.5) the point is (0.5, 0.5, 0.25) and S_u = (1, 0, v).
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    /// let at = patch.grid(&[0.5], &[0.5], 1).derivatives(0, 0);
    /// assert!(at.at(0, 0).dist(Vec3::new(0.5, 0.5, 0.25)) < 1e-15);
    /// assert!(at.at(1, 0).dist(Vec3::new(1.0, 0.0, 0.5)) < 1e-15);
    /// ```
    pub fn derivatives(&self, i: usize, j: usize) -> SurfaceDerivatives {
        let table = self.surface.combine(&self.u[i], &self.v[j], Orders::up_to(self.order));
        derivatives_of(&table, self.order)
    }

    /// Calls `visit` with every point of the grid, (i, j, the point with its derivatives), each once, the same as
    /// [`SurfaceGrid::derivatives`] gives it, in no order a caller may rely on.
    ///
    /// The rows of control points weighed by the basis in v are the same for the parameters in u that lie in one knot
    /// interval, so they are weighed once for the whole run of such parameters.
    ///
    /// # Parameters
    /// - `visit`: called with the index of the parameter in u, the index of the parameter in v and the point with its
    ///   derivatives up to the order of the grid.
    ///
    /// # Cost
    /// Per point the (p + 1) weighed rows of the point in u, and per run of parameters in u and every parameter in v
    /// the (p + 1)(q + 1) control points of the weighed rows; no allocation.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, SurfaceEval};
    /// use pm_numerics::Vec3;
    ///
    /// // The bilinear patch (u, v, u · v) over [0, 1]².
    /// let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let corner = |u: f64, v: f64| Vec3::new(u, v, u * v);
    /// let points = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
    /// let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    /// let (us, vs) = ([0.0, 0.5, 1.0], [0.25, 0.75]);
    /// let grid = patch.grid(&us, &vs, 1);
    /// let mut visited = 0;
    /// grid.for_each(|i, j, at| {
    ///     assert_eq!(at, patch.derivatives(us[i], vs[j], 1));
    ///     visited += 1;
    /// });
    /// assert_eq!(visited, 6);
    /// ```
    pub fn for_each(&self, visit: impl FnMut(usize, usize, SurfaceDerivatives)) {
        const _: () = assert!(MAX_DERIVATIVE_ORDER == 3, "an arm per order of derivative");
        // The order is a constant of the loops below, so that they are unrolled.
        match self.order {
            0 => self.visit_all::<0>(visit),
            1 => self.visit_all::<1>(visit),
            2 => self.visit_all::<2>(visit),
            _ => self.visit_all::<3>(visit),
        }
    }

    /// [`SurfaceGrid::for_each`] for the order `ORDER`, which is that of the grid.
    fn visit_all<const ORDER: usize>(&self, mut visit: impl FnMut(usize, usize, SurfaceDerivatives)) {
        let surface = self.surface;
        let (p, order) = (surface.u_knots().degree(), ORDER);
        let mut weighed = [[(Vec3::ZERO, 0.0); MAX_NURBS_DEGREE + 1]; MAX_DERIVATIVE_ORDER + 1];
        let mut start = 0;
        while start < self.u.len() {
            // The parameters from `start` on whose bases weigh the same rows of control points.
            let rows = &self.u[start].places;
            let end = start
                + self.u[start..]
                    .iter()
                    .take_while(|sample| &sample.places == rows)
                    .count();
            for (j, bv) in self.v.iter().enumerate() {
                for (l, per_order) in weighed.iter_mut().enumerate().take(order + 1) {
                    for (r, entry) in per_order.iter_mut().enumerate().take(p + 1) {
                        *entry = surface.weigh(rows[r], bv, l);
                    }
                }
                for (i, bu) in self.u.iter().enumerate().take(end).skip(start) {
                    let mut sums = [[Vec3::ZERO; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];
                    let mut weights = [[0.0; MAX_DERIVATIVE_ORDER + 1]; MAX_DERIVATIVE_ORDER + 1];
                    surface.accumulate(bu, Orders::up_to(order), |l, r| weighed[l][r], &mut sums, &mut weights);
                    surface.finish(&mut sums, &weights, Orders::up_to(order));
                    visit(i, j, derivatives_of(&sums, order));
                }
            }
            start = end;
        }
    }
}
