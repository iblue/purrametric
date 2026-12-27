//! Interpolate section data along the rolling path. All columns of one strip
//! share the station grid, end conditions and acceleration equations.

use std::sync::Arc;

use super::{SectionFit, SectionRejection};
use crate::pieces::QuinticGrid;
use crate::{Coefficients, CurvatureFit, FitPoint, Join, KnotVector, NurbsCurve, NurbsSurface, Pieces, SplineEnds};
use crate::{NurbsCurve2, SectionSolution};
use pm_numerics::Vec2;
use pm_numerics::{SolveError, Vec3};

/// Data for one coordinate column of a moving section. The arrays
/// contain precisely one entry per distinct station after a fill.
struct Column<P> {
    values: Vec<P>,
    rates: Vec<P>,
}

impl<P: FitPoint> Column<P> {
    fn new(count: usize) -> Self {
        Self {
            values: Vec::with_capacity(count),
            rates: Vec::with_capacity(count),
        }
    }

    /// The repeated periodic station is supplied by the winding. An adjoining
    /// chunk supplies value, rate and acceleration at a held end.
    fn fill(
        &mut self,
        len: usize,
        winding: Option<P>,
        joins: [Option<Join<P>>; 2],
        mut node: impl FnMut(usize) -> Result<[P; 2], SectionRejection>,
    ) -> Result<SplineEnds<P>, SectionRejection> {
        assert!(len >= 2, "at least one station interval");
        assert!(
            winding.is_none() || joins.iter().all(Option::is_none),
            "a periodic fit has no adjoining end"
        );
        self.values.clear();
        self.rates.clear();
        for i in 0..len - usize::from(winding.is_some()) {
            let held = SplineEnds::Open(joins).fixed(i, len - 1);
            let [value, rate] = match held {
                Some([value, rate, _]) => [value, rate],
                None => node(i)?,
            };
            self.values.push(value);
            self.rates.push(rate);
        }
        Ok(winding.map_or_else(
            || SplineEnds::Open(joins.map(|j| j.map(|jet| jet[2]))),
            SplineEnds::Periodic,
        ))
    }
}

impl SectionRejection {
    /// A failed interpolation concerns the entire grid of stations.
    fn interpolation_grid(ts: &[f64], error: SolveError) -> Self {
        Self::Fit {
            interval: (ts[0], ts[ts.len() - 1]),
            error,
            deviation: None,
        }
    }
}

impl SectionFit {
    /// Interpolate one moving quantity of a section on a station grid.
    ///
    /// # Parameters
    /// - `ts` gives the longitudinal parameters in order.
    /// - `winding` gives the displacement over a period, absent for an open fit.
    /// - `joins` supplies the value and first two derivatives at either held end.
    /// - `node` supplies value and rate at every other distinct node.
    ///
    /// # Returns
    /// One quintic Bézier polygon per interval.
    ///
    /// # Preconditions
    /// At least two strictly increasing parameters. Only open grids take held ends.
    /// A periodic grid ends at the initial station repeated with the winding.
    ///
    /// # Errors
    /// The first failure of `node` or [`SectionRejection::Fit`] on the full interval
    /// if the acceleration equations cannot be solved.
    ///
    /// # Cost
    /// Linear work and temporary storage in the station count.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SectionFit;
    /// use pm_numerics::Vec3;
    ///
    /// let lines = SectionFit::interpolate(&[0.0, 1.0], None, [None; 2], |i| Ok([Vec3::X * i as f64, Vec3::X]))
    ///     .expect("uniform translation");
    /// assert_eq!(lines[0][5],Vec3::X);
    /// ```
    pub fn interpolate<P: FitPoint>(
        ts: &[f64],
        winding: Option<P>,
        joins: [Option<Join<P>>; 2],
        node: impl FnMut(usize) -> Result<[P; 2], SectionRejection>,
    ) -> Result<Vec<Coefficients<P>>, SectionRejection> {
        let mut column = Column::new(ts.len());
        let ends = column.fill(ts.len(), winding, joins, node)?;
        Pieces::interpolating_bezier(ts, &column.values, &column.rates, ends)
            .map(|(pieces, _)| pieces)
            .map_err(|error| SectionRejection::interpolation_grid(ts, error))
    }
}

impl CurvatureFit {
    /// Interpolate transverse control rows into a regular biquintic Surface.
    /// A neighbouring section holds the entire boundary through order two.
    /// The result still requires a check against the moving reference and both contacts.
    ///
    /// # Parameters
    /// - `ts` gives the station parameters including both ends.
    /// - `basis` is the transverse basis shared by all rows and held sections.
    /// - `rows` contains position and rate control polygons at each station.
    /// - `closed` requests a periodic longitudinal basis without displacement.
    /// - `joins` supplies the adjoining polygons of position, rate and acceleration.
    ///
    /// # Returns
    /// A spline in longitudinal then transverse order over the complete common domain, which ends there: it is not
    /// continued beyond its knots ([`NurbsSurface::limited_to_data`]), as the curves of its springs end with its data.
    ///
    /// # Preconditions
    /// One pair of rows per parameter, each expressed on the clamped quintic `basis`. The parameters
    /// ascend strictly. At least one interval, at least two for a period. A periodic
    /// grid repeats the initial section at its end and has no adjoining sections.
    ///
    /// # Errors
    /// [`SectionRejection::Fit`] for a failed solve on the full interval.
    /// [`SectionRejection::Interpolation`] for unresolved knots or a failure
    /// to establish regularity of the resulting Surface.
    ///
    /// # Cost
    /// One factorization and O(n) scratch for n stations. O(nm) work and output
    /// storage for m transverse controls, followed by [`NurbsSurface::new`].
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureFit, KnotVector, SurfaceEval};
    /// # use pm_numerics::Vec3;
    /// # let ts = [0.0, 0.5, 1.0];
    /// # let basis = KnotVector::clamped_uniform(5, 1).unwrap();
    /// # let rows = ts.map(|u| {
    /// #     let line = (0..=5).map(|i| Vec3::new(u, i as f64 / 5.0, 0.0)).collect();
    /// #     [line, vec![Vec3::X; 6]]
    /// # });
    /// let net = CurvatureFit::surface(&ts, basis.into(), &rows, false, [None; 2]).unwrap();
    /// assert!(net.eval(0.25, 0.5).dist(Vec3::new(0.25, 0.5, 0.0)) < pm_numerics::CORRECTOR_TARGET);
    /// ```
    pub fn surface(
        ts: &[f64],
        basis: Arc<KnotVector>,
        rows: &[[Vec<Vec3>; 2]],
        closed: bool,
        joins: [Option<Join<&[Vec3]>>; 2],
    ) -> Result<NurbsSurface, SectionRejection> {
        assert_eq!(
            basis.degree(),
            crate::PIECE_DEGREE,
            "the transverse basis of a fitted section is quintic"
        );
        Self::weighted_surface(ts, (basis, &[]), rows, closed, joins)
    }

    /// [`Self::surface`] on any clamped transverse basis, with a weight per transverse control, the same in every row,
    /// or none for a polynomial Surface.
    ///
    /// # Errors
    /// As for [`Self::surface`].
    pub(crate) fn weighted_surface(
        ts: &[f64],
        (basis, weights): (Arc<KnotVector>, &[f64]),
        rows: &[[Vec<Vec3>; 2]],
        closed: bool,
        joins: [Option<Join<&[Vec3]>>; 2],
    ) -> Result<NurbsSurface, SectionRejection> {
        assert_eq!(ts.len(), rows.len(), "one row pair per station");
        assert!(
            !closed || joins.iter().all(Option::is_none),
            "a periodic fit has no adjoining end"
        );
        assert!(basis.period().is_none(), "the transverse basis is clamped");
        let width = basis.count();
        assert!(
            weights.is_empty() || weights.len() == width,
            "one weight per transverse control"
        );
        assert!(
            rows.iter().flatten().all(|row| row.len() == width)
                && joins.iter().flatten().flatten().all(|row| row.len() == width),
            "all rows must share the transverse basis"
        );
        let u = KnotVector::c2_quintics(ts, closed).map_err(SectionRejection::Interpolation)?;
        let winding = closed.then_some(Vec3::ZERO);
        let mut points = vec![Vec3::ZERO; u.count() * width];
        let layout = if closed {
            SplineEnds::Periodic(())
        } else {
            SplineEnds::Open(joins.map(|j| j.map(|_| ())))
        };
        let mut grid = QuinticGrid::new(ts, layout).map_err(|e| SectionRejection::interpolation_grid(ts, e))?;
        let mut column = Column::new(ts.len());
        for k in 0..width {
            let held = joins.map(|join| join.map(|jet| jet.map(|r| r[k])));
            let ends = column.fill(ts.len(), winding, held, |i| Ok(rows[i].each_ref().map(|r| r[k])))?;
            let polygons = grid.interpolate(&column.values, &column.rates, ends);
            let mut rows = points.chunks_exact_mut(width);
            NurbsCurve::write_c2_quintics(ts, polygons, winding, |p| {
                rows.next().expect("a control at each longitudinal index")[k] = p;
            });
            assert!(rows.next().is_none(), "a column fills the longitudinal basis");
        }
        let weights = weights.repeat(u.count());
        let net = NurbsSurface::new(Arc::new(u), basis, points, weights).map_err(SectionRejection::Interpolation)?;
        let data = net.knot_range();
        Ok(net.limited_to_data(data))
    }

    /// Extract the rows to hold when extending an open strip at `end`.
    /// Copy the clamped position row exactly and contract the longitudinal
    /// basis at that end for the velocity and acceleration.
    ///
    /// # Parameters
    /// - `net` supplies the Surface and its two bases.
    /// - `end` selects the boundary to extend.
    ///
    /// # Returns
    /// Three control polygons on `net.v_knots()`, in order of increasing
    /// longitudinal derivative, oriented with increasing u at either end.
    ///
    /// # Preconditions
    /// `net` comes from [`Self::surface`] on an open grid, or is the net of a
    /// conic, whose weights change only across v.
    /// `end` is 0 for the start or 1 for the finish.
    ///
    /// # Cost
    /// O(m) work and three rows of m transverse controls.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{CurvatureFit, KnotVector, SurfaceEval};
    /// # use pm_numerics::Vec3;
    /// # let ts = [0.0, 0.5, 1.0];
    /// # let basis = KnotVector::clamped_uniform(5, 1).unwrap();
    /// # let rows = ts.map(|u| {
    /// #     let line = (0..=5).map(|i| Vec3::new(u, i as f64 / 5.0, 0.0)).collect();
    /// #     [line, vec![Vec3::X; 6]]
    /// # });
    /// # let net = CurvatureFit::surface(&ts, basis.into(), &rows, false, [None; 2]).unwrap();
    /// let [position, rate, _] = CurvatureFit::end_rows(&net, 1);
    /// assert_eq!(position, rows[2][0]);
    /// assert!(rate.iter().all(|v| v.dist(Vec3::X) < pm_numerics::CORRECTOR_TARGET));
    /// ```
    pub fn end_rows(net: &NurbsSurface, end: usize) -> Join<Vec<Vec3>> {
        let along = net.u_knots();
        assert!(
            !along.is_periodic() && end < 2,
            "a held section is one end of an open strip"
        );
        let (lo, hi) = along.range();
        let controls = net.line_controls(crate::ParameterAxis::V, [lo, hi][end], 2);
        let width = net.v_knots().count();
        // A weight that does not change along u divides every derivative of its control alike.
        let row = |k| {
            (0..width)
                .map(|j| controls(j as isize, k).0 * (1.0 / controls(j as isize, 0).1))
                .collect()
        };
        let start = end * (along.count() - 1) * width;
        [net.points()[start..start + width].to_vec(), row(1), row(2)]
    }
}

impl SectionSolution {
    /// Position and longitudinal rate of one spring in its support coordinates.
    /// Both use the same unwrapped chart as the section solve.
    ///
    /// # Parameters
    /// `side` selects the support.
    ///
    /// # Returns
    /// Its UV coordinates and the derivative of that pair with respect to u.
    ///
    /// # Preconditions
    /// The side is zero for the left support or one for the right support.
    ///
    /// # Cost
    /// Two coordinate pairs, no allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{SectionFit, SectionSolution};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # let section = |u| SectionSolution {
    /// #     u, x: [u, 0.0, 0.0, u], rate: [1.0, 0.0, 0.0, 1.0],
    /// #     ball: Vec3::Z * u, ball_rate: Vec3::Z,
    /// #     radius: 1.0, radius_rate: 0.0, radius_accel: 0.0,
    /// #     contacts: [Vec3::X + Vec3::Z * u, Vec3::Y + Vec3::Z * u], contact_rates: [Vec3::Z; 2],
    /// # };
    /// let [uv, rate] = section(0.5).on_support(1);
    /// assert_eq!(uv, Vec2::new(0.0, 0.5));
    /// assert_eq!(rate, Vec2::Y);
    /// ```
    pub fn on_support(&self, side: usize) -> [Vec2; 2] {
        assert!(side < 2, "a section has two supports");
        let at = |x: &[f64; 4]| Vec2::new(x[2 * side], x[2 * side + 1]);
        [at(&self.x), at(&self.rate)]
    }
}

impl SectionFit {
    /// The PCurve of a fitted spring on its support, in the coordinates of the section solve.
    /// At a periodic end the winding is the displacement between the two chart representatives.
    ///
    /// # Parameters
    /// - `ts` and `solutions` give the ordered longitudinal stations and their solutions.
    /// - `side` selects the support as in [`SectionSolution::on_support`].
    /// - `closed` requests periodic continuation with winding.
    /// - `joins` holds the position and first two derivatives at adjoining ends.
    ///
    /// # Returns
    /// A C2 PCurve. Its position on the support still requires verification against the band.
    ///
    /// # Preconditions
    /// One solution at each parameter in a common unwrapped chart, in the order of
    /// [`Self::interpolate`]. A period requires at least two intervals.
    ///
    /// # Errors
    /// As for [`Self::interpolate`]. [`SectionRejection::Interpolation`] for
    /// unresolved knots or a failure to prove the PCurve regular.
    ///
    /// # Cost
    /// Linear work and storage in the station count.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{SectionFit, SectionSolution};
    /// # use pm_numerics::{Vec2, Vec3};
    /// # let section = |u| SectionSolution {
    /// #     u, x: [u, 0.0, 0.0, u], rate: [1.0, 0.0, 0.0, 1.0],
    /// #     ball: Vec3::Z * u, ball_rate: Vec3::Z,
    /// #     radius: 1.0, radius_rate: 0.0, radius_accel: 0.0,
    /// #     contacts: [Vec3::X + Vec3::Z * u, Vec3::Y + Vec3::Z * u], contact_rates: [Vec3::Z; 2],
    /// # };
    /// let ts = [0.0, 0.5, 1.0];
    /// let path = SectionFit::spring_pcurve(&ts, &ts.map(section), 1, false, [None; 2]).unwrap();
    /// assert!((path.eval(0.25) - Vec2::new(0.0, 0.25)).length() < pm_numerics::CORRECTOR_TARGET);
    /// ```
    pub fn spring_pcurve(
        ts: &[f64],
        solutions: &[SectionSolution],
        side: usize,
        closed: bool,
        joins: [Option<Join<Vec2>>; 2],
    ) -> Result<NurbsCurve2, SectionRejection> {
        assert_eq!(ts.len(), solutions.len(), "one solution at each station");
        assert!(
            ts.len() >= if closed { 3 } else { 2 },
            "one interval or at least two in a period"
        );
        let data = |i: usize| solutions[i].on_support(side);
        let winding = closed.then(|| data(ts.len() - 1)[0] - data(0)[0]);
        let pieces = Self::interpolate(ts, winding, joins, |i| Ok(data(i)))?;
        NurbsCurve2::from_c2_quintics(ts, &pieces, winding).map_err(SectionRejection::Interpolation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SurfaceEval;
    use pm_numerics::CORRECTOR_TARGET;

    #[test]
    fn supplied_values_rates_and_accelerations_replace_the_whole_boundary_jet() {
        let start = [Vec3::Y, Vec3::X, Vec3::Z];
        let end = [Vec3::Z, Vec3::Y, -Vec3::X];
        let joins = [start, end].map(Some);
        let result = SectionFit::interpolate(&[1.0, 3.0], None, joins, |_| unreachable!()).unwrap();
        assert_eq!(result, [crate::hermite_points(2.0, start, end)]);

        let error = SectionRejection::Solve {
            at: 2.0,
            error: SolveError::Singular,
        };
        let failed = SectionFit::interpolate(&[1.0, 2.0, 3.0], None, joins, |i| {
            assert_eq!(i, 1);
            Err(error)
        });
        assert_eq!(failed, Err(error));
    }

    #[test]
    fn periodic_nodes_use_the_initial_value_plus_winding_at_the_end() {
        let ts = [0.0, 1.0, 2.0];
        let node = |i| Ok([Vec3::Y + Vec3::X * ts[i], Vec3::X]);
        let open = SectionFit::interpolate(&ts, None, [None; 2], node).unwrap();
        let closed = SectionFit::interpolate(&ts, Some(Vec3::X * 2.0), [None; 2], |i| {
            assert!(i < ts.len() - 1);
            node(i)
        })
        .unwrap();
        assert_eq!(open, closed);
    }

    #[test]
    fn both_springs_keep_their_coordinates_and_winding() {
        let ts = [0.0, 1.0, 2.0];
        let solutions = ts.map(|u| SectionSolution {
            u,
            x: [u, 1.0, 3.0, -2.0 * u],
            rate: [1.0, 0.0, 0.0, -2.0],
            ball: Vec3::Z * u,
            ball_rate: Vec3::Z,
            radius: 1.0,
            radius_rate: 0.0,
            radius_accel: 0.0,
            contacts: [Vec3::X + Vec3::Z * u, Vec3::Y + Vec3::Z * u],
            contact_rates: [Vec3::Z; 2],
        });
        for side in [0, 1] {
            let open = SectionFit::spring_pcurve(&ts, &solutions, side, false, [None; 2]).unwrap();
            let closed = SectionFit::spring_pcurve(&ts, &solutions, side, true, [None; 2]).unwrap();
            let [origin, velocity] = solutions[0].on_support(side);
            assert_eq!(origin, [Vec2::Y, Vec2::X * 3.0][side]);
            assert_eq!(velocity, [Vec2::X, Vec2::Y * (-2.0)][side]);
            for t in [-0.5, 0.25, 1.5, 2.0, 3.75] {
                let p = origin + velocity * t;
                assert!((closed.derivatives_at(t, 1)[0] - p).length() < CORRECTOR_TARGET);
                assert!((open.derivatives_at(t, 1)[0] - p).length() < CORRECTOR_TARGET);
                assert!((closed.derivatives_at(t, 1)[1] - velocity).length() < CORRECTOR_TARGET);
            }
        }
    }

    /// One straight transverse Curve per station. The height is linear in
    /// v and quadratic in u. Its mixed derivative changes across the grid.
    #[test]
    fn held_rows_reproduce_the_same_acceleration_across_every_column() {
        let v = Arc::new(KnotVector::clamped_uniform(5, 1).unwrap());
        let ts = [0.0, 0.25, 1.0, 2.0];
        let jet = |u: f64| {
            let line = |p: Vec3, d: Vec3| (0..v.count()).map(|i| p + d * (i as f64 / 5.0)).collect::<Vec<_>>();
            [
                line(Vec3::X * u, Vec3::Y + Vec3::Z * (u * u)),
                line(Vec3::X, Vec3::Z * (2.0 * u)),
                line(Vec3::ZERO, Vec3::Z * 2.0),
            ]
        };
        let ends = [jet(0.0), jet(2.0)];
        let joins = ends.each_ref().map(|end| Some(end.each_ref().map(Vec::as_slice)));
        let mut rows = ts.map(|u| {
            let [p, d, _] = jet(u);
            [p, d]
        });
        for i in [0, ts.len() - 1] {
            for row in &mut rows[i] {
                row.fill(Vec3::ZERO);
            }
        }
        let s = CurvatureFit::surface(&ts, v, &rows, false, joins).unwrap();
        for (i, expected) in ends.iter().enumerate() {
            let actual = CurvatureFit::end_rows(&s, i);
            assert_eq!(actual[0], expected[0]);
            for (p, q) in actual.iter().flatten().zip(expected.iter().flatten()) {
                assert!(p.dist(*q) < CORRECTOR_TARGET);
            }
        }
        for u in [0.0, 0.125, 0.25, 0.75, 1.25, 2.0] {
            for t in [0.0, 0.25, 1.0] {
                let d = s.derivatives(u, t, 2);
                assert!(d.at(0, 0).dist(Vec3::new(u, t, t * u * u)) < CORRECTOR_TARGET);
                assert!(d.at(2, 0).dist(Vec3::Z * (2.0 * t)) < CORRECTOR_TARGET);
                assert!(d.at(1, 1).dist(Vec3::Z * (2.0 * u)) < CORRECTOR_TARGET);
            }
        }
    }

    #[test]
    fn a_periodic_strip_reuses_the_first_row_and_rejects_a_collapsed_section() {
        let v = Arc::new(KnotVector::clamped_uniform(5, 1).unwrap());
        let length = std::f64::consts::TAU;
        let ts: Vec<_> = pm_numerics::part_bounds(0.0, length, 4).collect();
        let mut rows: Vec<_> = ts
            .iter()
            .map(|&u| {
                let (s, c) = pm_numerics::sin_cos(u);
                let line = (0..v.count()).map(|k| Vec3::new(c, s, k as f64)).collect();
                [line, vec![Vec3::new(-s, c, 0.0); v.count()]]
            })
            .collect();
        rows[4] = rows[0].clone();
        let surface = CurvatureFit::surface(&ts, v.clone(), &rows, true, [None; 2]).unwrap();
        assert_eq!(surface.u_knots().period(), Some(length));
        for place in [0.0, 0.5, 1.0] {
            let d = surface.derivatives(length, place, 1);
            assert!(d.at(0, 0).dist(Vec3::new(1.0, 0.0, place * 5.0)) < CORRECTOR_TARGET);
            assert!(d.at(1, 0).dist(Vec3::Y) < CORRECTOR_TARGET);
        }
        for row in &mut rows {
            row[0].fill(Vec3::ZERO);
            row[1].fill(Vec3::ZERO);
        }
        assert!(matches!(
            CurvatureFit::surface(&ts, v, &rows, true, [None; 2]),
            Err(SectionRejection::Interpolation(crate::NurbsError::Singular(_)))
        ));
    }
}
