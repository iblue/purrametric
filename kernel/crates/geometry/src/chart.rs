//! A chart of the parameter plane of a surface: a map of (u, v) onto a plane in which the shape of a figure is about
//! its shape on the surface, e.g. for a triangulation whose Delaunay criterion and angles shall be those of the
//! surface.
//!
//! The chart is separable, x = X(u) and y = Y(v), each increasing and piecewise linear, so that it is inverted
//! exactly and a line of constant u or v (a seam, a pole) stays one. It is conformal where the ratio of the lengths of
//! a unit step, |S_u| / |S_v|, is a product of a function of u and one of v: then X′(u) / Y′(v) is that ratio, and a
//! small circle on the surface is a circle in the chart, whatever its size. That holds for every surface of
//! revolution with u the angle (a cylinder, a cone, a sphere, a torus: |S_u| is the radius of the parallel, which
//! depends on v only) and for every extrusion (|S_v| is constant). On a plane and a cylinder the chart is affine. Where
//! the ratio does not separate (a NURBS surface), the chart is the separable one closest to it in the logarithm, the
//! sum of a function of u and one of v fitted to ln(|S_u| / |S_v|) by the means over the rows and columns of a grid.
//!
//! Near a pole the parallels shrink to a point and a conformal chart stretches without bound (a sphere's Mercator
//! chart puts its poles at infinity). The chart takes the length of a unit step along each direction at least as a
//! given one: below the size of a triangle its shape no longer matters, and the pole stays a line of finite length in
//! the chart. Where no length falls below the given one, the chart is the conformal one.

use std::cmp::Ordering;

use pm_numerics::{Box2, Vec2, compare_exact, exp, larger_exact, ln};

use crate::domain::ParameterAxis;

/// The most pieces per direction of the grid over which [`Chart::conformal`] fits a chart, before the pieces whose
/// slopes differ too much are halved ([`CHART_SLOPE_RATIO`]): the means over a row or a column are then taken over
/// its 33 nodes. On a smooth surface the ratio of the lengths changes slowly away from a pole; 32 pieces put a line
/// every 5.6° of latitude on a sphere, enough for the means of a surface whose ratio does not separate. Depends on
/// nothing else.
pub const CHART_PIECES: usize = 32;

/// The largest factor by which the slope of an axis of a chart changes between two neighbouring nodes: a piece whose
/// slopes differ by more is halved. The chart is linear between nodes with the mean of their slopes, so a triangle
/// that spans a piece is distorted by about the half of this factor less one, an eighth; towards a pole the slope of
/// a conformal chart grows like the inverse of the radius of the parallel (on a sphere from 10 at 84° to 150 where the
/// parallel is shortest), which the grid of [`CHART_PIECES`] alone spans in one piece. Depends on nothing else.
pub const CHART_SLOPE_RATIO: f64 = 1.25;

/// The most halvings of a piece of the grid of a chart: a slope that jumps (a NURBS surface with a kink between two
/// spans) is no smoother after any number of them. 12 make a piece 1/4096 of the grid's, below which no triangle of
/// a mesh reaches. Depends on nothing else.
pub const CHART_MAX_HALVINGS: u32 = 12;

/// One axis of a [`Chart`]: an increasing, piecewise linear function of a parameter, continued beyond its first and
/// last node with the slopes there.
///
/// Invariant: at least two nodes; `params` and `values` strictly increasing; `below` and `above` positive and finite.
/// Established by [`ChartAxis::linear`] and [`Chart::conformal`].
///
/// # Cost
/// 16 bytes per node plus two slopes.
#[derive(Clone, Debug, PartialEq)]
pub struct ChartAxis {
    params: Vec<f64>,
    values: Vec<f64>,
    below: f64,
    above: f64,
}

impl ChartAxis {
    /// The axis that multiplies the parameter by `scale`.
    ///
    /// # Preconditions
    /// `scale` is positive and finite.
    pub fn linear(scale: f64) -> ChartAxis {
        assert!(
            compare_exact(scale, 0.0, "a scale as given, checked as the precondition") == Ordering::Greater
                && scale.is_finite(),
            "the scale of an axis is positive, got {scale}"
        );
        ChartAxis {
            params: vec![0.0, 1.0],
            values: vec![0.0, scale],
            below: scale,
            above: scale,
        }
    }

    /// The axis through the nodes `params` with the slopes `slopes` at them, integrated by the trapezoid rule from 0
    /// at the first node, so that the slope between two nodes is the mean of theirs.
    ///
    /// # Preconditions
    /// At least two nodes, strictly increasing; one positive, finite slope per node.
    fn integrated(params: Vec<f64>, slopes: &[f64]) -> ChartAxis {
        assert!(
            params.len() >= 2 && params.len() == slopes.len(),
            "an axis has two nodes or more, with a slope each"
        );
        let mut values = Vec::with_capacity(params.len());
        values.push(0.0);
        for i in 1..params.len() {
            let step = (params[i] - params[i - 1]) * (slopes[i] + slopes[i - 1]) * 0.5;
            values.push(values[i - 1] + step);
        }
        ChartAxis {
            below: slopes[0],
            above: slopes[slopes.len() - 1],
            params,
            values,
        }
    }

    /// The value at the parameter `t`.
    ///
    /// # Cost
    /// O(log nodes).
    pub fn map(&self, t: f64) -> f64 {
        ChartAxis::through(&self.params, &self.values, self.below, self.above, t)
    }

    /// The parameter at the value `x`, the inverse of [`ChartAxis::map`].
    ///
    /// # Cost
    /// O(log nodes).
    pub fn inverse(&self, x: f64) -> f64 {
        ChartAxis::through(&self.values, &self.params, 1.0 / self.below, 1.0 / self.above, x)
    }

    /// The piecewise linear function through the nodes (`from`[i], `to`[i]) at `t`, continued with the slopes
    /// `below` and `above`. The function is continuous: at a node either piece beside it gives its value, so `t` is
    /// compared with the nodes exactly.
    fn through(from: &[f64], to: &[f64], below: f64, above: f64, t: f64) -> f64 {
        let n = from.len() - 1;
        if compare_exact(
            t,
            from[0],
            "a node of a continuous map: either piece beside it gives its value",
        ) != Ordering::Greater
        {
            return to[0] + (t - from[0]) * below;
        }
        if compare_exact(
            t,
            from[n],
            "a node of a continuous map: either piece beside it gives its value",
        ) != Ordering::Less
        {
            return to[n] + (t - from[n]) * above;
        }
        let i = from.partition_point(|&p| {
            compare_exact(
                p,
                t,
                "a node of a continuous map: either piece beside it gives its value",
            ) != Ordering::Greater
        }) - 1;
        let s = (t - from[i]) / (from[i + 1] - from[i]);
        to[i] + (to[i + 1] - to[i]) * s
    }
}

/// A separable chart of the parameter plane of a surface (see the module).
///
/// Invariant: as for its axes. Established by [`Chart::affine`] and [`Chart::conformal`].
#[derive(Clone, Debug, PartialEq)]
pub struct Chart {
    /// X(u).
    pub u: ChartAxis,
    /// Y(v).
    pub v: ChartAxis,
}

impl Chart {
    /// The chart that multiplies u by `scale.x` and v by `scale.y`.
    ///
    /// # Preconditions
    /// Both scales are positive and finite.
    pub fn affine(scale: Vec2) -> Chart {
        Chart {
            u: ChartAxis::linear(scale.x),
            v: ChartAxis::linear(scale.y),
        }
    }

    /// The conformal chart over `region` of a surface whose lengths of a unit step in u and in v at (u, v) are
    /// (|S_u|, |S_v|), each taken at least as its component of `least` (see the module): from a grid of `pieces[0]`
    /// pieces along u and `pieces[1]` along v, with ln X′(u) − ln Y′(v) the sum of the mean over
    /// v and the mean over u of ln(|S_u| / |S_v|) less their total mean, exactly that logarithm where it separates; and
    /// X′ at the geometric mean of |S_u|, so that a unit of the chart is about a unit of length on the surface. Each
    /// axis then gets nodes between two whose slopes differ by more than [`CHART_SLOPE_RATIO`], up to
    /// [`CHART_MAX_HALVINGS`] times, its mean taken over the nodes of the grid.
    ///
    /// The grid is as fine as the figures to be drawn in the chart: a piece much shorter than a figure shows nothing
    /// that the figure could follow, and every point of the grid costs an evaluation of the surface. A triangulation
    /// asks for a piece per triangle across the region; [`CHART_PIECES`] is the finest grid.
    ///
    /// `lengths(us, vs, out)` writes the lengths at every pair of the parameters `us` and `vs`, at (`us[i]`, `vs[j]`)
    /// into `out[i · vs.len() + j]`, which has room for all of them: the lengths of a whole grid, or of one line of it,
    /// in one call, so that a surface shares the work of the points of a line.
    ///
    /// # Preconditions
    /// `region` is bounded with an extent in both directions; both components of `least` are positive and finite; the
    /// pieces lie between 1 and [`CHART_PIECES`] in each direction; the lengths are finite and not negative.
    ///
    /// # Cost
    /// One call of `lengths` for the (`pieces[0]` + 1) · (`pieces[1]` + 1) points of the grid and as many logarithms,
    /// and one for the points of a line of the grid per node added (on a sphere about a dozen towards each pole); a
    /// few allocations.
    pub fn conformal(
        region: Box2,
        least: Vec2,
        pieces: [usize; 2],
        lengths: impl Fn(&[f64], &[f64], &mut [(f64, f64)]),
    ) -> Chart {
        let width = checked_width(region, least);
        assert!(
            pieces.iter().all(|n| (1..=CHART_PIECES).contains(n)),
            "the grid of a chart has between 1 and {CHART_PIECES} pieces per direction, got {pieces:?}"
        );
        let [nu, nv] = pieces;
        let (count_u, count_v) = ((nu + 1) as f64, (nv + 1) as f64);
        let (grid_u, grid_v) = (grid(region.min.x, width.x, nu), grid(region.min.y, width.y, nv));
        let (least_u, least_v) = (least.x, least.y);
        // The logarithms of |S_u| and of |S_u| / |S_v| of the lengths of a point.
        let logs = |(su, sv): (f64, f64)| {
            let lu = ln(larger_exact(
                su,
                least_u,
                "a length of a unit step and the least one the chart takes; a tie changes nothing",
            ));
            let lv = ln(larger_exact(
                sv,
                least_v,
                "a length of a unit step and the least one the chart takes; a tie changes nothing",
            ));
            (lu, lu - lv)
        };
        let mut at = vec![(0.0, 0.0); (nu + 1) * (nv + 1)];
        lengths(&grid_u, &grid_v, &mut at);
        let mut sum_log_u = 0.0;
        let mut ratio = vec![vec![0.0; nv + 1]; nu + 1];
        for (i, row) in ratio.iter_mut().enumerate() {
            for (j, r) in row.iter_mut().enumerate() {
                let (lu, of_point) = logs(at[i * (nv + 1) + j]);
                sum_log_u += lu;
                *r = of_point;
            }
        }
        let rows: Vec<f64> = ratio.iter().map(|row| row.iter().sum::<f64>() / count_v).collect();
        let columns: Vec<f64> = (0..=nv)
            .map(|j| ratio.iter().map(|row| row[j]).sum::<f64>() / count_u)
            .collect();
        let mean = rows.iter().sum::<f64>() / count_u;
        let mean_log_u = sum_log_u / (count_u * count_v);
        // The mean of the logarithms of the ratio over a line of the grid, its points' lengths in `line`.
        let mean_over = |line: &[(f64, f64)]| line.iter().map(|&l| logs(l).1).sum::<f64>() / line.len() as f64;
        let row_at = |u: f64| {
            let mut line = [(0.0, 0.0); CHART_PIECES + 1];
            lengths(&[u], &grid_v, &mut line[..=nv]);
            mean_over(&line[..=nv])
        };
        let column_at = |v: f64| {
            let mut line = [(0.0, 0.0); CHART_PIECES + 1];
            lengths(&grid_u, &[v], &mut line[..=nu]);
            mean_over(&line[..=nu])
        };
        let (us, rows) = refined(grid_u.clone(), rows, row_at);
        let (vs, columns) = refined(grid_v.clone(), columns, column_at);
        // ln X′ = row − mean + ln |S_u|‾ and ln Y′ = ln |S_u|‾ − column: their difference is row + column − mean.
        let slopes_u: Vec<f64> = rows.iter().map(|&r| exp(r - mean + mean_log_u)).collect();
        let slopes_v: Vec<f64> = columns.iter().map(|&c| exp(mean_log_u - c)).collect();
        Chart {
            u: ChartAxis::integrated(us, &slopes_u),
            v: ChartAxis::integrated(vs, &slopes_v),
        }
    }

    /// [`Chart::conformal`] over the finest grid ([`CHART_PIECES`] pieces) for a surface whose lengths of a unit step
    /// depend on the coordinate `axis` only: `lengths(t)` gives |S_u| and |S_v| where that coordinate is t (on every
    /// surface of revolution with u the angle they depend on v, on an extrusion on u, on a plane and a cylinder on
    /// neither). The chart is then exactly the one of [`Chart::conformal`], whose means over the other direction are
    /// the values themselves: the axis of the other coordinate is linear, with the slope of the geometric mean of
    /// |S_u| (`axis` v) or of the length of the other direction (`axis` u), and only the axis of `axis` follows the
    /// lengths, refined as there. The grid is one line of values, so the finest one costs little.
    ///
    /// # Preconditions
    /// As for [`Chart::conformal`].
    ///
    /// # Cost
    /// [`CHART_PIECES`] + 1 calls of `lengths` and twice as many logarithms, and one more call per node added; a few
    /// allocations. A special case of [`Chart::conformal`], the same chart within the rounding of its means.
    pub fn conformal_along(
        region: Box2,
        least: Vec2,
        axis: ParameterAxis,
        lengths: impl Fn(f64) -> (f64, f64),
    ) -> Chart {
        let width = checked_width(region, least);
        let (least_u, least_v) = (least.x, least.y);
        // The logarithms of |S_u| and of |S_u| / |S_v| where the coordinate of `axis` is t.
        let logs = |t: f64| {
            let (su, sv) = lengths(t);
            let lu = ln(larger_exact(
                su,
                least_u,
                "a length of a unit step and the least one the chart takes; a tie changes nothing",
            ));
            let lv = ln(larger_exact(
                sv,
                least_v,
                "a length of a unit step and the least one the chart takes; a tie changes nothing",
            ));
            (lu, lu - lv)
        };
        let d = axis.index();
        let nodes = grid(region.min.component(d), width.component(d), CHART_PIECES);
        let count = nodes.len() as f64;
        let at: Vec<(f64, f64)> = nodes.iter().map(|&t| logs(t)).collect();
        let mean_log_u = at.iter().map(|&(lu, _)| lu).sum::<f64>() / count;
        let ratios: Vec<f64> = at.iter().map(|&(_, r)| r).collect();
        let mean = ratios.iter().sum::<f64>() / count;
        let (params, ratios) = refined(nodes, ratios, |t| logs(t).1);
        // As in `conformal`, with the rows (u) or the columns (v) the ratios themselves and the others their mean.
        let linear = |lo: f64, w: f64, slope: f64| ChartAxis::integrated(vec![lo, lo + w], &[slope, slope]);
        match axis {
            ParameterAxis::U => {
                let slopes: Vec<f64> = ratios.iter().map(|&r| exp(r - mean + mean_log_u)).collect();
                Chart {
                    u: ChartAxis::integrated(params, &slopes),
                    v: linear(region.min.y, width.y, exp(mean_log_u - mean)),
                }
            }
            ParameterAxis::V => {
                let slopes: Vec<f64> = ratios.iter().map(|&r| exp(mean_log_u - r)).collect();
                Chart {
                    u: linear(region.min.x, width.x, exp(mean_log_u)),
                    v: ChartAxis::integrated(params, &slopes),
                }
            }
        }
    }

    /// The chart with X multiplied by `factors.x` and Y by `factors.y`: a circle of the chart becomes an ellipse on
    /// the surface, `1 / factors.x` times as long along u and `1 / factors.y` along v as before. For a triangulation
    /// whose triangles shall be longer in the direction in which the surface allows longer steps.
    ///
    /// # Preconditions
    /// Both factors are positive and finite.
    ///
    /// # Cost
    /// O(nodes), no allocation.
    pub fn stretched(mut self, factors: Vec2) -> Chart {
        for (axis, factor) in [(&mut self.u, factors.x), (&mut self.v, factors.y)] {
            assert!(
                compare_exact(factor, 0.0, "a factor as given, checked as the precondition") == Ordering::Greater
                    && factor.is_finite(),
                "a chart is stretched by a positive factor, got {factors:?}"
            );
            for value in &mut axis.values {
                *value *= factor;
            }
            axis.below *= factor;
            axis.above *= factor;
        }
        self
    }

    /// The point of the chart at (u, v).
    ///
    /// # Cost
    /// O(log nodes).
    pub fn to_plane(&self, uv: Vec2) -> Vec2 {
        Vec2::new(self.u.map(uv.x), self.v.map(uv.y))
    }

    /// The (u, v) of a point of the chart, the inverse of [`Chart::to_plane`].
    ///
    /// # Cost
    /// O(log nodes).
    pub fn to_uv(&self, q: Vec2) -> Vec2 {
        Vec2::new(self.u.inverse(q.x), self.v.inverse(q.y))
    }
}

/// The width of `region`, after checking the preconditions of a conformal chart over it: bounded with an extent in both
/// directions, and both components of `least` positive and finite.
fn checked_width(region: Box2, least: Vec2) -> Vec2 {
    let width = region.max - region.min;
    assert!(
        compare_exact(
            width.x,
            0.0,
            "the extent of a region as given, checked as the precondition"
        ) == Ordering::Greater
            && compare_exact(
                width.y,
                0.0,
                "the extent of a region as given, checked as the precondition"
            ) == Ordering::Greater
            && width.x.is_finite()
            && width.y.is_finite(),
        "a chart covers a bounded region with an extent, got {region:?}"
    );
    assert!(
        compare_exact(least.x, 0.0, "a length as given, checked as the precondition") == Ordering::Greater
            && compare_exact(least.y, 0.0, "a length as given, checked as the precondition") == Ordering::Greater
            && least.x.is_finite()
            && least.y.is_finite(),
        "the least lengths of a unit step are positive and finite, got {least:?}"
    );
    width
}

/// The `n` + 1 nodes of the grid of `n` pieces of one axis of a chart from `lo` over the width `w`.
fn grid(lo: f64, w: f64, n: usize) -> Vec<f64> {
    (0..=n).map(|i| lo + w * (i as f64 / n as f64)).collect()
}

/// The nodes `params` of one axis of a chart with the logarithms `logs` of their slopes, a node added in the middle
/// of every piece whose slopes differ by more than [`CHART_SLOPE_RATIO`], its logarithm from `log_at`, until none does
/// or the piece has been halved [`CHART_MAX_HALVINGS`] times.
fn refined(params: Vec<f64>, logs: Vec<f64>, log_at: impl Fn(f64) -> f64) -> (Vec<f64>, Vec<f64>) {
    let most = ln(CHART_SLOPE_RATIO);
    let mut out_params = vec![params[0]];
    let mut out_logs = vec![logs[0]];
    for k in 0..params.len() - 1 {
        // The pieces still to look at, the next one last, with the halvings that made them.
        let mut pending = vec![(params[k + 1], logs[k + 1], 0)];
        while let Some(&(end, end_log, depth)) = pending.last() {
            let (start, start_log) = (out_params[out_params.len() - 1], out_logs[out_logs.len() - 1]);
            let steep = compare_exact(
                (end_log - start_log).abs(),
                most,
                "a ratio of slopes against the bound of the refinement, which is the decision: a piece at the bound \
                 is fine",
            ) == Ordering::Greater;
            if steep && depth < CHART_MAX_HALVINGS {
                let middle = (start + end) * 0.5;
                pending.push((middle, log_at(middle), depth + 1));
                // The piece from the start to the middle is looked at next, then the one from there to the end,
                // which keeps its own depth.
                let last = pending.len() - 1;
                pending[last - 1].2 = depth + 1;
                continue;
            }
            out_params.push(end);
            out_logs.push(end_log);
            pending.pop();
        }
    }
    (out_params, out_logs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn region(u: (f64, f64), v: (f64, f64)) -> Box2 {
        Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1))
    }

    /// The least lengths of a unit step with which every parameter line across `r` is at least `shortest` long.
    fn across(r: Box2, shortest: f64) -> Vec2 {
        let width = r.max - r.min;
        Vec2::new(shortest / width.x, shortest / width.y)
    }

    /// The lengths of a unit step in u and in v at a point.
    type Lengths = (f64, f64);

    /// The finest grid of a chart.
    const FINEST: [usize; 2] = [CHART_PIECES; 2];

    /// The lengths of a grid for [`Chart::conformal`] from those of a point, `lengths(u, v)`.
    fn pointwise(lengths: impl Fn(f64, f64) -> Lengths) -> impl Fn(&[f64], &[f64], &mut [Lengths]) {
        move |us, vs, out| {
            for (i, &u) in us.iter().enumerate() {
                for (j, &v) in vs.iter().enumerate() {
                    out[i * vs.len() + j] = lengths(u, v);
                }
            }
        }
    }

    #[test]
    fn an_axis_maps_and_inverts_inside_and_beyond_its_nodes() {
        let axis = ChartAxis::integrated(vec![0.0, 1.0, 3.0], &[1.0, 3.0, 1.0]);
        // From 0: 2 at 1 (the mean slope 2), 2 + 2·2 = 6 at 3.
        assert_eq!(axis.map(1.0), 2.0);
        assert_eq!(axis.map(3.0), 6.0);
        assert_eq!(axis.map(2.0), 4.0);
        // Beyond: with the slopes at the ends.
        assert_eq!(axis.map(-1.0), -1.0);
        assert_eq!(axis.map(5.0), 8.0);
        for t in [-2.0, 0.0, 0.5, 1.0, 2.5, 3.0, 4.0] {
            assert!((axis.inverse(axis.map(t)) - t).abs() < 1e-14, "{t}");
        }
        assert_eq!(ChartAxis::linear(2.5).map(-2.0), -5.0);
        assert_eq!(ChartAxis::linear(2.5).inverse(5.0), 2.0);
    }

    #[test]
    fn the_chart_of_a_cylinder_is_affine_with_its_lengths() {
        // |S_u| = r, |S_v| = 1: the conformal chart is the unrolled mantle, the special case of the affine one.
        let r = 50.0;
        let whole = region((0.0, 6.0), (-10.0, 10.0));
        let chart = Chart::conformal(whole, across(whole, 1.0), FINEST, pointwise(|_, _| (r, 1.0)));
        let affine = Chart::affine(Vec2::new(r, 1.0));
        for uv in [Vec2::new(0.5, -3.0), Vec2::new(4.0, 9.0), Vec2::new(7.0, 12.0)] {
            let (a, b) = (
                chart.to_plane(uv) - chart.to_plane(Vec2::new(0.0, -10.0)),
                affine.to_plane(uv) - affine.to_plane(Vec2::new(0.0, -10.0)),
            );
            assert!((a - b).length() < 1e-9, "{uv:?}: {a:?} against {b:?}");
        }
    }

    #[test]
    fn lengths_above_the_least_ones_are_kept_and_those_below_taken_as_the_least() {
        // A region twice as long as wide with lengths of 1: above the least ones the chart keeps its shape, a unit of
        // the chart a unit of length in both directions.
        let whole = region((0.0, 92.0), (0.0, 47.0));
        let kept = Chart::conformal(whole, Vec2::new(0.5, 0.25), FINEST, pointwise(|_, _| (1.0, 1.0)));
        let from = kept.to_plane(whole.min);
        for uv in [Vec2::new(92.0, 47.0), Vec2::new(10.0, 40.0), Vec2::new(60.0, 3.0)] {
            assert!((kept.to_plane(uv) - from - uv).length() < 1e-9, "{uv:?}");
        }
        // A length below the least one is taken as the least one: the chart of the lengths (0.1, 1) with the least
        // length 0.5 along u is the affine one of (0.5, 1).
        let floored = Chart::conformal(whole, Vec2::new(0.5, 0.25), FINEST, pointwise(|_, _| (0.1, 1.0)));
        let affine = Chart::affine(Vec2::new(0.5, 1.0));
        let from = floored.to_plane(whole.min);
        for uv in [Vec2::new(92.0, 47.0), Vec2::new(10.0, 40.0), Vec2::new(60.0, 3.0)] {
            assert!(
                (floored.to_plane(uv) - from - affine.to_plane(uv)).length() < 1e-9,
                "{uv:?}"
            );
        }
    }

    #[test]
    fn the_chart_of_a_surface_of_revolution_is_conformal() {
        // A torus: |S_u| = R + r·cos v, |S_v| = r. The ratio of the slopes is the ratio of the lengths at every node.
        let (major, minor) = (75.0, 45.0);
        let lengths = |_: f64, v: f64| (major + minor * pm_numerics::cos(v), minor);
        let whole = region((0.0, 2.0), (-1.0, 4.0));
        let chart = Chart::conformal(whole, across(whole, 1.0), FINEST, pointwise(lengths));
        let n = CHART_PIECES as f64;
        for j in [0.0, 7.0, 16.0, 31.0] {
            let v = -1.0 + 5.0 * j / n;
            let dv = 5.0 / n;
            let slope_v = (chart.v.map(v + dv) - chart.v.map(v)) / dv;
            let slope_u = (chart.u.map(1.5) - chart.u.map(0.5)) / 1.0;
            let (su, sv) = (lengths(0.0, v + dv / 2.0), lengths(0.0, v));
            // Between nodes the slope is the mean of the slopes at the nodes, so the ratio holds to the change of
            // the length over a piece.
            let expected = su.0 / sv.1;
            let got = slope_u / slope_v;
            assert!(
                (got / expected - 1.0).abs() < 0.02,
                "at v = {v}: {got} against {expected}"
            );
        }
        // A unit of the chart is about a unit of length: the slope of X is the geometric mean of the radii.
        let slope_u = chart.u.map(1.0) - chart.u.map(0.0);
        assert!(slope_u > major - minor && slope_u < major + minor, "{slope_u}");
    }

    #[test]
    fn a_pole_stays_at_a_finite_place_of_the_chart() {
        // A sphere of radius 10 with u the longitude: |S_u| = 10·cos v vanishes at the poles.
        let rho = 10.0;
        let lengths = |_: f64, v: f64| (rho * pm_numerics::cos(v), rho);
        let half = std::f64::consts::FRAC_PI_2;
        let whole = region((0.0, std::f64::consts::TAU), (-half, half));
        let chart = Chart::conformal(whole, across(whole, 0.5), FINEST, pointwise(lengths));
        let (bottom, top) = (chart.v.map(-half), chart.v.map(half));
        assert!(bottom.is_finite() && top.is_finite() && top > bottom);
        // Symmetric about the equator.
        let equator = chart.v.map(0.0);
        assert!(((equator - bottom) - (top - equator)).abs() < 1e-9 * (top - bottom));
        // Stretched towards the poles: the last piece is longer in the chart than the one at the equator.
        let piece = std::f64::consts::PI / CHART_PIECES as f64;
        assert!(chart.v.map(half) - chart.v.map(half - piece) > 2.0 * (chart.v.map(piece) - equator));
        // Between neighbouring nodes the slope changes by at most the ratio, also in the last piece of the grid,
        // where the conformal slope grows from 10 to the one of the shortest parallel.
        let (nodes, values) = (&chart.v.params, &chart.v.values);
        assert!(nodes.len() > CHART_PIECES + 1, "the pieces at the poles are halved");
        let slopes: Vec<f64> = (0..nodes.len() - 1)
            .map(|k| (values[k + 1] - values[k]) / (nodes[k + 1] - nodes[k]))
            .collect();
        for w in slopes.windows(2) {
            let ratio = w[0].max(w[1]) / w[0].min(w[1]);
            assert!(ratio <= CHART_SLOPE_RATIO * 1.01, "{ratio}");
        }
    }

    #[test]
    fn a_coarser_grid_gives_the_chart_of_the_finest_where_the_lengths_change_slowly() {
        // Constant lengths: the chart is the affine one whatever the grid.
        let whole = region((0.0, 6.0), (-10.0, 10.0));
        let finest = Chart::conformal(whole, across(whole, 1.0), FINEST, pointwise(|_, _| (50.0, 1.0)));
        let coarsest = Chart::conformal(whole, across(whole, 1.0), [1, 1], pointwise(|_, _| (50.0, 1.0)));
        assert!(chart_distance(&finest, &coarsest, whole) < 1e-12);
        // Lengths that change by a tenth over the region, in both directions and not as a product: a grid of two
        // pieces by three gives the chart of the finest one within a hundredth of its size.
        let lengths = |u: f64, v: f64| (2.0 + 0.1 * u + 0.05 * u * v, 1.0 + 0.1 * v * v);
        let r = region((0.0, 1.0), (0.0, 1.0));
        let finest = Chart::conformal(r, across(r, 0.1), FINEST, pointwise(lengths));
        let coarse = Chart::conformal(r, across(r, 0.1), [2, 3], pointwise(lengths));
        let apart = chart_distance(&finest, &coarse, r);
        assert!(apart < 0.01, "{apart}");
        assert_eq!(coarse.u.params.len(), 3);
        assert_eq!(coarse.v.params.len(), 4);
        // Where the slopes of two nodes of a coarse grid differ by more than the ratio, nodes come between them as
        // on the finest one.
        let steep = |_: f64, v: f64| (exp(3.0 * v), 1.0);
        let chart = Chart::conformal(r, across(r, 0.1), [2, 2], pointwise(steep));
        let (nodes, values) = (&chart.v.params, &chart.v.values);
        assert!(nodes.len() > 3, "{nodes:?}");
        let slopes: Vec<f64> = (0..nodes.len() - 1)
            .map(|k| (values[k + 1] - values[k]) / (nodes[k + 1] - nodes[k]))
            .collect();
        for w in slopes.windows(2) {
            let ratio = w[0].max(w[1]) / w[0].min(w[1]);
            assert!(ratio <= CHART_SLOPE_RATIO * 1.01, "{ratio}");
        }
    }

    #[test]
    #[should_panic(expected = "between 1 and")]
    fn a_grid_without_a_piece_is_a_bug() {
        let r = region((0.0, 1.0), (0.0, 1.0));
        let _ = Chart::conformal(r, across(r, 0.1), [0, 4], pointwise(|_, _| (1.0, 1.0)));
    }

    #[test]
    fn a_piece_is_halved_until_its_slopes_are_close_or_it_has_been_halved_enough() {
        // ln of the slope rising by 2 over [0, 1]: halvings until neighbouring nodes differ by at most ln 1.25.
        let (params, logs) = refined(vec![0.0, 1.0], vec![0.0, 2.0], |t| 2.0 * t);
        let most = ln(CHART_SLOPE_RATIO);
        assert!(logs.windows(2).all(|w| w[1] - w[0] <= most + 1e-12), "{logs:?}");
        assert!(params.windows(2).all(|w| w[1] > w[0]));
        assert_eq!(params.len(), 17, "2 / ln 1.25 = 9 pieces, the next power of two 16");
        // A jump stays a jump: halved as often as allowed, no more.
        let (params, _) = refined(vec![0.0, 1.0], vec![0.0, 2.0], |t| if t < 0.3 { 0.0 } else { 2.0 });
        let shortest = params.windows(2).map(|w| w[1] - w[0]).fold(f64::INFINITY, f64::min);
        assert_eq!(shortest, 1.0 / f64::from(1u32 << CHART_MAX_HALVINGS));
    }

    /// The largest distance between the points of two charts over a grid of `region`, relative to the size of the
    /// first.
    fn chart_distance(a: &Chart, b: &Chart, region: Box2) -> f64 {
        let size = (a.to_plane(region.max) - a.to_plane(region.min)).length();
        let mut worst = 0.0f64;
        for i in 0..=10 {
            for j in 0..=10 {
                let w = region.max - region.min;
                let uv = region.min + Vec2::new(w.x * i as f64 / 10.0, w.y * j as f64 / 10.0);
                worst = worst.max((a.to_plane(uv) - b.to_plane(uv)).length() / size);
            }
        }
        worst
    }

    #[test]
    fn a_chart_along_one_coordinate_is_the_conformal_chart() {
        // The special case against the general one: lengths of a torus (depending on v, the parallels shrinking to
        // the floor of the shortest line inside), of an extrusion (depending on u) and constant ones.
        let r = region((0.2, 4.0), (-2.5, 2.9));
        let torus = |v: f64| (3.0 + 2.9 * pm_numerics::cos(v), 2.9);
        let profile = |u: f64| (1.0 + 0.8 * pm_numerics::sin(u), 1.0);
        let constant = |_: f64| (2.0, 1.0);
        type Lengths<'a> = &'a dyn Fn(f64) -> (f64, f64);
        let cases: [(ParameterAxis, Lengths<'_>); 3] = [
            (ParameterAxis::V, &torus),
            (ParameterAxis::U, &profile),
            (ParameterAxis::V, &constant),
        ];
        for (axis, lengths) in cases {
            let along = Chart::conformal_along(r, across(r, 0.3), axis, lengths);
            let general = Chart::conformal(
                r,
                across(r, 0.3),
                FINEST,
                pointwise(|u, v| lengths(if axis == ParameterAxis::U { u } else { v })),
            );
            assert!(chart_distance(&general, &along, r) < 1e-12, "{axis:?}");
        }
    }

    #[test]
    fn a_stretched_chart_scales_each_axis_and_inverts() {
        let r = region((0.0, 2.0), (-1.0, 1.0));
        let chart = Chart::conformal_along(r, across(r, 0.1), ParameterAxis::V, |v| (2.0 + v, 1.0));
        let stretched = chart.clone().stretched(Vec2::new(1.0, 0.25));
        for uv in [Vec2::new(0.5, -0.5), Vec2::new(1.5, 0.75), Vec2::new(3.0, 2.0)] {
            let (p, q) = (chart.to_plane(uv), stretched.to_plane(uv));
            assert_eq!(q, Vec2::new(p.x, p.y * 0.25));
            assert!((stretched.to_uv(q) - uv).length() < 1e-14);
        }
    }

    #[test]
    #[should_panic(expected = "positive factor")]
    fn a_chart_stretched_by_zero_is_a_bug() {
        let _ = Chart::affine(Vec2::new(1.0, 1.0)).stretched(Vec2::new(1.0, 0.0));
    }
}
