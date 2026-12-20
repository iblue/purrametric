//! Departure from a support which is a graph in a given direction.
//! The chart is one-to-one on its whole rectangle. Each test cell
//! encloses its own lift into that same chart.

use std::cmp::Ordering;

use pm_numerics::{
    Box2, CORRECTOR_TARGET, Mat3, Newton, Range, Vec2, Vec3, compare_exact, cross_of_ranges, dot_of_ranges, is_sliver,
    part_bound,
};

use crate::{FIT_MAX_SPANS, HigherDerivativeBounds, Ribbon, Surface, SurfaceDerivatives, SurfaceEval};
use pm_cache::KeyedCache;

type Vector = [Range; 3];

/// A Taylor enclosure over a coordinate rectangle. Recover the
/// derivatives in the original coordinates by undoing the two
/// half widths. Only second derivatives of the wall are used.
struct Cell {
    ribbon: Ribbon,
    half: Vec2,
}

impl Cell {
    /// The enclosure over `region` with the bounds of the higher partials over it.
    fn new(surface: &impl SurfaceEval, region: Box2) -> Option<Self> {
        Self::within(surface, region, |region| surface.tight_higher_derivative_bounds(region))
    }

    /// The enclosure over `region`, a region in the domain of `surface`, with the bounds of the higher partials
    /// `higher` gives for it: bounds over `region`, or over any box that holds it. The expansion about the centre
    /// covers a box that holds `region` to rounding, and may reach past it, and past the domain, by that rounding; the
    /// enclosure holds for the points of `region`, whose remainders the bounds over `region` give along the segments
    /// from the centre ([`Ribbon::within`]), and is used only for them. None for a region that is not finite, is a
    /// sliver in either direction, or does not lie in the domain.
    fn within(
        surface: &impl SurfaceEval,
        region: Box2,
        higher: impl FnOnce(Box2) -> Option<HigherDerivativeBounds>,
    ) -> Option<Self> {
        if !region.is_finite() || is_sliver(region.min.x, region.max.x) || is_sliver(region.min.y, region.max.y) {
            return None;
        }
        if !surface.domain(region).is_whole(region) {
            return None;
        }
        let at = region.center();
        let size = |i| {
            Range::new(region.min.component(i), region.max.component(i))
                .reach_from(at.component(i))
                .value()
        };
        let half = Vec2::new(size(0), size(1));
        let ribbon = Ribbon::within(surface, at, Vec2::X * half.x, Vec2::Y * half.y, &higher(region)?)?;
        Some(Self { ribbon, half })
    }

    fn at(&self, i: usize, j: usize) -> Vector {
        let d = self.ribbon.over(i, j, Range::new(-1.0, 1.0));
        let scale = (0..i).fold(Range::point(1.0), |s, _| s.scaled(self.half.x));
        let scale = (0..j).fold(scale, |s, _| s.scaled(self.half.y));
        d.map(|r| r.over(scale))
    }
}

/// Inverse of [A B e] for all A and B in the two derivative boxes.
/// This includes the two partials averaged over any straight segment.
struct FrameBounds {
    rows: [Vector; 3],
    determinant: Range,
}

impl FrameBounds {
    /// Hull the two partials separately. Regularity of each cell
    /// alone would leave the projected chords between cells untested.
    fn over(wall: &Surface, bounds: Box2, e: Vec3) -> Option<Self> {
        // Take the hull in the dual frame at the centre. Averaging
        // commutes with any fixed linear map C. A nonsingular
        // enclosure of C [A B e] certifies both factors, even with
        // rounding in the choice of C.
        let at = bounds.center();
        let d = wall.derivatives(at.x, at.y, 1);
        let c = Mat3::from_columns(d.at(1, 0), d.at(0, 1), e).inverse()?;
        let map = |v| std::array::from_fn(|i| dot_of_ranges(Range::coordinates_of(c.row(i)), v));
        let axis = map(Range::coordinates_of(e));
        let mut n = 1;
        while n * n <= FIT_MAX_SPANS {
            let mut hull: Option<crate::nurbs_inverse::Tangents> = None;
            let x = |k| part_bound(bounds.min.x, bounds.max.x, n, k);
            let y = |k| part_bound(bounds.min.y, bounds.max.y, n, k);
            for i in 0..n {
                for j in 0..n {
                    let region = Box2::new(Vec2::new(x(i), y(j)), Vec2::new(x(i + 1), y(j + 1)));
                    let partials = Cell::new(wall, region)?;
                    let pair = crate::nurbs_inverse::Tangents([partials.at(1, 0), partials.at(0, 1)].map(map));
                    hull = Some(match hull {
                        None => pair,
                        Some(prev) => prev.union(pair),
                    });
                }
            }
            if let Some(mut frame) = Self::new(hull?.0, axis) {
                // Express (C [A B e])⁻¹ C on displacements in space.
                frame.rows = frame
                    .rows
                    .map(|row| std::array::from_fn(|i| dot_of_ranges(row, Range::coordinates_of(c.column(i)))));
                return Some(frame);
            }
            n *= 2;
        }
        None
    }
    fn new([a, b]: [Vector; 2], e: Vector) -> Option<Self> {
        let rows = [cross_of_ranges(b, e), cross_of_ranges(e, a), cross_of_ranges(a, b)];
        let determinant = dot_of_ranges(rows[2], e);
        determinant
            .meet_exact(Range::point(0.0))
            .is_none()
            .then_some(Self { rows, determinant })
    }

    fn component(&self, d: Vector, i: usize) -> Range {
        dot_of_ranges(self.rows[i], d).over(self.determinant)
    }
}

/// Bounds from [`SurfaceGraph::height`]. Both boundary lines and
/// the interior use the same lift to a single certified chart.
#[derive(Clone, Copy, Debug)]
pub struct GraphHeights {
    /// Signed height over the entire rectangle.
    pub height: Range,
    /// Derivative of the height with respect to the first parameter u.
    pub along: Range,
    /// Derivative of the height with respect to the second parameter v.
    pub rate: Range,
    /// Heights at the lower and upper limits of v, each over all of u.
    pub ends: [Range; 2],
}

/// Along every line parallel to the unit vector e the chart has at
/// most one point. A zero projected chord would contradict the
/// determinant bound for the mean partials on that chord.
/// [`Self::new`] establishes that bound throughout the rectangle.
///
/// # Cost
/// A few words, the bounds of the frame and the bounds of the higher partials of the wall kept per union of its spans
/// that a height asked for ([`SpanBounds`]).
pub struct SurfaceGraph<'s> {
    wall: &'s Surface,
    bounds: Box2,
    e: Vec3,
    frame: FrameBounds,
    higher: SpanBounds,
}

/// The bounds of the higher partials of a surface over a rectangle of its parameters, kept per union of whole spans:
/// a region takes those over the smallest union of the spans of the rectangle that holds it ([`SpanBounds::over`]).
/// That union crosses exactly the lines between spans the region crosses, so a region within one span keeps the order
/// of the bounds of its span, as the bounds over the region itself do; the bounds over the union hold over the region.
///
/// Invariant: `u` and `v` are the boundaries of the spans of the surface in the rectangle ([`SurfaceEval::spans`]),
/// ascending with its edges; a kept entry holds the bounds of the surface over the union of the spans its key names.
/// Established by [`SpanBounds::new`] and [`SpanBounds::over`], which builds an entry from the surface alone.
///
/// # Cost
/// The boundaries of the spans; per union asked for, its key and the bounds (about a hundred bytes) and one call of
/// [`SurfaceEval::tight_higher_derivative_bounds`]. A lookup takes O(log n) comparisons per direction.
struct SpanBounds {
    u: Vec<f64>,
    v: Vec<f64>,
    kept: KeyedCache<[usize; 4], Option<HigherDerivativeBounds>>,
}

impl SpanBounds {
    fn new(surface: &impl SurfaceEval, rectangle: Box2) -> Self {
        let (u, v) = surface.spans(rectangle);
        Self {
            u,
            v,
            kept: KeyedCache::new(),
        }
    }

    /// The bounds of the higher partials of `surface`, the surface of [`SpanBounds::new`], over the smallest union of
    /// whole spans that holds `region`; empty where the surface has none.
    ///
    /// # Preconditions
    /// `region` lies in the rectangle and is not a sliver.
    fn over(&self, surface: &impl SurfaceEval, region: Box2) -> Option<HigherDerivativeBounds> {
        // The spans whose interior the region meets: a region that ends on a line between two spans does not reach the
        // span beyond it. The union holds the region exactly, so the ends compare to the bit.
        let meeting = |ends: &[f64], lo: f64, hi: f64| {
            let first = ends[1..].partition_point(|&end| {
                compare_exact(end, lo, "the end of a span against the start of a region it holds") != Ordering::Greater
            });
            let beyond = ends[..ends.len() - 1].partition_point(|&start| {
                compare_exact(start, hi, "the start of a span against the end of a region it holds") == Ordering::Less
            });
            assert!(first < beyond, "the region lies in the rectangle");
            [first, beyond]
        };
        let [u0, u1] = meeting(&self.u, region.min.x, region.max.x);
        let [v0, v1] = meeting(&self.v, region.min.y, region.max.y);
        self.kept.get_or_build([u0, u1, v0, v1], || {
            let union = Box2::new(Vec2::new(self.u[u0], self.v[v0]), Vec2::new(self.u[u1], self.v[v1]));
            surface.tight_higher_derivative_bounds(union)
        })
    }
}

impl<'s> SurfaceGraph<'s> {
    /// Certify that the restriction of `wall` to `bounds` is a graph along `e`.
    ///
    /// # Parameters
    /// - `wall` supplies the chart.
    /// - `bounds` limits the chart in its parameter plane.
    /// - `e` is the direction in which heights increase.
    ///
    /// # Returns
    /// A one-to-one projection onto the plane normal to `e`. Returns
    /// `None` if the chart or its interval inverse cannot be established.
    ///
    /// # Preconditions
    /// `e` is a unit vector.
    ///
    /// # Cost
    /// O(n) Taylor enclosures for n cells in the final grid, at most
    /// [`FIT_MAX_SPANS`] cells in a grid. Constant auxiliary storage.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceGraph};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    /// let chart = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// assert!(SurfaceGraph::new(&wall, chart, Vec3::Z).is_some());
    /// assert!(SurfaceGraph::new(&wall, chart, Vec3::X).is_none());
    /// ```
    pub fn new(wall: &'s Surface, bounds: Box2, e: Vec3) -> Option<Self> {
        assert!(e.is_unit(), "a height is measured along a unit vector");
        if !bounds.is_finite() || !wall.domain(bounds).is_whole(bounds) {
            return None;
        }
        let frame = FrameBounds::over(wall, bounds, e)?;
        Some(Self {
            wall,
            bounds,
            e,
            frame,
            higher: SpanBounds::new(wall, bounds),
        })
    }

    /// Whether a closed parameter rectangle has a lift wholly inside
    /// this chart, including its boundary. Translate the rectangle by
    /// one fixed number of periods per axis. The translation and the
    /// resulting bounds are enclosed with outward rounding.
    ///
    /// # Parameters
    /// - `region` is a rectangle on the same support in any turn.
    ///
    /// # Returns
    /// False leaves coverage open, including a tie at the limit of
    /// the chart that cannot be resolved after translation.
    ///
    /// # Preconditions
    /// The rectangle is finite and nonempty.
    ///
    /// # Cost
    /// Constant time and storage.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceGraph};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    /// let bounds = Box2::new(Vec2::ZERO, Vec2::new(1.0,1.0));
    /// let graph = SurfaceGraph::new(&wall, bounds, Vec3::Z).unwrap();
    /// assert!(graph.covers(bounds));
    /// assert!(!graph.covers(Box2::new(-Vec2::X, Vec2::Y)));
    /// ```
    pub fn covers(&self, region: Box2) -> bool {
        assert!(region.is_finite() && !region.is_empty(), "a finite part of the support");
        let (u, v) = self.wall.periods();
        let in_chart = |axis: usize, period: Option<f64>| {
            let from = region.center().component(axis);
            let to = self.bounds.center().component(axis);
            let shift = period.map_or(Range::point(0.0), |p| {
                Range::point(p).scaled(crate::periods_between(from, to, p))
            });
            let lifted = Range::new(region.min.component(axis), region.max.component(axis)).plus(shift);
            let extent = Range::new(self.bounds.min.component(axis), self.bounds.max.component(axis));
            pm_numerics::equal_exact(
                &extent.meet_exact(lifted),
                &Some(lifted),
                "the complete translated enclosure must fit within the chart",
            )
        };
        in_chart(0, u) && in_chart(1, v)
    }

    /// Bound the absolute height of any point with a lift to this
    /// chart that lies within `distance` of any point of the chart.
    ///
    /// The difference from the second point is a linear combination
    /// of the two mean partials between it and the lift, plus e times
    /// the height. The last row of the inverse recovers this height.
    ///
    /// # Preconditions
    /// The distance is a nonnegative length. Both parameter pairs
    /// belong to this same graph.
    ///
    /// # Cost
    /// Constant time and storage.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceGraph};
    /// use pm_numerics::{Box2, UpperBound, Vec2, Vec3};
    ///
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    /// let chart = Box2::new(Vec2::ZERO, Vec2::new(1.0,1.0));
    /// let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
    /// assert!(graph.height_within(UpperBound::new(1.0)).value() >= 1.0);
    /// ```
    pub fn height_within(&self, distance: pm_numerics::UpperBound) -> pm_numerics::UpperBound {
        let row = self.frame.rows[2].map(|x| x.over(self.frame.determinant));
        pm_numerics::UpperBound::length_over(row) * distance
    }

    /// The affine predictor for the lift of P to S in direction e: the lift w and the height h of P, and the two
    /// partials of P in the frame [A B e] of S at w, whose first two coordinates are the rates of the lift and whose
    /// third is the rate of the height. No accuracy of this approximation is assumed in the proof.
    fn predictor(&self, band: &SurfaceDerivatives) -> Option<(Vec2, Vec3, Vec3, f64)> {
        let p = band.at(0, 0);
        let frame = |at: &SurfaceDerivatives| Mat3::from_columns(at.at(1, 0), at.at(0, 1), self.e);
        let centre = self.bounds.center();
        let [u, v, height] = Newton::solve(
            |&[u, v, h]| {
                let at = self.wall.derivatives(u, v, 1);
                let d = at.at(0, 0) + self.e * h - p;
                let matrix = frame(&at);
                (d.into(), std::array::from_fn(|i| matrix.row(i).into()))
            },
            [centre.x, centre.y, 0.0],
            [self.bounds.min.x, self.bounds.min.y, f64::NEG_INFINITY],
            [self.bounds.max.x, self.bounds.max.y, f64::INFINITY],
            CORRECTOR_TARGET,
        )
        .ok()?;
        let inverse = frame(&self.wall.derivatives(u, v, 1)).inverse()?;
        Some((
            Vec2::new(u, v),
            inverse * band.at(1, 0),
            inverse * band.at(0, 1),
            height,
        ))
    }

    /// Bound the signed height of a second Surface over this graph and
    /// both its partial derivatives in the parameters of that Surface.
    ///
    /// With D = P − S(w) − e h at a predicted lift w and height h, solve
    /// D = A δu + B δv + e (g − h) for the correction δ and height g. A and B are the mean partials
    /// from w to w+δ. Along the path from zero to D the bound on
    /// the correction keeps the solution in the chart interior.
    ///
    /// The correction is taken from D less e times the predicted rates of the height across the cell, a residual of
    /// the second order in the size of the cell: the first two rows of the inverse of every frame [A B e] map e to zero,
    /// so the correction is the same, and the widths of their bounds no longer carry the change of the height across
    /// the cell into the chart coordinates.
    ///
    /// # Parameters
    /// - `band` is the Surface to compare with the graph.
    /// - `r` is the parameter rectangle on `band`.
    ///
    /// # Returns
    /// Enclosures of height and rate throughout the rectangle. Returns
    /// `None` for unresolved widths, unavailable Taylor bounds or a lift
    /// that cannot be enclosed in the interior of this chart.
    ///
    /// # Preconditions
    /// The two Surfaces are in the same coordinate system. `band_bounds` bounds the partials of the third and the
    /// fourth order of `band` over a box holding `r`.
    ///
    /// # Cost
    /// One local Newton solve and three Taylor enclosures; the bounds of the higher partials of the wall over the unions
    /// of its spans the two lifted regions meet, built on the first height that asks for them and kept with the graph.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface, SurfaceEval, SurfaceGraph};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = |p| Surface::Plane(Plane::new(Frame::new(p, Vec3::Z, Vec3::X).unwrap()));
    /// let chart = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let wall = plane(Vec3::ZERO);
    /// let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
    /// let cell = Box2::new(Vec2::new(0.25, 0.25), Vec2::new(0.75, 0.75));
    /// let band = plane(Vec3::Z);
    /// let bounds = band.tight_higher_derivative_bounds(cell).unwrap();
    /// let h = graph.height(&band, cell, &bounds).unwrap();
    /// assert!(h.height.lo() > 0.0 && h.rate.lo() <= 0.0 && h.rate.hi() >= 0.0);
    /// ```
    pub fn height(
        &self,
        band: &impl SurfaceEval,
        r: Box2,
        band_bounds: &HigherDerivativeBounds,
    ) -> Option<GraphHeights> {
        let source = Cell::within(band, r, |_| Some(*band_bounds))?;
        let at = r.center();
        let (w, u, v, height) = self.predictor(&band.derivatives(at.x, at.y, 1))?;
        let (a, b) = (source.half.x, source.half.y);
        let (s, t) = (Vec2::new(u.x, u.y) * a, Vec2::new(v.x, v.y) * b);
        let whole = Range::new(-1.0, 1.0);
        let image = |i: usize| {
            Range::point(w.component(i))
                .plus(whole.scaled(s.component(i)))
                .plus(whole.scaled(t.component(i)))
        };
        let inside = |i: usize, x: Range| {
            let below = |a, b| {
                compare_exact(
                    a,
                    b,
                    "the outward-rounded enclosure must stay strictly inside the certified chart",
                ) == Ordering::Less
            };
            below(self.bounds.min.component(i), x.lo()) && below(x.hi(), self.bounds.max.component(i))
        };
        if !(0..2).all(|i| inside(i, image(i))) {
            return None;
        }
        let lift = Box2::new(
            Vec2::new(image(0).lo(), image(1).lo()),
            Vec2::new(image(0).hi(), image(1).hi()),
        );
        let target = Ribbon::within(self.wall, w, s, t, &self.higher.over(self.wall, lift)?)?;
        // The inverse maps e to (0, 0, 1). Remove a common nominal
        // height before taking interval products so its uncertainty
        // cannot widen the correction to the chart coordinates.
        let shift = Range::point(height);
        let direction = Range::coordinates_of(self.e);
        let along_e = |length: f64| direction.map(|x| x.times(Range::point(length)));
        let still = [Range::point(0.0); 3];
        let apart = source.ribbon.minus(&target).displaced(along_e(height), still, still);
        let d = apart
            .displaced(still, along_e(u.z * a), along_e(v.z * b))
            .over(0, 0, whole);
        let corrected = |i: usize| image(i).plus(Range::new(0.0, 1.0).times(self.frame.component(d, i)));
        let (x, y) = (corrected(0), corrected(1));
        if !inside(0, x) || !inside(1, y) {
            return None;
        }
        let region = Box2::new(Vec2::new(x.lo(), y.lo()), Vec2::new(x.hi(), y.hi()));
        let partials = Cell::within(self.wall, region, |_| self.higher.over(self.wall, region))?;
        let local = FrameBounds::new([partials.at(1, 0), partials.at(0, 1)], direction)?;
        let axis = local.rows[2];
        let height = |across| {
            apart
                .projected_over(0, 0, across, axis)
                .over(local.determinant)
                .plus(shift)
        };
        // P_t − S'(w+δ)t = D_t − S″[δ,t] in mean value form.
        // Projecting along the normal removes all tangent terms.
        let [dx, dy] = [0, 1].map(|i| local.component(d, i));
        let [uu, uv, vv] = [partials.at(2, 0), partials.at(1, 1), partials.at(0, 2)];
        let derivative = |i, j, t: Vec2, scale| {
            let rate = apart.projected_over(i, j, whole, axis);
            let change = std::array::from_fn(|i| {
                uu[i]
                    .times(dx.scaled(t.x))
                    .plus(uv[i].times(dx.scaled(t.y).plus(dy.scaled(t.x))))
                    .plus(vv[i].times(dy.scaled(t.y)))
            });
            rate.minus(dot_of_ranges(change, axis))
                .over(local.determinant)
                .over(Range::point(scale))
        };
        // Each stored limit may fall just inside the outward-rounded
        // ribbon. Enclose its actual coordinate before taking the line.
        let line = |v| {
            let at_v = Range::point(v).minus(Range::point(at.y)).over(Range::point(b));
            Some(height(at_v.meet_exact(whole)?))
        };
        Some(GraphHeights {
            height: height(whole),
            along: derivative(1, 0, s, a),
            rate: derivative(0, 1, t, b),
            ends: [line(r.min.y)?, line(r.max.y)?],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Curve, Cylinder, ExtrusionSurface, Frame, KnotVector, NurbsCurve, Plane, Sphere};
    use std::f64::consts::PI;
    use std::sync::Arc;

    /// The height enclosure of `band` over `r` with the bounds of its higher partials over `r` itself.
    fn height_over(graph: &SurfaceGraph<'_>, band: &Surface, r: Box2) -> Option<GraphHeights> {
        graph.height(band, r, &band.tight_higher_derivative_bounds(r)?)
    }

    #[test]
    fn a_region_takes_the_bounds_of_the_union_of_the_spans_it_meets() {
        // A bicubic whose third derivative along u jumps at its knot 0.5: no fourth derivative across it.
        let u = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).unwrap());
        let v = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).unwrap());
        let points = (0..5)
            .flat_map(|i| (0..4).map(move |j| Vec3::new(i as f64, j as f64, f64::from(u8::from((i * j) % 3 == 1)))))
            .collect();
        let wall = Surface::Nurbs(Arc::new(crate::NurbsSurface::new(u, v, points, vec![]).unwrap()));
        let rectangle = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let kept = SpanBounds::new(&wall, rectangle);
        let first = Box2::new(Vec2::ZERO, Vec2::new(0.5, 1.0));
        let own = |r: Box2| wall.tight_higher_derivative_bounds(r).unwrap();
        // The special case, the bounds over the region itself, against the general one, those over the union of the
        // spans it meets: the union holds the region, so its bounds are at least as large, and it has the same order.
        for (region, union) in [
            (Box2::new(Vec2::new(0.1, 0.2), Vec2::new(0.4, 0.7)), first),
            (Box2::new(Vec2::new(0.25, 0.2), Vec2::new(0.5, 0.7)), first),
            (Box2::new(Vec2::new(0.4, 0.2), Vec2::new(0.6, 0.7)), rectangle),
        ] {
            let bounds = kept.over(&wall, region).unwrap();
            assert_eq!(bounds, own(union), "{region:?}");
            let alone = own(region);
            let pairs = bounds
                .third
                .iter()
                .zip(&alone.third)
                .chain(bounds.fourth.iter().zip(&alone.fourth));
            for (b, a) in pairs {
                assert!(b.value() >= a.value(), "{region:?}: {b:?} against {a:?}");
                assert_eq!(b.is_finite(), a.is_finite(), "{region:?}: the order of the region");
            }
        }
        assert!(
            own(rectangle).fourth.iter().all(|b| !b.is_finite()) && own(first).fourth.iter().all(|b| b.is_finite())
        );
    }

    #[test]
    fn the_chart_and_the_lift_require_two_resolved_intervals() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let corner = Vec2::new(1.0, 1.0);
        let bounds = Box2::new(-corner, corner);
        let graph = SurfaceGraph::new(&wall, bounds, Vec3::Z).unwrap();
        for r in [Box2::from_point(Vec2::ZERO), Box2::new(-Vec2::Y, Vec2::Y)] {
            assert!(SurfaceGraph::new(&wall, r, Vec3::Z).is_none());
            assert!(height_over(&graph, &wall, r).is_none());
        }
        assert!(graph.covers(bounds));
        assert!(!graph.covers(Box2::new(-corner, corner * 2.0)));
        assert!(height_over(&graph, &wall, bounds).is_none());
        let interior = Box2::new(-corner * 0.5, corner * 0.5);
        let h = height_over(&graph, &wall, interior).unwrap();
        for bound in [h.height, h.along, h.rate, h.ends[0], h.ends[1]] {
            assert!(bound.lo() <= 0.0 && bound.hi() >= 0.0);
        }
    }

    #[test]
    fn height_near_a_graph_accounts_for_an_oblique_projection() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let chart = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        for z in [1.0, 0.8, -0.8] {
            let axis = Vec3::new(0.0, pm_numerics::sqrt(1.0 - z * z), z);
            let graph = SurfaceGraph::new(&wall, chart, axis).unwrap();
            let gap = pm_numerics::LINEAR_RESOLUTION;
            let bound = graph.height_within(pm_numerics::UpperBound::new(gap));
            assert!(bound.value() >= gap / z.abs());
            // The inverse recovers the normal component to angular resolution.
            assert!(z.abs() - gap / bound.value() < pm_numerics::ANGULAR_RESOLUTION);
        }
    }

    /// The plane (x, v, u) over the positive x branch of the cylinder.
    /// Its exact height is x − √(r² − v²). The derivative is v / √(r² − v²).
    #[test]
    fn the_height_and_its_rate_enclose_the_cylindrical_graph_in_both_directions() {
        let radius = 4.0;
        let cylinder = Surface::Cylinder(Cylinder::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), radius));
        let bounds = |angle: f64| Box2::new(Vec2::new(-angle, -1.0), Vec2::new(angle, 1.0));
        let sector = bounds(PI / 4.0);
        let patch = SurfaceGraph::new(&cylinder, sector, Vec3::X).unwrap();
        for turns in [-2.0, 0.0, 1.0] {
            let shift = Vec2::X * (turns * 2.0 * PI);
            let around = |a| Box2::new(shift + bounds(a).min, shift + bounds(a).max);
            assert!(patch.covers(around(PI / 8.0)));
            assert!(!patch.covers(around(PI / 2.0)));
        }
        assert!(SurfaceGraph::new(&cylinder, bounds(PI), Vec3::X).is_none());
        assert!(SurfaceGraph::new(&cylinder, sector, Vec3::Z).is_none());
        let cell = Box2::new(Vec2::new(-0.25, 0.5), Vec2::new(0.25, 1.0));
        for sign in [-1.0, 1.0] {
            let graph = SurfaceGraph::new(&cylinder, sector, Vec3::X * sign).unwrap();
            for x in [radius - 0.5, radius + 0.5] {
                let plane = Surface::Plane(Plane::new(Frame::new(Vec3::X * x, -Vec3::X, Vec3::Z).unwrap()));
                let GraphHeights {
                    height: g,
                    along,
                    rate,
                    ends,
                } = height_over(&graph, &plane, cell).unwrap();
                assert!(along.lo() <= 0.0 && along.hi() >= 0.0);
                for (v, end) in [cell.min.y, cell.max.y].into_iter().zip(ends) {
                    let expected = sign * (x - pm_numerics::sqrt(radius * radius - v * v));
                    assert!(end.lo() <= expected && expected <= end.hi());
                }
                assert!(g.scaled(sign * (x - radius)).lo() > 0.0 && rate.scaled(sign).lo() > 0.0);
                for v in [cell.min.y, cell.center().y, cell.max.y] {
                    let root = pm_numerics::sqrt(radius * radius - v * v);
                    let height = sign * (x - root);
                    let slope = sign * v / root;
                    assert!(g.lo() <= height && height <= g.hi());
                    assert!(rate.lo() <= slope && slope <= rate.hi());
                }
                let outside = Box2::new(Vec2::new(-2.0, 0.5), Vec2::new(0.25, 1.0));
                assert!(height_over(&graph, &plane, outside).is_none());
            }
        }
    }

    /// The wall is z = max(0,u−1)³. The end ordinates of the profile
    /// differ only in its last control. Its third derivative jumps at 1.
    #[test]
    fn the_height_is_bounded_across_a_jump_in_the_third_derivative() {
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).unwrap());
        // The Greville abscissae reproduce the identity u.
        let mut points = vec![
            Vec3::ZERO,
            Vec3::X * (1.0 / 3.0),
            Vec3::X,
            Vec3::X * (5.0 / 3.0),
            Vec3::X * 2.0,
        ];
        points[4].z = 1.0;
        let profile = Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, vec![]).unwrap()));
        let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Y)));
        let chart = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(2.0, 1.0));
        assert!(wall.derivative_enclosures(chart).is_none());
        let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
        // P(s,t) = (1+t,−s,1). Its height varies with t alone.
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::X + Vec3::Z, Vec3::Z, -Vec3::Y).unwrap()));
        let radius = 0.25;
        let span = Vec2::new(radius, radius);
        let GraphHeights { height, rate, .. } = height_over(&graph, &plane, Box2::new(-span, span)).unwrap();
        assert!(height.lo() > 0.0 && height.hi().is_finite());
        for v in [0.0, radius] {
            let expected = 1.0 - v * v * v;
            let slope = -3.0 * v * v;
            assert!(height.lo() <= expected && expected <= height.hi());
            assert!(rate.lo() <= slope && slope <= rate.hi());
        }
    }

    #[test]
    fn a_cell_that_ends_at_the_end_of_the_domain_has_an_enclosure() {
        // A bicubic whose data end at v = ±4/3, curved in both directions. The half widths about the centre of a cell
        // are rounded up, so the box the expansion covers reaches past the end of the data for some cells that end
        // there; the region lies in the domain, and its enclosure holds the surface at its points.
        let end = 4.0 / 3.0;
        let u = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).unwrap());
        let v = Arc::new(KnotVector::new(3, [[-end; 4], [end; 4]].concat(), false).unwrap());
        let points = (0..2)
            .flat_map(|i| (0..4).map(move |j| Vec3::new(f64::from(i), f64::from(j), f64::from(i * j % 3) / 4.0)))
            .collect();
        let data = Box2::new(Vec2::new(0.0, -end), Vec2::new(1.0, end));
        let band = Surface::Nurbs(Arc::new(
            crate::NurbsSurface::new(u, v, points, vec![])
                .unwrap()
                .limited_to_data(data),
        ));
        const HALVINGS: i32 = 40;
        let mut past = 0;
        let mut width = 2.0 * end;
        for k in 1..HALVINGS {
            width *= 0.5;
            let region = Box2::new(Vec2::new(0.25, end - width), Vec2::new(0.75, end));
            // The box the expansion covers, as the cell takes it.
            let at = region.center();
            let half = Vec2::new(
                Range::new(region.min.x, region.max.x).reach_from(at.x).value(),
                Range::new(region.min.y, region.max.y).reach_from(at.y).value(),
            );
            let covered = Box2::new(at - half, at + half);
            past += usize::from(!band.domain(covered).is_whole(covered));
            let cell = Cell::new(&band, region).expect("a region in the domain has an enclosure");
            let value = cell.at(0, 0);
            for point in [region.min, region.max, at, Vec2::new(region.min.x, region.max.y)] {
                let p = band.eval(point.x, point.y);
                for (range, x) in value.iter().zip([p.x, p.y, p.z]) {
                    assert!(range.lo() <= x && x <= range.hi(), "{k}: {x} outside {range:?}");
                }
            }
        }
        assert!(past > 0, "some of the boxes reach past the end of the domain");
    }

    #[test]
    fn a_band_that_rises_steeply_across_a_curved_wall_is_enclosed_up_to_the_side_of_the_chart() {
        // The unit sphere near its pole, whose partial along u is short there and turns much over the chart, so that
        // the bounds of the inverse frame over the chart are wide, and a plane that rises across it at 30°: the height
        // changes fast across a cell. Cells whose lifts come close to the side of the chart are enclosed, and the
        // enclosures hold the heights of the plane over the sphere along e.
        let sphere = Surface::Sphere(Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(), 1.0));
        let chart = Box2::new(Vec2::new(-0.35, 0.7), Vec2::new(0.35, 1.38));
        let e = sphere.normal(0.0, 1.0);
        let graph = SurfaceGraph::new(&sphere, chart, e).unwrap();
        let q = sphere.eval(0.0, 1.34);
        let d = sphere.derivatives(0.0, 1.34, 1);
        let along = d.at(1, 0).normalized().unwrap();
        let normal = sphere.normal(0.0, 1.34);
        let tilt = PI / 6.0;
        let (sin, cos) = pm_numerics::sin_cos(tilt);
        let tilted = normal * cos + along.cross(normal) * sin;
        let plane = Surface::Plane(Plane::new(Frame::new(q, tilted, along).unwrap()));
        // The height of a point over the unit sphere along e: P − h e lies on the sphere, the root nearer zero.
        let height_of = |p: Vec3| {
            let pe = p.dot(e);
            pe - pm_numerics::sqrt(pe * pe - p.dot(p) + 1.0)
        };
        const CELLS: usize = 8;
        const WIDTH: f64 = 0.01;
        for k in 0..CELLS {
            let b = -WIDTH * k as f64;
            let cell = Box2::new(Vec2::new(-WIDTH, b - WIDTH), Vec2::new(WIDTH, b));
            let h = height_over(&graph, &plane, cell).unwrap_or_else(|| panic!("cell {k} has an enclosure"));
            for (x, y) in [
                (cell.min.x, cell.min.y),
                (cell.max.x, cell.max.y),
                (0.0, b - WIDTH / 2.0),
            ] {
                let exact = height_of(plane.eval(x, y));
                assert!(
                    h.height.lo() <= exact && exact <= h.height.hi(),
                    "cell {k}: {exact} outside {:?}",
                    h.height
                );
            }
        }
    }
}
