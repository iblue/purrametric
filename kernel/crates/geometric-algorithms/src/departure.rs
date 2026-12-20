//! Departure from a regular support chart across the spring of a fitted strip.
//! Check both continuations as well as the entire strip between the springs.

use pm_geometry::{FIT_MAX_PATCHES, HigherDerivativeBounds, NurbsSurface, SupportSide, SurfaceEval, SurfaceGraph};
use pm_numerics::{Box2, Range, UpperBound, Vec2, compare_exact, equal_exact, is_finite_range};
use std::cmp::Ordering;

use crate::UnverifiedClearance;

/// Search limits over one side of the fitted strip, established by
/// the complete graph checks. A point inside the limits still needs
/// a contact test. The bounds apply at the checked tolerance and below.
#[derive(Clone, Copy, Debug)]
pub struct SpringZone {
    /// Number of accepted rectangles, including the continuations.
    pub cells: usize,
    /// All transverse parameters of points on the strip within
    /// tolerance of the checked wall, including the spring itself.
    pub transverse: Range,
    /// Bound on distance along the strip from any such point to its
    /// spring at the same u. For points on the wall add the tolerance.
    pub reach: UpperBound,
    /// The largest spatial query covered by the height enclosures.
    pub distance: f64,
    /// Transverse travel over the whole strip, for wider searches.
    entire: UpperBound,
}

impl SpringZone {
    fn new(spring: f64, distance: f64) -> Self {
        Self {
            distance,
            entire: UpperBound::ZERO,
            cells: 0,
            transverse: Range::point(spring),
            reach: UpperBound::ZERO,
        }
    }

    /// Bound the distance to the spring for a point on the checked
    /// wall lying within `gap` of the strip. A larger query than the
    /// certificate covers uses the entire transverse travel.
    ///
    /// # Preconditions
    /// The requested gap is a finite nonnegative length.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// # fn reach(zone: pm_geometric_algorithms::SpringZone) {
    /// let distance = zone.search_reach(zone.distance);
    /// assert!(distance.value() >= zone.reach.value());
    /// # }
    /// ```
    pub fn search_reach(&self, gap: f64) -> UpperBound {
        let travel = match compare_exact(gap, self.distance, "a search budget must fit inside the proven budget") {
            Ordering::Less | Ordering::Equal => self.reach,
            Ordering::Greater => self.entire,
        };
        travel + UpperBound::new(gap)
    }

    /// Intersect both mean value enclosures of v at a possible meeting
    /// with the height interval. If the derivative can vanish, interval
    /// division gives the entire line and leaves the cell unchanged.
    fn include(&mut self, r: Box2, h: pm_geometry::GraphHeights, allowed: Range) {
        self.cells += 1;
        let mut part = Range::new(r.min.y, r.max.y);
        let Some(height) = allowed.meet_exact(h.height) else {
            return;
        };
        for (at, bound) in [r.min.y, r.max.y].into_iter().zip(h.ends) {
            let from = Range::point(at).plus(height.minus(bound).over(h.rate));
            let Some(common) = part.meet_exact(from) else { return };
            part = common;
        }
        self.transverse = self.transverse.union(part);
    }
}

/// Bounds on how a strip leaves a support which is a graph in a known direction.
pub trait GeometricAlgorithmsSurfaceGraph {
    /// Prove a single exit from the tolerance zone on each side of one spring.
    /// Orient the graph so that the strip between the springs has negative height.
    /// Beyond this spring its continuation has positive height.
    ///
    /// # Parameters
    /// - `strip` is the complete fitted Surface including both continuations.
    /// - `side` chooses the spring to check at v = −1 (left) or +1 (right).
    /// - `tolerance` is the half width of the zone in the graph direction.
    ///
    /// # Returns
    /// The search limits for points within the given spatial tolerance
    /// of the chart. For every fixed u the spring is
    /// inside the zone and each end of the transverse Curve is strictly beyond
    /// it on its assigned side. All crossings of the corresponding level have
    /// strictly positive speed towards that end. The opposite level is never
    /// reached on the path from the spring. This establishes exactly one exit.
    ///
    /// # Preconditions
    /// The strip is regular, includes its full longitudinal range and
    /// extends beyond both springs. The tolerance is finite and positive.
    ///
    /// # Errors
    /// [`UnverifiedClearance`] gives the first unresolved rectangle and any
    /// available height bounds, signed positive towards the intended side on
    /// that interval. Only a strict violation of the lower limit `-tolerance`
    /// establishes a crossing to the wrong side beyond tolerance.
    ///
    /// # Cost
    /// Fewer than twice [`FIT_MAX_PATCHES`] height enclosures per row of the strip, the rows side by side on the threads
    /// of the pool ([`pm_trace::map_slots_until`]). One speed bound over the candidate zone per row. The subdivision
    /// stack of a row is linear in the depth of a single rectangle.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::GeometricAlgorithmsSurfaceGraph;
    /// use pm_geometry::{Frame, KnotVector, NurbsSurface, Plane, SupportSide, Surface, SurfaceGraph};
    /// use pm_numerics::{Box2, Vec2, Vec3, FIT_ACCURACY};
    ///
    /// // z = v − 1 crosses the chart z = 0 once, at the right spring.
    /// let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    /// let chart = Box2::new(Vec2::new(-1.0, -3.0), Vec2::new(2.0, 3.0));
    /// let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
    /// # let u = KnotVector::clamped_uniform(1, 1).unwrap();
    /// # let v = KnotVector::new(1, vec![-2.0, -2.0, 2.0, 2.0], false).unwrap();
    /// # let points = [0.0, 1.0].into_iter().flat_map(|x| [-2.0, 2.0].map(|y| Vec3::new(x, y, y-1.0)));
    /// # let strip = NurbsSurface::new(u.into(), v.into(), points.collect(), vec![]).unwrap();
    /// graph.verified_departure(&strip, SupportSide::Right, FIT_ACCURACY).unwrap();
    /// ```
    fn verified_departure(
        &self,
        strip: &NurbsSurface,
        side: SupportSide,
        tolerance: f64,
    ) -> Result<SpringZone, UnverifiedClearance>;
}

/// One of the two transverse paths, from the spring to a domain limit.
/// Its orientation is fixed for the whole interval in u.
struct Exit {
    spring: f64,
    end: f64,
    sign: f64,
    tolerance: f64,
    allowed: Range,
}

impl Exit {
    /// Every point stays above the wrong-side threshold. At a meeting
    /// with the exit level the derivative away from the spring is positive.
    fn certified(&self, r: Box2, level: Range, h: pm_geometry::GraphHeights) -> bool {
        let same = |a, b| equal_exact(&a, &b, "a stored end of the subdivision against its original cut");
        let below = |a, b| {
            compare_exact(
                a,
                b,
                "a strict comparison of outward-rounded bounds against the prescribed level",
            ) == Ordering::Less
        };
        let before = below(level.hi(), self.tolerance);
        let beyond = below(self.tolerance, level.lo());
        below(-self.tolerance, level.lo())
            && (before || beyond || below(0.0, h.rate.scaled(self.spring).lo()))
            && [r.min.y, r.max.y].into_iter().zip(h.ends).all(|(at, bound)| {
                let edge = bound.scaled(self.sign);
                (!same(at, self.spring) || below(edge.hi(), self.tolerance))
                    && (!same(at, self.end) || below(self.tolerance, edge.lo()))
            })
    }

    /// Check one knot rectangle on this side of the spring, into the zone of its row. The cells of the row and the
    /// rectangles still pending stay below [`FIT_MAX_PATCHES`]. `higher` bounds the higher partials of the strip over
    /// the knot rectangle, which holds every cell of its subdivision.
    fn cover(
        &self,
        graph: &SurfaceGraph<'_>,
        strip: &NurbsSurface,
        higher: &HigherDerivativeBounds,
        pending: &mut Vec<Box2>,
        zone: &mut SpringZone,
    ) -> Result<(), UnverifiedClearance> {
        while let Some(r) = pending.pop() {
            let mut part = UnverifiedClearance {
                region: r,
                bounds: None,
            };
            if zone.cells + pending.len() >= FIT_MAX_PATCHES {
                return Err(part);
            }
            let heights = graph.height(strip, r, higher);
            if let Some(h) = heights {
                let level = h.height.scaled(self.sign);
                part.bounds = Some(level);
                if part.violation(-self.tolerance).is_some() {
                    return Err(part);
                }
                if self.certified(r, level, h) {
                    zone.include(r, h, self.allowed);
                    continue;
                }
            }
            // Refine the direction of greatest variation of the
            // quantity being enclosed. Until a lift exists, subdivide
            // in space. Once lifted, measure the height change.
            let delta = r.max - r.min;
            let speed = match heights {
                Some(h) => Vec2::new(h.along.largest_magnitude(), h.rate.largest_magnitude()),
                None => strip.derivative_bounds(r).ok_or(part)?,
            };
            let axis = usize::from(
                compare_exact(
                    speed.x * delta.x,
                    speed.y * delta.y,
                    "relative sizes of two bounds to schedule a split, either partition suffices on a tie",
                ) == Ordering::Less,
            );
            let interval = Range::new(r.min.component(axis), r.max.component(axis));
            let (left, right) = r.split(axis, interval.resolved_middle().ok_or(part)?);
            pending.push(right);
            pending.push(left);
        }
        Ok(())
    }
}

impl GeometricAlgorithmsSurfaceGraph for SurfaceGraph<'_> {
    fn verified_departure(
        &self,
        strip: &NurbsSurface,
        side: SupportSide,
        tolerance: f64,
    ) -> Result<SpringZone, UnverifiedClearance> {
        let rows: Vec<Range> = strip
            .u_knots()
            .intervals()
            .map(|(_, lo, hi)| Range::new(lo, hi))
            .collect();
        check_rows(strip, &rows, side, tolerance, tolerance, |_| Some(self))
    }
}

/// Check the same exit conditions with a fixed projection throughout
/// each retained part of a row. A missing chart leaves that part unresolved.
///
/// The rows are independent proofs, each with its own chart and subdivision budget: side by side on the threads of the
/// pool, up to the first that fails in their order, whose failure is that of the rows one after the other. The zone
/// of the strip is the union of those of its rows.
pub(crate) fn check_rows<'s, T: std::borrow::Borrow<SurfaceGraph<'s>>>(
    strip: &NurbsSurface,
    rows: &[Range],
    side: SupportSide,
    tolerance: f64,
    distance: f64,
    chart: impl Fn(Range) -> Option<T> + Sync,
) -> Result<SpringZone, UnverifiedClearance> {
    let knots = strip.knot_range();
    let domain = strip.domain(knots).range;
    assert!(
        equal_exact(
            &[knots.min.x, knots.max.x],
            &[domain.min.x, domain.max.x],
            "the row partition covers the full longitudinal domain"
        ),
        "all complete rows of the fit must be available"
    );
    let below =
        |a, b| compare_exact(a, b, "ordering given domain limits and the knots which partition them") == Ordering::Less;
    assert!(
        below(domain.min.y, -1.0) && below(1.0, domain.max.y),
        "the transverse domain must extend beyond both springs"
    );
    assert!(
        is_finite_range(0.0, tolerance) && below(0.0, tolerance),
        "the exit level is a positive finite length"
    );
    let spring = [-1.0, 1.0][side.index()];
    assert!(
        is_finite_range(0.0, distance) && !below(distance, tolerance),
        "the spatial search covers the height tolerance"
    );
    let mut zone = SpringZone::new(spring, distance);
    let span = Range::new(domain.min.y, domain.max.y);
    zone.entire = span.reach_from(spring)
        * UpperBound::new(
            strip
                .derivative_bounds(domain)
                .ok_or(UnverifiedClearance {
                    region: domain,
                    bounds: None,
                })?
                .y,
        );
    let row_zone = |part: Range| -> Result<(SpringZone, UpperBound), UnverifiedClearance> {
        let (l, h) = part.ends();
        let graph = chart(part).ok_or_else(|| UnverifiedClearance {
            region: Box2::new(Vec2::new(l, domain.min.y), Vec2::new(h, domain.max.y)),
            bounds: None,
        })?;
        let graph = graph.borrow();
        let allowed = Range::around(0.0, graph.height_within(UpperBound::new(distance)).value());
        let mut row = SpringZone::new(spring, distance);
        let mut pending = Vec::new();
        for (_, lo, hi) in strip.v_knots().intervals() {
            let paths = [(domain.min.y, -1.0), (domain.max.y, 1.0)];
            for (end, dir) in paths {
                let Some(span) = Range::new(lo, hi).meet_exact(Range::spanning(spring, end)) else {
                    continue;
                };
                if !below(span.lo(), span.hi()) {
                    continue;
                }
                let rectangle = Box2::new(Vec2::new(l, span.lo()), Vec2::new(h, span.hi()));
                let higher = strip
                    .tight_higher_derivative_bounds(rectangle)
                    .ok_or(UnverifiedClearance {
                        region: rectangle,
                        bounds: None,
                    })?;
                pending.push(rectangle);
                let exit = Exit {
                    spring,
                    end,
                    sign: spring * dir,
                    tolerance,
                    allowed,
                };
                exit.cover(graph, strip, &higher, &mut pending, &mut row)?;
            }
        }
        let region = Box2::new(Vec2::new(l, row.transverse.lo()), Vec2::new(h, row.transverse.hi()));
        let speed = strip
            .derivative_bounds(region)
            .ok_or(UnverifiedClearance { region, bounds: None })?
            .y;
        Ok((row, UpperBound::new(speed) * row.transverse.reach_from(spring)))
    };
    let proven = pm_trace::map_slots_until(
        pm_trace::Module::GeometricAlgorithms,
        rows,
        |&part| row_zone(part),
        Result::is_err,
    );
    for proof in proven {
        let (row, reach) = proof?;
        zone.reach = zone.reach.larger(reach);
        zone.transverse = zone.transverse.union(row.transverse);
        zone.cells += row.cells;
    }
    Ok(zone)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::{Frame, KnotVector, Plane, Surface};
    use pm_numerics::{FIT_ACCURACY, Vec3};

    /// On the outward path from v = 1 to 2 the cubic stays positive,
    /// yet crosses the exit level at 1.25, 1.5 and 1.75. Its spring
    /// and both terminal heights agree in sign with a single exit.
    #[test]
    fn meeting_the_exit_level_three_times_fails_even_on_the_right_side() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let chart = Box2::new(Vec2::new(-1.0, -3.0), Vec2::new(2.0, 3.0));
        let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
        let u = KnotVector::clamped_uniform(1, 1).unwrap();
        let knots = [-2.0, 2.0].into_iter().flat_map(|x| [x; 6]).collect();
        let v = KnotVector::new(5, knots, false).unwrap();
        let row = |x| {
            let at = |y| {
                let t = y - 1.5;
                let scale = FIT_ACCURACY * (32.0 / 3.0);
                let h = FIT_ACCURACY + scale * t * (t * t - 1.0 / 16.0);
                let slope = scale * (3.0 * t * t - 1.0 / 16.0);
                [
                    Vec3::new(x, y, h),
                    Vec3::new(0.0, 1.0, slope),
                    Vec3::Z * (6.0 * scale * t),
                ]
            };
            pm_geometry::hermite_points(4.0, at(-2.0), at(2.0))
        };
        let points = [0.0, 1.0].into_iter().flat_map(row).collect();
        let strip = NurbsSurface::new(u.into(), v.into(), points, vec![]).unwrap();
        let height = |y| strip.eval(0.5, y).z;
        assert!(height(-2.0) < -FIT_ACCURACY && height(2.0) > FIT_ACCURACY);
        assert!(height(1.0).abs() < pm_numerics::CORRECTOR_TARGET);
        assert!(height(1.375) > FIT_ACCURACY);
        assert!(height(1.625) > 0.0 && height(1.625) < FIT_ACCURACY);
        let part = graph
            .verified_departure(&strip, SupportSide::Right, FIT_ACCURACY)
            .unwrap_err();
        assert!(part.region.min.y > 1.0 && part.violation(-FIT_ACCURACY).is_none());
    }

    #[test]
    fn a_single_exit_requires_the_right_side_and_both_limits() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let chart = Box2::new(Vec2::new(-1.0, -3.0), Vec2::new(2.0, 3.0));
        let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
        let plane = |slope: f64, offset: f64| {
            let u = KnotVector::clamped_uniform(1, 1).unwrap();
            let v = KnotVector::new(1, vec![-2.0, -2.0, 2.0, 2.0], false).unwrap();
            let points = [0.0, 1.0]
                .into_iter()
                .flat_map(|x| [-2.0, 2.0].map(|y| Vec3::new(x, y, slope * y + offset)));
            NurbsSurface::new(u.into(), v.into(), points.collect(), vec![]).unwrap()
        };
        for (side, slope) in [(SupportSide::Left, -1.0), (SupportSide::Right, 1.0)] {
            let check = |strip: &NurbsSurface| graph.verified_departure(strip, side, FIT_ACCURACY);
            // The two restrictions meet all the inequalities on the
            // original two rectangles, independent of the exit width.
            let zone = check(&plane(slope, -1.0)).unwrap();
            assert_eq!(zone.cells, 2);
            assert!(zone.search_reach(FIT_ACCURACY).value() >= zone.reach.value() + FIT_ACCURACY);
            assert!(zone.search_reach(FIT_ACCURACY / 2.0).value() >= zone.reach.value());
            let full = Range::new(-2.0, 2.0).reach_from(slope);
            assert!(zone.search_reach(2.0 * FIT_ACCURACY).value() >= full.value());
            let far = pm_numerics::sqrt(2.0) * FIT_ACCURACY;
            assert!(zone.reach.value() >= far && zone.reach.value() <= far + pm_numerics::CORRECTOR_TARGET);
            assert!(zone.transverse.lo() <= slope - FIT_ACCURACY && zone.transverse.hi() >= slope + FIT_ACCURACY);
            assert!(check(&plane(-slope, 1.0)).is_err());
            assert!(check(&plane(0.0, 0.0)).is_err());
            assert!(check(&plane(slope, 0.0)).is_err());
        }
    }
}
