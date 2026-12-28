//! Departure from a regular support chart across the spring of a fitted strip.
//! Check both continuations as well as the entire strip between the springs.

use pm_geometry::{FIT_MAX_PATCHES, HigherDerivativeBounds, NurbsSurface, SupportSide, SurfaceEval, SurfaceGraph};
use pm_numerics::{Box2, Range, UpperBound, Vec2, compare_exact, equal_exact, is_finite_range};
use std::cmp::Ordering;
use std::collections::VecDeque;

use crate::UnverifiedClearance;

/// Search limits over one side of the fitted strip, established by
/// the complete graph checks. A point inside the limits still needs
/// a contact test. The bounds apply at the checked tolerance and below.
/// On rows beside a run-out the zone may hold the whole section, and the limits
/// are then those of the section itself.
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

/// Where a transverse path ends against the zone of the wall, over an interval in u.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Ending {
    /// Strictly beyond the zone everywhere.
    Beyond,
    /// Strictly inside it everywhere: the section is narrower there than the touch of the strip.
    Inside,
    /// The bounds hold the level of the exit.
    Unresolved,
}

/// The part of one path of a row over a knot rectangle of the strip.
struct Piece {
    exit: Exit,
    rectangle: Box2,
    /// Bounds of the higher partials of the strip over the rectangle, which holds every cell of its subdivision.
    higher: HigherDerivativeBounds,
}

/// The two halves of the cell `r`, cut across the direction in which the enclosed quantity varies most: the height where
/// its bounds `heights` are known, the place in space until then. None where the cell cannot be cut there.
fn halves(strip: &NurbsSurface, r: Box2, heights: Option<pm_geometry::GraphHeights>) -> Option<[Box2; 2]> {
    let delta = r.max - r.min;
    let speed = match heights {
        Some(h) => Vec2::new(h.along.largest_magnitude(), h.rate.largest_magnitude()),
        None => strip.derivative_bounds(r)?,
    };
    let axis = usize::from(
        compare_exact(
            speed.x * delta.x,
            speed.y * delta.y,
            "relative sizes of two bounds to schedule a split, either partition suffices on a tie",
        ) == Ordering::Less,
    );
    halved(r, axis)
}

/// The two halves of the cell `r` along the coordinate `axis`. None where no parameter is resolved between its sides.
fn halved(r: Box2, axis: usize) -> Option<[Box2; 2]> {
    let interval = Range::new(r.min.component(axis), r.max.component(axis));
    let (left, right) = r.split(axis, interval.resolved_middle()?);
    Some([left, right])
}

/// The two halves of a cell `r` that has no height enclosure, cut across the direction whose own derivative of the
/// order of the remainder moves the strip more over the cell, by the bounds `higher` over it: what keeps the lift of
/// the cell from the chart is that remainder, which the other cut would leave as it is. None where the cell cannot be
/// cut there, or has no finite bounds.
fn halves_of_remainder(r: Box2, higher: &HigherDerivativeBounds) -> Option<[Box2; 2]> {
    let partials = higher.remainder_order()?;
    let order = partials.len() - 1;
    let delta = r.max - r.min;
    let moved = |bound: UpperBound, step: f64| (0..order).fold(bound, |moved, _| moved.scaled(step)).value();
    let axis = usize::from(
        compare_exact(
            moved(partials[order], delta.x),
            moved(partials[0], delta.y),
            "relative sizes of two bounds to schedule a split, either partition suffices on a tie",
        ) == Ordering::Less,
    );
    halved(r, axis)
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
    /// Whether the strict order of two bounds rounded outward is proven.
    fn below(a: f64, b: f64) -> bool {
        compare_exact(
            a,
            b,
            "a strict comparison of outward-rounded bounds against the prescribed level",
        ) == Ordering::Less
    }

    /// The bounds of the oriented height on the sides of the cell `r` that lie at the place `at` of the path.
    fn heights_at(&self, r: Box2, h: pm_geometry::GraphHeights, at: f64) -> impl Iterator<Item = Range> {
        let sides = [r.min.y, r.max.y].into_iter().zip(h.ends);
        let sign = self.sign;
        sides
            .filter(move |(v, _)| equal_exact(v, &at, "a stored end of the subdivision against its original cut"))
            .map(move |(_, bound)| bound.scaled(sign))
    }

    /// Every point stays above the wrong-side threshold and starts inside the zone. At a meeting
    /// with the exit level the derivative away from the spring is positive: the path leaves the zone at most once.
    fn certified(&self, r: Box2, level: Range, h: pm_geometry::GraphHeights) -> bool {
        let before = Self::below(level.hi(), self.tolerance);
        let beyond = Self::below(self.tolerance, level.lo());
        Self::below(-self.tolerance, level.lo())
            && (before || beyond || Self::below(0.0, h.rate.scaled(self.spring).lo()))
            && self
                .heights_at(r, h, self.spring)
                .all(|edge| Self::below(edge.hi(), self.tolerance))
    }

    /// Where the path ends over the cell `r`; beyond the zone for a cell that does not reach the end.
    fn ending(&self, r: Box2, h: pm_geometry::GraphHeights) -> Ending {
        self.heights_at(r, h, self.end).fold(Ending::Beyond, |_, edge| {
            if Self::below(self.tolerance, edge.lo()) {
                Ending::Beyond
            } else if Self::below(edge.hi(), self.tolerance) {
                Ending::Inside
            } else {
                Ending::Unresolved
            }
        })
    }
}

impl Piece {
    /// Whether the cell `r` of the subdivision reaches the end of the path.
    fn reaches_the_end(&self, r: Box2) -> bool {
        let same = |v| {
            equal_exact(
                &v,
                &self.exit.end,
                "a stored end of the subdivision against its original cut",
            )
        };
        same(r.min.y) || same(r.max.y)
    }

    /// Whether the path is shown to end beyond the zone at every u of the piece; so it is for a piece that does not
    /// reach the end.
    ///
    /// The cells along the end are taken in the order of their size, the largest first. Beside a place where the end
    /// crosses the level of the exit a cell then soon lies inside as a whole, which answers the question. Without a
    /// proof, where no cut separates the end from the level or [`FIT_MAX_PATCHES`] cells do not, the answer is no.
    fn leaves(&self, graph: &SurfaceGraph<'_>, strip: &NurbsSurface) -> bool {
        let reaches = |r: &Box2| self.reaches_the_end(*r);
        let mut pending: VecDeque<Box2> = Some(self.rectangle).into_iter().filter(reaches).collect();
        let mut cells = 0;
        while let Some(r) = pending.pop_front() {
            cells += 1;
            let heights = graph.height(strip, r, &self.higher);
            match heights.map_or(Ending::Unresolved, |h| self.exit.ending(r, h)) {
                Ending::Beyond => {}
                Ending::Inside => return false,
                Ending::Unresolved => match halves(strip, r, heights) {
                    Some(halves) if cells + pending.len() < FIT_MAX_PATCHES => {
                        pending.extend(halves.into_iter().filter(reaches));
                    }
                    Some(_) | None => return false,
                },
            }
        }
        true
    }

    /// Check the piece, into the `zone` of its row. The cells of the row and the rectangles still pending stay below
    /// [`FIT_MAX_PATCHES`].
    ///
    /// Every cell proves at most one exit. On a row that `leaves` the zone every path also has to end beyond it; a cell
    /// that proves the opposite ends the check.
    fn cover(
        &self,
        graph: &SurfaceGraph<'_>,
        strip: &NurbsSurface,
        leaves: bool,
        zone: &mut SpringZone,
    ) -> Result<(), UnverifiedClearance> {
        let exit = &self.exit;
        let mut pending = vec![self.rectangle];
        while let Some(r) = pending.pop() {
            let mut part = UnverifiedClearance {
                region: r,
                bounds: None,
            };
            if zone.cells + pending.len() >= FIT_MAX_PATCHES {
                return Err(part);
            }
            let heights = graph.height(strip, r, &self.higher);
            if let Some(h) = heights {
                let level = h.height.scaled(exit.sign);
                part.bounds = Some(level);
                let ending = exit.ending(r, h);
                if part.violation(-exit.tolerance).is_some() || (leaves && ending == Ending::Inside) {
                    return Err(part);
                }
                if exit.certified(r, level, h) && (!leaves || ending == Ending::Beyond) {
                    zone.include(r, h, exit.allowed);
                    continue;
                }
            }
            let [left, right] = halves(strip, r, heights).ok_or(part)?;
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
        check_rows(strip, &rows, side, [tolerance; 2], [false; 2], |_| Some(self))
    }
}

/// Show that every point of `strip` over `region` lies within the height
/// `allowed` of the graph, on either side of it.
///
/// # Preconditions
/// `region` lies in the domain of the strip and has a width in both
/// directions. `allowed` is a positive length.
///
/// # Errors
/// [`UnverifiedClearance`] with the first cell that lies outside, or that
/// neither the bounds nor a further cut settle within [`FIT_MAX_PATCHES`]
/// cells.
///
/// # Returns
/// The number of cells it took.
///
/// # Cost
/// One height enclosure per cell and the higher partials of the strip over
/// it. Those over a whole row would serve every cell of it, but beside a
/// pole the partials across fall with the distance from it, and those of a
/// rational strip are the closer the less its weights change over the cell.
pub(crate) fn within_heights(
    graph: &SurfaceGraph<'_>,
    strip: &NurbsSurface,
    region: Box2,
    allowed: f64,
) -> Result<usize, UnverifiedClearance> {
    let mut cells = 0;
    for (_, lo, hi) in strip.v_knots().intervals() {
        let Some(span) = Range::new(lo, hi).meet_exact(Range::new(region.min.y, region.max.y)) else {
            continue;
        };
        if equal_exact(
            &span.lo(),
            &span.hi(),
            "a knot at the end of the region bounds no cell in it",
        ) {
            continue;
        }
        let whole = Box2::new(Vec2::new(region.min.x, span.lo()), Vec2::new(region.max.x, span.hi()));
        let higher = strip.tight_higher_derivative_bounds(whole).ok_or(UnverifiedClearance {
            region: whole,
            bounds: None,
        })?;
        let mut pending = vec![(whole, higher)];
        while let Some((r, higher)) = pending.pop() {
            cells += 1;
            let heights = graph.height(strip, r, &higher);
            let part = UnverifiedClearance {
                region: r,
                bounds: heights.map(|h| h.height),
            };
            if let Some(h) = heights {
                if Exit::below(-allowed, h.height.lo()) && Exit::below(h.height.hi(), allowed) {
                    continue;
                }
                if Exit::below(allowed, h.height.lo()) || Exit::below(h.height.hi(), -allowed) {
                    return Err(part);
                }
            }
            if cells + pending.len() >= FIT_MAX_PATCHES {
                return Err(part);
            }
            let halves = match heights {
                Some(_) => halves(strip, r, heights),
                None => halves_of_remainder(r, &higher),
            };
            for half in halves.ok_or(part)? {
                pending.push((half, strip.tight_higher_derivative_bounds(half).ok_or(part)?));
            }
        }
    }
    Ok(cells)
}

/// Check the same exit conditions with a fixed projection throughout
/// each retained part of a row. A missing chart leaves that part unresolved.
/// `limits` are the tolerance of the height and the distance the search limits have to cover.
///
/// The strip closes at an end that `runs_out` names, first for the range of the rows, then for its end. Beside it the
/// section is narrower than the touch of the strip, and a path may end inside the zone. There at most one exit is
/// proven, and the limits hold the whole section. This holds from such an end up to the first row that leaves the zone
/// everywhere; every row from there on has to leave it, and a strip that does so on no row is not verified.
///
/// The rows are independent proofs, each with its own chart and subdivision budget: side by side on the threads of the
/// pool, up to the first that fails in their order, whose failure is that of the rows one after the other. The zone
/// of the strip is the union of those of its rows.
pub(crate) fn check_rows<'s, T: std::borrow::Borrow<SurfaceGraph<'s>>>(
    strip: &NurbsSurface,
    rows: &[Range],
    side: SupportSide,
    limits: [f64; 2],
    runs_out: [bool; 2],
    chart: impl Fn(Range) -> Option<T> + Sync,
) -> Result<SpringZone, UnverifiedClearance> {
    let [tolerance, distance] = limits;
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
    let whole = |part: Range| UnverifiedClearance {
        region: Box2::new(Vec2::new(part.lo(), domain.min.y), Vec2::new(part.hi(), domain.max.y)),
        bounds: None,
    };
    // Per row its zone, the reach of its touch and whether every path leaves the zone.
    let row_zone = |part: Range| -> Result<(SpringZone, UpperBound, bool), UnverifiedClearance> {
        let (l, h) = part.ends();
        let graph = chart(part).ok_or_else(|| whole(part))?;
        let graph = graph.borrow();
        let allowed = Range::around(0.0, graph.height_within(UpperBound::new(distance)).value());
        let mut pieces = Vec::new();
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
                let exit = Exit {
                    spring,
                    end,
                    sign: spring * dir,
                    tolerance,
                    allowed,
                };
                pieces.push(Piece {
                    exit,
                    rectangle,
                    higher,
                });
            }
        }
        // Without a run-out every row has to leave the zone, which its cells then show.
        let leaves = !runs_out.contains(&true) || pieces.iter().all(|piece| piece.leaves(graph, strip));
        let mut row = SpringZone::new(spring, distance);
        for piece in &pieces {
            piece.cover(graph, strip, leaves, &mut row)?;
        }
        let region = Box2::new(Vec2::new(l, row.transverse.lo()), Vec2::new(h, row.transverse.hi()));
        let speed = strip
            .derivative_bounds(region)
            .ok_or(UnverifiedClearance { region, bounds: None })?
            .y;
        Ok((row, UpperBound::new(speed) * row.transverse.reach_from(spring), leaves))
    };
    let proven = pm_trace::map_slots_until(
        pm_trace::Module::GeometricAlgorithms,
        rows,
        |&part| row_zone(part),
        Result::is_err,
    );
    let mut leaves = Vec::with_capacity(rows.len());
    for proof in proven {
        let (row, reach, all) = proof?;
        zone.reach = zone.reach.larger(reach);
        zone.transverse = zone.transverse.union(row.transverse);
        zone.cells += row.cells;
        leaves.push(all);
    }
    let [first, last] = [leaves.iter().position(|&all| all), leaves.iter().rposition(|&all| all)];
    let (Some(first), Some(last)) = (first, last) else {
        return Err(whole(span_of(rows)));
    };
    let from = if runs_out[0] { first } else { 0 };
    let to = if runs_out[1] { last + 1 } else { rows.len() };
    match (from..to).find(|&k| !leaves[k]) {
        Some(k) => Err(whole(rows[k])),
        None => Ok(zone),
    }
}

/// The range from the start of the first row to the end of the last.
///
/// # Preconditions
/// There is a row, and they are in order.
fn span_of(rows: &[Range]) -> Range {
    let (first, last) = (rows.first(), rows.last());
    let (first, last) = first.zip(last).expect("a strip has a row");
    Range::new(first.lo(), last.hi())
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_geometry::{Frame, KnotVector, Plane, Surface, greville_abscissae};
    use pm_numerics::{FIT_ACCURACY, Vec3};

    /// The strip z = `slope` · y over [0, 1] × [−1, 1].
    fn tilted(slope: f64) -> NurbsSurface {
        let u = KnotVector::clamped_uniform(1, 1).unwrap();
        let v = KnotVector::new(1, vec![-1.0, -1.0, 1.0, 1.0], false).unwrap();
        let points = [0.0, 1.0]
            .into_iter()
            .flat_map(|x| [-1.0, 1.0].map(|y| Vec3::new(x, y, slope * y)))
            .collect();
        NurbsSurface::new(u.into(), v.into(), points, vec![]).unwrap()
    }

    #[test]
    fn a_strip_lies_within_a_height_on_both_sides_of_a_wall_or_the_cell_beyond_it_is_told() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let chart = Box2::new(Vec2::new(-1.0, -2.0), Vec2::new(2.0, 2.0));
        let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
        let whole = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0));
        let half = FIT_ACCURACY / 2.0;
        // In the wall, and up to half the height allowed below it on one side and above it on the other.
        for slope in [0.0, half, -half] {
            assert!(within_heights(&graph, &tilted(slope), whole, FIT_ACCURACY).is_ok());
        }
        // Up to twice the height: beyond it for |y| > 1/2, so a region up to y = 1/4 still holds.
        for slope in [2.0 * FIT_ACCURACY, -2.0 * FIT_ACCURACY] {
            let miss = within_heights(&graph, &tilted(slope), whole, FIT_ACCURACY).unwrap_err();
            let far = miss.region.min.y.abs().max(miss.region.max.y.abs());
            assert!(far > 0.5, "{miss:?}");
            let inner = Box2::new(Vec2::new(0.0, -0.25), Vec2::new(1.0, 0.25));
            assert!(within_heights(&graph, &tilted(slope), inner, FIT_ACCURACY).is_ok());
        }
    }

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

    /// A strip whose sections are lines across the wall z = 0 through the spring at v = 1, with the slopes `slopes` at
    /// the stations u = 0, 1, … and slopes between those of the two neighbours elsewhere. The path to the far side ends at
    /// the height 3 times the slope, the other one at the slope.
    fn fan(slopes: &[f64]) -> NurbsSurface {
        // Three control rows per station with the same slope make its first two rates zero there, which a quintic of
        // class C2 needs to hold every station by itself.
        let last = (slopes.len() - 1) as f64;
        let stations = (0..slopes.len()).flat_map(|station| [station as f64; 3]);
        let knots: Vec<f64> = [0.0; 3].into_iter().chain(stations).chain([last; 3]).collect();
        let along = greville_abscissae(5, &knots, false);
        let points = along
            .into_iter()
            .enumerate()
            .flat_map(|(i, x)| [-2.0, 2.0].map(|y| Vec3::new(x, y, slopes[i / 3] * (y - 1.0))));
        let u = KnotVector::new(5, knots, false).unwrap();
        let v = KnotVector::new(1, vec![-2.0, -2.0, 2.0, 2.0], false).unwrap();
        NurbsSurface::new(u.into(), v.into(), points.collect(), vec![]).unwrap()
    }

    /// Beside a run-out a section may be too flat to leave the zone: up to the first row that leaves it everywhere,
    /// from the end that runs out alone, and not on a strip that leaves it on no row. The reach of the touch is then the
    /// whole section, also on the row where the sections begin to leave.
    #[test]
    fn beside_a_run_out_the_zone_may_hold_the_whole_section() {
        let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let chart = Box2::new(Vec2::new(-1.0, -3.0), Vec2::new(5.0, 3.0));
        let graph = SurfaceGraph::new(&wall, chart, Vec3::Z).unwrap();
        let check = |slopes: &[f64], runs_out| {
            let strip = fan(slopes);
            let rows: Vec<_> = strip.u_knots().intervals().map(|(_, a, b)| Range::new(a, b)).collect();
            check_rows(&strip, &rows, SupportSide::Right, [FIT_ACCURACY; 2], runs_out, |_| {
                Some(&graph)
            })
        };
        let (flat, steep) = (FIT_ACCURACY / 8.0, 0.5);
        let closing = [flat, steep, steep, steep];
        let zone = check(&closing, [true, false]).unwrap();
        assert!(zone.transverse.lo() <= -2.0 && zone.transverse.hi() >= 2.0);
        assert!(zone.reach.value() >= 3.0 && zone.reach.value() < 3.5);
        assert!(check(&closing, [true; 2]).is_ok());
        for runs_out in [[false; 2], [false, true]] {
            let part = check(&closing, runs_out).unwrap_err();
            assert!(part.region.min.x >= 0.0 && part.region.max.x <= 1.0, "{part:?}");
        }
        // Closed at both ends, wide in the middle row.
        let both = [flat, steep, steep, flat];
        assert!(check(&both, [true; 2]).is_ok());
        for runs_out in [[true, false], [false, true]] {
            assert!(check(&both, runs_out).is_err());
        }
        // Flat again behind a row that has left the zone, and flat everywhere.
        let waist = check(&[flat, steep, steep, flat, steep], [true, false]).unwrap_err();
        assert_eq!((waist.region.min.x, waist.region.max.x), (2.0, 3.0));
        let nowhere = check(&[flat; 4], [true; 2]).unwrap_err();
        assert_eq!((nowhere.region.min.x, nowhere.region.max.x), (0.0, 3.0));
        // A section on the wrong side stays refused beside a run-out.
        assert!(check(&[-steep, steep, steep, steep], [true, false]).is_err());
        // On a strip that leaves everywhere the ends make no difference.
        let zones = [[false; 2], [true; 2]].map(|runs_out| check(&[steep; 4], runs_out).unwrap());
        assert_eq!(zones[0].cells, zones[1].cells);
        assert_eq!(zones[0].reach, zones[1].reach);
    }
}
