//! Bounds on the agreement of Curves and their PCurves, continuity at
//! contacts and the oriented distance between Surfaces, given the geometry
//! and tolerances without topology.

use pm_geometry::{
    ContactBounds, Curve, CurveEval, Implicit, NormalSide, PCurve, PCurveEval, SEPARATION_ORDER, Surface, SurfaceCurve,
};
use std::cmp::Ordering;

use pm_numerics::{Box2, ContactBudget, Range, compare_exact, is_finite_range, larger_tolerance, smaller_exact};

use crate::curve_distance::distance_samples;
use crate::surface_crest::{Gap, Other};
use crate::{UnverifiedContact, UnverifiedInterval};

/// See [`crate::GeometricAlgorithmsCurve::deviation_on_surface`].
pub(crate) fn deviation_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
    assert!(
        is_finite_range(t0, t1),
        "a deviation is measured over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    if is_defined_by(curve, surface, pcurve) {
        return 0.0;
    }
    sampled_deviation(curve, surface, pcurve, t0, t1)
}

/// See [`crate::GeometricAlgorithmsCurve::deviations_on_surfaces`].
pub(crate) fn deviations_on_surfaces(curve: &Curve, sides: [(&Surface, &PCurve); 2], t0: f64, t1: f64) -> [f64; 2] {
    assert!(
        is_finite_range(t0, t1),
        "a deviation needs a finite ordered range, got [{t0}, {t1}]"
    );
    if sides.iter().any(|&(s, p)| is_defined_by(curve, s, p)) {
        return sides.map(|(s, p)| deviation_on_surface(curve, s, p, t0, t1));
    }
    let bounds = sides.map(|(_, p)| shared_spans(curve, p, t0, t1));
    if pm_numerics::equal_exact(
        &bounds[0],
        &bounds[1],
        "only identical span boundaries produce the same sampling parameters",
    ) {
        sampled_worst(curve, sides, &distance_samples(&bounds[0])).map(|(distance, _)| distance)
    } else {
        std::array::from_fn(|i| sampled_worst(curve, [sides[i]], &distance_samples(&bounds[i]))[0].0)
    }
}

/// The deviation at the samples of the spans of both curves, the measure the proof of [`is_defined_by`] replaces
/// where it applies.
fn sampled_deviation(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
    let bounds = shared_spans(curve, pcurve, t0, t1);
    sampled_worst(curve, [(surface, pcurve)], &distance_samples(&bounds))[0].0
}

/// The ordered union of the Curve and PCurve span boundaries.
fn shared_spans(curve: &Curve, pcurve: &PCurve, t0: f64, t1: f64) -> Vec<f64> {
    let mut bounds = CurveEval::spans(curve, t0, t1);
    bounds.extend(PCurveEval::spans(pcurve, t0, t1));
    bounds.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "bounds of spans, sorted exactly: a tolerance would not be transitive, and equal ones are merged",
        )
    });
    bounds.dedup();
    bounds
}

/// The ordered ends of the windows of the proof of [`verified_on_surface`] over [t0, t1]: t0, t1 and the joints strictly
/// between them of the parametrizations of the curve and of the PCurve ([`Curve::parameter_joints`],
/// [`PCurve::joints`]) at which a derivative up to the order the enclosure reads ([`SEPARATION_ORDER`]) may jump.
/// Within a window the bounds of every order it reads hold for one piece of each; where a curve on a surface crosses a
/// joint line of its surface, its bounds fall to the orders continuous there, which the enclosure then uses. A division
/// of a window into spans without a joint between them would only repeat the bounds.
fn shared_joints(curve: &Curve, pcurve: &PCurve, t0: f64, t1: f64) -> Vec<f64> {
    let inner = |t: f64| {
        compare_exact(
            t0,
            t,
            "joints against the ends of the range they were asked over, of the same parameter",
        ) == Ordering::Less
            && compare_exact(
                t,
                t1,
                "joints against the ends of the range they were asked over, of the same parameter",
            ) == Ordering::Less
    };
    let mut bounds = vec![t0];
    bounds.extend(
        curve
            .parameter_joints(t0, t1)
            .into_iter()
            .chain(pcurve.joints(t0, t1))
            .filter(|&(t, order)| order <= SEPARATION_ORDER && inner(t))
            .map(|(t, _)| t),
    );
    bounds.sort_by(|a, b| compare_exact(*a, *b, "joints, sorted exactly: equal ones are merged"));
    bounds.dedup();
    bounds.push(t1);
    bounds
}

/// See [`crate::GeometricAlgorithmsCurve::verified_on_surface`].
pub(crate) fn verified_on_surface(
    curve: &Curve,
    surface: &Surface,
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    allowed: Range,
) -> Result<f64, UnverifiedInterval> {
    verified_over_windows(curve, surface, pcurve, (t0, t1), allowed, shared_joints)
}

/// [`verified_on_surface`] with the windows `windows` gives for the curve, the PCurve and the range (ascending, with its
/// ends): every division of the range is sound, for every window is proven whole; how the range is divided decides
/// only how much the proof subdivides.
fn verified_over_windows(
    curve: &Curve,
    surface: &Surface,
    pcurve: &PCurve,
    (t0, t1): (f64, f64),
    allowed: Range,
    windows: impl Fn(&Curve, &PCurve, f64, f64) -> Vec<f64>,
) -> Result<f64, UnverifiedInterval> {
    use pm_numerics::FIT_ACCURACY;
    let tolerance = allowed.hi();
    assert!(is_finite_range(t0, t1), "the interval must be finite and ordered");
    assert!(
        is_finite_range(0.0, allowed.lo()) && tolerance.is_finite(),
        "the tolerance must be finite and nonnegative"
    );
    let mut certified = allowed.lo();
    if is_defined_by(curve, surface, pcurve) {
        return Ok(certified);
    }
    let mut measured = 0.0;
    let goal = |distance| larger_tolerance(allowed.lo(), distance + FIT_ACCURACY);
    let mut accept = |separation: pm_geometry::CurveSeparation, measured: &mut f64| {
        let [a, b] = separation.points;
        *measured = larger_tolerance(*measured, a.dist(b));
        let target = goal(*measured);
        if let Some(upper) = separation.upper.map(|b| b.value())
            && compare_exact(
                upper,
                tolerance,
                "a certified bound must fit within the allowed tolerance",
            ) != Ordering::Greater
            && compare_exact(
                upper,
                target,
                "the enclosure must resolve the separation to fitting accuracy",
            ) != Ordering::Greater
        {
            certified = larger_tolerance(certified, upper);
            return true;
        }
        false
    };
    let image = pm_geometry::SurfaceCurve::new(surface.clone(), pcurve.clone());
    if image
        .analytic_separation(curve, t0, t1)
        .is_some_and(|s| accept(s, &mut measured))
    {
        return Ok(certified);
    }
    let mut breaks = windows(curve, pcurve, t0, t1);
    if breaks.len() == 1 {
        breaks.push(t1);
    }
    let mut remaining = Vec::new();
    let mut spans = breaks.len() - 1;
    // Estimate the space left for the remainder from the largest discrepancy seen so far.
    // The full check at each new interval still uses its own derivatives and both limits.
    let divide = |range, spans, distance| {
        curve.separations(
            &image,
            range,
            goal(distance) - distance,
            1 + pm_geometry::FIT_MAX_SPANS.saturating_sub(spans),
        )
    };
    for pair in breaks.windows(2) {
        let first = divide(Range::new(pair[0], pair[1]), spans, measured);
        spans += first.len() - 1;
        remaining.push(first);
        while let Some(pending) = remaining.last_mut() {
            let Some(separation) = pending.next() else {
                remaining.pop();
                continue;
            };
            if accept(separation, &mut measured) {
                continue;
            }
            let range = separation.range;
            let [point, on] = separation.points;
            let Some(halves) = halves(range, &mut spans).filter(|_| point.coincides(on, tolerance)) else {
                return Err(UnverifiedInterval {
                    range,
                    point,
                    measured: point.dist(on),
                    upper: separation.upper.map(|b| b.value()),
                    tolerance,
                });
            };
            for half in halves {
                let next = divide(half, spans, measured);
                spans += next.len() - 1;
                remaining.push(next);
            }
        }
    }
    Ok(certified)
}

/// A cut with two resolvable halves, within the common limit on the
/// total number of pieces including those already certified.
fn cut(range: Range, spans: usize) -> Option<f64> {
    if spans >= pm_geometry::FIT_MAX_SPANS {
        return None;
    }
    range.resolved_middle()
}

/// Bisection in stack order.
fn halves(range: Range, spans: &mut usize) -> Option<[Range; 2]> {
    let m = cut(range, *spans)?;
    *spans += 1;
    Some([Range::new(m, range.hi()), Range::new(range.lo(), m)])
}

/// See [`crate::GeometricAlgorithmsCurve::proves_clearance`].
pub(crate) fn curve_clearance(
    curve: &Curve,
    interval: Range,
    support: Implicit<'_>,
    side: NormalSide,
    minimum: f64,
) -> bool {
    assert!(
        is_finite_range(interval.lo(), interval.hi()) && minimum.is_finite(),
        "finite interval and clearance"
    );
    let sign = side.sign();
    let at_least =
        |lo, goal| compare_exact(lo, goal, "a lower bound on the oriented distance or its level") != Ordering::Less;
    if compare_exact(interval.lo(), interval.hi(), "a singleton in the supplied closed range") == Ordering::Equal {
        let distance = support.signed_distance_of(Range::coordinates_of(curve.eval(interval.lo())));
        return at_least(distance.scaled(sign).lo(), minimum);
    }
    let ends = curve.spans(interval.lo(), interval.hi());
    let mut spans = ends.len() - 1;
    let mut pending = Vec::new();
    let mut level = [Range::point(0.0); pm_geometry::LEVEL_POINTS];
    for pair in ends.windows(2) {
        pending.push(Range::new(pair[0], pair[1]));
        while let Some(range) = pending.pop() {
            let Some(piece) = curve.approximate(range.lo(), range.hi()) else {
                return false;
            };
            // The signed distance can change by at most the positional
            // deviation. Move the level by that amount towards the kept side.
            let goal = Range::point(minimum).plus(Range::point(piece.deviation)).hi();
            if goal.is_finite()
                && let Some(n) = piece.level_along(support, sign * goal, &mut level)
                && level[..n].iter().all(|c| at_least(c.scaled(sign).lo(), 0.0))
            {
                continue;
            }
            let Some(parts) = halves(range, &mut spans) else {
                return false;
            };
            pending.extend(parts);
        }
    }
    true
}

/// A rectangle without a proof of clearance. The bounds, where present,
/// enclose all signed distances on the rectangle in the requested direction.
/// Established by [`crate::GeometricAlgorithmsSurface::verified_clearance`].
#[derive(Clone, Copy, Debug)]
pub struct UnverifiedClearance {
    /// The remaining part of the parameter plane.
    pub region: Box2,
    /// Oriented distances there, in model units.
    pub bounds: Option<Range>,
}

impl UnverifiedClearance {
    /// The bounds if they prove a strict violation of `minimum`
    /// across the whole reported rectangle. An absent bound proves nothing.
    ///
    /// # Parameters
    /// - `minimum` is the signed clearance required throughout the reported rectangle.
    ///
    /// # Returns
    /// The distance range when even its upper endpoint falls short, otherwise `None`.
    ///
    /// # Preconditions
    /// The requested minimum is finite, in model units.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::UnverifiedClearance;
    /// use pm_numerics::{Box2, Range, Vec2};
    ///
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// let failed = UnverifiedClearance { region, bounds: Some(Range::new(-0.2, -0.1)) };
    /// // A negative upper bound disproves zero clearance, but may still allow a smaller minimum.
    /// assert!(failed.violation(0.0).is_some());
    /// assert!(failed.violation(-0.15).is_none());
    /// ```
    pub fn violation(&self, minimum: f64) -> Option<Range> {
        assert!(minimum.is_finite(), "the minimum clearance must be finite");
        self.bounds.filter(|limits| {
            compare_exact(
                limits.hi(),
                minimum,
                "a strict upper bound beyond the threshold proves a violation",
            ) == Ordering::Less
        })
    }
}

/// See [`crate::GeometricAlgorithmsSurface::verified_clearance`].
pub(crate) fn verified_clearance(
    surface: &Surface,
    region: Box2,
    support: Implicit<'_>,
    side: NormalSide,
    minimum: f64,
) -> Result<usize, UnverifiedClearance> {
    assert!(
        !region.is_empty() && region.is_finite(),
        "a clearance needs a finite, nonempty rectangle"
    );
    assert!(minimum.is_finite(), "the minimum clearance must be finite");
    let gap = Gap::new(surface, Other::Distance(support), side.sign());
    if let Surface::Blend(fit) = surface {
        let open = match fit.clearance_spans(region, support, side, minimum) {
            Ok(spans) => return Ok(spans),
            Err(open) => open,
        };
        // A strict violation on a subset disproves the global inequality.
        // A proof on a subset cannot settle the rest.
        if !(open.contains(region.min) && open.contains(region.max))
            && let Err(failure) = gap.clearance_by_derivatives(open, minimum)
            && failure.violation(minimum).is_some()
        {
            return Err(failure);
        }
    }
    gap.clearance_by_derivatives(region, minimum)
}

impl Gap<'_> {
    /// Cover the entire rectangle with derivative bounds on the signed
    /// gap, irrespective of how either Surface is represented. Each
    /// bisection keeps the stronger pair of bounds. Visit every current
    /// rectangle before refining its children so that a crossing cannot
    /// consume the budget ahead of a patch strictly beyond the threshold.
    /// The rectangles of one generation are bounded side by side on the
    /// threads of the pool and taken in their order, so the result is that
    /// of visiting them one after the other.
    ///
    /// # Preconditions
    /// The finite rectangle lies on the Surface and the minimum is finite.
    ///
    /// # Errors
    /// The first failed bound, including where a signed gap is unavailable.
    ///
    /// # Cost
    /// Per smooth span one enclosure of the gap ([`Gap::distance_bounds`]), and per rectangle that it does not
    /// prove four more: those of its halves across each axis.
    pub(crate) fn clearance_by_derivatives(&self, region: Box2, minimum: f64) -> Result<usize, UnverifiedClearance> {
        // Every enclosure contributes both a lower bound for proving the
        // inequality and an upper bound for disproving it. Even a discarded
        // partition can supply the latter. Keep the largest certified subset.
        let bound = |region| {
            let (bounds, centre) = self.distance_bounds(region).unzip();
            let part = UnverifiedClearance { region, bounds };
            let point = UnverifiedClearance {
                region: Box2::from_point(region.center()),
                bounds: centre,
            };
            match [part, point].into_iter().find(|p| p.violation(minimum).is_some()) {
                Some(witness) => Err(witness),
                None => Ok(part),
            }
        };
        let below = |x| {
            compare_exact(
                x,
                minimum,
                "a certified bound against the required clearance, equality suffices",
            ) == Ordering::Less
        };
        let areas: Vec<Box2> = self.span_regions(region).collect();
        let mut spans = areas.len();
        if spans > pm_geometry::FIT_MAX_SPANS {
            return Err(bound(region)?);
        }
        let module = pm_trace::Module::GeometricAlgorithms;
        let mut generation = pm_trace::map_slots(module, &areas, |&area| bound(area))
            .into_iter()
            .collect::<Result<Vec<_>, _>>()?;
        // The span of `rect` along `axis`.
        let along = |rect: Box2, axis: usize| Range::new(rect.min.component(axis), rect.max.component(axis));
        while !generation.is_empty() {
            // The halves of every rectangle that is not proven, across each axis at the cut its middle allows, bounded
            // side by side; whether the cut is allowed follows the order below.
            let open: Vec<Box2> = generation
                .iter()
                .filter(|part| part.bounds.is_some_and(|limits| below(limits.lo())))
                .map(|part| part.region)
                .collect();
            let mut halves = pm_trace::map_slots(module, &open, |&rect| {
                [0, 1].map(|axis| {
                    let at = along(rect, axis).resolved_middle()?;
                    let (lo, hi) = rect.split(axis, at);
                    Some([bound(lo), bound(hi)])
                })
            })
            .into_iter();
            let mut next = Vec::with_capacity(2 * open.len());
            for part in generation {
                let limits = part.bounds.ok_or(part)?;
                if !below(limits.lo()) {
                    continue;
                }
                let bounded = halves.next().expect("every rectangle not proven has its halves");
                // Each split covers the same image. Its weaker lower bound holds
                // over that whole image. Keep the pair giving the strongest proof.
                let rect = part.region;
                let mut candidates = [None; 2];
                for (axis, (proposal, halves)) in candidates.iter_mut().zip(bounded).enumerate() {
                    let (Some(_), Some([lo, hi])) = (cut(along(rect, axis), spans), halves) else {
                        continue;
                    };
                    let children = [lo?, hi?];
                    if let [Some(a), Some(b)] = children.map(|p| p.bounds) {
                        let score = smaller_exact(
                            a.lo(),
                            b.lo(),
                            "the weaker of two certified lower bounds holds over their union",
                        );
                        *proposal = Some((score, children));
                    }
                }
                let (_, children) = candidates
                    .into_iter()
                    .flatten()
                    .max_by(|a, b| compare_exact(a.0, b.0, "the strongest lower bound, either covering in a tie"))
                    .ok_or(part)?;
                next.extend(children);
                spans += 1;
            }
            generation = next;
        }
        Ok(spans)
    }
}

/// Interval checks of the contact between two Surfaces along their PCurves.
pub trait GeometricAlgorithmsSurfaceCurve {
    /// Proves position and oriented normal agreement over the whole interval,
    /// and second fundamental form agreement unless the budget is restricted
    /// to [`ContactBudget::first_order`]. A subdivision for the proof never
    /// reduces the physical lever of the comparison. Returns the number of
    /// intervals needed for the differential bounds.
    ///
    /// # Parameters
    /// - `other` is the corresponding Curve on the second Surface.
    /// - `side` specifies the orientation of its normal.
    /// - `interval` gives the shared parameter interval.
    /// - `budget` sets the lever, tolerance shares and required order of contact.
    ///
    /// # Returns
    /// The number of intervals used to certify differential agreement.
    ///
    /// # Preconditions
    /// As for [`SurfaceCurve::contact_bounds`]. The two PCurves use the same
    /// parameter. The interval lies within the span used to derive the budget.
    ///
    /// # Errors
    /// [`UnverifiedContact`] identifies the remaining position or differential
    /// check. Both checks stop at parameter resolution or the fit span limit.
    ///
    /// # Cost
    /// One same-parameter position check and O(n) contact bounds for n
    /// intervals. The stack stores only the outstanding siblings.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Frame, Plane, Surface};
    /// # use pm_numerics::Vec3;
    /// # let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
    /// let plane = Surface::Plane(Plane::new(frame));
    /// # use pm_geometry::{Line2, PCurve, SurfaceCurve};
    /// # use pm_numerics::Vec2;
    /// let path = PCurve::Line2(Line2::new(Vec2::Y, Vec2::X));
    /// let image = SurfaceCurve::new(plane, path);
    /// use pm_geometric_algorithms::GeometricAlgorithmsSurfaceCurve;
    /// use pm_geometry::NormalSide;
    /// use pm_numerics::{ContactBudget, LINEAR_RESOLUTION, Range, UpperBound};
    ///
    /// let lengths = [1.0, 2.0].map(UpperBound::new);
    /// let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).expect("regular patch");
    /// let span = Range::new(0.0, 1.0);
    /// // Reversing just one normal breaks agreement even on the same line of a plane.
    /// assert!(image.verified_contact(&image, NormalSide::Positive, span, budget).is_ok());
    /// assert!(image.verified_contact(&image, NormalSide::Negative, span, budget).is_err());
    /// ```
    fn verified_contact(
        &self,
        other: &Self,
        side: NormalSide,
        interval: Range,
        budget: ContactBudget,
    ) -> Result<usize, UnverifiedContact>;
}

impl GeometricAlgorithmsSurfaceCurve for SurfaceCurve {
    fn verified_contact(
        &self,
        other: &Self,
        side: NormalSide,
        interval: Range,
        budget: ContactBudget,
    ) -> Result<usize, UnverifiedContact> {
        let curve = Curve::Surface(std::sync::Arc::new(self.clone()));
        verified_on_surface(
            &curve,
            other.surface(),
            other.pcurve(),
            interval.lo(),
            interval.hi(),
            Range::point(budget.position()),
        )
        .map_err(UnverifiedContact::Position)?;
        verified_differential(interval, budget, |range| self.contact_bounds(other, side, range))
    }
}

/// Check the differential part of a contact with a fixed physical lever,
/// including across subdivisions of its proof.
///
/// # Preconditions
/// `enclose` provides bounds throughout each requested subinterval or
/// returns `None` if it cannot resolve them. Position is checked separately.
///
/// # Errors
/// Returns the first unresolved or disproved interval and its bounds.
///
/// # Cost
/// One enclosure per node of the bisection tree, with a stack of its depth.
pub(crate) fn verified_differential(
    interval: Range,
    budget: ContactBudget,
    mut enclose: impl FnMut(Range) -> Option<ContactBounds>,
) -> Result<usize, UnverifiedContact> {
    let mut spans = 1;
    let mut remaining = vec![interval];
    while let Some(range) = remaining.pop() {
        let bounds = enclose(range);
        if bounds.is_some_and(|b| budget.accepts(b.normal, b.curvature)) {
            continue;
        }
        let failure = UnverifiedContact::Differential { range, bounds, budget };
        if bounds.is_some_and(|b| budget.excludes(b.least_normal, b.least_curvature)) {
            return Err(failure);
        }
        let parts = halves(range, &mut spans).ok_or(failure)?;
        remaining.extend(parts);
    }
    Ok(spans)
}

/// True if `curve` is defined as `pcurve` on `surface`: a curve on a surface whose surface and curve in the parameter
/// plane are equal to these. Its point at every parameter is then the surface at the point of the curve in the
/// parameter plane, both evaluated by the same functions on the same values: the deviation is exactly zero at every
/// parameter, so no sample is needed to know it.
///
/// # Cost
/// A comparison of two surfaces and two curves in the parameter plane, O(1) for shared definitions and for analytic
/// values, O(data) for equal values that are not shared.
fn is_defined_by(curve: &Curve, surface: &Surface, pcurve: &PCurve) -> bool {
    matches!(curve, Curve::Surface(on) if on.surface() == surface && on.pcurve() == pcurve)
}

/// See [`crate::GeometricAlgorithmsCurve::worst_on_surface`].
pub(crate) fn worst_on_surface(curve: &Curve, surface: &Surface, pcurve: &PCurve, at: &[f64]) -> (f64, f64) {
    assert!(!at.is_empty(), "a deviation is measured at one place at least");
    if is_defined_by(curve, surface, pcurve) {
        return (0.0, at[0]);
    }
    sampled_worst(curve, [(surface, pcurve)], at)[0]
}

/// The largest distance at the places `at` and the first place where it is measured, by evaluation. Infinite where the
/// curve in the parameter plane leaves the part of the plane its surface has data for ([`Surface::evaluated_at`]): it
/// names no point there.
fn sampled_worst<const N: usize>(curve: &Curve, sides: [(&Surface, &PCurve); N], at: &[f64]) -> [(f64, f64); N] {
    let mut worst = [(0.0, at[0]); N];
    for &t in at {
        let point = curve.eval(t);
        for ((surface, pcurve), best) in sides.iter().zip(&mut worst) {
            let named = surface.is_analytic() || surface.evaluated_at(pcurve.eval(t));
            let d = if named {
                pcurve.eval_on(surface, t).dist(point)
            } else {
                f64::INFINITY
            };
            if compare_exact(
                d,
                best.0,
                "distances at the samples, of which the largest is the deviation. A tie keeps the first place",
            ) == Ordering::Greater
            {
                *best = (d, t);
            }
        }
    }
    worst
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line2};
    use pm_numerics::{Vec2, Vec3};

    use super::*;

    #[test]
    fn clearance_on_a_curve_covers_its_interior_and_a_single_parameter() {
        use crate::GeometricAlgorithmsCurve;
        use pm_geometry::{Line, Sphere};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
        let support = Surface::Sphere(Sphere::new(frame, 1.0));
        let level = support.implicit().unwrap();
        let line = Curve::Line(Line::new(Vec3::Y * 0.5, Vec3::X));
        let span = Range::new(-1., 1.);
        assert!(!line.proves_clearance(span, level, NormalSide::Positive, 0.0));
        assert!(line.proves_clearance(span, level, NormalSide::Positive, -0.6));
        assert!(line.proves_clearance(Range::point(0.0), level, NormalSide::Negative, 0.4));
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        assert!(circle.proves_clearance(Range::new(0.0, TAU), level, NormalSide::Positive, 0.99));
        assert!(circle.proves_clearance(Range::point(TAU), level, NormalSide::Positive, 0.99));
        assert!(!circle.proves_clearance(Range::point(TAU), level, NormalSide::Negative, 0.0));
    }

    #[test]
    fn clearance_bounds_the_whole_image_and_reports_the_signed_interval() {
        use crate::GeometricAlgorithmsSurface;
        use pm_geometry::test_support::plane;
        use pm_numerics::LINEAR_RESOLUTION;
        let support = plane(Vec3::ZERO, Vec3::Z);
        let level = support.implicit().unwrap();
        let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        for (height, side, opposite) in [
            (1.0, NormalSide::Positive, NormalSide::Negative),
            (-1.0, NormalSide::Negative, NormalSide::Positive),
        ] {
            let surface = plane(Vec3::Z * height, Vec3::Z);
            let budget = 1.0 - LINEAR_RESOLUTION;
            assert_eq!(surface.verified_clearance(region, level, side, budget).unwrap(), 1);
            let failure = surface
                .verified_clearance(region, level, opposite, -budget)
                .unwrap_err();
            assert_eq!(failure.region, region);
            assert!(failure.violation(-budget).is_some());
            assert!(failure.violation(-1.0).is_none());
            assert!(
                UnverifiedClearance { region, bounds: None }
                    .violation(-budget)
                    .is_none()
            );
            let bounds = failure.bounds.unwrap();
            assert!(bounds.lo() <= -1.0 && bounds.hi() >= -1.0 && bounds.hi() < -budget);
        }
        let held = Box2::from_point(Vec2::ZERO);
        assert!(
            support
                .verified_clearance(held, level, NormalSide::Positive, -LINEAR_RESOLUTION)
                .is_ok()
        );
    }

    #[test]
    fn clearance_tests_the_interior_even_when_all_corners_clear_the_cylinder() {
        use crate::GeometricAlgorithmsSurface;
        use pm_geometry::{Plane, SurfaceEval};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
        let support = Surface::Cylinder(Cylinder::new(frame, 1.0));
        let level = support.implicit().unwrap();
        let surface = Surface::Plane(Plane::new(Frame::new(Vec3::Y * 0.5, Vec3::Y, Vec3::X).unwrap()));
        let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 1.0));
        for p in region.corners() {
            assert!(level.signed_distance(surface.eval(p.x, p.y)).0 > 0.0);
        }
        let positive = NormalSide::Positive;
        let err = surface.verified_clearance(region, level, positive, 0.0).unwrap_err();
        assert_eq!(err.region, Box2::from_point(region.center()));
        let bound = err.violation(0.0).unwrap();
        assert!(bound.lo() <= -0.5 && bound.hi() >= -0.5);
        // Where the centre clears the cylinder, the minimum is still
        // attained on the same interior line and needs subdivision.
        let skew = Box2::new(region.min, Vec2::new(4.0, 1.0));
        let p = skew.center();
        assert!(level.signed_distance(surface.eval(p.x, p.y)).0 > 0.0);
        let err = surface.verified_clearance(skew, level, positive, 0.0).unwrap_err();
        assert!(skew.contains(err.region.min) && skew.contains(err.region.max));
        assert!(err.violation(0.0).is_some(), "{err:?}");
        assert!(surface.verified_clearance(region, level, positive, -0.6).unwrap() > 1);
    }

    #[test]
    fn contact_requires_the_whole_differential_and_the_position() {
        use pm_geometry::Plane;
        use pm_numerics::{LINEAR_RESOLUTION, UpperBound};
        let axis = |surface| SurfaceCurve::new(surface, PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)));
        let wall = |x| {
            axis(Surface::Plane(Plane::new(
                Frame::new(Vec3::X * x, Vec3::X, Vec3::Y).unwrap(),
            )))
        };
        let round = axis(Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap(),
            1.0,
        )));
        let tangent = wall(1.0);
        let budget = ContactBudget::over([UpperBound::new(1.0); 2], LINEAR_RESOLUTION).unwrap();
        let interval = Range::new(0.0, 1.0);
        let test = |a: &SurfaceCurve, b: &SurfaceCurve| a.verified_contact(b, NormalSide::Positive, interval, budget);
        assert_eq!(test(&tangent, &tangent).unwrap(), 1);
        assert!(matches!(
            test(&tangent, &wall(2.0)),
            Err(UnverifiedContact::Position(_))
        ));
        for (a, b) in [(&tangent, &round), (&round, &tangent)] {
            let first = |side| a.verified_contact(b, side, interval, budget.first_order());
            assert!(first(NormalSide::Positive).is_ok());
            assert!(matches!(
                first(NormalSide::Negative),
                Err(UnverifiedContact::Differential { .. })
            ));
            let Err(UnverifiedContact::Differential {
                range,
                bounds: Some(bounds),
                budget,
            }) = test(a, b)
            else {
                panic!("the tangent plane and cylinder have different curvature");
            };
            assert_eq!(range.lo(), interval.lo());
            assert_eq!(range, interval);
            assert!(bounds.curvature.value() >= 1.0);
            assert!(budget.excludes(bounds.least_normal, bounds.least_curvature));
        }
    }

    #[test]
    fn a_quadratic_excursion_between_lane_samples_is_not_accepted() {
        use pm_geometry::{Line, NurbsCurve2, Plane};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let surface = Surface::Plane(Plane::new(frame));
        let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        // At the midpoint h of the first sampling interval the height is
        // tol (1 + h²/2). At every sample it is at most tol (1 − h²/2).
        let h = 0.5 / crate::DISTANCE_SAMPLES as f64;
        let tol = pm_numerics::LINEAR_RESOLUTION;
        let height = |t: f64| tol * (1.0 + h * h / 2.0 - (t - h) * (t - h));
        let quadratic = NurbsCurve2::bezier(vec![
            Vec2::new(0.0, height(0.0)),
            Vec2::new(0.5, height(0.0) + tol * h),
            Vec2::new(1.0, height(1.0)),
        ])
        .expect("an increasing first coordinate");
        let on = PCurve::Nurbs2(std::sync::Arc::new(quadratic));
        assert!(deviation_on_surface(&axis, &surface, &on, 0.0, 1.0) < tol);
        let rejected = verified_on_surface(&axis, &surface, &on, 0.0, 1.0, Range::point(tol))
            .expect_err("the first interval exceeds the tolerance");
        assert!(rejected.range.lo() <= h && h <= rejected.range.hi());
        assert!(rejected.measured > tol);
        let measured = verified_on_surface(&axis, &surface, &on, 0.0, 1.0, Range::new(tol, 2.0 * tol))
            .expect("the allowed range covers the excursion");
        assert!(measured >= height(h) && measured <= height(h) + pm_numerics::FIT_ACCURACY);
        assert!(verified_on_surface(&axis, &surface, &on, h, h, Range::point(tol)).is_err());
        assert!(verified_on_surface(&axis, &surface, &on, 1.0, 1.0, Range::point(tol)).is_ok());
        assert!(verified_on_surface(&axis, &surface, &on, 2.0 * h, 1.0, Range::point(tol)).is_ok());
        assert!(verified_on_surface(&axis, &surface, &on, 0.0, 1.0, Range::point(2.0 * tol)).is_ok());
    }

    #[test]
    fn a_contact_curve_is_proven_over_the_joints_as_over_the_spans() {
        // The windows over the joints against the general division over the spans of both: the same verdicts, and
        // tolerances that both resolve the measured deviation to fitting accuracy.
        use pm_geometry::SupportSide;
        use pm_geometry::test_support::blend_fixtures::box_round;
        let b = box_round();
        let (t0, t1) = b.range();
        let blend = Surface::Blend(std::sync::Arc::new(b.clone()));
        for side in [SupportSide::Left, SupportSide::Right] {
            let support = b.support(side).surface().clone();
            let (on_blend, on_support, _) = b
                .carried_contact_pcurves(side, t0, t1, b.carried_error(side, t0, t1))
                .expect("fits");
            let curve = Curve::Surface(std::sync::Arc::new(SurfaceCurve::new(blend.clone(), on_blend)));
            let joints = shared_joints(&curve, &on_support, t0, t1);
            let spans = shared_spans(&curve, &on_support, t0, t1);
            assert!(
                joints.len() < spans.len() && joints.iter().all(|t| spans.contains(t)),
                "{joints:?} {spans:?}"
            );
            for allowed in [
                Range::point(pm_numerics::LINEAR_RESOLUTION),
                Range::new(0.0, pm_numerics::LINEAR_RESOLUTION),
                Range::point(1e-9),
            ] {
                let over = |windows: fn(&Curve, &PCurve, f64, f64) -> Vec<f64>| {
                    verified_over_windows(&curve, &support, &on_support, (t0, t1), allowed, windows)
                };
                let (by_joints, by_spans) = (over(shared_joints), over(shared_spans));
                assert_eq!(by_joints.is_ok(), by_spans.is_ok(), "{side:?} within {allowed:?}");
                if let (Ok(a), Ok(b)) = (by_joints, by_spans) {
                    let measured = deviation_on_surface(&curve, &support, &on_support, t0, t1);
                    for x in [a, b] {
                        assert!(x >= measured && x <= allowed.lo().max(measured) + pm_numerics::FIT_ACCURACY);
                    }
                }
            }
        }
    }

    #[test]
    fn a_rim_lies_on_its_cylinder_and_a_shifted_one_does_not() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        assert!(deviation_on_surface(&circle, &cylinder, &rim, 0.0, TAU) < 1e-14);
        assert!(
            verified_on_surface(
                &circle,
                &cylinder,
                &rim,
                0.0,
                TAU,
                Range::point(pm_numerics::LINEAR_RESOLUTION)
            )
            .is_ok()
        );
        let higher = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.1), Vec2::new(1.0, 0.0)));
        assert!((deviation_on_surface(&circle, &cylinder, &higher, 0.0, TAU) - 0.1).abs() < 1e-14);
    }

    #[test]
    fn the_worst_place_of_a_rim_is_where_it_leaves_its_cylinder_farthest() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        // A rim that climbs from the circle to 0.1 above it over a turn: farthest at its end.
        let climbing = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.1 / TAU)));
        let (deviation, t) = worst_on_surface(&circle, &cylinder, &climbing, &[0.0, 1.0, TAU / 2.0, TAU]);
        assert!((deviation - 0.1).abs() < 1e-14, "{deviation}");
        assert_eq!(t, TAU);
        // The deviation over the samples of the spans is the same measure at more places.
        assert!((deviation_on_surface(&circle, &cylinder, &climbing, 0.0, TAU) - deviation).abs() < 1e-14);
        // On the surface the worst place is the first, of equal ones.
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        assert_eq!(worst_on_surface(&circle, &cylinder, &rim, &[0.5, 3.0]).1, 0.5);
    }

    #[test]
    fn measuring_two_lifts_shares_only_the_samples_they_have_in_common() {
        use crate::GeometricAlgorithmsCurve;
        use pm_geometry::{Line, NurbsCurve2, Plane};
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let surface = Surface::Plane(Plane::new(frame));
        let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
        let bent =
            NurbsCurve2::bezier(vec![Vec2::ZERO, Vec2::new(0.5, 1.0), Vec2::new(1.0, 0.0)]).expect("a quadratic");
        let split = bent
            .clone()
            .on_knots(&std::sync::Arc::new(bent.knots().with_parts_per_interval(2)));
        let one = PCurve::Nurbs2(std::sync::Arc::new(bent));
        let two = PCurve::Nurbs2(std::sync::Arc::new(split));
        for other in [&line, &two] {
            let sides = [(&surface, &one), (&surface, other)];
            for (lo, hi) in [(0.0, 1.0), (0.1, 0.8), (0.4, 0.4)] {
                assert_eq!(
                    axis.deviations_on_surfaces(sides, lo, hi),
                    sides.map(|(s, p)| axis.deviation_on_surface(s, p, lo, hi))
                );
            }
        }
    }

    #[test]
    fn a_curve_defined_as_the_curve_of_a_lane_on_its_surface_has_no_deviation_as_the_samples_measure() {
        // The proof against the general case: the samples of the same curve on the same surface measure exactly zero
        // too, over the rim of a cylinder as a curve on it, and a curve on a surface with another curve in the
        // parameter plane is measured.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.0)));
        let curve = Curve::Surface(std::sync::Arc::new(pm_geometry::SurfaceCurve::new(
            cylinder.clone(),
            rim.clone(),
        )));
        assert!(is_defined_by(&curve, &cylinder, &rim));
        assert!(verified_on_surface(&curve, &cylinder, &rim, 0.0, TAU, Range::point(0.0)).is_ok());
        assert_eq!(deviation_on_surface(&curve, &cylinder, &rim, 0.0, TAU), 0.0);
        assert_eq!(sampled_deviation(&curve, &cylinder, &rim, 0.0, TAU), 0.0);
        assert_eq!(worst_on_surface(&curve, &cylinder, &rim, &[0.5, 3.0]), (0.0, 0.5));
        let higher = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.6), Vec2::new(1.0, 0.0)));
        assert!(!is_defined_by(&curve, &cylinder, &higher));
        assert!((deviation_on_surface(&curve, &cylinder, &higher, 0.0, TAU) - 0.1).abs() < 1e-14);
        assert_eq!(
            deviations_on_surfaces(&curve, [(&cylinder, &rim), (&cylinder, &higher)], 0.0, TAU),
            [0.0, deviation_on_surface(&curve, &cylinder, &higher, 0.0, TAU)]
        );
        let wider = Surface::Cylinder(Cylinder::new(frame, 2.5));
        assert!(!is_defined_by(&curve, &wider, &rim));
        assert!(!is_defined_by(&Curve::Circle(Circle::new(frame, 2.0)), &cylinder, &rim));
    }
}
