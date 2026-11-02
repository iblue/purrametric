//! The branches of a curve of a closed form with its curves in the parameter planes of both surfaces: exact where the
//! curve is a parameter line, lies in a plane or is an oblique plane section of a cylinder, fitted otherwise; split at the points it shares with other branches
//! (junctions) and at the poles it runs through; cut to the parameter ranges of the search region.
//!
//! Decision: the closed forms are cut at every bounded parameter range of the region, as tracing cuts its branches
//! (a periodic range at least one period wide bounds nothing). The parameters where a curve leaves a range are the
//! zeros of a coordinate of its curve in the parameter plane, exact or fitted, minus the bound: isolated and refined as
//! every zero of a function of a curve parameter in this crate ([`Lipschitz::isolate`]), one way for every curve,
//! instead of a closed form for each kind of exact curve. Whether a curve leaves a range where it crosses a bound is
//! decided in space with the tolerance ([`shallow`]), not in the parameter plane.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{
    Curve, CurveEval, Cylinder, DomainLimit, Line2, PCurve, PCurveEval, Surface, SurfaceEval, covers_period,
    periods_meeting, representative_from, unroll,
};
use pm_numerics::{
    Isolated, LINEAR_RESOLUTION, Lipschitz, Range, SolveError, Vec2, clamp_exact, compare_exact, is_sliver,
    larger_exact, parameter_resolution_at, smaller_exact,
};

use crate::IntersectionError;

use crate::curve_distance::is_longer_than;

use crate::surface_surface::{Geometry, Raw, Unclosed};
use crate::{Contact, GeometricAlgorithmsCurve, SearchRegion};

/// The curve of a curve of a closed form in the parameter plane of one of the surfaces, as known before its pieces are.
#[derive(Clone, Debug)]
pub(crate) enum Lift {
    /// Exact, the same over every piece: a parameter line, or the curve on a plane.
    Exact(PCurve),
    /// Exact and winding around a periodic surface (an oblique plane section of a cylinder): over each piece moved by
    /// whole periods in u, so that its start lies nearest to u = 0, where a fitted curve starts too.
    Wound(PCurve),
    /// A great circle of a sphere through both poles: two half meridians with exact curves, the first at the
    /// longitude φ (`.0`) with v = t − s (`.1`), the second at φ + π with v = π − (t − s), split at the poles.
    Meridian(f64, f64),
    /// Fitted over each piece.
    Fitted,
}

impl Lift {
    /// The lift of `curve` onto `cylinder`: exact where it is an oblique plane section of it (see
    /// [`crate::create::on_cylinder`]), fitted otherwise.
    pub(crate) fn on_cylinder(curve: &Curve, cylinder: &Cylinder) -> Lift {
        crate::create::on_cylinder(curve, cylinder).map_or(Lift::Fitted, Lift::Wound)
    }

    /// The exact curve over the piece [p0, p1]; empty where it is fitted. A half meridian is chosen by the latitude
    /// of the middle, with its line moved by the whole turns the piece lies off.
    fn exact(&self, p0: f64, p1: f64) -> Option<PCurve> {
        let middle = (p0 + p1) / 2.0;
        match self {
            Lift::Exact(p) => Some(p.clone()),
            Lift::Wound(p) => {
                let u = p.eval(p0).x;
                Some(p.shifted(Vec2::new(unroll(u, 0.0, TAU) - u, 0.0)))
            }
            Lift::Fitted => None,
            Lift::Meridian(phi, start) => {
                let local = representative_from(middle - start, -FRAC_PI_2, TAU);
                let start = middle - local;
                let first = compare_exact(
                    local,
                    FRAC_PI_2,
                    "the latitude of the middle of a piece, which the poles bound: at a pole both half meridians meet, \
                     so a tie changes nothing",
                ) == Ordering::Less;
                Some(if first {
                    PCurve::Line2(Line2::new(Vec2::new(*phi, -start), Vec2::Y))
                } else {
                    PCurve::Line2(Line2::new(Vec2::new(*phi + PI, PI + start), Vec2::new(0.0, -1.0)))
                })
            }
        }
    }
}

/// A point where a curve of a closed form stops: at the parameter t, the point of the geometry it shares with other
/// branches, or a pole with its reason.
#[derive(Clone, Copy, Debug)]
pub(crate) enum Stop {
    /// A point shared by branches, by its index in the points of the geometry.
    Shared(f64, usize),
    /// A pole of a surface: the branch ends there with the reason `Pole`.
    Pole(f64),
}

impl Stop {
    fn t(&self) -> f64 {
        match *self {
            Stop::Shared(t, _) | Stop::Pole(t) => t,
        }
    }
}

/// The pair of surfaces of a closed form with its search region and the tolerance.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pair<'s> {
    pub(crate) a: &'s Surface,
    pub(crate) b: &'s Surface,
    pub(crate) region: &'s SearchRegion,
    pub(crate) tol: f64,
}

/// One curve of a closed form: the curve over [t0, t1] (closed: one period from t0), its curves in both parameter
/// planes, the points where it stops, and how the surfaces meet along it.
#[derive(Clone, Debug)]
pub(crate) struct Lifted<'c> {
    pub(crate) curve: &'c Curve,
    pub(crate) range: (f64, f64, bool),
    pub(crate) lifts: [&'c Lift; 2],
    pub(crate) stops: &'c [Stop],
    pub(crate) contact: Contact,
    /// The largest distance of the curve from the surfaces, as the closed form measures it: 0 where it lies on both
    /// exactly, more where the closed form decided a position within the tolerance.
    pub(crate) deviation: f64,
}

/// Adds the branches of a curve of a closed form to the geometry: split at its stops (a closed curve opens at the
/// first), its curves in the parameter planes from its lifts (exact, or fitted over each piece), cut to the parameter
/// ranges of the region; each end at a stop ends there, the others where the range cuts.
///
/// # Errors
/// [`Unclosed::Failed`] if a fit fails.
pub(crate) fn emit(pair: Pair<'_>, lifted: &Lifted<'_>, geometry: &mut Geometry) -> Result<(), Unclosed> {
    let Pair { a, b, region, tol } = pair;
    let Lifted {
        curve,
        range: (t0, t1, closed),
        lifts,
        stops,
        contact,
        deviation,
    } = *lifted;
    let period = curve.period().filter(|_| closed);
    // The pieces between the stops, each end with the stop it lies at.
    let mut pieces: Vec<(f64, f64, Option<Stop>, Option<Stop>)> = Vec::new();
    let mut inner: Vec<Stop> = stops
        .iter()
        .map(|&s| match (s, period) {
            (Stop::Shared(t, i), Some(p)) => Stop::Shared(representative_from(t, t0, p), i),
            (Stop::Pole(t), Some(p)) => Stop::Pole(representative_from(t, t0, p)),
            (s, None) => s,
        })
        // The stops of the construction lie at the ends of the range exactly (the apex of a generator, the ends of the
        // arc of a spindle torus) or are moved into one period from t0.
        .filter(|s| {
            compare_exact(s.t(), t0, "a stop of the construction against the start of its range") != Ordering::Less
                && compare_exact(s.t(), t1, "a stop of the construction against the end of its range")
                    != Ordering::Greater
        })
        .collect();
    inner.sort_by(|x, y| {
        compare_exact(
            x.t(),
            y.t(),
            "parameters of stops, sorted exactly so that the pieces follow the curve; a tie keeps their order",
        )
    });
    match period {
        Some(p) if !inner.is_empty() => {
            let first = inner[0];
            let mut ends = inner.clone();
            ends.push(match first {
                Stop::Shared(t, i) => Stop::Shared(t + p, i),
                Stop::Pole(t) => Stop::Pole(t + p),
            });
            // As on an open range, between two stops within the parameter resolution lies a sliver, no piece: a pole
            // of each surface at the same point of the curve (two spheres whose poles meet where their circle runs)
            // gave a piece of no length, which has no curve in the parameter plane. The window up to the first stop
            // a period on spans the rest of the period, so a piece remains.
            for w in ends.windows(2) {
                if !is_sliver(w[0].t(), w[1].t()) {
                    pieces.push((w[0].t(), w[1].t(), Some(w[0]), Some(w[1])));
                }
            }
        }
        _ => {
            let mut from = (t0, None);
            // The stops are in order; between two within the parameter resolution lies a sliver, no piece.
            for s in inner {
                if !is_sliver(from.0, s.t()) {
                    pieces.push((from.0, s.t(), from.1, Some(s)));
                }
                from = (s.t(), Some(s));
            }
            if !is_sliver(from.0, t1) || pieces.is_empty() {
                pieces.push((from.0, t1, from.1, None));
            }
        }
    }
    let whole = period.is_some() && stops.is_empty();
    for (p0, p1, start, end) in pieces {
        let mut curves = Vec::with_capacity(2);
        for (lift, s) in [(lifts[0], a), (lifts[1], b)] {
            curves.push(match lift.exact(p0, p1) {
                Some(c) => c,
                None => curve.pcurve_on(s, p0, p1, whole)?.0,
            });
        }
        let pcurve_b = curves.pop().expect("two curves");
        let pcurve_a = curves.pop().expect("two curves");
        let mut kept = vec![(p0, p1)];
        for (c, uv, s) in [(&pcurve_a, region.uv_a, a), (&pcurve_b, region.uv_b, b)] {
            let (pu, pv) = s.periods();
            for (axis, period) in [(0, pu), (1, pv)] {
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                if !(lo.is_finite() && hi.is_finite()) || period.is_some_and(|p| covers_period(lo, hi, p)) {
                    continue;
                }
                let mut next = Vec::with_capacity(kept.len());
                for (x, y) in kept {
                    let parts = within(c, x, y, axis, (lo, hi), period)
                        .map_err(|_| IntersectionError::NotConverged(curve.eval(x)))?;
                    next.extend(bridged(parts, (x, y), |t| {
                        shallow(c, s, t, axis, (lo, hi), period, tol)
                    }));
                }
                kept = next;
            }
        }
        // On a whole closed curve the part at the end of the period continues into the part at its start: one piece
        // across the seam of the parameter, not two that end where the parameter begins again.
        if let Some(period) = period.filter(|_| whole)
            && kept.len() > 1
            && compare_exact(
                kept[0].0,
                p0,
                "the start of a part, kept exactly where it starts the piece",
            ) == Ordering::Equal
            && compare_exact(
                kept[kept.len() - 1].1,
                p1,
                "the end of a part, kept exactly where it ends the piece",
            ) == Ordering::Equal
        {
            let first = kept.remove(0);
            let last = kept.len() - 1;
            kept[last].1 = first.1 + period;
        }
        // A cut within the linear resolution of a stop is that stop: the range of a surface often ends right there
        // (a pole is the bound of the range of a sphere), and a fitted curve in the parameter plane may cross it a
        // hair early.
        let near = |a: f64, b: f64| {
            !is_longer_than(
                curve,
                smaller_exact(a, b, "a cut and a stop, put in order; a tie changes nothing"),
                larger_exact(a, b, "a cut and a stop, put in order; a tie changes nothing"),
                LINEAR_RESOLUTION,
            )
        };
        // A cut exactly at the stop is the stop already.
        let at_stop = |cut: f64, stop: f64| {
            compare_exact(
                cut,
                stop,
                "a cut set to the stop is the stop exactly; a tie changes nothing",
            ) == Ordering::Equal
        };
        if let Some(first) = kept.first_mut()
            && start.is_some()
            && !at_stop(first.0, p0)
            && near(first.0, p0)
        {
            first.0 = p0;
        }
        if let Some(last) = kept.last_mut()
            && end.is_some()
            && !at_stop(last.1, p1)
            && near(last.1, p1)
        {
            last.1 = p1;
        }
        // Cut where the ranges left anything but the whole piece, whose ends the parts keep exactly.
        let cut = kept.len() != 1 || !at_stop(kept[0].0, p0) || !at_stop(kept[0].1, p1);
        for (x, y) in kept {
            let at = |t: f64, stop: Option<Stop>, edge: f64| if at_stop(t, edge) { stop } else { None };
            let (s, e) = (at(x, start, p0), at(y, end, p1));
            let limit = |stop: Option<Stop>| match stop {
                Some(Stop::Pole(_)) => Some(DomainLimit::Pole),
                _ => None,
            };
            let shared = |stop: Option<Stop>| match stop {
                Some(Stop::Shared(_, i)) => Some(i),
                _ => None,
            };
            geometry.branches.push(Raw {
                limits: [limit(s), limit(e)],
                ends: [shared(s), shared(e)],
                deviation,
                ..Raw::exact(
                    curve.clone(),
                    pcurve_a.clone(),
                    pcurve_b.clone(),
                    (x, y),
                    whole && !cut,
                    contact,
                )
            });
        }
    }
    Ok(())
}

/// The parts of [x, y] with the gaps between them and at both ends closed where `shallow` holds at the middle of the
/// gap: where the curve leaves a parameter range of a surface only within the tolerance (e.g. touching its bound,
/// which a fitted curve in the parameter plane crosses by its deviation), it does not leave the range.
fn bridged(parts: Vec<(f64, f64)>, (x, y): (f64, f64), shallow: impl Fn(f64) -> bool) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(parts.len());
    for (a, b) in parts {
        match out.last_mut() {
            Some(last) if shallow((last.1 + a) / 2.0) => last.1 = b,
            _ => out.push((a, b)),
        }
    }
    // The parts of [x, y] from `within` keep x and y exactly where they start or end there: a gap only where they do
    // not.
    if let Some(first) = out.first_mut()
        && compare_exact(
            first.0,
            x,
            "the start of the first part, x exactly where it starts there",
        ) == Ordering::Greater
        && shallow((x + first.0) / 2.0)
    {
        first.0 = x;
    }
    if let Some(last) = out.last_mut()
        && compare_exact(last.1, y, "the end of the last part, y exactly where it ends there") == Ordering::Less
        && shallow((last.1 + y) / 2.0)
    {
        last.1 = y;
    }
    out
}

/// True if the point of `pcurve` at t on `surface` lies within `tol` of the surface at the same point with coordinate
/// `axis` clamped to [lo, hi] (modulo the period, where the coordinate is periodic).
fn shallow(
    pcurve: &PCurve,
    surface: &Surface,
    t: f64,
    axis: usize,
    (lo, hi): (f64, f64),
    period: Option<f64>,
    tol: f64,
) -> bool {
    let uv = pcurve.eval(t);
    let c = period.map_or(uv.component(axis), |p| representative_from(uv.component(axis), lo, p));
    // Beyond hi on a periodic coordinate the nearer bound is lo of the next period, where it is nearer than hi.
    let beyond_hi = compare_exact(
        c,
        hi,
        "a coordinate beyond the bound it is clamped to; a tie changes nothing",
    ) == Ordering::Greater;
    let nearer_lo = |p: f64| {
        compare_exact(
            c - hi,
            lo + p - c,
            "the ways to the two bounds, the nearer of which is taken; on a tie either is as near",
        ) == Ordering::Greater
    };
    let clamped = if beyond_hi && period.is_some_and(nearer_lo) {
        lo
    } else {
        clamp_exact(
            c,
            lo,
            hi,
            "a coordinate clamped to the range; at a bound it is the bound",
        )
    };
    let inside = uv.with_component(axis, clamped + (uv.component(axis) - c));
    surface
        .eval(uv.x, uv.y)
        .coincides(surface.eval(inside.x, inside.y), tol)
}

/// The parts of [t0, t1] in which coordinate `axis` of `pcurve` lies in [lo, hi] (modulo the period, where the
/// coordinate is periodic), ascending. The coordinate c crosses a bound where c(t) − level vanishes, for the levels
/// lo + k · p and hi + k · p that the box of the coordinate over the range reaches (lo and hi without a period); the
/// zeros are isolated with the bound of |c′| as the Lipschitz constant and refined by Newton ([`Lipschitz::isolate`]).
/// Between two crossings the coordinate stays on one side, the bounds included, read off the middle of the longest
/// run of the stretch that the isolation cleared of every level ([`clear_middle`]); a stretch without such a run lies
/// on a level, which is inside. A touch of a level without a crossing changes no side (a coordinate within the
/// resolution of a level is on it to the isolation, so the noise about a touch is no crossing). The parts keep t0 and
/// t1 exactly where the curve is inside there, their other ends are the crossings, and a stretch not longer than the
/// parameter resolution is a sliver and none. A range that is a sliver itself has no crossing to find: it is in or out
/// by its start.
///
/// Decision: the isolation of numerics with the derivative bound of the curve, as every search for the zeros of a
/// function of a curve parameter in this crate, and the side of a stretch from a place the isolation cleared, far from
/// the levels. Rejected: toggling the side from the start of the range at every crossing, because a crossing within a
/// rounding of an end of the range escapes the isolation where the curve meets the Lipschitz bound there (the rule of
/// exclusion is strict in exact arithmetic only; a sinusoid touching a bound at the end of a piece did), and the side
/// of the start then stood for the whole stretch. Rejected: the middle of the stretch, which is the touch itself
/// where a stretch lies symmetrically about it: a circle of radius 25.4 in the plane of a rectangle 50.8 wide touches
/// the far side at the middle of the arc between the other two sides, the rounding of the width of the rectangle (its
/// side lay at 50.79999999999999) put that one point beyond the bound, and the whole arc fell out of the intersection
/// of the plane and a tube. The leaves of the isolation are
/// as wide as the parameter width over which c moves by at most the parameter resolution of the level (that
/// resolution over the bound of |c′|, plus the resolution of t so that a leaf is wider than it): a dip across a level
/// narrower than that moves the coordinate by less than its resolution and is no crossing. Rejected: halving the
/// range with the conservative boxes of the curve down to the parameter resolution, where the middle of the last
/// piece decided (a second isolation beside that of numerics, about forty boxes per crossing instead of a few Newton
/// steps, without a floor for the width of a piece, so that a curve running along a bound within the rounding was
/// halved along its whole length, and with a decision at the bound by the middle of a piece); and a closed form per
/// kind of curve.
///
/// # Preconditions
/// t0 ≤ t1, both finite; lo ≤ hi, both finite; a period, if given, is positive and [lo, hi] does not cover it; the
/// curve bounds its derivative over the range (the curves of closed forms in the parameter plane do: lines, conics,
/// sinusoids and fitted splines).
///
/// # Errors
/// [`SolveError::NotConverged`] where the refinement of a crossing does not converge ([`Roots::find_in`], which needs
/// the coordinate to be NaN).
///
/// # Cost
/// Per level about log₂((t1 − t0) / width) evaluations of the curve and the refinement per crossing; one allocation
/// for the crossings and one for the parts.
///
/// [`Roots::find_in`]: pm_numerics::Roots::find_in
fn within(
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    axis: usize,
    (lo, hi): (f64, f64),
    period: Option<f64>,
) -> Result<Vec<(f64, f64)>, SolveError> {
    // The side of the coordinate c, the bounds included.
    let inside_at = |c: f64| {
        let c = period.map_or(c, |p| representative_from(c, lo, p));
        compare_exact(
            c,
            lo,
            "the coordinate at the middle of a stretch between crossings against a bound, the bound included",
        ) != Ordering::Less
            && compare_exact(
                c,
                hi,
                "the coordinate at the middle of a stretch between crossings against a bound, the bound included",
            ) != Ordering::Greater
    };
    if is_sliver(t0, t1) {
        let inside = inside_at(pcurve.eval(t0).component(axis));
        return Ok(if inside { vec![(t0, t1)] } else { Vec::new() });
    }
    let bound = pcurve
        .derivative_bound(t0, t1)
        .expect("the curves of closed forms in the parameter plane bound their derivative")
        .component(axis);
    assert!(
        bound.is_finite(),
        "the curves of closed forms in the parameter plane have a finite bound of their derivative, got {bound}"
    );
    let levels: Vec<f64> = match period {
        None => vec![lo, hi],
        Some(p) => {
            // The copies of lo and hi that the box of the coordinate over the range reaches, from the first at or
            // above its minimum to the last at or below its maximum; a level outside the box has no zero.
            let range = pcurve.bounding_box(t0, t1);
            let reach = Range::new(range.min.component(axis), range.max.component(axis));
            let mut levels = Vec::new();
            for level in [lo, hi] {
                levels.extend(periods_meeting(Range::point(level), reach, Some(p)).map(|k| level + k as f64 * p));
            }
            levels
        }
    };
    let curvature = pcurve
        .second_derivative_bound()
        .map_or(f64::INFINITY, |b| b.component(axis));
    let mut crossings: Vec<f64> = Vec::new();
    let mut touches: Vec<(f64, f64)> = Vec::new();
    for level in levels {
        let resolution = parameter_resolution_at(level);
        let width = resolution / bound
            + parameter_resolution_at(larger_exact(
                t0.abs(),
                t1.abs(),
                "magnitudes of the ends of one range, of which the larger gives the resolution; a tie changes nothing",
            ));
        let f = |t: f64| {
            let d = pcurve.derivatives(t, 1);
            (d.at(0).component(axis) - level, d.at(1).component(axis))
        };
        for place in Lipschitz::isolate_curved(f, t0, t1, (bound, curvature), width, resolution)? {
            match place {
                Isolated::Root { t, .. } => crossings.push(t),
                Isolated::Touch(place) => touches.push((place.t0, place.t1)),
            }
        }
    }
    touches.sort_by(|a, b| {
        compare_exact(
            a.0,
            b.0,
            "starts of the touches of several levels, put in order; a tie keeps their order",
        )
    });
    crossings.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "crossings of one curve with the levels, in the order of the parameter; two at one parameter are two \
             levels met at once, which toggle twice",
        )
    });
    // The side of each stretch between crossings is read where the isolation cleared it of every level, off them by
    // more than a rounding; where it cleared nothing the curve runs along a level (inside then, the bounds included,
    // and within the tolerance in space either way). A crossing within a rounding of an end of the range may escape
    // the isolation (its rule of exclusion is strict in exact arithmetic only); the place cleared still tells the side.
    let mut ends = Vec::with_capacity(crossings.len() + 2);
    ends.push(t0);
    ends.extend(crossings);
    ends.push(t1);
    let mut parts: Vec<(f64, f64)> = Vec::new();
    for w in ends.windows(2) {
        let (x, y) = (w[0], w[1]);
        let inside = clear_middle((x, y), &touches).is_none_or(|t| inside_at(pcurve.eval(t).component(axis)));
        if is_sliver(x, y) || !inside {
            continue;
        }
        match parts.last_mut() {
            Some(last)
                if compare_exact(last.1, x, "the crossing shared by two stretches, the same number")
                    == Ordering::Equal =>
            {
                last.1 = y;
            }
            _ => parts.push((x, y)),
        }
    }
    Ok(parts)
}

/// The middle of the longest run of [x, y] outside `touches` (intervals sorted by their start), or empty if they leave
/// no run longer than the parameter resolution.
fn clear_middle((x, y): (f64, f64), touches: &[(f64, f64)]) -> Option<f64> {
    let mut longest: Option<(f64, f64)> = None;
    let mut consider = |a: f64, b: f64| {
        let is_run = compare_exact(a, b, "the ends of a run, backwards where a touch covers it") == Ordering::Less
            && !is_sliver(a, b);
        let longer = longest.is_none_or(|(c, d)| {
            compare_exact(b - a, d - c, "lengths of runs, of which either serves on a tie") == Ordering::Greater
        });
        if is_run && longer {
            longest = Some((a, b));
        }
    };
    let mut from = x;
    for &(a, b) in touches {
        consider(
            from,
            smaller_exact(a, y, "the start of a touch cut to the stretch; a tie changes nothing"),
        );
        from = larger_exact(
            from,
            b,
            "the end of a touch, past which the run goes on; a tie changes nothing",
        );
    }
    consider(from, y);
    longest.map(|(a, b)| (a + b) / 2.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    use pm_geometry::{Circle2, Frame2};

    #[test]
    fn within_finds_where_a_line_leaves_a_range_also_periodic() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), None).unwrap();
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!((parts[0].0 - 2.0).abs() < 1e-10 && (parts[0].1 - 3.0).abs() < 1e-10);
        // Periodic with 2π: [2, 3] again at [2 + 2π, 3 + 2π].
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), Some(TAU)).unwrap();
        assert_eq!(parts.len(), 2, "{parts:?}");
        assert!((parts[1].0 - 2.0 - TAU).abs() < 1e-10);
        // A visit shorter than any sampling would see.
        let parts = within(&line, -100.0, 100.0, 0, (2.0, 2.0 + 1e-6), None).unwrap();
        assert_eq!(parts.len(), 1);
        // Inside from the start.
        let parts = within(&line, 2.5, 10.0, 0, (2.0, 3.0), None).unwrap();
        assert_eq!(parts[0].0, 2.5);
    }

    #[test]
    fn a_crossing_at_the_middle_of_a_halving_is_found() {
        // u = t over [0, 2π] against [−π/2, π/2] modulo 2π: the crossings π/2 and 3π/2 are middles of the halving.
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let parts = within(&line, 0.0, TAU, 0, (-FRAC_PI_2, FRAC_PI_2), Some(TAU)).unwrap();
        assert_eq!(parts.len(), 2, "{parts:?}");
        assert!(
            (parts[0].1 - FRAC_PI_2).abs() < 1e-12 && (parts[1].0 - 1.5 * PI).abs() < 1e-12,
            "{parts:?}"
        );
    }

    /// The unit circle about the origin, v = sin t.
    fn unit_circle() -> PCurve {
        PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1.0))
    }

    #[test]
    fn within_toggles_the_side_at_every_crossing_of_either_bound() {
        // v = sin t in [−0.5, 0.5]: inside at t = 0, out at π/6, in at 5π/6, out at 7π/6, in at 11π/6.
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-0.5, 0.5), None).unwrap();
        assert_eq!(parts.len(), 3, "{parts:?}");
        let expected = [
            (0.0, PI / 6.0),
            (5.0 * PI / 6.0, 7.0 * PI / 6.0),
            (11.0 * PI / 6.0, TAU),
        ];
        for ((x, y), (ex, ey)) in parts.iter().zip(expected) {
            assert!((x - ex).abs() < 1e-9 && (y - ey).abs() < 1e-9, "{parts:?}");
        }
    }

    #[test]
    fn a_touch_of_a_bound_toggles_nothing() {
        // v = sin t reaches 1 at π/2 from inside: no crossing, the whole range.
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-2.0, 1.0), None).unwrap();
        assert_eq!(parts, vec![(0.0, TAU)], "from inside: the whole range");
        // It touches −1 at 3π/2 from outside: no crossing either, and the side of the stretch is that beside the touch.
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-2.0, -1.0), None).unwrap();
        assert!(parts.is_empty(), "from outside: nothing, {parts:?}");
    }

    /// A circle of radius 25.4 about (0, 25.4), the width of the rectangle it touches 50.8.
    fn circle_in_a_rectangle() -> PCurve {
        PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(0.0, 25.4), Vec2::X, Vec2::Y), 25.4))
    }

    #[test]
    fn a_touch_at_the_middle_of_a_stretch_does_not_stand_for_it() {
        // The arc about the top of the circle, symmetric about the touch, so that the middle of the stretch is the
        // touch; a bound a rounding below the top leaves that one point beyond it.
        let (t0, t1) = (FRAC_PI_2 - 0.4, FRAC_PI_2 + 0.4);
        let hi = 50.79999999999999;
        let top = circle_in_a_rectangle().eval((t0 + t1) / 2.0).y;
        assert!(top > hi, "the case needs the middle beyond the bound, got {top}");
        let parts = within(&circle_in_a_rectangle(), t0, t1, 1, (0.0, hi), None).unwrap();
        assert_eq!(parts, vec![(t0, t1)], "from inside: the whole arc");
        // The same touch from outside: the middle lies on the bound, which is included, the arc does not.
        let parts = within(&circle_in_a_rectangle(), t0, t1, 1, (50.8, 60.0), None).unwrap();
        assert!(parts.is_empty(), "from outside: nothing, {parts:?}");
    }

    #[test]
    fn the_side_of_a_stretch_comes_from_its_longest_run_outside_the_touches() {
        let touches = [(1.0, 2.0), (6.0, 7.0)];
        assert_eq!(clear_middle((0.0, 10.0), &touches), Some(4.0), "between the touches");
        assert_eq!(clear_middle((0.0, 2.0), &touches), Some(0.5), "before the first");
        assert_eq!(
            clear_middle((6.5, 10.0), &touches),
            Some(8.5),
            "after the last, which starts before the stretch"
        );
        assert_eq!(clear_middle((3.0, 5.0), &[]), Some(4.0), "the middle without touches");
        assert_eq!(clear_middle((1.2, 1.8), &touches), None, "a touch covers the stretch");
    }

    #[test]
    fn a_curve_on_a_bound_lies_inside() {
        // u = t, v = 3 exactly on the bound hi = 3: a constant coordinate, no crossing, inside by its start.
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 3.0), Vec2::X));
        let parts = within(&line, -1.0, 1.0, 1, (2.0, 3.0), None).unwrap();
        assert_eq!(parts, vec![(-1.0, 1.0)]);
        let parts = within(&line, -1.0, 1.0, 1, (3.5, 4.0), None).unwrap();
        assert!(parts.is_empty(), "{parts:?}");
    }

    #[test]
    fn a_range_that_is_a_sliver_is_in_or_out_by_its_start() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::X));
        let t = 2.5;
        let parts = within(&line, t, t + 1e-14, 0, (2.0, 3.0), None).unwrap();
        assert_eq!(parts, vec![(t, t + 1e-14)]);
        let parts = within(&line, t, t + 1e-14, 0, (3.0, 4.0), None).unwrap();
        assert!(parts.is_empty());
    }
}
