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
    Box2, Box3, Isolated, LINEAR_RESOLUTION, Lipschitz, Range, Roots, SolveError, Vec2, clamp_exact, compare_exact,
    is_sliver, larger_exact, parameter_resolution_at, part_bound, smaller_exact,
};

use crate::curve_distance::is_longer_than;

use crate::surface_surface::{Geometry, Raw, Unclosed};
use crate::{Contact, GeometricAlgorithmsCurve, SearchRegion, UncertainReason, UncertainRegion};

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
/// Where the isolation of the place at which a part leaves a range gives up ([`within`]), that part is an undecided
/// region of the geometry with the reason [`UncertainReason::Tracing`]: over the rectangles of its curves in both
/// parameter planes ([`within_box`]) and the box of the curve over it grown by the tolerance; none where a rectangle
/// lies outside its range, so that the part lies outside the region. A part kept that ends where such a part begins or
/// ends runs into its region. Decision: a region, not the failure of the whole intersection, which a part that may as
/// well lie beside the faces would otherwise make (a circle on a sphere passing near its pole beside the face).
///
/// Where a curve in a parameter plane is fitted, the piece is first cut to its parts near the region ([`parts_near`]
/// of the box in space both ranges share, [`near_region`]), and only those are fitted: the fit costs by the length of
/// the curve, of which the ranges often hold a short arc (the circle of a plane on a sphere against a face of the
/// sphere), and nothing where the curve passes the region by. The parts are a superset of what the ranges hold, so
/// the cut to the ranges gives the same pieces as on the whole curve; should a piece ever reach the end of such a
/// part, the whole piece is fitted as before.
///
/// # Errors
/// [`Unclosed::Failed`] if a fit fails.
pub(crate) fn emit(pair: Pair<'_>, lifted: &Lifted<'_>, geometry: &mut Geometry) -> Result<(), Unclosed> {
    emit_cut(pair, lifted, true, geometry)
}

/// [`emit`], the pieces cut to their parts near the region before their curves are fitted where `near` holds, and
/// fitted whole otherwise: the general case, against which the cut is tested.
fn emit_cut(pair: Pair<'_>, lifted: &Lifted<'_>, near: bool, geometry: &mut Geometry) -> Result<(), Unclosed> {
    let Lifted {
        curve,
        range: (t0, t1, closed),
        lifts,
        stops,
        deviation,
        ..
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
    let near = near.then(|| near_region(pair, deviation)).flatten();
    for piece in pieces {
        let (p0, p1, start, end) = piece;
        let fitted = lifts.iter().any(|lift| lift.exact(p0, p1).is_none());
        let Some(near) = near.filter(|_| fitted) else {
            emit_piece(pair, lifted, piece, (p0, p1), whole, geometry)?;
            continue;
        };
        let mut parts = parts_near(curve, (p0, p1), &near);
        // On a whole closed curve the part at the end of the period continues into the part at its start.
        if let Some(period) = period.filter(|_| whole)
            && parts.len() > 1
            && same_end(parts[0].0, p0)
            && same_end(parts[parts.len() - 1].1, p1)
        {
            let first = parts.remove(0);
            let last = parts.len() - 1;
            parts[last].1 = first.1 + period;
        }
        if parts.len() == 1 && same_end(parts[0].0, p0) && same_end(parts[0].1, p1) {
            emit_piece(pair, lifted, piece, (p0, p1), whole, geometry)?;
            continue;
        }
        // Each part with the stops of the piece at the ends it shares with it. A part whose pieces reach an end that
        // the region cut says that the cut was no superset there: nothing of the parts is kept, and the piece is
        // fitted whole.
        let mark = (geometry.branches.len(), geometry.uncertain.len());
        let mut complete = true;
        for (x, y) in parts {
            let part = (x, y, start.filter(|_| same_end(x, p0)), end.filter(|_| same_end(y, p1)));
            if !emit_piece(pair, lifted, part, (p0, p1), false, geometry)? {
                complete = false;
                break;
            }
        }
        if !complete {
            geometry.branches.truncate(mark.0);
            geometry.uncertain.truncate(mark.1);
            emit_piece(pair, lifted, piece, (p0, p1), whole, geometry)?;
        }
    }
    Ok(())
}

/// True if the parameters `x` and `y` of ends of parts are the same end: parts keep the ends of what they are cut
/// from exactly.
fn same_end(x: f64, y: f64) -> bool {
    compare_exact(
        x,
        y,
        "an end of a part against an end of what it was cut from, kept exactly",
    ) == Ordering::Equal
}

/// Into how many equal parts a piece of a curve of a closed form is divided to find those near the region
/// ([`parts_near`]): 64. A part is kept or dropped as a whole, so up to two parts beside what the region holds are
/// fitted with it, a thirty-second of the piece; finer parts would cost boxes for nothing. A choice.
const NEAR_PARTS: usize = 64;

/// The box in space that holds every point of both surfaces over the ranges of the region of `pair`, grown by the
/// tolerance and by `deviation`, the distance a curve of the closed form may lie from the surfaces: a point of such a
/// curve whose places in both parameter planes lie in the ranges lies in it. From the boxes of the surfaces over
/// their ranges, of those that are bounded; empty (no such box) where neither is.
///
/// # Cost
/// The box of each surface over its range.
fn near_region(pair: Pair<'_>, deviation: f64) -> Option<Box3> {
    let Pair { a, b, region, tol } = pair;
    [(a, region.uv_a), (b, region.uv_b)]
        .into_iter()
        .filter(|(_, uv)| uv.is_finite())
        .map(|(s, uv)| s.bounding_box(uv))
        .reduce(|x, y| x.intersection(&y))
        .map(|both| both.expanded(tol + deviation))
}

/// The parts of [p0, p1] over which `curve` may come into the box `near`, ascending and apart: of [`NEAR_PARTS`] equal
/// parts those whose boxes meet `near`, neighbours joined. A superset of where the curve lies in the box; its ends
/// are those of the equal parts, p0 and p1 exactly where a part starts or ends there. At an end that is neither, the
/// curve lies outside `near`: the part beyond it does.
///
/// # Preconditions
/// p0 < p1, both finite.
///
/// # Cost
/// [`NEAR_PARTS`] boxes of the curve; one allocation.
fn parts_near(curve: &Curve, (p0, p1): (f64, f64), near: &Box3) -> Vec<(f64, f64)> {
    let mut parts: Vec<(f64, f64)> = Vec::new();
    let mut joins = false;
    for k in 0..NEAR_PARTS {
        let (x, y) = (part_bound(p0, p1, NEAR_PARTS, k), part_bound(p0, p1, NEAR_PARTS, k + 1));
        let meets = curve.bounding_box(x, y).intersects(near);
        if meets {
            match parts.last_mut() {
                Some(last) if joins => last.1 = y,
                _ => parts.push((x, y)),
            }
        }
        joins = meets;
    }
    parts
}

/// The branches of the piece `piece` of the curve of `lifted`, a part of its piece `of` between two stops (or all of
/// it): its curves in the parameter planes, exact or fitted over the piece, cut to the parameter ranges of the
/// region, see [`emit`]. `whole`: the piece is a whole closed curve.
///
/// # Returns
/// False, with nothing added to the geometry, where a part kept reaches an end of the piece that is no end of `of`:
/// the piece was cut there on the grounds that the curve leaves the region before it.
///
/// # Errors
/// [`Unclosed::Failed`] if a fit fails.
fn emit_piece(
    pair: Pair<'_>,
    lifted: &Lifted<'_>,
    (p0, p1, start, end): (f64, f64, Option<Stop>, Option<Stop>),
    of: (f64, f64),
    whole: bool,
    geometry: &mut Geometry,
) -> Result<bool, Unclosed> {
    let Pair { a, b, region, tol } = pair;
    let Lifted {
        curve,
        range: (_, _, closed),
        lifts,
        contact,
        deviation,
        ..
    } = *lifted;
    let period = curve.period().filter(|_| closed);
    {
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
        // The parts over which the isolation gives up, where the piece leaves a range is unknown.
        let mut unknown: Vec<(f64, f64)> = Vec::new();
        for (c, uv, s) in [(&pcurve_a, region.uv_a, a), (&pcurve_b, region.uv_b, b)] {
            let (pu, pv) = s.periods();
            for (axis, period) in [(0, pu), (1, pv)] {
                let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
                if !(lo.is_finite() && hi.is_finite()) || period.is_some_and(|p| covers_period(lo, hi, p)) {
                    continue;
                }
                let mut next = Vec::with_capacity(kept.len());
                for (x, y) in kept {
                    let Ok(parts) = within(c, x, y, axis, (lo, hi), period, 0.0) else {
                        unknown.push((x, y));
                        continue;
                    };
                    next.extend(bridged(parts, (x, y), |t| {
                        shallow(c, s, t, axis, (lo, hi), period, tol)
                    }));
                }
                kept = next;
            }
        }
        // A part kept, or one of unknown extent, that reaches an end at which the piece was cut off its own: the curve
        // does not leave the region before that end.
        let reaches = |parts: &[(f64, f64)]| {
            parts
                .iter()
                .any(|&(x, y)| (same_end(x, p0) && !same_end(p0, of.0)) || (same_end(y, p1) && !same_end(p1, of.1)))
        };
        if reaches(&kept) || reaches(&unknown) {
            return Ok(false);
        }
        // Each part of unknown extent an undecided region where it may lie in both ranges; the ends of the parts kept
        // that lie at it run into it.
        let mut regions: Vec<(f64, f64, usize)> = Vec::with_capacity(unknown.len());
        for &(x, y) in &unknown {
            let (Some(uv_a), Some(uv_b)) = (
                within_box(&pcurve_a, (x, y), a, region.uv_a),
                within_box(&pcurve_b, (x, y), b, region.uv_b),
            ) else {
                continue;
            };
            regions.push((x, y, geometry.uncertain.len()));
            geometry.uncertain.push(UncertainRegion {
                uv_a,
                uv_b,
                space: curve.bounding_box(x, y).expanded(tol),
                reason: UncertainReason::Tracing,
            });
        }
        let into = |t: f64| {
            regions.iter().find_map(|&(x, y, k)| {
                [x, y]
                    .iter()
                    .any(|&e| {
                        compare_exact(t, e, "an end of a part against an end of a part it was cut from")
                            == Ordering::Equal
                    })
                    .then_some(k)
            })
        };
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
                uncertain: [into(x), into(y)],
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
    Ok(true)
}

/// The rectangle of the curve `pcurve` in the parameter plane of `surface` over [x, y] ([`PCurveEval::bounding_box`])
/// cut to the range `uv`, each periodic coordinate first moved by whole periods so that the rectangle starts at or
/// above the start of the range; empty where it misses the range, so that the curve lies outside it over [x, y]. The
/// rectangle of an undecided part of a closed form ([`emit`]).
///
/// # Cost
/// The box of the curve over [x, y].
fn within_box(pcurve: &PCurve, (x, y): (f64, f64), surface: &Surface, uv: Box2) -> Option<Box2> {
    let b = pcurve.bounding_box(x, y);
    let (pu, pv) = surface.periods();
    let shift = Vec2::new(
        pu.map_or(0.0, |p| representative_from(b.min.x, uv.min.x, p) - b.min.x),
        pv.map_or(0.0, |p| representative_from(b.min.y, uv.min.y, p) - b.min.y),
    );
    let within = Box2::new(b.min + shift, b.max + shift).intersection(&uv);
    (!within.is_empty()).then_some(within)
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
/// `axis` clamped to [lo, hi] (modulo the period, where the coordinate is periodic; an infinite bound clamps nothing).
///
/// # Preconditions
/// lo ≤ hi; with a period both are finite.
pub(crate) fn shallow(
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
/// lo + k · p and hi + k · p that the box of the coordinate over a span reaches (lo and hi without a period); the zeros
/// are isolated span by span ([`PCurveEval::spans`]) with the bound of |c′| over the span as the Lipschitz constant and
/// that of |c″| where the curve has one, and refined by Newton ([`Lipschitz::isolate_curved`]). Between two crossings
/// the coordinate stays on one side, the bounds included, read off the middle of the longest run of the stretch that
/// the isolation cleared of every level ([`clear_middle`]); a stretch without such a run lies on a level within its
/// resolution: inside (the bounds included) where a neighbouring stretch is or where none has a side, outside between
/// two outside. A touch of a level without a crossing changes no side (a coordinate within the resolution of a level is
/// on it to the isolation, so the noise about a touch is no crossing), but the stretches on both sides of it are read
/// apart: where a steep crossing showed as a touch, because its run of leaves ended within the resolution on one side,
/// the side changes at the touch. The parts keep t0 and t1 exactly where the curve is inside there, their other ends
/// are the crossings, and a stretch not longer than the parameter resolution is a sliver and none. A range that is a
/// sliver itself has no crossing to find: it is in or out by its start.
///
/// Decision: the isolation of numerics with the derivative bound of the curve, as every search for the zeros of a
/// function of a curve parameter in this crate, and the side of a stretch from a place the isolation cleared, far from
/// the levels. Span by span, with the bounds of each: a fitted curve in the parameter plane of a sphere for a circle
/// that passes its pole at 4.4 · 10⁻³ mm turns in u at 246 per unit of its parameter there and below 1 elsewhere, and
/// one isolation over the whole circle with that bound gave up, and the whole intersection with it. Rejected: toggling
/// the side from the start of the range at every crossing, because a crossing within a rounding of an end of the range
/// escapes the isolation where the curve meets the Lipschitz bound there (the rule of exclusion is strict in exact
/// arithmetic only; a sinusoid touching a bound at the end of a piece did), and the side of the start then stood for
/// the whole stretch. Rejected: the middle of the stretch, which is the touch itself where a stretch lies symmetrically
/// about it: a circle of radius 25.4 in the plane of a rectangle 50.8 wide touches the far side at the middle of the
/// arc between the other two sides, the rounding of the width of the rectangle (its side lay at 50.79999999999999) put
/// that one point beyond the bound, and the whole arc fell out of the intersection of the plane and a tube. The leaves
/// of the isolation are as wide as the parameter width over which c moves by at most the resolution of the level (that
/// resolution over the bound of |c′|, plus the resolution of t so that a leaf is wider than it): a dip across a level
/// narrower than that moves the coordinate by less than its resolution and is no crossing. The resolution of a level is
/// its parameter resolution, or what the coordinate moves by over `min_width` of t where that is larger: a caller whose
/// t measures the length of the curve in space and that decides in space with a tolerance passes the tolerance, so that
/// a curve that runs along a level within it (a side of an intersection along the rim of a face) takes leaves of that
/// length, not leaves down to the rounding, millions over a stretch of a tenth of a millimetre, at which the isolation
/// gives up. Its crossings are then refined to the parameter resolution of their level in the bracket the isolation
/// found, so that where they are does not depend on it. Rejected: halving the range with the conservative boxes of the
/// curve down to the parameter resolution, where the middle of the last piece decided (a second isolation beside that
/// of numerics, about forty boxes per crossing instead of a few Newton steps, without a floor for the width of a piece,
/// so that a curve running along a bound within the rounding was halved along its whole length, and with a decision at
/// the bound by the middle of a piece); and a closed form per kind of curve.
///
/// # Preconditions
/// t0 ≤ t1, both finite; lo ≤ hi, an infinite one no bound (a range bounded on one side: no level there); a period,
/// if given, is positive, both bounds are finite and [lo, hi] does not cover it; the curve bounds its derivative over
/// the range (the curves of closed forms in the parameter plane do: lines, conics, sinusoids and fitted splines; so
/// does a side of a traced intersection curve, by its pieces); `min_width` ≥ 0.
///
/// # Errors
/// [`SolveError::NotConverged`] where the isolation of a span gives up (the coordinate stays near a level over more
/// leaves than it visits, [`pm_numerics::ISOLATION_MAX_PARTS`]) or the refinement of a crossing does not converge
/// ([`Roots::find_in`], which needs the coordinate to be NaN).
///
/// # Cost
/// Per span its bounds, and per level that its box reaches about log₂((s1 − s0) / width) evaluations of the curve and
/// the refinement per crossing (twice with a coarser resolution); one allocation each for the spans, the crossings and
/// the parts.
///
/// [`Roots::find_in`]: pm_numerics::Roots::find_in
pub(crate) fn within(
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    axis: usize,
    (lo, hi): (f64, f64),
    period: Option<f64>,
    min_width: f64,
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
    let mut crossings: Vec<f64> = Vec::new();
    let mut touches: Vec<(f64, f64)> = Vec::new();
    // The inner bounds of the spans, where each stretch between crossings is read again.
    let mut joins: Vec<f64> = Vec::new();
    for span in pcurve.spans(t0, t1).windows(2) {
        let (s0, s1) = (span[0], span[1]);
        if is_sliver(s0, s1) {
            continue;
        }
        if compare_exact(
            s0,
            t0,
            "the start of a span and of the range, the same number at the first",
        ) == Ordering::Greater
        {
            joins.push(s0);
        }
        let bound = pcurve
            .derivative_bound(s0, s1)
            .expect("the curves of closed forms in the parameter plane bound their derivative")
            .component(axis);
        assert!(
            bound.is_finite(),
            "the curves of closed forms in the parameter plane have a finite bound of their derivative, got {bound}"
        );
        let curvature = pcurve
            .derivative_bounds_to_fourth(s0, s1)
            .map(|b| b[1])
            .or_else(|| pcurve.second_derivative_bound())
            .map_or(f64::INFINITY, |b| b.component(axis));
        let levels: Vec<f64> = match period {
            None => [lo, hi].into_iter().filter(|level| level.is_finite()).collect(),
            Some(p) => {
                // The copies of lo and hi that the box of the coordinate over the span reaches, from the first at or
                // above its minimum to the last at or below its maximum; a level outside the box has no zero.
                let range = pcurve.bounding_box(s0, s1);
                let reach = Range::new(range.min.component(axis), range.max.component(axis));
                let mut levels = Vec::new();
                for level in [lo, hi] {
                    levels.extend(periods_meeting(Range::point(level), reach, Some(p)).map(|k| level + k as f64 * p));
                }
                levels
            }
        };
        for level in levels {
            let fine = parameter_resolution_at(level);
            // What the coordinate moves by over `min_width` at most; a tie changes nothing.
            let resolution = larger_exact(
                fine,
                min_width * bound,
                "resolutions of a level, the coarser of which holds",
            );
            let width = resolution / bound
                + parameter_resolution_at(larger_exact(
                    s0.abs(),
                    s1.abs(),
                    "magnitudes of the ends of one span, of which the larger gives the resolution; a tie changes \
                     nothing",
                ));
            let f = |t: f64| {
                let d = pcurve.derivatives(t, 1);
                (d.at(0).component(axis) - level, d.at(1).component(axis))
            };
            // The isolation to a coarser resolution than that of the level found its crossings only to that: each is
            // refined in the bracket of its run.
            let coarse =
                compare_exact(resolution, fine, "a resolution and the one it is at least") == Ordering::Greater;
            for place in Lipschitz::isolate_curved(f, s0, s1, (bound, curvature), width, resolution)? {
                match place {
                    Isolated::Root { enclosure, .. } if coarse => {
                        crossings.push(Roots::find_in(f, enclosure.t0, enclosure.t1, fine)?);
                    }
                    Isolated::Root { t, .. } => crossings.push(t),
                    Isolated::Touch(place) => touches.push((place.t0, place.t1)),
                }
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
    // The side of each stretch between crossings is read where the isolation cleared it of every level, off them by
    // more than a rounding; where it cleared nothing the curve runs along a level (inside then, the bounds included,
    // and within the tolerance in space either way). A crossing within a rounding of an end of the range or of a span
    // may escape the isolation (its rule of exclusion is strict in exact arithmetic only); the place cleared still
    // tells the side, and the inner bounds of the spans part the stretches as the crossings do. So does the middle of
    // each touch: a touch changes no side, and the stretches on both sides of it are one part again; but a steep
    // crossing whose run of leaves ends within the resolution of the level on one side shows as a touch (one value
    // beyond the resolution, the other within it), and the side changes there.
    crossings.extend(joins);
    crossings.extend(touches.iter().map(|&(a, b)| (a + b) / 2.0));
    crossings.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "crossings and inner bounds of spans, in the order of the parameter; two at one parameter (two levels met \
             at once, or a crossing at a bound of a span) leave a sliver between them",
        )
    });
    let mut ends = Vec::with_capacity(crossings.len() + 2);
    ends.push(t0);
    ends.extend(crossings);
    ends.push(t1);
    // The side of each stretch that is no sliver where a place cleared of every level tells it; none where the
    // touches cover the stretch.
    let stretches: Vec<(f64, f64, Option<bool>)> = ends
        .windows(2)
        .filter(|w| !is_sliver(w[0], w[1]))
        .map(|w| {
            let side = clear_middle((w[0], w[1]), &touches).map(|t| inside_at(pcurve.eval(t).component(axis)));
            (w[0], w[1], side)
        })
        .collect();
    let mut parts: Vec<(f64, f64)> = Vec::new();
    for (k, &(x, y, side)) in stretches.iter().enumerate() {
        // A stretch that the touches cover lies on a level within its resolution: inside, the bounds included, where a
        // neighbour is or where none has a side (the curve runs along a level over the whole range); outside between
        // two outside, where the curve touches a bound from beyond it.
        let inside = side.unwrap_or_else(|| {
            let before = stretches[..k].iter().rev().find_map(|s| s.2);
            let after = stretches[k + 1..].iter().find_map(|s| s.2);
            match (before, after) {
                (None, None) => true,
                (before, after) => before == Some(true) || after == Some(true),
            }
        });
        if !inside {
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

    use pm_geometry::{Circle2, Frame, Frame2};
    use pm_numerics::{Box3, Vec3};

    #[test]
    fn within_finds_where_a_line_leaves_a_range_also_periodic() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), None, 0.0).unwrap();
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!((parts[0].0 - 2.0).abs() < 1e-10 && (parts[0].1 - 3.0).abs() < 1e-10);
        // Periodic with 2π: [2, 3] again at [2 + 2π, 3 + 2π].
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), Some(TAU), 0.0).unwrap();
        assert_eq!(parts.len(), 2, "{parts:?}");
        assert!((parts[1].0 - 2.0 - TAU).abs() < 1e-10);
        // A visit shorter than any sampling would see.
        let parts = within(&line, -100.0, 100.0, 0, (2.0, 2.0 + 1e-6), None, 0.0).unwrap();
        assert_eq!(parts.len(), 1);
        // Inside from the start.
        let parts = within(&line, 2.5, 10.0, 0, (2.0, 3.0), None, 0.0).unwrap();
        assert_eq!(parts[0].0, 2.5);
    }

    #[test]
    fn a_crossing_at_the_middle_of_a_halving_is_found() {
        // u = t over [0, 2π] against [−π/2, π/2] modulo 2π: the crossings π/2 and 3π/2 are middles of the halving.
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let parts = within(&line, 0.0, TAU, 0, (-FRAC_PI_2, FRAC_PI_2), Some(TAU), 0.0).unwrap();
        assert_eq!(parts.len(), 2, "{parts:?}");
        assert!(
            (parts[0].1 - FRAC_PI_2).abs() < 1e-12 && (parts[1].0 - 1.5 * PI).abs() < 1e-12,
            "{parts:?}"
        );
    }

    #[test]
    fn a_crossing_at_a_bound_of_a_span_parts_the_stretches_there() {
        // v = sin t against v ≤ 0 over [−1, 1]: the crossing at t = 0 is a bound of the quarter turns, the spans of a
        // circle; the stretches on both sides of it are read apart, inside before it.
        let parts = within(&unit_circle(), -1.0, 1.0, 1, (-2.0, 0.0), None, 0.0).unwrap();
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!(parts[0].0 == -1.0 && parts[0].1.abs() < 1e-12, "{parts:?}");
        // The whole circle, inside over the lower half turn, both of whose ends are bounds of spans: to the parameter
        // resolution of the level 0.
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-2.0, 0.0), None, 0.0).unwrap();
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!(
            (parts[0].0 - PI).abs() < 1e-11 && (parts[0].1 - TAU).abs() < 1e-11,
            "{parts:?}"
        );
    }

    #[test]
    fn a_resolution_of_the_caller_isolates_coarser_and_refines_the_crossings_to_the_level() {
        // u = t against [2, 3] with leaves of 0.1: the crossings still at 2 and 3 to the parameter resolution.
        let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let parts = within(&line, 0.0, 10.0, 0, (2.0, 3.0), None, 0.1).unwrap();
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!(
            (parts[0].0 - 2.0).abs() < 1e-14 && (parts[0].1 - 3.0).abs() < 1e-14,
            "{parts:?}"
        );
        // A bound at infinity is none: u ≤ 3 over the whole line before 3.
        let parts = within(&line, 0.0, 10.0, 0, (f64::NEG_INFINITY, 3.0), None, 0.1).unwrap();
        assert!(
            parts.len() == 1 && parts[0].0 == 0.0 && (parts[0].1 - 3.0).abs() < 1e-14,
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
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-0.5, 0.5), None, 0.0).unwrap();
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
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-2.0, 1.0), None, 0.0).unwrap();
        assert_eq!(parts, vec![(0.0, TAU)], "from inside: the whole range");
        // It touches −1 at 3π/2 from outside: no crossing either, and the side of the stretch is that beside the touch.
        let parts = within(&unit_circle(), 0.0, TAU, 1, (-2.0, -1.0), None, 0.0).unwrap();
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
        let parts = within(&circle_in_a_rectangle(), t0, t1, 1, (0.0, hi), None, 0.0).unwrap();
        assert_eq!(parts, vec![(t0, t1)], "from inside: the whole arc");
        // The same touch from outside: the middle lies on the bound, which is included, the arc does not.
        let parts = within(&circle_in_a_rectangle(), t0, t1, 1, (50.8, 60.0), None, 0.0).unwrap();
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
        let parts = within(&line, -1.0, 1.0, 1, (2.0, 3.0), None, 0.0).unwrap();
        assert_eq!(parts, vec![(-1.0, 1.0)]);
        let parts = within(&line, -1.0, 1.0, 1, (3.5, 4.0), None, 0.0).unwrap();
        assert!(parts.is_empty(), "{parts:?}");
    }

    #[test]
    fn a_range_that_is_a_sliver_is_in_or_out_by_its_start() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::X));
        let t = 2.5;
        let parts = within(&line, t, t + 1e-14, 0, (2.0, 3.0), None, 0.0).unwrap();
        assert_eq!(parts, vec![(t, t + 1e-14)]);
        let parts = within(&line, t, t + 1e-14, 0, (3.0, 4.0), None, 0.0).unwrap();
        assert!(parts.is_empty());
    }

    /// The quintic (t, 10⁶ · t⁵) over [0, 1] in Bézier form: it leaves v = 0 at t = 0 so flatly that it stays within
    /// the parameter resolution of the level over some 2.5 · 10⁻⁴ of t, while the bound of its second derivative,
    /// 2 · 10⁷, keeps the parts the isolation can clear there below 10⁻⁹: more parts than the isolation visits.
    fn flat_crossing() -> PCurve {
        let knots =
            pm_geometry::KnotVector::new(5, [[0.0; 6], [1.0; 6]].concat(), false).expect("a Bézier knot vector");
        let mut points: Vec<Vec2> = (0..5).map(|k| Vec2::new(k as f64 / 5.0, 0.0)).collect();
        points.push(Vec2::new(1.0, 1e6));
        PCurve::Nurbs2(std::sync::Arc::new(
            pm_geometry::Nurbs::new(std::sync::Arc::new(knots), points, Vec::new()).expect("a cubic"),
        ))
    }

    #[test]
    fn a_piece_whose_exit_the_isolation_cannot_find_is_an_undecided_region() {
        let pcurve = flat_crossing();
        assert!(
            within(&pcurve, 0.0, 1.0, 1, (0.0, 1.0), None, 0.0).is_err(),
            "the case needs a failing isolation"
        );
        let a = crate::surface_test_support::plane(Vec3::ZERO, Vec3::Z);
        let b = crate::surface_test_support::plane(Vec3::ZERO, Vec3::Y);
        let curve = Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(2.0, 1.0)),
            uv_b: Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0)),
            space: Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0)),
        };
        let lift_a = Lift::Exact(pcurve);
        let lift_b = Lift::Exact(PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)));
        let lifted = Lifted {
            curve: &curve,
            range: (0.0, 1.0, false),
            lifts: [&lift_a, &lift_b],
            stops: &[],
            contact: Contact::Transversal,
            deviation: 0.0,
        };
        let pair = Pair {
            a: &a,
            b: &b,
            region: &region,
            tol: 1e-5,
        };
        let mut geometry = Geometry::default();
        assert!(
            emit(pair, &lifted, &mut geometry).is_ok(),
            "no failure of the whole call"
        );
        // The whole piece is undecided where it may leave the range of a: no branch, one region over it.
        assert!(geometry.branches.is_empty(), "{:?}", geometry.branches.len());
        assert_eq!(geometry.uncertain.len(), 1);
        let r = geometry.uncertain[0];
        assert_eq!(r.reason, UncertainReason::Tracing);
        assert!(
            r.uv_a.contains(Vec2::new(0.5, 0.0)) && r.uv_b.contains(Vec2::new(0.5, 0.0)),
            "{r:?}"
        );
        assert!(r.space.contains(Vec3::new(0.5, 0.0, 0.0)), "{r:?}");
        // The same part beside the range of a (v in [−6, −5]) is no region: there the isolation decides at once.
        let beside = SearchRegion {
            uv_a: Box2::new(Vec2::new(-1.0, -6.0), Vec2::new(2.0, -5.0)),
            ..region
        };
        let mut geometry = Geometry::default();
        let pair = Pair {
            region: &beside,
            ..pair
        };
        assert!(emit(pair, &lifted, &mut geometry).is_ok());
        assert!(geometry.branches.is_empty() && geometry.uncertain.is_empty());
    }

    /// A circle of radius 5 about the origin in the plane z = 0, over one turn.
    fn circle_of_five() -> Curve {
        Curve::Circle(pm_geometry::Circle::new(
            crate::surface_test_support::frame(Vec3::ZERO, Vec3::Z),
            5.0,
        ))
    }

    #[test]
    fn the_parts_near_a_box_hold_where_the_curve_lies_in_it_and_keep_the_ends_exactly() {
        let circle = circle_of_five();
        let cube = |centre: Vec3, half: f64| {
            Box3::new(
                centre - Vec3::new(half, half, half),
                centre + Vec3::new(half, half, half),
            )
        };
        // About the point at t = 0: the circle lies in the box for |t| below asin(1 / 5), on both sides of the start
        // of its turn, so a part at each end of the range, each with that end exactly.
        let parts = parts_near(&circle, (0.0, TAU), &cube(Vec3::new(5.0, 0.0, 0.0), 1.0));
        let reach = pm_numerics::asin(1.0 / 5.0);
        let [first, last] = parts[..] else {
            panic!("a part at each end of the turn, got {parts:?}");
        };
        assert_eq!((first.0, last.1), (0.0, TAU));
        assert!(first.1 >= reach && last.0 <= TAU - reach, "{parts:?}");
        // No more than the two equal parts beside what the box holds.
        let part = TAU / NEAR_PARTS as f64;
        assert!(
            first.1 <= reach + 2.0 * part && last.0 >= TAU - reach - 2.0 * part,
            "{parts:?}"
        );
        // About the point at t = π: one part inside the range.
        let parts = parts_near(&circle, (0.0, TAU), &cube(Vec3::new(-5.0, 0.0, 0.0), 1.0));
        let [(x, y)] = parts[..] else {
            panic!("one part, got {parts:?}");
        };
        assert!(
            x <= PI - reach && y >= PI + reach && y - x <= 2.0 * reach + 4.0 * part,
            "{parts:?}"
        );
        // A box the curve passes by, and one that holds all of it.
        assert!(parts_near(&circle, (0.0, TAU), &cube(Vec3::new(0.0, 0.0, 3.0), 1.0)).is_empty());
        assert_eq!(
            parts_near(&circle, (0.0, TAU), &cube(Vec3::ZERO, 6.0)),
            vec![(0.0, TAU)]
        );
    }

    /// The special case against the general one: a circle of a plane on a sphere, its curves in both parameter
    /// planes fitted, gives the same pieces whether it is cut to the parts near the region before the fit or fitted
    /// whole; over a face that holds an arc, one that holds the arc through the start of the turn of the circle, the
    /// whole sphere (a closed piece) and a face the circle passes by. The cut fits less, and nothing where the
    /// circle passes by.
    #[test]
    fn a_curve_cut_to_the_region_before_its_fit_gives_the_pieces_of_the_curve_fitted_whole() {
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
        // The sphere of radius 5 about the origin and a plane tilted against its axis at the distance 3: a circle of
        // radius 4 that is no parallel of the sphere.
        let sphere = Surface::Sphere(pm_geometry::Sphere::new(
            crate::surface_test_support::frame(Vec3::ZERO, Vec3::Z),
            5.0,
        ));
        let normal = Vec3::new(0.3, 0.1, 1.0).normalized().expect("a direction");
        let plane = crate::surface_test_support::plane(normal * 3.0, normal);
        let circle = Curve::Circle(pm_geometry::Circle::new(
            crate::surface_test_support::frame(normal * 3.0, normal),
            4.0,
        ));
        let flat = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0));
        let space = Box3::new(Vec3::new(-10.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
        // Where the circle starts its turn, on the sphere.
        let start = sphere.uv_of(circle.eval(0.0), Vec2::ZERO).expect("a sphere inverts");
        let about = |centre: Vec2, half: f64| Box2::new(centre - Vec2::new(half, half), centre + Vec2::new(half, half));
        let cases = [
            ("an arc", about(Vec2::new(1.0, 0.6), 0.5), 1, false),
            ("the arc through the start of the turn", about(start, 0.4), 1, false),
            (
                "the whole sphere",
                Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2)),
                1,
                true,
            ),
            ("beside the circle", about(Vec2::new(1.0, -0.8), 0.3), 0, false),
        ];
        for (name, uv_b, pieces, closed) in cases {
            let region = SearchRegion {
                uv_a: flat,
                uv_b,
                space,
            };
            let pair = Pair {
                a: &plane,
                b: &sphere,
                region: &region,
                tol: 1e-5,
            };
            let lifted = Lifted {
                curve: &circle,
                range: (0.0, TAU, true),
                lifts: [&Lift::Fitted, &Lift::Fitted],
                stops: &[],
                contact: Contact::Transversal,
                deviation: 0.0,
            };
            let emitted = |near: bool| {
                let (geometry, record) = Trace::record(TraceLevel::Spans, name.to_string(), monotonic_clock, || {
                    let mut geometry = Geometry::default();
                    emit_cut(pair, &lifted, near, &mut geometry).unwrap_or_else(|_| panic!("{name}: a fit failed"));
                    geometry
                });
                (geometry, record.expect("recorded").counters)
            };
            let ((cut, cost), (whole, whole_cost)) = (emitted(true), emitted(false));
            assert!(cut.uncertain.is_empty() && whole.uncertain.is_empty(), "{name}");
            assert_eq!((cut.branches.len(), whole.branches.len()), (pieces, pieces), "{name}");
            for (x, y) in cut.branches.iter().zip(&whole.branches) {
                assert_eq!((x.closed, y.closed), (closed, closed), "{name}");
                // The ends are where a fitted curve leaves the range: the same within the accuracy of two fits.
                assert!(
                    (x.t0 - y.t0).abs() < 1e-6 && (x.t1 - y.t1).abs() < 1e-6,
                    "{name}: {} to {} against {} to {}",
                    x.t0,
                    x.t1,
                    y.t0,
                    y.t1
                );
                // The curves in the parameter plane of the sphere give the points of the circle, both of them.
                for k in 0..=8 {
                    let t = x.t0 + (x.t1 - x.t0) * f64::from(k) / 8.0;
                    for raw in [x, y] {
                        let uv = raw.pcurve_b.eval(t);
                        // A fit lies within the accuracy of a fit at its places of measurement, and a little more
                        // between them.
                        assert!(
                            sphere.eval(uv.x, uv.y).dist(circle.eval(t)) < 2.0 * pm_numerics::FIT_ACCURACY,
                            "{name}: the curve on the sphere at {t}"
                        );
                    }
                }
            }
            let (fits, whole_fits) = (cost.get(Counter::Fits), whole_cost.get(Counter::Fits));
            let (evaluations, whole_evaluations) = (
                cost.get(Counter::SurfaceEvaluations),
                whole_cost.get(Counter::SurfaceEvaluations),
            );
            match name {
                // Nothing near the region: nothing is fitted, where the whole circle was, in both planes.
                "beside the circle" => assert_eq!((fits, whole_fits), (0, 2), "{name}"),
                // The same fit of the whole circle.
                "the whole sphere" => assert_eq!(evaluations, whole_evaluations, "{name}"),
                // An arc of a fifth of the circle and less: under half the work.
                _ => assert!(
                    2 * evaluations < whole_evaluations,
                    "{name}: {evaluations} against {whole_evaluations}"
                ),
            }
        }
    }

    #[test]
    fn the_rectangle_of_an_undecided_part_is_cut_to_the_range_moved_by_periods() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.25)));
        let plane = crate::surface_test_support::plane(Vec3::ZERO, Vec3::Z);
        let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(4.0, 1.0));
        // Over [1, 3]: u in [1, 3], v in [0.75, 1.25], cut to v ≤ 1.
        let cut = within_box(&line, (1.0, 3.0), &plane, range).expect("meets the range");
        assert_eq!(cut, Box2::new(Vec2::new(1.0, 0.75), Vec2::new(3.0, 1.0)));
        // Beyond the range: none.
        assert!(within_box(&line, (5.0, 6.0), &plane, range).is_none());
        // On a cylinder, periodic in u, a rectangle one turn on lies in the range again.
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            1.0,
        ));
        let along = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.5), Vec2::X));
        let turned = within_box(&along, (1.0 + TAU, 3.0 + TAU), &cylinder, range).expect("one turn on");
        assert!(
            (turned.min.x - 1.0).abs() < 1e-12 && (turned.max.x - 3.0).abs() < 1e-12,
            "{turned:?}"
        );
    }
}
