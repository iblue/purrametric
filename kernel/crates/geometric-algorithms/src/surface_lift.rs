//! The branches of a curve of a closed form with its curves in the parameter planes of both surfaces: exact where the
//! curve is a parameter line, lies in a plane or is an oblique plane section of a cylinder, fitted otherwise; split at the points it shares with other branches
//! (junctions) and at the poles it runs through; cut to the parameter ranges of the search region.
//!
//! Decision: the closed forms are cut at every bounded parameter range of the region, as tracing cuts its branches
//! (a periodic range at least one period wide bounds nothing). The parameters where a curve leaves a range are found
//! on its curve in the parameter plane, exact or fitted, by halving with its conservative boxes down to the parameter
//! resolution: one way for every curve, instead of a closed form for each kind of exact curve.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{
    Curve, CurveEval, Cylinder, DomainLimit, Line2, PCurve, PCurveEval, Surface, SurfaceEval, representative_from,
    unroll,
};
use pm_numerics::{LINEAR_RESOLUTION, PARAMETER_RESOLUTION, Vec2};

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
                Some(if local < FRAC_PI_2 {
                    PCurve::Line2(Line2::new(pm_numerics::Vec2::new(*phi, -start), Vec2::new(0.0, 1.0)))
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
    /// The largest distance of the curve from the surfaces: the linear resolution where it lies on both exactly, more
    /// where the closed form decided a position within the tolerance.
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
        .filter(|s| s.t() >= t0 && s.t() <= t1)
        .collect();
    inner.sort_by(|x, y| x.t().total_cmp(&y.t()));
    match period {
        Some(p) if !inner.is_empty() => {
            let first = inner[0];
            let mut ends = inner.clone();
            ends.push(match first {
                Stop::Shared(t, i) => Stop::Shared(t + p, i),
                Stop::Pole(t) => Stop::Pole(t + p),
            });
            for w in ends.windows(2) {
                pieces.push((w[0].t(), w[1].t(), Some(w[0]), Some(w[1])));
            }
        }
        _ => {
            let mut from = (t0, None);
            for s in inner {
                if s.t() > from.0 {
                    pieces.push((from.0, s.t(), from.1, Some(s)));
                }
                from = (s.t(), Some(s));
            }
            if t1 > from.0 || pieces.is_empty() {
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
                if !(lo.is_finite() && hi.is_finite()) || period.is_some_and(|p| hi - lo >= p) {
                    continue;
                }
                kept = kept
                    .into_iter()
                    .flat_map(|(x, y)| {
                        let parts = within(c, x, y, axis, (lo, hi), period);
                        bridged(parts, (x, y), |t| shallow(c, s, t, axis, (lo, hi), period, tol))
                    })
                    .collect();
            }
        }
        // On a whole closed curve the part at the end of the period continues into the part at its start: one piece
        // across the seam of the parameter, not two that end where the parameter begins again.
        if let Some(period) = period.filter(|_| whole)
            && kept.len() > 1
            && kept[0].0 == p0
            && kept[kept.len() - 1].1 == p1
        {
            let first = kept.remove(0);
            let last = kept.len() - 1;
            kept[last].1 = first.1 + period;
        }
        // A cut within the linear resolution of a stop is that stop: the range of a surface often ends right there
        // (a pole is the bound of the range of a sphere), and a fitted curve in the parameter plane may cross it a
        // hair early.
        let near = |a: f64, b: f64| !is_longer_than(curve, a.min(b), a.max(b), LINEAR_RESOLUTION);
        if let Some(first) = kept.first_mut()
            && start.is_some()
            && first.0 != p0
            && near(first.0, p0)
        {
            first.0 = p0;
        }
        if let Some(last) = kept.last_mut()
            && end.is_some()
            && last.1 != p1
            && near(last.1, p1)
        {
            last.1 = p1;
        }
        let cut = kept.len() != 1 || kept[0] != (p0, p1);
        for (x, y) in kept {
            let at = |t: f64, stop: Option<Stop>, edge: f64| if t == edge { stop } else { None };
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
    if let Some(first) = out.first_mut()
        && first.0 > x
        && shallow((x + first.0) / 2.0)
    {
        first.0 = x;
    }
    if let Some(last) = out.last_mut()
        && last.1 < y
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
    let clamped = if c > hi && period.is_some_and(|p| c - hi > lo + p - c) {
        lo
    } else {
        c.clamp(lo, hi)
    };
    let inside = uv.with_component(axis, clamped + (uv.component(axis) - c));
    surface.eval(uv.x, uv.y).dist(surface.eval(inside.x, inside.y)) <= tol
}

/// The parts of [t0, t1] in which coordinate `axis` of `pcurve` lies in [lo, hi] (modulo the period, where the
/// coordinate is periodic): the range is halved until the box of the curve over a part lies wholly inside or wholly
/// outside, down to the parameter resolution, where the middle decides. Conservative boxes find even a short visit.
fn within(
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    axis: usize,
    (lo, hi): (f64, f64),
    period: Option<f64>,
) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut add = |x: f64, y: f64| match out.last_mut() {
        Some(last) if last.1 == x => last.1 = y,
        _ => out.push((x, y)),
    };
    let mut stack = vec![(t0, t1)];
    while let Some((x, y)) = stack.pop() {
        let b = pcurve.bounding_box(x, y);
        let (c0, c1) = (b.min.component(axis), b.max.component(axis));
        let verdict = match period {
            None => {
                if c0 >= lo && c1 <= hi {
                    Some(true)
                } else if c1 < lo || c0 > hi {
                    Some(false)
                } else {
                    None
                }
            }
            Some(p) if c1 - c0 < p => {
                let start = representative_from(c0, lo, p);
                let end = start + (c1 - c0);
                if end <= hi {
                    Some(true)
                } else if start > hi && end < lo + p {
                    Some(false)
                } else {
                    None
                }
            }
            Some(_) => None,
        };
        let small = y - x <= PARAMETER_RESOLUTION * (1.0 + x.abs().max(y.abs()));
        match verdict {
            Some(true) => add(x, y),
            Some(false) => {}
            None if small => {
                let m = pcurve.eval((x + y) / 2.0).component(axis);
                let m = period.map_or(m, |p| representative_from(m, lo, p));
                if m >= lo && m <= hi {
                    add(x, y);
                }
            }
            None => {
                let m = (x + y) / 2.0;
                // The later half first onto the stack, so that the parts come out in the order of t.
                stack.push((m, y));
                stack.push((x, m));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn within_finds_where_a_line_leaves_a_range_also_periodic() {
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), None);
        assert_eq!(parts.len(), 1, "{parts:?}");
        assert!((parts[0].0 - 2.0).abs() < 1e-10 && (parts[0].1 - 3.0).abs() < 1e-10);
        // Periodic with 2π: [2, 3] again at [2 + 2π, 3 + 2π].
        let parts = within(&line, -1.0, 10.0, 0, (2.0, 3.0), Some(TAU));
        assert_eq!(parts.len(), 2, "{parts:?}");
        assert!((parts[1].0 - 2.0 - TAU).abs() < 1e-10);
        // A visit shorter than any sampling would see.
        let parts = within(&line, -100.0, 100.0, 0, (2.0, 2.0 + 1e-6), None);
        assert_eq!(parts.len(), 1);
        // Inside from the start.
        let parts = within(&line, 2.5, 10.0, 0, (2.0, 3.0), None);
        assert_eq!(parts[0].0, 2.5);
    }
}
