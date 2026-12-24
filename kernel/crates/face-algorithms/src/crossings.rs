//! Where a curve meets the boundary of a face, and in which direction. Computed in space, not in (u, v), because the
//! tolerance of an edge is a length in space: the curve against the curve of every lane whose edge comes near.

use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval};
use std::cmp::Ordering;

use pm_numerics::{Comparison, compare_exact, compare_parameters, larger_exact, larger_tolerance};
use pm_trace::{Module, Span, Trace};

use crate::classify::{attempt_in, classify};
use crate::source::FaceSource;
use crate::{Containment, Crossing, LaneSpan, Stretch, Transition};

/// A hit of the curve over [t0, t1] (a point if they are equal) on one lane.
#[derive(Clone, Copy, Debug)]
struct Hit {
    t0: f64,
    t1: f64,
    span: LaneSpan,
}

/// See [`crate::FaceAlgorithmsFaceRef::crossings`].
pub(crate) fn crossings<'w, S: FaceSource<'w>>(
    source: S,
    curve: &Curve,
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    tol: f64,
) -> Result<Vec<Crossing>, IntersectionError> {
    Trace::span(Span::Crossings, Module::FaceAlgorithms, || {
        assert!(
            compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") != Ordering::Greater,
            "crossings need a range t0 <= t1, got [{t0}, {t1}]"
        );
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        let mut joined: Vec<Crossing> = Vec::new();
        for hit in hits(source, curve, t0, t1, tol)? {
            let joint = tol + source.lane_edge(hit.span.lane).largest_vertex_tolerance();
            // A hit that begins before the last place ends, or at its end within the parameter resolution (the same
            // point of the curve), belongs to it; else it belongs to it if its start lies within the joint tolerance.
            let joins = |last: &Crossing| match compare_parameters(hit.t0, last.t1) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => curve.eval(last.t1).coincides(curve.eval(hit.t0), joint),
            };
            match joined.last_mut() {
                Some(last) if joins(last) => {
                    last.t1 = larger_exact(
                        last.t1,
                        hit.t1,
                        "ends of hits on one curve, the later of which ends the joined place; a tie changes nothing",
                    );
                    last.lanes.push(hit.span);
                }
                _ => joined.push(Crossing {
                    t0: hit.t0,
                    t1: hit.t1,
                    lanes: vec![hit.span],
                    kind: Transition::Touching,
                }),
            }
        }
        let sides = sides_between(source, curve, pcurve, (t0, t1), tol, &mut joined);
        for (i, crossing) in joined.iter_mut().enumerate() {
            crossing.kind = match (sides[i], sides[i + 1]) {
                (Some(b), Some(a)) => transition(b, a),
                (None, Some(a)) => transition(!a, a),
                (Some(b), None) => transition(b, !b),
                (None, None) => Transition::Touching,
            };
            // The hit in the vertex where a run along a lane starts begins with the run and lies before it: the middles
            // order the two where the starts do not.
            crossing.lanes.sort_by(|a, b| {
                compare_exact(
                    a.t0 + a.t1,
                    b.t0 + b.t1,
                    "middles of hits on one curve, sorted exactly: a tolerance would not be transitive",
                )
            });
        }
        Ok(joined)
    })
}

/// See [`crate::FaceAlgorithmsFaceRef::stretches`].
pub(crate) fn stretches<'w, S: FaceSource<'w>>(
    source: S,
    curve: &Curve,
    pcurve: &PCurve,
    t0: f64,
    t1: f64,
    tol: f64,
) -> Result<Vec<Stretch>, IntersectionError> {
    let is_inside = |a: f64, b: f64| {
        compare_parameters(a, b) == Comparison::Less
            && matches!(
                attempt_in(source, pcurve.eval((a + b) / 2.0), None),
                Some(Containment::Inside)
            )
    };
    let mut found = Vec::new();
    let inside = |a: f64, b: f64| {
        is_inside(a, b).then_some(Stretch {
            t0: a,
            t1: b,
            is_along_boundary: false,
        })
    };
    let mut from = t0;
    for crossing in crossings(source, curve, pcurve, t0, t1, tol)? {
        found.extend(inside(from, crossing.t0));
        let joint = crossing.lanes.iter().fold(tol, |joint, span| {
            larger_tolerance(joint, tol + source.lane_edge(span.lane).largest_vertex_tolerance())
        });
        if !curve.eval(crossing.t0).coincides(curve.eval(crossing.t1), joint) {
            found.push(Stretch {
                t0: crossing.t0,
                t1: crossing.t1,
                is_along_boundary: true,
            });
        }
        from = crossing.t1;
    }
    found.extend(inside(from, t1));
    Ok(found)
}

/// The sides of the stretches of the curve before, between and after the places `joined` (one more than places),
/// inside if true, none where a place reaches the end of the range within `tol`: `classify` at the middle of each
/// stretch. A middle on the boundary joins the stretch to the places beside it, which then reach across it (or to
/// the end of the range), and the sides are taken anew.
///
/// A middle on the boundary. `classify` and the intersection with the lanes measure the boundary each with
/// its own tolerance, and a curve that runs along a lane within one of them lies on the boundary there. A piece of a
/// round rolled on from a change of support begins on the smooth edge it crossed, a little off it within the largest
/// local tolerance; its contact curve met the edge again just after its start (r = 95.4 of a round beside the cap of a
/// partly revolved arc on a spindle), and the middle between the start and that hit lay on the boundary. The curve lies
/// on the boundary from the start up to the hit: the place reaches back to the start, with the transition from the
/// side behind it.
///
/// # Cost
/// A classification per stretch; again for the stretches after a join, at most once per place more.
fn sides_between<'w, S: FaceSource<'w>>(
    source: S,
    curve: &Curve,
    pcurve: &PCurve,
    (t0, t1): (f64, f64),
    tol: f64,
    joined: &mut Vec<Crossing>,
) -> Vec<Option<bool>> {
    if joined.is_empty() {
        return vec![None];
    }
    let at = |a: f64, b: f64| curve.eval(a).coincides(curve.eval(b), tol);
    'classify: loop {
        let n = joined.len();
        let mut sides = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let lo = if k == 0 { t0 } else { joined[k - 1].t1 };
            let hi = if k == n { t1 } else { joined[k].t0 };
            if (k == 0 && at(hi, t0)) || (k == n && at(lo, t1)) {
                sides.push(None);
                continue;
            }
            match classify(source, pcurve.eval((lo + hi) / 2.0)) {
                Containment::Inside => sides.push(Some(true)),
                Containment::Outside => sides.push(Some(false)),
                Containment::Boundary(..) => {
                    if k == 0 {
                        joined[0].t0 = t0;
                    } else if k == n {
                        joined[n - 1].t1 = t1;
                    } else {
                        let next = joined.remove(k);
                        joined[k - 1].t1 = next.t1;
                        joined[k - 1].lanes.extend(next.lanes);
                    }
                    continue 'classify;
                }
            }
        }
        return sides;
    }
}

/// The transition from the side before (inside if true) to the side after.
fn transition(before: bool, after: bool) -> Transition {
    match (before, after) {
        (false, true) => Transition::Entering,
        (true, false) => Transition::Leaving,
        _ => Transition::Touching,
    }
}

/// The hits of the curve over [t0, t1] on every lane whose edge, grown by the sum of the tolerances, meets the box of
/// the curve: curve × curve with `tol` plus the tolerance of the edge, points as hits in a point and common sections
/// as hits along the lane. Ascending by t0, on equal t0 in the order of the lanes.
fn hits<'w, S: FaceSource<'w>>(
    source: S,
    curve: &Curve,
    t0: f64,
    t1: f64,
    tol: f64,
) -> Result<Vec<Hit>, IntersectionError> {
    let reach = curve.bounding_box(t0, t1);
    let mut hits = Vec::new();
    for lane in source.lanes() {
        let edge = source.lane_edge(lane);
        let sum = tol + edge.tolerance();
        let (e0, e1) = (edge.t0(), edge.t1());
        if !edge.space_box().expanded(sum).intersects(&reach) {
            continue;
        }
        // The edge is followed beyond the ends of its data along its continuation; of the curve only its data are
        // known here.
        let x = curve.intersect_curve_knowing(
            edge.curve(),
            (t0, t1),
            (e0, e1),
            sum,
            [&|| None, &|| crate::lower::continuation(edge)],
            &[],
        )?;
        for p in &x.points {
            hits.push(Hit {
                t0: p.t,
                t1: p.t,
                span: LaneSpan {
                    lane,
                    t0: p.t,
                    t1: p.t,
                    lane_t0: p.s,
                    lane_t1: p.s,
                },
            });
        }
        for o in &x.overlaps {
            hits.push(Hit {
                t0: o.t0,
                t1: o.t1,
                span: LaneSpan {
                    lane,
                    t0: o.t0,
                    t1: o.t1,
                    lane_t0: o.s0,
                    lane_t1: o.s1,
                },
            });
        }
    }
    hits.sort_by(|a, b| {
        compare_exact(
            a.t0,
            b.t0,
            "parameters of hits on one curve, sorted exactly: a tolerance would not be transitive",
        )
        .then(a.span.lane.cmp(&b.span.lane))
    });
    Ok(hits)
}
