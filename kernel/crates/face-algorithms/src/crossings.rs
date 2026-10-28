//! Where a curve meets the boundary of a face, and in which direction. Computed in space, not in (u, v), because the
//! tolerance of an edge is a length in space: the curve against the curve of every lane whose edge comes near.

use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval};
use pm_numerics::LINEAR_RESOLUTION;
use pm_topology::LanePos;

use crate::classify::classify;
use crate::source::FaceSource;
use crate::{Containment, Crossing, LaneSpan, Transition};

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
    assert!(t0 <= t1, "crossings need a range t0 <= t1, got [{t0}, {t1}]");
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let mut joined: Vec<Crossing> = Vec::new();
    for hit in hits(source, curve, t0, t1, tol)? {
        let joint = tol + joint_tolerance(source, hit.span.lane);
        match joined.last_mut() {
            Some(last) if hit.t0 <= last.t1 || curve.eval(last.t1).dist(curve.eval(hit.t0)) <= joint => {
                last.t1 = last.t1.max(hit.t1);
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
    let side = |t: f64| match classify(source, pcurve.eval(t)) {
        Containment::Inside => Ok(true),
        Containment::Outside => Ok(false),
        Containment::Boundary(..) => Err(IntersectionError::NotConverged(curve.eval(t))),
    };
    let at = |a: f64, b: f64| curve.eval(a).dist(curve.eval(b)) <= tol;
    for i in 0..joined.len() {
        let before_end = if i == 0 { t0 } else { joined[i - 1].t1 };
        let after_start = joined.get(i + 1).map_or(t1, |c| c.t0);
        let (c0, c1) = (joined[i].t0, joined[i].t1);
        let before = (!at(c0, t0)).then(|| side((before_end + c0) / 2.0)).transpose()?;
        let after = (!at(c1, t1)).then(|| side((c1 + after_start) / 2.0)).transpose()?;
        joined[i].kind = match (before, after) {
            (Some(b), Some(a)) => transition(b, a),
            (None, Some(a)) => transition(!a, a),
            (Some(b), None) => transition(b, !b),
            (None, None) => Transition::Touching,
        };
    }
    Ok(joined)
}

/// The transition from the side before (inside if true) to the side after.
fn transition(before: bool, after: bool) -> Transition {
    match (before, after) {
        (false, true) => Transition::Entering,
        (true, false) => Transition::Leaving,
        _ => Transition::Touching,
    }
}

/// The tolerance with which hits on two lanes count as one place at a vertex: the largest tolerance of the vertices of
/// the edge of `lane`, at least the linear resolution.
fn joint_tolerance<'w, S: FaceSource<'w>>(source: S, lane: LanePos) -> f64 {
    source
        .lane_edge(lane)
        .vertices()
        .map(|v| v.tolerance())
        .fold(LINEAR_RESOLUTION, f64::max)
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
        if !edge.curve().bounding_box(e0, e1).expanded(sum).intersects(&reach) {
            continue;
        }
        let x = curve.intersect_curve(edge.curve(), t0, t1, e0, e1, sum)?;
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
    hits.sort_by(|a, b| a.t0.total_cmp(&b.t0).then(a.span.lane.cmp(&b.span.lane)));
    Ok(hits)
}
