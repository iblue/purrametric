//! How the boundary of a face cuts a curve lying on its surface: the stretches of the curve on the face with the places
//! they end at, each with the lane and the parameter of its edge, so that an edge along a stretch can be entered into
//! the face and the edges it meets split there.

use std::cmp::Ordering;

use pm_geometric_algorithms::IntersectionError;
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval};
use pm_numerics::{Comparison, classify, compare_exact, compare_parameters};
use pm_topology::FaceRef;

use crate::prelude::*;
use crate::{Containment, CutPlace, FaceCut, LaneSpan, RangeEnds};

/// See [`crate::FaceAlgorithmsFaceRef::cuts`].
pub(crate) fn cuts(
    face: FaceRef<'_>,
    curve: &Curve,
    pcurve: &PCurve,
    (t0, t1): (f64, f64),
    ends: RangeEnds,
    tol: f64,
) -> Result<Vec<FaceCut>, IntersectionError> {
    let crossings = face.crossings(curve, pcurve, t0, t1, tol)?;
    // Whether the curve over [a, b] is longer than the tolerance.
    let longer = |a: f64, b: f64| -> Result<bool, IntersectionError> {
        if compare_parameters(a, b) != Comparison::Less {
            return Ok(false);
        }
        let length = curve
            .length(a, b)
            .map_err(|_| IntersectionError::NotConverged(curve.eval(a)))?;
        Ok(match classify(length, tol) {
            Comparison::Greater => true,
            Comparison::Within | Comparison::Less => false,
        })
    };
    // The place on the lane of `span` at `t` of the place `k` on the boundary: an end of the range where it lies
    // within the tolerance of it on the first or the last place.
    let place = |k: usize, span: &LaneSpan, t: f64, lane_t: f64| -> Result<CutPlace, IntersectionError> {
        let end = if k == 0 && !longer(t0, t)? {
            Some(0)
        } else if k + 1 == crossings.len() && !longer(t, t1)? {
            Some(1)
        } else {
            None
        };
        Ok(CutPlace {
            t,
            end,
            on: Some((span.lane, lane_t)),
        })
    };
    // Per place on the boundary where the curve meets it first, the hit that starts first, and where it leaves it
    // last, the hit that ends last, also where the place reaches on along the boundary; and the stretches along the
    // lanes of its hits.
    let mut stretches = Vec::new();
    let mut places: Vec<(CutPlace, CutPlace)> = Vec::with_capacity(crossings.len());
    for (k, crossing) in crossings.iter().enumerate() {
        let first = crossing
            .lanes
            .first()
            .expect("a place where a Curve meets the boundary meets a lane");
        let last = crossing.lanes.iter().fold(first, |last, span| {
            match compare_exact(
                span.t1,
                last.t1,
                "ends of hits on one curve, the later of which leaves the boundary",
            ) {
                Ordering::Greater => span,
                Ordering::Less | Ordering::Equal => last,
            }
        });
        for span in &crossing.lanes {
            if longer(span.t0, span.t1)? {
                let (a, b) = (
                    place(k, span, span.t0, span.lane_t0)?,
                    place(k, span, span.t1, span.lane_t1)?,
                );
                stretches.push(FaceCut {
                    from: a,
                    to: b,
                    along: Some(span.lane),
                });
            }
        }
        places.push((
            place(k, first, first.t0, first.lane_t0)?,
            place(k, last, last.t1, last.lane_t1)?,
        ));
    }
    // The gaps between the places, each from where the curve leaves the boundary to where it meets it next.
    let start = CutPlace {
        t: t0,
        end: Some(0),
        on: None,
    };
    let end = CutPlace {
        t: t1,
        end: Some(1),
        on: None,
    };
    let mut gaps: Vec<(CutPlace, CutPlace)> = places.windows(2).map(|w| (w[0].1, w[1].0)).collect();
    let period = t1 - t0;
    match (places.first(), places.last()) {
        (Some(&(enter, _)), Some(&(_, leave))) if ends == RangeEnds::NoPlace => {
            // The first place again, a period later: at the end of the range where it lies at its start.
            let again = CutPlace {
                t: enter.t + period,
                end: (enter.end == Some(0)).then_some(1),
                ..enter
            };
            gaps.push((leave, again));
        }
        (Some(&(enter, _)), Some(&(_, leave))) => {
            // With the ends one place, the place at one end is that at the other.
            let one = ends == RangeEnds::OnePlace;
            let first = match leave.end {
                Some(1) if one => CutPlace {
                    t: leave.t - period,
                    end: Some(0),
                    ..leave
                },
                _ => start,
            };
            let last = match enter.end {
                Some(0) if one => CutPlace {
                    t: enter.t + period,
                    end: Some(1),
                    ..enter
                },
                _ => end,
            };
            gaps.insert(0, (first, enter));
            gaps.push((leave, last));
        }
        _ => gaps.push((start, end)),
    }
    for (from, to) in gaps {
        // The whole range, where the curve meets the boundary nowhere, is a stretch of any length.
        let stretch = match (from.on, to.on) {
            (None, None) => compare_parameters(from.t, to.t) == Comparison::Less,
            _ => longer(from.t, to.t)?,
        };
        if stretch && inside(face, pcurve, &from, &to) {
            stretches.push(FaceCut { from, to, along: None });
        }
    }
    stretches.sort_by(|a, b| {
        compare_exact(
            a.from.t,
            b.from.t,
            "starts of stretches of one curve, sorted exactly: a tolerance would not be transitive",
        )
    });
    Ok(stretches)
}

/// Whether the stretch of the curve `pcurve` in the parameter plane of `face` from `from` to `to`, which meets its
/// boundary nowhere between them, lies inside it: decided by its middle ([`FaceAlgorithmsFaceRef::classify`]).
fn inside(face: FaceRef<'_>, pcurve: &PCurve, from: &CutPlace, to: &CutPlace) -> bool {
    matches!(face.classify(pcurve.eval((from.t + to.t) / 2.0)), Containment::Inside)
}
