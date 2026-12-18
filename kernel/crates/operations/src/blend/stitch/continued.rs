//! Split the sections of adjacent growing walls where they limit the same band.
//! A turn replaces part of each cut by a single Edge shared only by the two walls.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, Contact, Hints, SearchRegion, Zone};
use pm_geometry::{CurveEval, PCurveEval};
use pm_numerics::{Box3, BoxTree, Comparison, Vec3, compare_exact, compare_parameters, larger_tolerance};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, FaceId, VertexId, World};

use super::{
    BlendError, CutPlace, Link, PiecePlace, SewCut, SewOther, SewPartner, SewPoint, Traced, failed, settle_uncertain,
    side_of_edge, toward_wedge, verified_tolerance,
};

impl SewCut {
    /// An interval of a continued section has an anchor on the traced sheet or
    /// on the old rim of this wall at each end. A closed section has no free
    /// end. A line running on to the search limit supplies no constraint there.
    fn bounded_on(&self, world: &World, wall: FaceId, points: &[SewPoint]) -> bool {
        self.ends.is_none_or(|ends| {
            ends.into_iter().all(|i| {
                points[i].vertex.is_some()
                    || points[i]
                        .on_edge
                        .is_some_and(|(edge, _)| world.edge(edge).lane_in(wall).is_some())
            })
        })
    }
}

/// At this station on one cut, the limiting wall on the other cut changes side.
/// The forward interval is exposed exactly when `after` is true.
#[derive(Clone, Copy, Debug)]
struct Change {
    cut: usize,
    t: f64,
    other: FaceId,
    after: bool,
}

/// A candidate turn in the common point table. The two sides are in Face order.
struct Meeting {
    point: usize,
    faces: [FaceId; 2],
    sides: [Change; 2],
}

/// Where sections of the growing walls meet, before the point groups are formed.
#[derive(Default)]
pub(super) struct Meetings(Vec<Meeting>);

impl Meetings {
    /// Collect all transverse exchanges of limiting walls beyond their old rims.
    /// Crossings on the old rim already have the station of the incident Edge.
    ///
    /// # Errors
    /// A failed Curve intersection or an unresolved transverse sector.
    ///
    /// # Cost
    /// One spatial index over the candidate cuts and one Curve intersection
    /// per overlapping pair on a common piece. Storage linear in cuts and hits.
    pub(super) fn collect(
        world: &World,
        traced: &Traced,
        growing: &BTreeMap<FaceId, [bool; 2]>,
        cuts: &[SewCut],
        points: &mut Vec<SewPoint>,
    ) -> Result<Self, BlendError> {
        let mut meetings = Self::default();
        let candidates: Vec<_> = cuts
            .iter()
            .enumerate()
            .filter_map(|(k, c)| match c.other {
                SewOther::Face(f)
                    if growing
                        .get(&f)
                        .is_some_and(|s| s[usize::from(traced.pieces[c.piece].convex)])
                        && c.bounded_on(world, f, points) =>
                {
                    Some((k, f))
                }
                _ => None,
            })
            .collect();
        if candidates.len() < 2 {
            return Ok(meetings);
        }
        let boxes = BoxTree::new(
            candidates
                .iter()
                .map(|&(k, _)| {
                    let c = &cuts[k];
                    c.curve.bounding_box(c.t0, c.t1).expanded(c.deviation)
                })
                .collect(),
        );
        for (i, &(ki, a)) in candidates.iter().enumerate() {
            for j in boxes.query(boxes.bounds_of(i)) {
                let (kj, b) = candidates[j];
                if a >= b || cuts[ki].piece != cuts[kj].piece {
                    continue;
                }
                let pair = [&cuts[ki], &cuts[kj]];
                let [ca, cb] = pair;
                // Two occurrences of the very same Curve cannot exchange
                // transversely along their common interval.
                if ca.curve == cb.curve {
                    continue;
                }
                let piece = &traced.pieces[ca.piece];
                let tol = ca.deviation + cb.deviation;
                // A junction already assigned by the trace owns its station.
                // The same pair can meet again elsewhere along the cuts.
                let mut zones = [Zone::new(Vec3::ZERO, 0.0); 2];
                let mut known = 0;
                for i in ca.ends.into_iter().flatten() {
                    if cb.ends.is_some_and(|ends| ends.contains(&i)) {
                        zones[known] = Zone::new(points[i].position, points[i].tol + tol);
                        known += 1;
                    }
                }
                let x = ca
                    .curve
                    .intersect_curve_knowing(
                        &cb.curve,
                        (ca.t0, ca.t1),
                        (cb.t0, cb.t1),
                        tol,
                        [&|| None, &|| None],
                        &zones[..known],
                    )
                    .map_err(|why| failed(piece.edge, SewPartner::Face(b), why))?;
                for p in x.points {
                    if p.contact == Contact::Tangential {
                        continue;
                    }
                    let faces = [a, b];
                    let ts = [p.t, p.s];
                    let uv = [0, 1].map(|s| pair[s].on_other.eval(ts[s]));
                    if ![0, 1]
                        .into_iter()
                        .all(|s| world.face(faces[s]).try_classify(uv[s]) == Some(Containment::Outside))
                    {
                        continue;
                    }
                    if piece.locate(ca.on_piece.eval(p.t), p.position, tol) == PiecePlace::Outside {
                        continue;
                    }
                    let change = |s: usize| {
                        let other = faces[1 - s];
                        let normal = world.face(other).normal(uv[1 - s]);
                        let t = ts[s];
                        let tangent = pair[s].curve.derivative(t).normalized()?;
                        // When the band adds material the two walls bound the
                        // added solid. When it removes material they bound the void.
                        let after = match tangent.side_within(normal, piece.radius, tol) {
                            Comparison::Less => !piece.convex,
                            Comparison::Greater => piece.convex,
                            Comparison::Within => return None,
                        };
                        Some(Change {
                            cut: [ki, kj][s],
                            t,
                            other,
                            after,
                        })
                    };
                    let (Some(left), Some(right)) = (change(0), change(1)) else {
                        return Err(BlendError::Unclosed(a, Some(Box::new([p.position, p.position]))));
                    };
                    meetings.0.push(Meeting {
                        point: points.len(),
                        faces,
                        sides: [left, right],
                    });
                    points.push(SewPoint {
                        position: p.position,
                        tol,
                        vertex: None,
                        on_edge: None,
                        hint: false,
                    });
                }
            }
        }
        Ok(meetings)
    }
}

/// The exposure of one Curve before its first station and on each subsequent interval.
/// A closed Curve ends in its initial state.
struct Intervals {
    first: bool,
    following: Vec<(f64, bool)>,
}

impl Intervals {
    /// Each limit declares its occupied half on crossing. Its first crossing fixes
    /// its initial side, independent of all the other limits. Reject incompatible
    /// observations of the same side or a change after one complete turn.
    fn sweep(events: &mut [(Change, VertexId)], closed: bool) -> Result<Self, Change> {
        events.sort_by(|(p, _), (q, _)| compare_exact(p.t, q.t, "sort parameters on one cut before grouping"));
        let mut states = BTreeMap::new();
        for &(event, _) in events.iter() {
            states.entry(event.other).or_insert(!event.after);
        }
        let mut hidden = states.values().filter(|&&inside| !inside).count();
        let first = hidden == 0;
        let mut following = Vec::with_capacity(events.len());
        let mut seen = BTreeMap::new();
        for &(event, v) in events.iter() {
            if let Some(after) = seen.insert((event.other, v), event.after) {
                if after != event.after {
                    return Err(event);
                }
                continue;
            }
            if states.insert(event.other, event.after) == Some(event.after) {
                return Err(event);
            }
            if event.after {
                hidden -= 1;
            } else {
                hidden += 1;
            }
            following.push((event.t, hidden == 0));
        }
        if closed {
            for &(event, _) in events.iter() {
                if states.remove(&event.other) == Some(event.after) {
                    return Err(event);
                }
            }
        }
        Ok(Self { first, following })
    }

    /// The midpoint lies strictly between stations. After the last crossing this
    /// also covers an interval carried past the parameter seam of a closed cut.
    fn contains(&self, t: f64) -> bool {
        let i = self
            .following
            .partition_point(|&(s, _)| match compare_parameters(s, t) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            });
        if i == 0 { self.first } else { self.following[i - 1].1 }
    }
}

/// A change of limiting wall is a candidate seam end until both wall sections
/// have supplied their retained intervals.
#[derive(Default)]
pub(super) struct Exposure {
    spans: BTreeMap<usize, Intervals>,
    crossings: BTreeMap<[FaceId; 2], BTreeSet<VertexId>>,
}

impl Meetings {
    /// Intersect the limits of all active walls after imprint. A potential limit
    /// needs an actual exposed sector at the removed rim. All cut indices refer
    /// to the same table as at collection and all points have been grouped.
    ///
    /// # Errors
    /// A wall changes side inconsistently along an interval of a cut.
    pub(super) fn exposure(
        self,
        traced: &Traced,
        active: &BTreeMap<FaceId, [bool; 2]>,
        cuts: &[SewCut],
        points: &[SewPoint],
        places: &mut Vec<CutPlace>,
    ) -> Result<Exposure, BlendError> {
        let mut hits: BTreeMap<usize, Vec<(Change, VertexId)>> = BTreeMap::new();
        let mut result = Exposure::default();
        for m in self.0 {
            let piece = &traced.pieces[cuts[m.sides[0].cut].piece];
            if !m
                .faces
                .iter()
                .all(|f| active.get(f).is_some_and(|sectors| sectors[usize::from(piece.convex)]))
            {
                continue;
            }
            let vertex = points[m.point].vertex.expect("the stations have been grouped");
            for change in m.sides {
                hits.entry(change.cut).or_default().push((change, vertex));
                places.push(CutPlace {
                    cut: change.cut,
                    t: change.t,
                    point: m.point,
                });
            }
            result.crossings.entry(m.faces).or_default().insert(vertex);
        }
        for (k, mut events) in hits {
            let cut = &cuts[k];
            let spans = Intervals::sweep(&mut events, cut.ends.is_none()).map_err(|at| {
                let p = cut.curve.eval(at.t);
                BlendError::Unclosed(at.other, Some(Box::new([p, cut.curve.eval(cut.t1)])))
            })?;
            result.spans.insert(k, spans);
        }
        Ok(result)
    }
}

/// Incidence of the seam on the first wall in Face order. It cancels the Lane
/// on the continued wall, opposite to the Lane the original wall would keep.
struct Turn {
    vertex: VertexId,
    piece: usize,
    leaves: bool,
}

impl Exposure {
    /// Whether a complete open interval of cut k is visible past every limit.
    pub(super) fn retains(&self, k: usize, cut: &SewCut) -> bool {
        self.spans
            .get(&k)
            .is_none_or(|spans| spans.contains((cut.t0 + cut.t1) / 2.0))
    }

    /// Count oriented ends after cutting. Across a subdivision the two uses
    /// cancel. A hidden change leaves neither end and needs no wall seam.
    ///
    /// # Errors
    /// Reject unbalanced turns or a wall intersection without one verified
    /// outgoing interval at each retained turn.
    pub(super) fn seams(
        self,
        world: &mut World,
        traced: &Traced,
        cuts: &[SewCut],
        points: &[SewPoint],
        links: &mut Vec<Link>,
    ) -> Result<(), BlendError> {
        if self.crossings.is_empty() {
            return Ok(());
        }
        let mut ends = BTreeMap::new();
        for (&faces, vs) in &self.crossings {
            for &v in vs {
                for f in faces {
                    ends.insert((v, f), (0isize, None));
                }
            }
        }
        for cut in cuts {
            let (SewOther::Face(f), Some(pair)) = (cut.other, cut.ends) else {
                continue;
            };
            for (j, p) in pair.into_iter().enumerate() {
                let v = points[p].vertex.expect("the stations have been grouped");
                if let Some((sum, piece)) = ends.get_mut(&(v, f)) {
                    *sum += cut.incidence(world, traced, f, j).ok_or_else(|| cut.unclosed(f, j))?;
                    *piece = Some(cut.piece);
                }
            }
        }
        for (faces, vs) in self.crossings {
            let mut turns = Vec::new();
            for vertex in vs {
                let [(a, piece), (b, _)] = faces.map(|f| ends[&(vertex, f)]);
                if a == 0 && b == 0 {
                    continue;
                }
                if a.abs() != 1 || b != -a {
                    let p = world.vertex(vertex).point();
                    return Err(BlendError::Unclosed(faces[0], Some(Box::new([p, p]))));
                }
                turns.push(Turn {
                    vertex,
                    piece: piece.expect("a nonzero incidence has an incident piece"),
                    leaves: a > 0,
                });
            }
            if !turns.is_empty() {
                join(world, traced, faces, &turns, links)?;
            }
        }
        Ok(())
    }
}

/// Intersect the two walls through their actual band stations. Each retained
/// branch runs into the wedge at both ends. No interval to a search limit is a seam.
fn join(
    world: &mut World,
    traced: &Traced,
    faces: [FaceId; 2],
    stations: &[Turn],
    links: &mut Vec<Link>,
) -> Result<(), BlendError> {
    let [a, b] = faces;
    let [fa, fb] = faces.map(|f| world.face(f));
    let tol = stations
        .iter()
        .map(|s| world.vertex(s.vertex).tolerance())
        .fold(0., larger_tolerance);
    let hints = Hints {
        through: stations.iter().map(|s| world.vertex(s.vertex).point()).collect(),
        ..Hints::default()
    };
    let reach = pm_numerics::largest_exact(
        stations.iter().map(|s| traced.pieces[s.piece].reach),
        0.0,
        "union of the stored search bounds",
    );
    let search = SearchRegion {
        uv_a: fa.surface().grown_range(fa.uv_box(), reach),
        uv_b: fb.surface().grown_range(fb.uv_box(), reach),
        space: Box3::from_points(hints.through.iter().copied()).expanded(reach),
    };
    let piece = |i: usize| stations[i].piece;
    let x = fa
        .surface()
        .intersect_through(fb.surface(), &search, &hints, tol)
        .map_err(|why| failed(traced.pieces[piece(0)].edge, SewPartner::Face(b), why))?;
    settle_uncertain(&x, [None, None], tol, |_| true)
        .map_err(|why| failed(traced.pieces[piece(0)].edge, SewPartner::Face(b), why))?;
    let mut uses = vec![0usize; stations.len()];
    for c in x.branches {
        let BranchEnds::Open(start, end) = c.ends else { continue };
        let (Some(i), Some(j)) = (x.points[start].hint, x.points[end].hint) else {
            continue;
        };
        let enters = |k: usize, d| {
            toward_wedge(
                &traced.pieces[piece(k)],
                d,
                side_of_edge(traced, piece(k), hints.through[k]),
            )
        };
        if enters(i, c.curve.derivative(c.t0)) != Comparison::Greater
            || enters(j, -c.curve.derivative(c.t1)) != Comparison::Greater
        {
            continue;
        }
        if stations[i].leaves == stations[j].leaves {
            continue;
        }
        let tolerance = verified_tolerance(
            &c.curve,
            (c.t0, c.t1),
            c.tolerance(),
            [
                (SewPartner::Face(a), world.face(a).surface(), &c.pcurve_a),
                (SewPartner::Face(b), world.face(b).surface(), &c.pcurve_b),
            ],
        )?;
        let edge = world.add_edge(
            c.curve,
            c.t0,
            c.t1,
            Some(stations[i].vertex),
            Some(stations[j].vertex),
            Some(tolerance),
            None,
        );
        let direction = if stations[i].leaves {
            Direction::Along
        } else {
            Direction::Against
        };
        links.push(Link::seam(a, edge, c.pcurve_a, Some(direction)));
        links.push(Link::seam(b, edge, c.pcurve_b, Some(direction.reversed())));
        uses[i] += 1;
        uses[j] += 1;
    }
    if let Some(i) = uses.iter().position(|&n| n != 1) {
        let p = hints.through[i];
        return Err(BlendError::Unclosed(a, Some(Box::new([p, p]))));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use pm_numerics::Vec3;

    /// One closed section crosses two walls with overlapping hidden intervals.
    /// Starting in the overlap, neither first crossing by itself exposes the cut.
    #[test]
    fn all_active_limits_apply_across_the_period_and_a_subdivision() {
        let mut world = World::new();
        let body = crate::boolean_tests::cube(&mut world);
        let faces = world.body(body).faces().map(|f| f.id()).collect::<Vec<_>>();
        let mut events = Vec::new();
        for (t, other, after) in [
            (1., faces[0], true),
            (2., faces[1], true),
            (4., faces[1], false),
            (5., faces[0], false),
        ] {
            let v = world.add_vertex(Vec3::X * t, None, None);
            events.push((
                Change {
                    cut: 0,
                    t,
                    other,
                    after,
                },
                v,
            ));
        }
        let visible = |spans: &Intervals| {
            for i in 0..6 {
                assert_eq!(spans.contains(i as f64 + 0.5), (2..4).contains(&i));
            }
            assert!(!spans.contains(6.5));
        };
        visible(&Intervals::sweep(&mut events, true).expect("two closed limits"));
        events.push(events[1]);
        events.reverse();
        visible(&Intervals::sweep(&mut events, true).expect("the same station on both pieces"));
        for (change, _) in &mut events {
            change.t = 6. - change.t;
            change.after = !change.after;
        }
        visible(&Intervals::sweep(&mut events, true).expect("reversed parameter"));
        let mut single = [events[0]];
        assert!(Intervals::sweep(&mut single, false).is_ok());
        assert!(Intervals::sweep(&mut single, true).is_err());
        let mut conflict = [events[0]; 2];
        conflict[0].0.after = !conflict[0].0.after;
        assert!(Intervals::sweep(&mut conflict, false).is_err());
    }
}
