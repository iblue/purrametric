//! Phase A of the blend, the definition: every edge checked (two lanes in different faces, a radius above the minimum
//! size, an opening of one sign along it), split where the blend runs out inside it, the chains continued along
//! tangential edges with propagation, and united where they continue each other; then the rounds: where chains of
//! different convexity end at a vertex, the chains of one convexity are blended first and those of the other on the
//! result.
//!
//! A blend runs out where the supports of its edge become tangent: there its contact curves meet the edge, and its band
//! closes in a point. Where that happens inside an edge, at a zero of the opening, the edge is split there, and each
//! piece opens to one side and runs out at the place. A run-out is no joint: pieces that meet at it end there each for
//! itself, and a chain does not go on through it.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{BlendSection, Coincidence, CurveEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, MIN_FEATURE_FACTOR, Roots, Vec3, classify, compare_with_tolerance, cos,
    larger_exact, part_bounds,
};
use pm_topology::{BodyId, EdgeId, EdgeRef, FaceId, VertexId, World};

use super::trace::{Continuations, edge_blend};
use super::{BlendChainSpec, BlendError, BlendUnsupported, CONVEXITY_SAMPLES, MixedOrder};
use crate::imprint::{EdgePieces, EdgeSplit, split_edges};

/// A chain of edges the blend treats as one: tangential at every vertex inside, of one convexity and one cross
/// section.
///
/// Invariant: consecutive edges share a vertex at which they continue each other, listed in `joints`; with `closed`
/// the last continues into the first (a ring edge alone has no joint). Established by [`chains`].
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Chain {
    /// The edges in the order of the chain.
    pub edges: Vec<EdgeId>,
    /// The vertices inside the chain with the two ends of edges that meet there.
    pub joints: Vec<Joint>,
    /// The last edge continues into the first.
    pub closed: bool,
    /// The cross section along the chain.
    pub section: Arc<BlendSection>,
    /// The largest radius of the cross section along the chain, its radius where it is constant: the lever of the rule
    /// of tangency and the measure of the strip.
    pub radius: f64,
    /// The faces bend outwards at the edges: the ball lies in the material.
    pub convex: bool,
    /// Per edge of the chain, whether it runs in the direction of the chain ([`chain`]).
    pub runs_along: BTreeMap<EdgeId, bool>,
    /// Per end of an edge of the chain where the chain ends although an edge continues it there, which propagation
    /// admitted but whose own check failed: that failure, the reason why the chain does not go on ([`grow`]).
    pub refused: BTreeMap<End, BlendError>,
    /// Per edge of the chain, whether the supports become tangent at its start and at its end ([`check`]). Ends listed
    /// here are no ends of the chain to continue; they close in a point.
    pub run_outs: BTreeMap<EdgeId, [bool; 2]>,
}

impl Chain {
    /// The cross section of the chain as the blend of `edge` takes it, its offsets in the order of the supports of that
    /// edge. The chain gives `left` for the support on the left of its direction, seen from outside the material: for a
    /// convex edge with the side of the centre inwards, so that for an edge along the chain v grows towards that left;
    /// for a concave edge with the centre in the air, where v grows towards the right. An edge against the chain turns
    /// both around. So the offsets change places where the convexity and the running along the chain agree. This is the
    /// one place of that rule; a circle does not care. The side is that of the chain, not of the edge, whose direction
    /// may change along one chain while the cross section holds over all of it.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// O(log edges) and a clone of the courses of an exchanged chamfer.
    pub fn section_along(&self, edge: EdgeId) -> Arc<BlendSection> {
        if self.convex == self.runs_along[&edge] {
            BlendSection::swapped(&self.section)
        } else {
            self.section.clone()
        }
    }

    /// The vertices where the chain ends, one per end: the ends of its edges that continue into no other edge of the
    /// chain at a joint. None for a closed chain; a chain whose ends meet at one vertex without continuing each other
    /// lists that vertex twice.
    ///
    /// # Cost
    /// O(edges · joints) of the chain.
    pub fn end_vertices(&self, world: &World) -> Vec<VertexId> {
        let mut out = Vec::new();
        for &e in &self.edges {
            let edge = world.edge(e);
            for (at_end, vertex) in [(false, edge.start()), (true, edge.end())] {
                let joined = self.joints.iter().any(|j| j.ends.contains(&(e, at_end)));
                if let Some(v) = vertex
                    && !joined
                {
                    out.push(v.id());
                }
            }
        }
        out
    }

    /// The part of the cross section of the chain over `edge`: every course restricted to the fraction of the arc
    /// length of the chain that the edge covers ([`BlendSection::restricted`]); a constant one stays itself.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// For a course that is not constant the arc length of every edge of the chain.
    pub fn section_of(&self, world: &World, edge: EdgeId) -> Arc<BlendSection> {
        if self.section.constant_offsets().is_some() {
            return self.section.clone();
        }
        let lengths: Vec<f64> = self
            .edges
            .iter()
            .map(|&e| {
                let x = world.edge(e);
                x.curve().length(x.t0(), x.t1()).unwrap_or(x.t1() - x.t0())
            })
            .collect();
        let total: f64 = lengths.iter().sum();
        let at = self
            .edges
            .iter()
            .position(|&e| e == edge)
            .expect("the edge belongs to the chain");
        let before: f64 = lengths[..at].iter().sum();
        self.section.restricted(before / total, (before + lengths[at]) / total)
    }
}

/// A vertex inside a chain, where two of its edges continue each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Joint {
    /// The vertex.
    pub vertex: VertexId,
    /// The ends of the edges that meet there, in the order of the chain: the edge and whether it meets the vertex
    /// with its end (t1) rather than its start (t0).
    pub ends: [End; 2],
}

/// What phase A found out about an edge that opens to one side: that side, and whether the blend runs out at its ends.
#[derive(Clone, Copy, Debug)]
struct Opening {
    /// Whether the supports become tangent at the start and at the end of the edge.
    run_outs: [bool; 2],
    convex: bool,
}

/// The outcome of [`check`] for a range of an edge that passes it.
///
/// Invariant: the places of `RunsOutAt` are not empty and lie inside the range in the order of the curve, the first
/// surely farther than the minimum size from the start of the range, the last from its end, and each from the place
/// before it. Established by [`check`].
#[derive(Clone, Debug)]
enum Checked {
    /// The edge opens to one side over the range.
    Opens(Opening),
    /// The blend runs out at these places inside the range, in the order of the curve; between two of them, and
    /// between an end of the range and the place next to it, the edge opens to one side.
    RunsOutAt(Vec<Place>),
}

/// A place inside an edge where the blend runs out: a zero of the opening of the edge, where its supports are tangent
/// and the contact curves of the blend meet the edge from both sides.
#[derive(Clone, Copy, Debug)]
struct Place {
    /// The parameter of the place on the curve of the edge.
    t: f64,
    /// The point of the curve there.
    point: Vec3,
}

/// An edge to blend with its cross section and whether it was named explicitly.
#[derive(Clone, Debug)]
struct Chosen {
    section: Arc<BlendSection>,
    radius: f64,
    opening: Opening,
    /// The rank among the edges the caller gave, in the order given; empty for an edge that propagation added.
    given: Option<usize>,
}

/// The chains of the blend, from the given ones: every edge checked, split at the places where the blend runs out
/// inside it, continued along the tangential edges that `propagate` admits, and united where chains continue each
/// other.
///
/// A given edge is split at every place where the blend runs out inside it, and each piece is blended as given. An
/// edge that propagation admits is split only at the place nearest to the vertex where it continues the chain: the
/// chain runs along it up to there and runs out; the rest of it continues no chain.
///
/// # Parameters
/// - `world`: the world of the body; the edges of the blend are split in it.
/// - `splits`: receives the splits of edges in the order they happened, also where phase A fails afterwards; the
///   errors and the chains name the pieces.
///
/// # Preconditions
/// Every edge belongs to `body`, and an edge given in two chains has the same cross section in both.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`] and [`BlendError::SmoothEdge`] for an edge of a chain
/// without `skip_unblendable`; [`BlendError::TooSmall`]; [`BlendError::ChainConflict`] where chains of different
/// cross sections continue each other; [`BlendUnsupported::RunOut`] for an edge whose opening becomes smooth inside it
/// without changing its sign, or over more than the sample at an end ([`check`]); [`BlendError::CannotRunOut`] for a
/// cross section without a ball where the blend runs out.
///
/// # Cost
/// Per edge [`CONVEXITY_SAMPLES`] + 1 openings, per place where the blend runs out inside it a root search on the
/// opening, one split and the openings of the pieces; per vertex of a chain the openings and tangents of its edges.
pub(super) fn chains(
    world: &mut World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: impl Fn(EdgeId) -> bool,
    splits: &mut Vec<EdgePieces>,
) -> Result<Vec<Chain>, BlendError> {
    let mut edges: BTreeMap<EdgeId, Chosen> = BTreeMap::new();
    let mut rank = 0;
    for spec in specs {
        let radius = spec.section.max_size();
        let smallest = spec.section.min_size();
        for &edge in &spec.edges {
            assert!(
                world.edge(edge).lanes().all(|l| l.face().body().id() == body),
                "the edges of a blend belong to its body"
            );
            let given = edges.get(&edge).and_then(|known| known.given).unwrap_or(rank);
            rank += 1;
            // The edge, or the pieces it splits into where the blend runs out inside it; a piece is checked again,
            // since its own samples may find a place that those of the edge passed.
            let mut pending = vec![edge];
            while let Some(e) = pending.pop() {
                let x = world.edge(e);
                let opening = match check_for(&spec.section, world, e, (x.t0(), x.t1()), radius, smallest) {
                    Ok(Checked::Opens(opening)) => opening,
                    Ok(Checked::RunsOutAt(places)) => {
                        let pieces = split_at(world, e, &places);
                        pending.extend(pieces.pieces.iter().rev());
                        splits.push(pieces);
                        continue;
                    }
                    Err(BlendError::LaminarEdge(_) | BlendError::SlitEdge(_) | BlendError::SmoothEdge(_))
                        if spec.skip_unblendable =>
                    {
                        continue;
                    }
                    Err(error) => return Err(error),
                };
                if let Some(known) = edges.get(&e) {
                    assert!(
                        known.section == spec.section,
                        "an edge given in two chains has the same cross section in both"
                    );
                }
                edges.insert(
                    e,
                    Chosen {
                        section: spec.section.clone(),
                        radius,
                        opening,
                        given: Some(given),
                    },
                );
            }
        }
    }
    let refused = grow(world, &mut edges, propagate, splits);
    for (&edge, chosen) in &edges {
        for v in world.edge(edge).vertices() {
            if !chosen.section.is_chord() && ends_in_a_crease(world, edge, v.id()) {
                return Err(BlendError::Unsupported(BlendUnsupported::Crease(v.id())));
            }
        }
    }
    let links = links(world, &edges)?;
    let mut chains = order(world, &edges, &links);
    for chain in &mut chains {
        chain.refused = refused
            .iter()
            .filter(|((e, _), _)| chain.edges.contains(e))
            .map(|(&end, error)| (end, error.clone()))
            .collect();
    }
    Ok(chains)
}

/// [`chains`] on a copy of `world`, for tests whose blends run out inside no edge, so that the chains hold for `world`
/// itself.
///
/// # Preconditions
/// Phase A splits no edge.
#[cfg(test)]
pub(super) fn chains_of_whole_edges(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    propagate: impl Fn(EdgeId) -> bool,
) -> Result<Vec<Chain>, BlendError> {
    let mut splits = Vec::new();
    let chains = chains(&mut world.clone(), body, specs, propagate, &mut splits);
    assert!(splits.is_empty(), "the blend runs out inside no edge");
    chains
}

/// [`check`] for the cross section `section`: where the supports become tangent along the edge, a section without a
/// ball fails with [`BlendError::CannotRunOut`], at the end that runs out, at the first place inside the range where
/// the blend would run out, or else at the middle of the range. The straight line keeps the distance of its contact
/// points and would lie on the supports there.
fn check_for(
    section: &BlendSection,
    world: &World,
    edge: EdgeId,
    range: (f64, f64),
    radius: f64,
    smallest: f64,
) -> Result<Checked, BlendError> {
    let result = check(world, edge, range, radius, smallest);
    if section.rolls_a_ball() {
        return result;
    }
    match result {
        Ok(Checked::Opens(Opening {
            run_outs: [true, _], ..
        })) => Err(BlendError::CannotRunOut(edge, range.0)),
        Ok(Checked::Opens(Opening {
            run_outs: [_, true], ..
        })) => Err(BlendError::CannotRunOut(edge, range.1)),
        Ok(Checked::RunsOutAt(places)) => Err(BlendError::CannotRunOut(edge, places[0].t)),
        Err(BlendError::Unsupported(BlendUnsupported::RunOut(_))) => {
            Err(BlendError::CannotRunOut(edge, (range.0 + range.1) / 2.0))
        }
        other => other,
    }
}

/// The checks of one edge over `range` of its parameter (the whole edge, or the part of it up to a place where the
/// blend runs out): two lanes that form no slit (in different faces, or in one face at two places of it, as the side
/// edge of a twisted sweep on both rims of its side face), the radius above its minimum size, and the opening along
/// it.
///
/// The opening counts as zero where its angle times the radius is at most the tolerance of the edge: there the
/// contact points lie closer than the tolerance, and the blend has no width. It is sampled at [`CONVEXITY_SAMPLES`]
/// places over the range. Where two open samples next to each other open to different sides, the faces are tangent
/// between them, and the blend runs out there: a root search on the signed angle of the opening
/// ([`Convexity::signed_angle`]) finds the place, where it changes its sign. Samples without opening are admitted only
/// between two such samples and at an end of the range, where the blend runs out at that end. A ring opens to one side
/// at every sample.
///
/// A place is no object of its own where it does not lie surely farther than the minimum size
/// ([`MIN_FEATURE_FACTOR`] times the largest tolerance of the edge and its vertices) from an end of the range or from
/// the place before it: a place that near an end is that end, where the blend then runs out, and the part of the range
/// beyond it does not count for the side; a place that near the one before is that one.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`]; [`BlendError::SmoothEdge`] for an edge stored as smooth or
/// without opening at every sample; [`BlendError::TooSmall`] for a radius not surely above the minimum size;
/// [`BlendUnsupported::RunOut`] where the opening vanishes inside the range without changing its sign (the faces touch
/// and part again) or over more than the sample at an end, where a ring does not open to one side at every sample, and
/// where no sample opens beyond the places near the ends.
///
/// # Cost
/// [`CONVEXITY_SAMPLES`] openings; per place a root search by bisection on the opening down to the parameter
/// resolution, about 50 openings.
fn check(world: &World, edge: EdgeId, range: (f64, f64), radius: f64, smallest: f64) -> Result<Checked, BlendError> {
    let e = world.edge(edge);
    if e.lanes().count() != 2 {
        return Err(BlendError::LaminarEdge(edge));
    }
    if e.is_slit() {
        return Err(BlendError::SlitEdge(edge));
    }
    if e.is_smooth() {
        return Err(BlendError::SmoothEdge(edge));
    }
    let largest = e.largest_tolerance();
    // A measured length: within the tolerance (of the edge and its vertices) of the minimum size it does not surely
    // reach it, and fails as below it.
    match compare_with_tolerance(smallest, MIN_FEATURE_FACTOR * largest, largest) {
        Comparison::Less | Comparison::Within => return Err(BlendError::TooSmall(edge)),
        Comparison::Greater => {}
    }
    let unsupported = || BlendError::Unsupported(BlendUnsupported::RunOut(edge));
    let samples: Vec<(f64, Option<bool>)> = part_bounds(range.0, range.1, CONVEXITY_SAMPLES - 1)
        .map(|t| (t, opening_at(e, t, radius)))
        .collect();
    if samples.iter().all(|&(_, side)| side.is_none()) {
        return Err(BlendError::SmoothEdge(edge));
    }
    // A ring has no ends: a place on it would open it into an edge that runs out at both ends, which is not built.
    if e.is_ring() {
        let side = samples[0].1;
        return match side {
            Some(convex) if samples.iter().all(|&(_, s)| s == side) => Ok(Checked::Opens(Opening {
                convex,
                run_outs: [false, false],
            })),
            _ => Err(unsupported()),
        };
    }
    let n = samples.len();
    let open: Vec<usize> = (0..n).filter(|&i| samples[i].1.is_some()).collect();
    // Without opening over more than the sample at an end: the band has no width beyond that end.
    if open[0] > 1 || open[open.len() - 1] + 2 < n {
        return Err(unsupported());
    }
    // The pairs of open samples next to each other, with only samples without opening between them.
    let mut crossings = Vec::new();
    for pair in open.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if samples[a].1 != samples[b].1 {
            crossings.push((a, b));
        } else if b > a + 1 {
            // Between two samples opening to one side the opening vanishes: the faces touch and part again.
            return Err(unsupported());
        }
    }
    let signed = |t: f64| (e.convexity(t).signed_angle(), 0.0);
    // Places not surely farther than the minimum size from an end of the range or from the place before them.
    let minimum = MIN_FEATURE_FACTOR * largest;
    let apart = |p: Vec3, q: Vec3| compare_with_tolerance(p.dist(q), minimum, largest) == Comparison::Greater;
    let ends = [e.curve().eval(range.0), e.curve().eval(range.1)];
    // The places in the order of the curve, each with the open samples on both sides of it.
    let mut kept: Vec<(Place, usize, usize)> = Vec::with_capacity(crossings.len());
    // The samples that count for the side where no place stays: those between the places that are the ends.
    let (mut from, mut to) = (0, n - 1);
    let mut runs_out = [samples[0].1.is_none(), samples[n - 1].1.is_none()];
    for (a, b) in crossings {
        // The derivative is not known: the search bisects, and the place is the change of the sign of the opening.
        let t =
            Roots::find_in(signed, samples[a].0, samples[b].0, 0.0).expect("the opening between two faces is finite");
        let place = Place {
            t,
            point: e.curve().eval(t),
        };
        match kept.last() {
            Some(last) if !apart(last.0.point, place.point) => {}
            Some(_) => kept.push((place, a, b)),
            None if !apart(ends[0], place.point) => {
                from = b;
                runs_out[0] = true;
            }
            None => kept.push((place, a, b)),
        }
    }
    while let Some(&(last, a, _)) = kept.last()
        && !apart(last.point, ends[1])
    {
        to = a;
        runs_out[1] = true;
        kept.pop();
    }
    if !kept.is_empty() {
        return Ok(Checked::RunsOutAt(kept.into_iter().map(|(place, ..)| place).collect()));
    }
    let Some(convex) = (from..=to).find_map(|i| samples[i].1) else {
        return Err(unsupported());
    };
    Ok(Checked::Opens(Opening {
        convex,
        run_outs: runs_out,
    }))
}

/// The side the edge opens to at t, convex or not; empty where it does not open: within the tolerance of the edge the
/// angle of the opening times the radius is zero, the contact points lie closer than it.
fn opening_at(e: EdgeRef<'_>, t: f64, radius: f64) -> Option<bool> {
    let opens = |angle: f64| classify(angle * radius, e.tolerance()) == Comparison::Greater;
    match e.convexity(t) {
        Convexity::Convex(angle) if opens(angle) => Some(true),
        Convexity::Concave(angle) if opens(angle) => Some(false),
        _ => None,
    }
}

/// The faces of an edge with two lanes.
fn faces(edge: EdgeRef<'_>) -> Vec<FaceId> {
    edge.faces().map(|f| f.id()).collect()
}

/// Whether `f` continues the blend along `e` at their common vertex `v`: `f` is an edge with two lanes in different
/// faces that is not smooth and opens to the same side at `v`; its tangent continues that of `e` (the angle between
/// them times the lever L = r / cos(φ/2) at most the tolerance of `v`, at least the angular resolution, with φ the
/// opening there: by that lever the cross sections of both blends move apart); each of its faces is a face of `e` or
/// joins one across smooth edges at `v`, and every other edge at `v` is smooth, a change of support and not an end; or
/// both faces of `f` lie on the supports of `e`, whatever else ends at `v`.
/// A stored smooth flag proves the join; without it the geometric opening at `v` decides it. A conservative flag
/// left by an earlier operation must not change which chain is propagated or linked from explicit selections.
fn continues(world: &World, e: EdgeId, f: EdgeId, v: VertexId, radius: f64) -> bool {
    continues_within(world, e, f, v, radius, None)
}

/// [`continues`], and where the tangents of `e` and `f` really kink at `v` by no more than `kink`, that kink taken as
/// tangent, also at every other edge at `v` that would have to be smooth. A tangent join with a side edge that is not
/// smooth stays no join: the kink is what this admits, not a worse smoothness of the supports.
fn continues_within(world: &World, e: EdgeId, f: EdgeId, v: VertexId, radius: f64, kink: Option<f64>) -> bool {
    let (ea, fa) = (world.edge(e), world.edge(f));
    if e == f || fa.lanes().count() != 2 || fa.is_smooth() || fa.is_slit() {
        return false;
    }
    let (te, de) = ea.leaving(v);
    let (tf, df) = fa.leaving(v);
    let (oe, of) = (ea.convexity(te), fa.convexity(tf));
    let phi = match (oe, of) {
        (Convexity::Convex(a), Convexity::Convex(_)) | (Convexity::Concave(a), Convexity::Concave(_)) => a,
        _ => return false,
    };
    let lever = radius / cos(phi / 2.0);
    let allowed = larger_exact(
        world.vertex(v).tolerance() / lever,
        ANGULAR_RESOLUTION,
        "an angle of the tolerance and the angular resolution that bounds it from below; a tie changes nothing",
    );
    let angle = de.angle(-df);
    let within = match classify(angle, allowed) {
        // Within the angle the tolerance allows, the tangents continue each other. An angle is not negative.
        Comparison::Less | Comparison::Within => None,
        // At exactly the angle the kink is admitted.
        Comparison::Greater => match kink {
            Some(k) if compare_with_tolerance(angle, k, ANGULAR_RESOLUTION) != Comparison::Greater => kink,
            _ => return false,
        },
    };
    let (fe, ff) = (faces(ea), faces(fa));
    // Boolean assembly may conservatively leave the smooth flag unset. At a chain joint the geometric opening
    // at this vertex decides whether the supports join tangentially, as it does for the other incident edges.
    let smooth_at_joint = |edge: EdgeRef<'_>| {
        edge.is_smooth() || {
            let (t, _) = edge.leaving(v);
            edge.lanes().count() == 2
                && !edge.is_slit()
                && match edge.convexity(t) {
                    Convexity::Smooth => true,
                    // At exactly the angle the kink is admitted, as it is for the tangents of the chain above.
                    Convexity::Convex(a) | Convexity::Concave(a) => within.is_some_and(|within| {
                        compare_with_tolerance(a, within, ANGULAR_RESOLUTION) != Comparison::Greater
                    }),
                }
        }
    };
    // Across smooth edges at `v` from the faces of `e`: through more than one where an earlier round ends there, whose
    // pieces lie around the vertex between the support they left and the support they run on.
    let smooth_neighbours = |face: FaceId| {
        let mut reached = fe.clone();
        let mut next = 0;
        while let Some(&g) = reached.get(next) {
            next += 1;
            for x in world.vertex(v).edges() {
                if x.id() != e && x.id() != f && x.faces().any(|h| h.id() == g) && smooth_at_joint(x) {
                    for h in x.faces().map(|h| h.id()) {
                        if !reached.contains(&h) {
                            reached.push(h);
                        }
                    }
                }
            }
        }
        reached.contains(&face)
    };
    // Both faces of `f` on the supports of `e`: the blend goes on along them, and what else ends at `v` parts the
    // supports there at most, as a hole does that crosses a contact curve (the rim of a hole touching the chain, a slot
    // across the rim of a plate, each cutting the edge in two).
    let tol = world.vertex(v).tolerance();
    let on_a_support = |face: FaceId| {
        fe.iter().any(|&g| {
            g == face
                || world
                    .face(g)
                    .surface()
                    .coincidence(world.face(face).surface(), tol, || radius)
                    == Coincidence::Same
        })
    };
    if ff.iter().all(|&g| on_a_support(g)) {
        return true;
    }
    if !ff.iter().all(|&g| fe.contains(&g) || smooth_neighbours(g)) {
        return false;
    }
    world
        .vertex(v)
        .edges()
        .all(|x| x.id() == e || x.id() == f || smooth_at_joint(x))
}

/// True if `e` goes on at `v` almost along itself in an edge with none of its faces, and the only other edges at `v` run
/// across it between their faces in slight creases, at least one of them not smooth ([`BlendUnsupported::Crease`]).
///
/// Only for a section whose contact points are the feet of a ball (a circle, a conic): a chord has no ball that reaches
/// over the crease, and its plane ends on the faces of the crease like on any others (e.g. a corner edge below two
/// chamfers of 10 by 4 mm).
///
/// Decided before the search for the sheet, which would fail at such a crease.
///
/// # Cost
/// The tangents and openings of the edges at the vertex.
fn ends_in_a_crease(world: &World, e: EdgeId, v: VertexId) -> bool {
    let edge = world.edge(e);
    let own = faces(edge);
    let slight = |angle: f64| compare_with_tolerance(angle, CREASE_ANGLE, ANGULAR_RESOLUTION) != Comparison::Greater;
    let vertex = world.vertex(v);
    // Whether a face goes on first, which takes no evaluation: at most vertices of a chain one does.
    let goes_on = |f: EdgeRef<'_>| {
        f.id() != e
            && f.lanes().count() == 2
            && !f.is_smooth()
            && !f.is_slit()
            && !faces(f).iter().any(|x| own.contains(x))
            && {
                let (_, leaving) = edge.leaving(v);
                let (_, tangent) = f.leaving(v);
                slight(leaving.angle(-tangent))
            }
    };
    let Some(next) = vertex.edges().find(|&f| goes_on(f)) else {
        return false;
    };
    let across: Vec<EdgeRef<'_>> = vertex.edges().filter(|x| x.id() != e && x.id() != next.id()).collect();
    let creased = |x: &EdgeRef<'_>| {
        let (t, _) = x.leaving(v);
        match x.convexity(t) {
            Convexity::Convex(a) | Convexity::Concave(a) => slight(a),
            Convexity::Smooth => false,
        }
    };
    !across.is_empty()
        && across
            .iter()
            .all(|x| x.lanes().count() == 2 && (x.is_smooth() || creased(x)))
        && across.iter().any(|x| !x.is_smooth() && creased(x))
}

/// The largest angle at which an edge goes on and a crease lies across a chain for [`ends_in_a_crease`], in radians: 30
/// degrees. A rectangle swept along a line and an arc tangent to it creases by up to 17 degrees at a twist of 90 degrees
/// (measured on a part of 59 by 24 mm with a radius of 62 mm), and the balls of the blends reach over the crease from
/// both sides up to this angle. A round value above it, far from the sharp edges that cap a blend.
const CREASE_ANGLE: f64 = std::f64::consts::PI / 6.0;

/// The largest kink at a vertex over which a blend with propagation goes on along the next edge, in radians: 5 degrees,
/// between the tangents of both edges and across the edge between their side faces. The rounds of edges that meet at
/// such a kink stay two rounds that meet in a mitre ([`links`] and [`continues`] stay exact), but the second edge is
/// rounded although it was not named. The value lies just above the kinks along which CADFS propagates
/// and well below those at which it stops.
const PROPAGATION_ANGLE: f64 = std::f64::consts::PI / 36.0;

/// Adds every edge that `admit` admits and that continues a chain at a vertex where it is the only edge that does,
/// until none is added. An edge whose own check fails ends the chain there; per end of an edge where that happens,
/// the failure of the check is returned (see [`Chain::refused`]). The failure is kept, not raised: the end of the
/// chain there is decided in phase B like every other end, and only where no face caps it and no end face closes it
/// does the blend fail, with this failure.
///
/// A run-out is no joint: from an end of an edge where the blend runs out the chain does not go on. Where the blend
/// runs out inside an edge it admits, the chain goes on along it up to the place nearest to the vertex, and the edge is
/// split there (into `splits`) once that part is admitted; the rest of it continues no chain.
fn grow(
    world: &mut World,
    edges: &mut BTreeMap<EdgeId, Chosen>,
    admit: impl Fn(EdgeId) -> bool,
    splits: &mut Vec<EdgePieces>,
) -> BTreeMap<End, BlendError> {
    let mut refused = BTreeMap::new();
    let mut queue: Vec<EdgeId> = edges.keys().copied().collect();
    while let Some(e) = queue.pop() {
        let blended = edges[&e].clone();
        let edge = world.edge(e);
        let vertices: Vec<(VertexId, bool)> = [(edge.start(), false), (edge.end(), true)]
            .into_iter()
            .filter(|&(_, at_end)| !blended.opening.run_outs[usize::from(at_end)])
            .filter_map(|(v, at_end)| v.map(|v| (v.id(), at_end)))
            .collect();
        for (v, at_end) in vertices {
            let candidates: Vec<EdgeId> = world
                .vertex(v)
                .edges()
                .map(|f| f.id())
                .filter(|&f| {
                    f != e
                        && !edges.contains_key(&f)
                        && continues_within(world, e, f, v, blended.radius, Some(PROPAGATION_ANGLE))
                })
                .collect();
            let [f] = candidates[..] else {
                continue;
            };
            if !admit(f) {
                continue;
            }
            match continuation(world, f, v, &blended) {
                Ok(Some((opening, place))) => {
                    let piece = match place {
                        None => f,
                        Some(place) => {
                            // The first piece keeps the start of the edge, the second its end.
                            let from_start = world.edge(f).start().is_some_and(|x| x.id() == v);
                            let pieces = split_at(world, f, &[place]);
                            let piece = if from_start { pieces.pieces[0] } else { pieces.pieces[1] };
                            splits.push(pieces);
                            piece
                        }
                    };
                    edges.insert(
                        piece,
                        Chosen {
                            opening,
                            given: None,
                            ..blended.clone()
                        },
                    );
                    queue.push(piece);
                }
                Ok(None) => {}
                Err(error) => {
                    refused.insert((e, at_end), error);
                }
            }
        }
        queue.sort_unstable_by(|a, b| b.cmp(a));
        queue.dedup();
    }
    refused
}

/// The part of `f` by which a chain of `blended` goes on from the vertex `v` where `f` continues it: its opening, and
/// the place inside `f` where the part ends and the blend runs out, none where it is all of `f`. Its check
/// ([`check_for`]) runs over the range from `v` up to the place nearest to `v` while it finds places, so that the part
/// opens to one side. None where the part opens to the other side than the chain, which then ends at `v` without a
/// failure.
///
/// # Errors
/// That of the check of the part; [`BlendUnsupported::RunOut`] for a part that runs out where its ball does not fit (a
/// mitre of two rounds of the radius of the blend runs out, but the offsets of its supports are their axes) or its
/// band folds.
///
/// # Cost
/// That of [`check`] per range, and the surface of the blend over the part where it runs out.
fn continuation(
    world: &World,
    f: EdgeId,
    v: VertexId,
    blended: &Chosen,
) -> Result<Option<(Opening, Option<Place>)>, BlendError> {
    let edge = world.edge(f);
    let from_start = edge.start().is_some_and(|x| x.id() == v);
    let mut range = (edge.t0(), edge.t1());
    let mut cut = None;
    let opening = loop {
        match check_for(
            &blended.section,
            world,
            f,
            range,
            blended.radius,
            blended.section.min_size(),
        )? {
            Checked::Opens(opening) => break opening,
            Checked::RunsOutAt(places) => {
                let near = if from_start {
                    places[0]
                } else {
                    places[places.len() - 1]
                };
                range = if from_start {
                    (range.0, near.t)
                } else {
                    (near.t, range.1)
                };
                cut = Some(near);
            }
        }
    };
    if opening.run_outs != [false, false]
        && edge_blend(
            world,
            f,
            range,
            &blended.section,
            blended.opening.convex,
            opening.run_outs,
            &Continuations::new(),
        )
        .map_or(true, |b| b.band_folds(range.0, range.1).is_some())
    {
        return Err(BlendError::Unsupported(BlendUnsupported::RunOut(f)));
    }
    Ok((opening.convex == blended.opening.convex).then_some((opening, cut)))
}

/// Splits `edge` at `places`, each at a new vertex on its curve with the tolerance of the edge: the pieces in the
/// direction of its curve, the first keeping the ID of the edge and every piece its name and tolerance.
///
/// # Preconditions
/// `places` lie inside the edge, apart from its ends and from each other ([`check`]).
///
/// # Cost
/// One vertex and one split per place.
fn split_at(world: &mut World, edge: EdgeId, places: &[Place]) -> EdgePieces {
    let tol = world.edge(edge).tol();
    let splits: Vec<EdgeSplit> = places
        .iter()
        .map(|p| EdgeSplit {
            edge,
            t: p.t,
            vertex: world.add_vertex(p.point, tol, None),
        })
        .collect();
    split_edges(world, &splits)
        .into_iter()
        .next()
        .expect("an edge with places inside it splits")
}

/// An end of an edge: the edge and whether it is its end (t1) rather than its start (t0).
pub(super) type End = (EdgeId, bool);

/// The links between edges to blend that continue each other at a vertex: per end of an edge the end of the other
/// edge it continues into. An end with more than one candidate is an end of a chain, and so is an end where the blend
/// runs out: there the band has no cross section that two edges could share.
///
/// # Errors
/// [`BlendError::ChainConflict`] for linked edges with different cross sections; a chord swapped along an edge that runs
/// against the other is the same cross section.
fn links(world: &World, edges: &BTreeMap<EdgeId, Chosen>) -> Result<BTreeMap<End, End>, BlendError> {
    let mut vertices: BTreeSet<VertexId> = BTreeSet::new();
    for &e in edges.keys() {
        vertices.extend(world.edge(e).vertices().map(|v| v.id()));
    }
    let mut links = BTreeMap::new();
    for v in vertices {
        let ends: Vec<End> = edges
            .iter()
            .flat_map(|(&e, chosen)| {
                let edge = world.edge(e);
                let mut at = Vec::new();
                if edge.start().map(|s| s.id()) == Some(v) {
                    at.push((e, false));
                }
                if edge.end().map(|s| s.id()) == Some(v) {
                    at.push((e, true));
                }
                at.retain(|&(_, at_end)| !chosen.opening.run_outs[usize::from(at_end)]);
                at
            })
            .collect();
        for &a in &ends {
            let partners: Vec<End> = ends
                .iter()
                .copied()
                .filter(|&b| b != a && continues(world, a.0, b.0, v, edges[&a.0].radius))
                .collect();
            if let [b] = partners[..] {
                // Two ends of the same kind: the edges run against each other through the vertex, and the side that is
                // left of one is right of the other. Their sections then describe one chord swapped.
                let (first, second) = (&edges[&a.0].section, &edges[&b.0].section);
                let opposed = a.1 == b.1;
                if first != second && !(opposed && *first == BlendSection::swapped(second)) {
                    return Err(BlendError::ChainConflict(v));
                }
                links.insert(a, b);
            }
        }
    }
    let both: BTreeMap<End, End> = links
        .iter()
        .filter(|&(a, b)| links.get(b) == Some(a))
        .map(|(&a, &b)| (a, b))
        .collect();
    Ok(both)
}

/// The chains as paths through the links: from every end without a link, then the cycles, each from its smallest
/// edge in the direction of that edge.
fn order(world: &World, edges: &BTreeMap<EdgeId, Chosen>, links: &BTreeMap<End, End>) -> Vec<Chain> {
    let mut done: BTreeSet<EdgeId> = BTreeSet::new();
    let mut chains = Vec::new();
    let vertex_of = |(e, at_end): End| {
        let edge = world.edge(e);
        if at_end { edge.end() } else { edge.start() }
            .expect("an edge with a link has vertices")
            .id()
    };
    let walk = |first: EdgeId, forward: bool, done: &mut BTreeSet<EdgeId>| {
        let mut list = vec![first];
        let mut along = BTreeMap::from([(first, forward)]);
        let mut joints = Vec::new();
        done.insert(first);
        let mut at: End = (first, forward);
        let mut closed = false;
        while let Some(&next) = links.get(&at) {
            joints.push(Joint {
                vertex: vertex_of(at),
                ends: [at, next],
            });
            if next.0 == first {
                closed = true;
                break;
            }
            if !done.insert(next.0) {
                break;
            }
            list.push(next.0);
            // Entered at its start, an edge runs along the walk.
            along.insert(next.0, !next.1);
            at = (next.0, !next.1);
        }
        let ring = world.edge(first).is_ring();
        (list, along, joints, closed || ring)
    };
    let starts: Vec<End> = edges
        .keys()
        .flat_map(|&e| [(e, false), (e, true)])
        .filter(|end| !links.contains_key(end))
        .collect();
    for (e, at_end) in starts {
        if done.contains(&e) || world.edge(e).is_ring() {
            continue;
        }
        let (list, along, joints, closed) = walk(e, !at_end, &mut done);
        chains.push(chain(edges, list, along, joints, closed));
    }
    for &e in edges.keys() {
        if !done.contains(&e) {
            let (list, along, joints, closed) = walk(e, true, &mut done);
            chains.push(chain(edges, list, along, joints, closed));
        }
    }
    chains
}

/// The chain of `list` with the cross section and the opening of its first edge, shared by all by the links. Its
/// direction is that of the edge among them the caller gave first, along its own parameter, so that it does not depend
/// on the order in which the walk found its edges (`along`, each edge along the walk); on a closed chain too.
fn chain(
    edges: &BTreeMap<EdgeId, Chosen>,
    list: Vec<EdgeId>,
    along: BTreeMap<EdgeId, bool>,
    joints: Vec<Joint>,
    closed: bool,
) -> Chain {
    let first = &edges[&list[0]];
    let reference = list.iter().filter_map(|e| edges[e].given.map(|rank| (rank, *e))).min();
    let turned = reference.is_some_and(|(_, e)| !along[&e]);
    // The section is read in the direction of the reference, whose own it is; edges against it may name it swapped.
    let section = reference.map_or_else(|| first.section.clone(), |(_, e)| edges[&e].section.clone());
    Chain {
        runs_along: along.into_iter().map(|(e, a)| (e, a != turned)).collect(),
        section,
        radius: first.radius,
        convex: first.opening.convex,
        run_outs: list.iter().map(|e| (*e, edges[e].opening.run_outs)).collect(),
        edges: list,
        joints,
        closed,
        refused: BTreeMap::new(),
    }
}

/// The number of chain ends at a mixed vertex at which `MixedOrder::MinorityFirst` takes the chain of the other
/// convexity first: three, the corner of a box or the foot of a web with one convex and two concave edges, where one
/// convexity stands alone. With more ends a corner has no single deviating chain, and the rule falls back to convex
/// first.
pub const MINORITY_ENDS: usize = 3;

/// The rounds of the blend: one with all chains where no chains of different convexity end at a common vertex;
/// otherwise two, all chains of one convexity in each, the first by `order`. Since every chain of a round has one
/// convexity, a vertex of a round is then an end, a mitre or a corner.
///
/// A vertex is mixed where chains of both convexities end. `MinorityFirst` takes at every mixed vertex with
/// [`MINORITY_ENDS`] chain ends the convexity of the one chain that deviates there first; where the vertices disagree
/// or none has a minority, the convex chains go first, as with `ConvexFirst`.
///
/// Overlapping strips of different convexity, which only phase B finds, split the chains with [`split_rounds`].
///
/// # Cost
/// O(edges · joints) per chain for its ends, O(ends · log ends) to count them.
pub(super) fn rounds(world: &World, chains: Vec<Chain>, order: MixedOrder) -> Vec<Vec<Chain>> {
    // Per vertex the number of chain ends there, concave and convex.
    let mut ends: BTreeMap<VertexId, [usize; 2]> = BTreeMap::new();
    for chain in &chains {
        for v in chain.end_vertices(world) {
            ends.entry(v).or_default()[usize::from(chain.convex)] += 1;
        }
    }
    let mixed: Vec<[usize; 2]> = ends
        .into_values()
        .filter(|&[concave, convex]| concave > 0 && convex > 0)
        .collect();
    if mixed.is_empty() {
        return vec![chains];
    }
    let convex_first = match order {
        MixedOrder::ConvexFirst => true,
        MixedOrder::ConcaveFirst => false,
        MixedOrder::MinorityFirst => {
            let votes: BTreeSet<bool> = mixed
                .iter()
                .filter(|&&[concave, convex]| concave + convex == MINORITY_ENDS)
                .map(|&[concave, convex]| convex < concave)
                .collect();
            match votes.into_iter().collect::<Vec<bool>>()[..] {
                [convex] => convex,
                _ => order.convex_first(),
            }
        }
    };
    split_rounds(chains, convex_first)
}

/// The two rounds of `chains` by their convexity, the convex ones first if `convex_first`, each in the order of
/// `chains`.
///
/// # Preconditions
/// `chains` has chains of both convexities.
pub(super) fn split_rounds(chains: Vec<Chain>, convex_first: bool) -> Vec<Vec<Chain>> {
    let (first, second): (Vec<Chain>, Vec<Chain>) = chains.into_iter().partition(|c| c.convex == convex_first);
    assert!(
        !first.is_empty() && !second.is_empty(),
        "chains split into rounds have both convexities"
    );
    vec![first, second]
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{BlendSection, Law};
    use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3};
    use pm_topology::{BodyId, EdgeId, World};

    use super::*;
    use crate::OperationsWorld;
    use crate::blend_tests::pentagon_loft;

    /// Phase A of the round of radius `r` of `edge` of `body`, and the splits it made.
    fn defined(
        world: &mut World,
        body: BodyId,
        edge: EdgeId,
        r: f64,
    ) -> (Result<Vec<Chain>, BlendError>, Vec<EdgePieces>) {
        let specs = [BlendChainSpec {
            edges: vec![edge],
            section: Arc::new(BlendSection::Circular(Law::Constant(r))),
            skip_unblendable: false,
        }];
        let mut splits = Vec::new();
        let chains = chains(world, body, &specs, |_| false, &mut splits);
        (chains, splits)
    }

    /// Per end of the only edge of `chain` (start, end), whether it lies at `point`.
    fn ends_at(world: &World, chain: &Chain, point: Vec3) -> [bool; 2] {
        assert_eq!(chain.edges.len(), 1, "a chain of one edge");
        let e = world.edge(chain.edges[0]);
        [e.start(), e.end()].map(|v| v.expect("a piece has vertices").point().dist(point) < 1e-6)
    }

    #[test]
    fn an_edge_whose_faces_cross_each_other_splits_where_they_are_tangent_into_pieces_that_run_out_there() {
        // The faces of the side edge are tangent at z = 5, convex below and concave above.
        let mut world = World::new();
        let (body, edge) = pentagon_loft(&mut world, 8.0);
        let (chains, splits) = defined(&mut world, body, edge, 1.0);
        let chains = chains.expect("both pieces open to one side");
        assert_eq!(splits.len(), 1);
        assert_eq!(splits[0].edge, edge);
        assert_eq!(splits[0].pieces.len(), 2);
        let place = Vec3::new(10.0, 5.0, 5.0);
        let between = world.edge(splits[0].pieces[0]).end().expect("a piece has vertices");
        assert!(between.point().dist(place) < 1e-6, "the place at {:?}", between.point());
        // A run-out is no joint: each piece is a chain of its own, of its own convexity, and runs out at the place only.
        assert_eq!(chains.len(), 2);
        for chain in &chains {
            let below = Vec3::new(12.0, 5.0, 0.0);
            let lower = ends_at(&world, chain, below).contains(&true);
            assert_eq!(chain.convex, lower, "convex below the place, concave above");
            assert_eq!(chain.run_outs[&chain.edges[0]], ends_at(&world, chain, place));
        }
    }

    #[test]
    fn a_place_within_the_minimum_size_of_a_vertex_is_that_vertex() {
        // The faces are tangent half the minimum size below the top, and open concave above by more than the
        // tolerance for the radius: the place is the top vertex, where the convex blend runs out.
        let delta = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION / 2.0;
        let mut world = World::new();
        let (body, edge) = pentagon_loft(&mut world, 12.0 - 20.0 / (10.0 - delta));
        let r = 5.0;
        let e = world.edge(edge);
        assert_eq!(e.largest_tolerance(), LINEAR_RESOLUTION, "the minimum size of the test");
        let top = Vec3::new(12.0 - 20.0 / (10.0 - delta), 5.0, 10.0);
        let at_top = if e.end().expect("vertices").point().dist(top) < 1e-6 {
            e.t1()
        } else {
            e.t0()
        };
        assert_eq!(opening_at(e, at_top, r), Some(false), "concave at the top");
        let (chains, splits) = defined(&mut world, body, edge, r);
        let chains = chains.expect("the edge opens convex up to the top");
        assert!(splits.is_empty(), "no piece below the minimum size");
        assert_eq!(chains.len(), 1);
        assert!(chains[0].convex);
        assert_eq!(chains[0].run_outs[&edge], ends_at(&world, &chains[0], top));
    }

    #[test]
    fn a_chain_goes_on_along_an_edge_it_propagates_into_up_to_the_place_nearest_to_its_joint() {
        // Two lofts one on the other, the corner at x = 12, 10.5 and 9 at z = 0, 10 and 20: the side edge is two edges
        // that continue each other at z = 10, and the faces of the upper one are tangent at z = 40/3, convex below and
        // concave above.
        let mut world = World::new();
        let body = crate::blend_tests::pentagons_lofted(&mut world, 12.0, 10.5, 0.0);
        let tool = crate::blend_tests::pentagons_lofted(&mut world, 10.5, 9.0, 10.0);
        world
            .boolean(body, &[tool], crate::BoolOp::Unite)
            .expect("two lofts one on the other");
        crate::boolean_tests::name_all(&mut world);
        let joint = Vec3::new(10.5, 5.0, 10.0);
        let lower = crate::blend_tests::edge_between(&world, body, Vec3::new(12.0, 5.0, 0.0), joint);
        let upper = crate::blend_tests::edge_between(&world, body, joint, Vec3::new(9.0, 5.0, 20.0));
        let specs = [BlendChainSpec {
            edges: vec![lower],
            section: Arc::new(BlendSection::Circular(Law::Constant(1.0))),
            skip_unblendable: false,
        }];
        let mut splits = Vec::new();
        let chains = chains(&mut world, body, &specs, |_| true, &mut splits).expect("the lower edge and a piece");
        assert_eq!(splits.len(), 1, "the upper edge splits once");
        assert_eq!(splits[0].edge, upper);
        let place = Vec3::new(10.0, 5.0, 40.0 / 3.0);
        let at = |e: EdgeId, p: Vec3| world.edge(e).vertices().any(|v| v.point().dist(p) < 1e-6);
        let [piece, rest] = splits[0].pieces[..] else {
            panic!("two pieces, got {:?}", splits[0].pieces);
        };
        let (piece, rest) = if at(piece, joint) { (piece, rest) } else { (rest, piece) };
        assert!(at(piece, place) && at(rest, place), "the pieces meet at the place");
        // The chain runs along the lower edge and the piece up to the place, where it runs out; the rest of the upper
        // edge continues no chain.
        assert_eq!(chains.len(), 1);
        let chain = &chains[0];
        assert!(chain.convex);
        assert_eq!(chain.edges.len(), 2);
        assert!(chain.edges.contains(&lower) && chain.edges.contains(&piece));
        let p = world.edge(piece);
        let ends = [p.start(), p.end()].map(|v| v.expect("a piece has vertices").point().dist(place) < 1e-6);
        assert_eq!(chain.run_outs[&piece], ends);
    }

    #[test]
    fn a_place_beyond_the_minimum_size_of_a_vertex_splits_the_edge() {
        // The faces are tangent 1 below the top.
        let mut world = World::new();
        let top = 12.0 - 20.0 / 9.0;
        let (body, edge) = pentagon_loft(&mut world, top);
        let (chains, splits) = defined(&mut world, body, edge, 1.0);
        assert_eq!(chains.expect("both pieces open to one side").len(), 2);
        assert_eq!(splits.len(), 1);
        let between = world.edge(splits[0].pieces[0]).end().expect("a piece has vertices");
        assert!(
            between.point().dist(Vec3::new(10.0, 5.0, 9.0)) < 1e-6,
            "the place at {:?}",
            between.point()
        );
    }
}
