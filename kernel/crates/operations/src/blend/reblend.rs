//! The re-blend: a new round whose ball does not fit an older, smaller round in its way rebuilds that round around
//! itself. The older round is taken out of the body, the sharp edges under it come back ([`unblend`]), the new round
//! is built on them, and the older round is built again on the result, where it rolls around the new round as its rim
//! over any smooth edge. The result is the body that the two rounds in the opposite order give.
//!
//! A ball of radius r cannot roll onto a convex round of a smaller radius: its contact curve ends at the smooth edge of
//! that round. So no sheet of the new round closes on the body as it is; yet the shape is well defined. The vertical
//! edge of a plate whose rim is rounded with 6.35 gets a round of 12.7: the new cylinder runs up to the height of the
//! rim round, and the rim round goes on around it as a torus of major radius 12.7 − 6.35 and tube 6.35, in place of the
//! mitre it had at the old corner.
//!
//! The phases of the blend do the work of both rounds; this module only adds the step before them. A blend stays a
//! sheet sewn into the body: the older round is one more round of the same operation, after the new one.
//!
//! The re-blend is asked only after the plain blend failed with an error that may come from an older round
//! (`BlendError::may_reach_an_older_round`) and [`older_rounds`] finds one in the way of a chain, and by the fillet
//! feature only after every overflow failed, so that a body the plain blend closes keeps exactly that result.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::settle_uncertain;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, Hints, SearchRegion};
use pm_geometry::{BlendSection, Carrier, CurveEval, PCurve, PCurveEval, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_with_tolerance, floored_tolerance,
    larger_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BlendKind, BlendSide, Direction, EdgeId, FaceId, Facing, LaneId, VertexId, World};

use super::definition::Chain;
use super::sheet::AcrossTheData;
use super::stitch::{PlannedLane, align, merge_extension};
use super::trace::{Continuations, beyond_vertex};

/// How far the search for a sharp edge goes beyond the blend on top of it, as a multiple of the largest size of its
/// cross section (the radius of a round, the larger offset of a chamfer): the sharp vertex lies r · tan(θ/2) beyond the
/// end of the contact curve, with θ the turning angle of the faces, and 64 covers a turn of 178 degrees, the sharpest
/// spike a round of a model is seen on. A sharper one fails as not found. A ball that stands still on a round lies that
/// far from the vertex of the edge beside it as well.
pub(super) const SHARP_EDGE_REACH: f64 = 64.0;

/// The points at which a cross curve of a round is sampled: an arc is known by three points on one sphere.
const CROSS_SAMPLES: usize = 3;

/// A blend taken out of a body, to be built again: the sharp edges it stands on, its cross section, its supports and its
/// name.
///
/// Invariant: `edges` is not empty; the edges are sharp edges of one body between `supports[0]` and `supports[1]`.
/// Established by [`unblend`], which makes one edge per blend, and by the local operation, which finds the edges
/// between the supports in its result.
#[derive(Clone, Debug)]
pub(crate) struct Spine {
    /// The face of the blend in the body it was taken out of.
    pub round: FaceId,
    /// The sharp edges under the blend.
    pub edges: Vec<EdgeId>,
    /// The cross section of the blend as its face recorded it: read in a direction that has `supports[0]` on its left,
    /// seen from outside the material ([`pm_topology::BlendSide`]).
    pub section: Arc<BlendSection>,
    /// The faces the blend stands on, on its left and on its right.
    pub supports: [FaceId; 2],
    /// The name of the blend, which its new faces keep.
    pub name: Option<Name>,
}

impl Spine {
    /// The cross section as the chain of the blend takes it, whose direction is that of the first of its edges
    /// ([`super::BlendChainSpec::section`]): as recorded where the lane of the left support on that edge runs along
    /// it, which puts that support on the left of the edge, with its sides exchanged otherwise
    /// ([`BlendSection::swapped`]).
    ///
    /// # Cost
    /// O(1); a clone of the courses of an exchanged chamfer.
    pub(crate) fn section_along_edges(&self, world: &World) -> Arc<BlendSection> {
        let lane = world
            .edge(self.edges[0])
            .lane_in(self.supports[0])
            .expect("the edges of a spine lie between its supports");
        match lane.direction() {
            Direction::Along => self.section.clone(),
            Direction::Against => BlendSection::swapped(&self.section),
        }
    }
}

/// What [`unblend`] did to the body.
#[derive(Clone, Debug, Default)]
pub(crate) struct Unblended {
    /// The sharp edges, one per blend, the largest size first. The order of the rounds is not recorded in the body,
    /// and a ball rolls on over a larger round where it cannot over a smaller one: the smaller round goes last.
    pub spines: Vec<Spine>,
    /// Per sharp vertex the vertex at the end of the contact curve that it stands for.
    pub vertices: BTreeMap<VertexId, VertexId>,
}

/// The constant radius of the round `f`, if it is a round of a constant circular section.
fn radius_of(world: &World, f: FaceId) -> Option<f64> {
    match world.face(f).blend()? {
        BlendKind::Section(section) => section.constant_size(),
        BlendKind::Corner | BlendKind::End => None,
    }
}

/// Whether the round `f` is convex: its surface bends away from its outward normal, seen across it from a point of one
/// contact curve to the nearest point of the other, its cross section there. None if it has no two contact curves or
/// is flat within the resolution; none also for a face that is no blend.
///
/// # Cost
/// O(lanes) to find two contact curves, a projection onto a curve and two evaluations.
pub(super) fn round_is_convex(world: &World, f: FaceId) -> Option<bool> {
    let face = world.face(f);
    face.blend()?;
    let surface = face.surface();
    let mut contacts = face.lanes().filter(|l| l.edge().is_smooth());
    let first = contacts.next()?;
    let across = first.partner()?.face().id();
    let second = contacts.find(|l| l.partner().is_some_and(|p| p.face().id() != across))?;
    let (a, b) = (first.edge(), second.edge());
    let uv = first.pcurve().eval((a.t0() + a.t1()) / 2.0);
    let here = surface.eval(uv.x, uv.y);
    let (t, _) = b.curve().project(here, b.t0(), b.t1());
    let outward = match face.facing() {
        Facing::Outward => surface.normal(uv.x, uv.y),
        Facing::Inward => -surface.normal(uv.x, uv.y),
    };
    match classify((b.curve().eval(t) - here).dot(outward), LINEAR_RESOLUTION) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        Comparison::Within => None,
    }
}

/// Whether `edge` of the round `f` is one of its cross curves, where it joins the next round of its chain: the centres
/// of the ball through its points, against the normals of `f`, are one point. Along a contact curve they move with
/// the ball.
///
/// # Cost
/// [`CROSS_SAMPLES`] evaluations of the curve of the lane and the normal of the surface.
fn is_cross_curve(world: &World, f: FaceId, edge: EdgeId, radius: f64) -> bool {
    let e = world.edge(edge);
    let Some(lane) = e.lane_in(f) else { return false };
    let surface = world.face(f).surface();
    let tol = floored_tolerance(e.tolerance());
    let share = |k: usize| (k + 1) as f64 / (CROSS_SAMPLES + 1) as f64;
    let at = |k: usize, side: f64| {
        let t = e.t0() + (e.t1() - e.t0()) * share(k);
        let uv = lane.pcurve().eval(t);
        surface.eval(uv.x, uv.y) + surface.normal(uv.x, uv.y) * (side * radius)
    };
    [1.0, -1.0]
        .iter()
        .any(|&side| (1..CROSS_SAMPLES).all(|k| at(0, side).coincides(at(k, side), 2.0 * tol)))
}

/// The older rounds in the way of a new round of `chains`: at a vertex of a chain the faces of a constant circular
/// section whose radius is at most that of the chain, which its ball cannot roll onto, or, where they meet in a mitre
/// at that vertex, whose convexity is the opposite, as the chain ends on that mitre (a vertical concave edge below the
/// mitre of two rim rounds, where the rim rolls around the new round); and
/// the rounds that end on those at a mitre or continue them at a cross curve, since each stands only with the other.
/// Sorted by ID.
///
/// # Cost
/// O(edges of the chains) to find the seeds; per round of the result its lanes.
pub(super) fn older_rounds(world: &World, chains: &[Chain]) -> Vec<FaceId> {
    let mut rounds: BTreeSet<FaceId> = BTreeSet::new();
    for chain in chains {
        for &e in &chain.edges {
            for v in world.edge(e).vertices() {
                let on_a_mitre = v
                    .edges()
                    .any(|x| !x.is_smooth() && x.lanes().count() == 2 && x.faces().all(|f| f.blend().is_some()));
                for at in v.edges() {
                    for g in at.faces() {
                        let in_the_way = radius_of(world, g.id()).is_some_and(|rho| {
                            compare_with_tolerance(rho, chain.radius, LINEAR_RESOLUTION) != Comparison::Greater
                                || (on_a_mitre && round_is_convex(world, g.id()) == Some(!chain.convex))
                        });
                        if in_the_way {
                            rounds.insert(g.id());
                        }
                    }
                }
            }
        }
    }
    let mut stack: Vec<FaceId> = rounds.iter().copied().collect();
    while let Some(f) = stack.pop() {
        let Some(radius) = radius_of(world, f) else { continue };
        for e in world.face(f).edges() {
            for g in e.faces().map(|g| g.id()).filter(|&g| g != f) {
                if world.face(g).blend().is_none() || rounds.contains(&g) {
                    continue;
                }
                if !e.is_smooth() || is_cross_curve(world, f, e.id(), radius) {
                    rounds.insert(g);
                    stack.push(g);
                }
            }
        }
    }
    rounds.into_iter().collect()
}

/// One blend as read from its face.
///
/// Invariant: `supports` are two different faces outside the blends taken out, on the left and on the right of the
/// blend ([`BlendSide`]). `ends` holds per end of the band its contact curve's vertex on each support, in the order of
/// `supports`; empty for a ring between two closed contact curves. `size` is the largest size of `section`.
#[derive(Clone, Debug)]
struct Round {
    face: FaceId,
    section: Arc<BlendSection>,
    size: f64,
    supports: [FaceId; 2],
    ends: Option<[[VertexId; 2]; 2]>,
}

/// The index of a side in the supports of a [`Round`]: the left one first.
fn slot(side: BlendSide) -> usize {
    match side {
        BlendSide::Left => 0,
        BlendSide::Right => 1,
    }
}

/// The blend `f` of the blends `out`, read from what its face records: its cross section ([`BlendKind::Section`]) and,
/// on every lane along a contact curve, the side of the support across it ([`BlendSide`]); every other lane is an end.
/// None if its face is no band between two supports: it has no cross section; a side has no lane, or lanes across two
/// faces, or across a blend taken out with it; both sides lie on one face; or the lanes of each side are not one run of
/// its one loop (a band that ends at vertices) or one whole loop of its two (a ring).
///
/// # Cost
/// O(lanes of the face).
fn read_round(world: &World, out: &BTreeSet<FaceId>, f: FaceId) -> Option<Round> {
    let face = world.face(f);
    let Some(BlendKind::Section(section)) = face.blend() else {
        return None;
    };
    let mut across: [Option<FaceId>; 2] = [None, None];
    for lane in face.lanes() {
        let Some(side) = lane.blend_side() else { continue };
        let other = lane.partner()?.face().id();
        if out.contains(&other) || other == f {
            return None;
        }
        match across[slot(side)] {
            Some(known) if known != other => return None,
            _ => across[slot(side)] = Some(other),
        }
    }
    let supports = [across[0]?, across[1]?];
    if supports[0] == supports[1] {
        return None;
    }
    let loops: Vec<_> = face.loops().collect();
    let ends = match loops[..] {
        [a, b] => {
            let whole = |l: pm_topology::LoopRef<'_>| -> Option<BlendSide> {
                let mut sides = l.lanes().map(|x| x.blend_side());
                let first = sides.next()??;
                sides.all(|s| s == Some(first)).then_some(first)
            };
            if whole(a)? == whole(b)? {
                return None;
            }
            None
        }
        [l] => {
            let lanes: Vec<_> = l.lanes().collect();
            let sides: Vec<Option<BlendSide>> = lanes.iter().map(|x| x.blend_side()).collect();
            let n = lanes.len();
            let begin = (0..n).find(|&i| sides[i].is_some() && sides[(i + n - 1) % n] != sides[i])?;
            let mut runs: Vec<(BlendSide, VertexId, VertexId)> = Vec::new();
            for k in 0..n {
                let i = (begin + k) % n;
                let Some(side) = sides[i] else { continue };
                let (start, end) = (lanes[i].start_vertex()?.id(), lanes[i].end_vertex()?.id());
                match runs.last_mut() {
                    Some(run) if run.0 == side && run.2 == start => run.2 = end,
                    _ => runs.push((side, start, end)),
                }
            }
            let [a, b] = runs[..] else { return None };
            // Along the loop run a, an end, run b and the other end: per end the vertex of each run there, that of a
            // first, then in the order of the supports.
            let ends = [[a.2, b.1], [a.1, b.2]];
            match (a.0, b.0) {
                (BlendSide::Left, BlendSide::Right) => Some(ends),
                (BlendSide::Right, BlendSide::Left) => Some(ends.map(|[x, y]| [y, x])),
                (BlendSide::Left, BlendSide::Left) | (BlendSide::Right, BlendSide::Right) => return None,
            }
        }
        _ => return None,
    };
    Some(Round {
        face: f,
        section: section.clone(),
        size: section.max_size(),
        supports,
        ends,
    })
}

/// An edge that grows from one of its vertices to a sharp vertex.
#[derive(Clone, Debug)]
struct Growth {
    /// The extension over the curve of the edge.
    edge: EdgeId,
    /// Its range.
    range: (f64, f64),
    /// Its curve on each face of the edge.
    pcurves: BTreeMap<FaceId, PCurve>,
    /// Where it extends the edge across the end of the data of its curve: that extension.
    beyond_data: Option<AcrossTheData>,
}

/// The working state of [`unblend`].
struct Work {
    /// The sharp vertices made so far.
    sharp: Vec<VertexId>,
    /// Per edge and vertex of it its growth; an edge whose vertex is the sharp vertex already has none.
    growths: BTreeMap<(EdgeId, VertexId), Growth>,
    /// Per sharp vertex the vertex it stands for.
    stands_for: BTreeMap<VertexId, VertexId>,
}

/// The sharp vertex at the vertex `p` of a contact curve on support `on` of a blend whose largest size is `size`: the
/// one edge outside the blends that ends at `p` on `on`, continued over `p` up to the surface of the other support,
/// `beyond`; the edge grows there ([`Growth`]). `Some(None)` where no such edge ends at `p`, as the contact curve goes
/// on along the rim of its support. None if the blend has no such vertex: more than one edge ends there, one lies on
/// `beyond` already, the continuation misses the surface, or the curve of the edge on a face does not continue.
///
/// # Cost
/// An intersection of a curve and a surface; where the data of the edge end within the reach, the continuation of the
/// edge up to it and the joins; otherwise per lane the continued curve, a fit where it is not exact.
fn sharp_vertex(
    world: &mut World,
    work: &mut Work,
    out: &BTreeSet<FaceId>,
    p: VertexId,
    (on, beyond): (FaceId, FaceId),
    size: f64,
) -> Option<Option<VertexId>> {
    let arrivals: Vec<EdgeId> = world
        .vertex(p)
        .edges()
        .filter(|e| e.faces().all(|g| !out.contains(&g.id())) && e.faces().any(|g| g.id() == on))
        .map(|e| e.id())
        .collect();
    let edge = match arrivals[..] {
        [] => return Some(None),
        [edge] => edge,
        _ => return None,
    };
    if world.edge(edge).faces().any(|g| g.id() == beyond) {
        return None;
    }
    if let Some(growth) = work.growths.get(&(edge, p)) {
        let e = world.edge(growth.edge);
        return Some(Some(e.vertices().find(|v| v.id() != p)?.id()));
    }
    let e = world.edge(edge);
    let at_start = e.start().map(|v| v.id()) == Some(p);
    let (t_p, _) = e.leaving(p);
    // The edge grows beyond p along its curve, or along its continuation where its data end before the reach, as the
    // sheet of a blend grows along an edge ([`beyond_vertex`]). The world changes between the questions of an unblend,
    // so the continuation is that of this question alone.
    let along = beyond_vertex(e, t_p, SHARP_EDGE_REACH * size, at_start, &Continuations::new())?;
    let range = along.range;
    let other = world.face(beyond);
    let mut tol = floored_tolerance(e.tolerance());
    let region = other.surface().grown_range(other.uv_box(), SHARP_EDGE_REACH * size);
    // The faces of the edge carry an extension across its data with the curves that come with it; a curve of a lane
    // beyond an edge that goes on as it is holds only where it is exact, and is not offered.
    let carriers: Vec<Carrier<'_>> = along.across.as_ref().map_or_else(Vec::new, |across| {
        e.lanes()
            .zip(&across.extended.joined.pcurves)
            .map(|(lane, pcurve)| Carrier {
                surface: lane.face().surface(),
                pcurve: pcurve.clone(),
            })
            .collect()
    });
    let hits = along
        .curve
        .intersect_surface_knowing(other.surface(), range, region, tol, &carriers, &|| None)
        .ok()?;
    let from_p = |t: f64| (t - t_p).abs();
    let hit = hits.points.iter().min_by(|a, b| {
        compare_exact(
            from_p(a.t),
            from_p(b.t),
            "the parameters of the hits of one curve on a surface: the nearest of a list is any exact order",
        )
    })?;
    let (position, t) = (hit.position, hit.t);
    let at_p = world.vertex(p).point().coincides(position, 2.0 * tol);
    if at_p {
        work.stands_for.entry(p).or_insert(p);
        return Some(Some(p));
    }
    let vertex = match work
        .sharp
        .iter()
        .copied()
        .find(|&v| world.vertex(v).point().coincides(position, 2.0 * tol))
    {
        Some(v) => v,
        None => {
            let v = world.add_vertex(position, Some(tol), None);
            work.sharp.push(v);
            v
        }
    };
    work.stands_for.entry(vertex).or_insert(p);
    let e = world.edge(edge);
    // The curves of the lanes over the grown edge: those of the extension across the data where the edge is extended
    // so; otherwise the curves of the lanes continued over the grown range, a fitted one fitted again (it holds only
    // over its edge), with their deviation in the tolerance.
    let pcurves: BTreeMap<FaceId, PCurve> = match &along.across {
        Some(across) => e
            .lanes()
            .zip(&across.extended.joined.pcurves)
            .map(|(lane, pcurve)| (lane.face().id(), pcurve.clone()))
            .collect(),
        None => {
            let grown = if at_start { (t, e.t1()) } else { (e.t0(), t) };
            let held = if at_start { e.t1() } else { e.t0() };
            let mut continued = BTreeMap::new();
            for lane in e.lanes() {
                let face = lane.face();
                let (pcurve, deviation) = e
                    .curve()
                    .continued_pcurve(face.surface(), lane.pcurve(), grown, held, tol)
                    .ok()?;
                tol = larger_tolerance(tol, deviation);
                continued.insert(face.id(), pcurve);
            }
            continued
        }
    };
    let (curve, name, smooth) = (along.curve.clone(), e.name().cloned(), e.is_smooth());
    let range = if at_start { (t, t_p) } else { (t_p, t) };
    let (start, end) = if at_start { (vertex, p) } else { (p, vertex) };
    let grown_edge = world.add_edge(curve, range.0, range.1, Some(start), Some(end), Some(tol), name);
    world.edge_mut(grown_edge).set_smooth(smooth);
    work.growths.insert(
        (edge, p),
        Growth {
            edge: grown_edge,
            range,
            pcurves,
            beyond_data: along.across,
        },
    );
    Some(Some(vertex))
}

/// The sharp vertices at the ends of `rounds`, per round with ends. The ends of rounds that share a vertex of their
/// contact curves stand on one sharp vertex: a mitre of two rounds on one support pinches there, and a round that ends
/// on a neighbour of that kind may have no edge of its own that reaches its end, only the one of the round beside it (a
/// round capped by a face that is the support of the round it mitres with).
///
/// # Errors
/// The round at an end of a group that finds no sharp vertex or two, or whose two ends fall on one.
fn sharp_ends(
    world: &mut World,
    work: &mut Work,
    out: &BTreeSet<FaceId>,
    rounds: &BTreeMap<FaceId, Round>,
) -> Result<BTreeMap<FaceId, [VertexId; 2]>, FaceId> {
    // The ends as a list, grouped by the vertices they share.
    let mut ends: Vec<(FaceId, usize, [VertexId; 2])> = Vec::new();
    for round in rounds.values() {
        if let Some(both) = round.ends {
            ends.extend(both.iter().enumerate().map(|(k, &vertices)| (round.face, k, vertices)));
        }
    }
    let mut group: Vec<usize> = (0..ends.len()).collect();
    for i in 0..ends.len() {
        for j in 0..i {
            if ends[i].2.iter().any(|v| ends[j].2.contains(v)) {
                let (from, to) = (group[i], group[j]);
                for g in &mut group {
                    if *g == from {
                        *g = to;
                    }
                }
            }
        }
    }
    let mut at: BTreeMap<usize, VertexId> = BTreeMap::new();
    for (i, &(face, _, vertices)) in ends.iter().enumerate() {
        let round = &rounds[&face];
        let [s0, s1] = round.supports;
        for (p, sides) in [(vertices[0], (s0, s1)), (vertices[1], (s1, s0))] {
            if let Some(vertex) = sharp_vertex(world, work, out, p, sides, round.size).ok_or(face)? {
                match at.get(&group[i]) {
                    Some(&known) if known != vertex => return Err(face),
                    _ => {
                        at.insert(group[i], vertex);
                    }
                }
            }
        }
    }
    let mut result: BTreeMap<FaceId, [Option<VertexId>; 2]> = BTreeMap::new();
    for (i, &(face, k, _)) in ends.iter().enumerate() {
        result.entry(face).or_default()[k] = Some(*at.get(&group[i]).ok_or(face)?);
    }
    result
        .into_iter()
        .map(|(face, [a, b])| match (a, b) {
            (Some(a), Some(b)) if a != b => Ok((face, [a, b])),
            _ => Err(face),
        })
        .collect()
}

/// A sharp edge with its curves on its two faces.
#[derive(Clone, Debug)]
struct SharpEdge {
    edge: EdgeId,
    on: [PCurve; 2],
}

/// The sharp edge under the blend `round` between its sharp vertices `ends`, none for a ring: the branch of the
/// intersection of the surfaces of its supports between those vertices nearest the blend, closed for a ring.
fn sharp_edge(world: &mut World, round: &Round, ends: Option<[VertexId; 2]>) -> Option<SharpEdge> {
    let [a, b] = round.supports.map(|s| world.face(s));
    let reach = SHARP_EDGE_REACH * round.size;
    let tol = larger_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance());
    let search = SearchRegion {
        uv_a: a.surface().grown_range(a.uv_box(), reach),
        uv_b: b.surface().grown_range(b.uv_box(), reach),
        space: a.space_box().union(&b.space_box()).expanded(reach),
    };
    let through: Vec<Vec3> = ends.iter().flatten().map(|&v| world.vertex(v).point()).collect();
    let hints = Hints {
        through,
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    let x = a.surface().intersect(b.surface(), &search, &hints, tol).ok()?;
    let middle = world.face(round.face).edges().next()?.middle();
    let is_between = |branch: &pm_geometric_algorithms::IntersectionBranch| match (branch.ends, ends) {
        (BranchEnds::Closed, None) => true,
        (BranchEnds::Open(s, e), Some(_)) => {
            let hint = |i: usize| x.points[i].hint;
            matches!((hint(s), hint(e)), (Some(0), Some(1)) | (Some(1), Some(0)))
        }
        _ => false,
    };
    let distance = |branch: &pm_geometric_algorithms::IntersectionBranch| {
        branch.curve.eval((branch.t0 + branch.t1) / 2.0).dist(middle)
    };
    let (k, branch) = x
        .branches
        .iter()
        .enumerate()
        .filter(|(_, b)| is_between(b))
        .min_by(|(_, p), (_, q)| {
            compare_exact(
                distance(p),
                distance(q),
                "the distances of the branches to the round: the nearest of a list is any exact order",
            )
        })?;
    // Both supports are searched beyond their faces: a region left undecided beside one of them, at which the sharp
    // edge does not end, concerns neither.
    settle_uncertain(&x, [Some(a), Some(b)], tol, |i| i == k).ok()?;
    let vertices = match (branch.ends, ends) {
        (BranchEnds::Open(s, _), Some([v0, v1])) => {
            if x.points[s].hint == Some(0) {
                (Some(v0), Some(v1))
            } else {
                (Some(v1), Some(v0))
            }
        }
        _ => (None, None),
    };
    let edge = world.add_edge(
        branch.curve.clone(),
        branch.t0,
        branch.t1,
        vertices.0,
        vertices.1,
        Some(branch.tolerance()),
        None,
    );
    Some(SharpEdge {
        edge,
        on: [branch.pcurve_a.clone(), branch.pcurve_b.clone()],
    })
}

/// A planned rerouting of a run of lanes.
struct Reroute {
    face: FaceId,
    from: LaneId,
    to: LaneId,
    lanes: Vec<PlannedLane>,
}

/// The lane on `edge` in the direction from the vertex `from` with the vertex it ends at; none if it has no end there.
fn lane_from(
    world: &World,
    edge: EdgeId,
    from: Option<VertexId>,
    pcurve: PCurve,
) -> Option<(PlannedLane, Option<VertexId>)> {
    let e = world.edge(edge);
    let (start, end) = (e.start().map(|v| v.id()), e.end().map(|v| v.id()));
    let direction = if start == from {
        Direction::Along
    } else if end == from {
        Direction::Against
    } else {
        return None;
    };
    let next = if direction == Direction::Along { end } else { start };
    Some((
        PlannedLane {
            edge,
            direction,
            pcurve,
        },
        next,
    ))
}

/// The direction in which a loop that ran along `lane`, a lane along a blend taken out, goes along the sharp edge
/// `sharp` under that blend: the one in which the tangent of the sharp edge points the way of the lane, at the place
/// of the sharp edge nearest the middle of the lane. `size`, the largest size of the blend, is the lever of the angle
/// between the tangents. None where they are perpendicular within the tolerances of the two edges.
///
/// # Cost
/// A projection onto the curve of the sharp edge and two derivatives.
fn sense(world: &World, lane: pm_topology::LaneRef<'_>, sharp: EdgeId, size: f64) -> Option<Direction> {
    let (e, s) = (lane.edge(), world.edge(sharp));
    let middle = (e.t0() + e.t1()) / 2.0;
    let (t, _) = s.curve().project(e.curve().eval(middle), s.t0(), s.t1());
    let way = lane.tangent(middle).normalized()?;
    let along = s.tangent(t).normalized()?;
    match way.side_within(along, size, larger_tolerance(e.tolerance(), s.tolerance())) {
        Comparison::Greater => Some(Direction::Along),
        Comparison::Less => Some(Direction::Against),
        Comparison::Within => None,
    }
}

/// The runs of lanes of `face` on the blends `out` as the path that replaces them: the growth of the edge before the
/// run up to its sharp vertex, the sharp edge of each blend the face supports, the growth of the edge after the run.
/// A whole loop on blends goes around their sharp edges in the sense of the old loop ([`sense`] of its first lane),
/// from the end of the first sharp edge it starts at; a ring alone, which has no ends, is the new loop. None where the
/// path does not close.
///
/// # Cost
/// O(lanes of `face`), one alignment per run.
fn plan_reroutes(
    world: &World,
    out: &BTreeSet<FaceId>,
    rounds: &BTreeMap<FaceId, Round>,
    sharp: &BTreeMap<FaceId, SharpEdge>,
    growths: &BTreeMap<(EdgeId, VertexId), Growth>,
    face: FaceId,
) -> Option<Vec<Reroute>> {
    let mut plans = Vec::new();
    for l in world.face(face).loops() {
        let lanes: Vec<_> = l.lanes().collect();
        let n = lanes.len();
        let on_round: Vec<bool> = lanes
            .iter()
            .map(|x| x.partner().is_some_and(|p| out.contains(&p.face().id())))
            .collect();
        if !on_round.iter().any(|&x| x) {
            continue;
        }
        let whole = on_round.iter().all(|&x| x);
        let begins: Vec<usize> = if whole {
            vec![0]
        } else {
            (0..n).filter(|&i| on_round[i] && !on_round[(i + n - 1) % n]).collect()
        };
        for begin in begins {
            let mut last = begin;
            while on_round[(last + 1) % n] && (last + 1) % n != begin {
                last = (last + 1) % n;
            }
            let first = lanes[begin];
            let mut at = first.start_vertex().map(|v| v.id());
            let mut path: Vec<PlannedLane> = Vec::new();
            if whole {
                let round = first.partner()?.face().id();
                let (r, edge) = (rounds.get(&round)?, sharp.get(&round)?);
                let direction = sense(world, first, edge.edge, r.size)?;
                let e = world.edge(edge.edge);
                if e.is_ring() {
                    let side = r.supports.iter().position(|&s| s == face)?;
                    path.push(PlannedLane {
                        edge: edge.edge,
                        direction,
                        pcurve: edge.on[side].clone(),
                    });
                    if n != 1 {
                        return None;
                    }
                    plans.push(rerouted(world, face, (first, first), &path));
                    continue;
                }
                let (from, _) = direction.ordered(e.start()?, e.end()?);
                at = Some(from.id());
            }
            let start = at;
            let mut step = |path: &mut Vec<PlannedLane>, edge: EdgeId, pcurve: PCurve| -> Option<()> {
                let (lane, next) = lane_from(world, edge, at, pcurve)?;
                at = next;
                path.push(lane);
                Some(())
            };
            if !whole {
                let before = lanes[(begin + n - 1) % n].edge().id();
                if let Some(g) = growths.get(&(before, first.start_vertex()?.id())) {
                    step(&mut path, g.edge, g.pcurves.get(&face)?.clone())?;
                }
            }
            let mut seen = BTreeSet::new();
            let mut i = begin;
            loop {
                let round = lanes[i].partner()?.face().id();
                if seen.insert(round) {
                    let r = rounds.get(&round)?;
                    if let Some(side) = r.supports.iter().position(|&s| s == face) {
                        let edge = sharp.get(&round)?;
                        step(&mut path, edge.edge, edge.on[side].clone())?;
                    }
                }
                if i == last {
                    break;
                }
                i = (i + 1) % n;
            }
            if !whole {
                let after = lanes[(last + 1) % n].edge().id();
                let p = lanes[last].end_vertex()?.id();
                if let Some(g) = growths.get(&(after, p)) {
                    step(&mut path, g.edge, g.pcurves.get(&face)?.clone())?;
                }
            }
            let end = lanes[last].end_vertex().map(|v| v.id());
            if path.is_empty() || (at != end && !whole) || (whole && at != start) {
                return None;
            }
            plans.push(rerouted(world, face, (first, lanes[last]), &path));
        }
    }
    Some(plans)
}

/// The rerouting of the lanes of `face` from `run.0` to `run.1` along `path`, its curves aligned on the surface of the
/// face with the start of the first lane of the run.
///
/// # Cost
/// One alignment of the path.
fn rerouted(
    world: &World,
    face: FaceId,
    (first, last): (pm_topology::LaneRef<'_>, pm_topology::LaneRef<'_>),
    path: &[PlannedLane],
) -> Reroute {
    let surface = world.face(face).surface().clone();
    let anchor = first.pcurve().eval(match first.direction() {
        Direction::Along => first.edge().t0(),
        Direction::Against => first.edge().t1(),
    });
    Reroute {
        face,
        from: first.id(),
        to: last.id(),
        lanes: align(&surface, path, world, Some(anchor), world.face(face).facing()),
    }
}

/// Takes the blends `faces` out of the body and brings back the sharp edges under them: each support grows to its
/// sharp edge with the other support, and each edge that ended on a contact curve or at an end of a blend grows to the
/// sharp vertex at the end of that sharp edge. The edge keeps its ID, name and flags; the rest of the body is not
/// touched. A blend is read from what its face records ([`BlendKind::Section`] and the sides of its contact curves,
/// [`pm_topology::BlendSide`]): its supports, its contact edges and its ends, for every cross section; a band that is a
/// ring (no ends) comes out as a closed sharp edge.
///
/// # Parameters
/// - `world`: the world of the body, changed in place.
/// - `faces`: the rounds to take out, faces of one body.
///
/// # Returns
/// The spines, one sharp edge per blend, and the sharp vertices with the vertices they stand for.
///
/// # Preconditions
/// `faces` are faces of `world`.
///
/// # Errors
/// The blend that cannot be taken out: it is no band between two supports as its face records it (a corner or an end
/// face, a band whose sides are not recorded), its sharp edge or a sharp vertex at its ends cannot be found (an end of
/// a band no edge reaches, such as a corner face), or a support or an edge that grows at its end cannot be rebuilt
/// around it. The world is a working copy then and its state is meaningless.
///
/// # Cost
/// Per round its lanes, two intersections of an edge with a surface and one of two surfaces; per support its lanes.
pub(crate) fn unblend(world: &mut World, faces: &[FaceId]) -> Result<Unblended, FaceId> {
    let out: BTreeSet<FaceId> = faces.iter().copied().collect();
    let mut rounds = BTreeMap::new();
    for &f in faces {
        rounds.insert(f, read_round(world, &out, f).ok_or(f)?);
    }
    let mut work = Work {
        sharp: Vec::new(),
        growths: BTreeMap::new(),
        stands_for: BTreeMap::new(),
    };
    let sharp_ends = sharp_ends(world, &mut work, &out, &rounds)?;
    let mut sharp = BTreeMap::new();
    for round in rounds.values() {
        let ends = sharp_ends.get(&round.face).copied();
        sharp.insert(round.face, sharp_edge(world, round, ends).ok_or(round.face)?);
    }
    // The round at a support or a vertex, for a failure there: the first of `faces` it borders.
    let bordering = |world: &World, face: FaceId| -> FaceId {
        faces
            .iter()
            .copied()
            .find(|&f| world.face(f).edges().any(|e| e.faces().any(|g| g.id() == face)))
            .unwrap_or(faces[0])
    };
    let at_vertex = |world: &World, vertex: VertexId| -> FaceId {
        faces
            .iter()
            .copied()
            .find(|&f| world.face(f).edges().any(|e| e.vertices().any(|v| v.id() == vertex)))
            .unwrap_or(faces[0])
    };
    let neighbours: BTreeSet<FaceId> = faces
        .iter()
        .flat_map(|&f| {
            world
                .face(f)
                .edges()
                .flat_map(|e| e.faces().map(|g| g.id()).collect::<Vec<_>>())
        })
        .filter(|g| !out.contains(g))
        .collect();
    let mut plans = Vec::new();
    for &n in &neighbours {
        plans.extend(plan_reroutes(world, &out, &rounds, &sharp, &work.growths, n).ok_or_else(|| bordering(world, n))?);
    }
    let growing_at: BTreeMap<(EdgeId, VertexId), FaceId> = work
        .growths
        .keys()
        .map(|&(edge, p)| ((edge, p), at_vertex(world, p)))
        .collect();
    for plan in plans {
        let path = plan.lanes.iter().map(PlannedLane::spec).collect();
        world.reroute_loop(plan.face, plan.from, plan.to, path);
    }
    let mut spines: Vec<Spine> = faces
        .iter()
        .map(|f| Spine {
            round: *f,
            edges: vec![sharp[f].edge],
            section: rounds[f].section.clone(),
            supports: rounds[f].supports,
            name: world.face_name(*f),
        })
        .collect();
    spines.sort_by(|a, b| {
        match compare_exact(
            b.section.max_size(),
            a.section.max_size(),
            "the given sizes of two sections: an order of the rounds, the same one on every run",
        ) {
            Ordering::Equal => a.edges.cmp(&b.edges),
            other => other,
        }
    });
    for &f in faces {
        world.remove_face(f);
    }
    for ((edge, p), growth) in &work.growths {
        if merge_extension(
            world,
            *edge,
            &[],
            growth.edge,
            growth.range,
            growth.beyond_data.as_ref(),
        )
        .is_err()
        {
            return Err(growing_at[&(*edge, *p)]);
        }
    }
    Ok(Unblended {
        spines,
        vertices: work.stands_for,
    })
}

#[cfg(test)]
mod tests {
    use crate::SectionCourses;
    use pm_analysis::prelude::*;
    use pm_geometry::Law;
    use pm_topology::BodyId;

    use super::*;
    use crate::blend::NARROW_KINK;
    use crate::blend::{BlendCell, BlendChainSpec, BlendOptions, blend, definition};
    use crate::boolean_tests::{block, column, name_all};
    use pm_naming::Name;
    use pm_topology::BlendSide;
    use std::f64::consts::PI;

    /// The relative target of the volumes.
    const VOLUME_TARGET: f64 = 1e-9;

    /// The block from the origin to (40, 20, 10).
    fn plate(world: &mut World) -> BodyId {
        let body = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 20.0, 10.0));
        name_all(world);
        body
    }

    /// The edge of `body` between two points, by its vertices.
    fn edge(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
        let at = |v: Option<pm_topology::VertexRef<'_>>, q: Vec3| v.is_some_and(|v| v.point().coincides(q, 1e-9));
        world
            .body(body)
            .edges()
            .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
            .map(|e| e.id())
            .expect("an edge between the two points")
    }

    /// Rounds `edges` of `body` with the radius `r`, as one call.
    fn round(world: &mut World, body: BodyId, edges: &[EdgeId], r: f64) {
        blended(world, body, edges, BlendSection::circular(Law::Constant(r)));
    }

    /// Blends `edges` of `body` with `section`, one chain per edge, as one call.
    fn blended(world: &mut World, body: BodyId, edges: &[EdgeId], section: BlendSection) {
        let section = Arc::new(section);
        let specs: Vec<BlendChainSpec> = edges
            .iter()
            .map(|&e| BlendChainSpec {
                edges: vec![e],
                section: section.clone(),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            })
            .collect();
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => w.edge_name(e),
            BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
        };
        blend(world, body, &specs, BlendOptions::default(), name).expect("the blend");
    }

    /// The blend faces of `body`.
    fn blends(world: &World, body: BodyId) -> Vec<FaceId> {
        world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect()
    }

    /// The areas of the faces of `body` with their names.
    fn areas(world: &World, body: BodyId) -> Vec<(Name, f64)> {
        world
            .body(body)
            .faces()
            .map(|f| (f.name().clone(), f.area().expect("converges")))
            .collect()
    }

    /// Builds the blends of `unblended` again on `body`, each with its section along its edges.
    fn blended_again(world: &mut World, body: BodyId, unblended: &Unblended) {
        let specs: Vec<BlendChainSpec> = unblended
            .spines
            .iter()
            .map(|spine| BlendChainSpec {
                edges: spine.edges.clone(),
                section: spine.section_along_edges(world),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            })
            .collect();
        let name = |w: &World, cell: BlendCell| match cell {
            BlendCell::Blend(e) => w.edge_name(e),
            BlendCell::Corner(v) | BlendCell::End(_, v) => w.vertex_name(v),
        };
        blend(world, body, &specs, BlendOptions::default(), name).expect("the blend again");
    }

    /// The four edges of the top of the plate.
    fn top_rim(world: &World, body: BodyId) -> [EdgeId; 4] {
        let corner = |x: f64, y: f64| Vec3::new(x, y, 10.0);
        [
            edge(world, body, corner(0.0, 0.0), corner(40.0, 0.0)),
            edge(world, body, corner(40.0, 0.0), corner(40.0, 20.0)),
            edge(world, body, corner(40.0, 20.0), corner(0.0, 20.0)),
            edge(world, body, corner(0.0, 20.0), corner(0.0, 0.0)),
        ]
    }

    fn volume(world: &World, body: BodyId) -> f64 {
        world
            .body(body)
            .mass_properties(8000.0 * VOLUME_TARGET)
            .expect("the volume converges")
            .volume
    }

    #[test]
    fn taking_out_one_round_brings_back_the_sharp_edge() {
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        round(&mut world, body, &[e], 2.0);
        let rounds: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        let unblended = unblend(&mut world, &rounds).expect("a band between two supports");
        assert_eq!(unblended.spines.len(), 1);
        assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert_eq!(world.body(body).edges().count(), 12);
        assert_eq!(world.body(body).vertices().count(), 8);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
    }

    #[test]
    fn taking_out_a_rim_with_mitres_brings_back_all_its_corners() {
        let mut world = World::new();
        let body = plate(&mut world);
        let rim = top_rim(&world, body);
        round(&mut world, body, &rim, 2.0);
        let rounds: Vec<FaceId> = world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_some())
            .map(|f| f.id())
            .collect();
        assert_eq!(rounds.len(), 4);
        let unblended = unblend(&mut world, &rounds).expect("bands between two supports");
        assert_eq!(unblended.spines.len(), 4);
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert_eq!(world.body(body).edges().count(), 12);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        // The edges under the rim keep their identity: the vertical edges grew, as the chains of a new round ask.
        edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0));
    }

    #[test]
    fn taking_out_a_chamfer_brings_back_the_sharp_edge_with_each_support_on_its_side() {
        // The chamfer of offsets 1 and 2 on the top edge y = 0 of the plate: taken out, the plate is whole again, the
        // spine stands on the top and the front with the support of the left offset first, as the face recorded it,
        // and the chamfer built again from the spine is the same chamfer: every face keeps its area.
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        blended(
            &mut world,
            body,
            &[e],
            BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)),
        );
        let before = areas(&world, body);
        let chamfer = blends(&world, body);
        let left = world
            .face(chamfer[0])
            .lanes()
            .find(|l| l.blend_side() == Some(BlendSide::Left))
            .and_then(|l| l.partner())
            .expect("a support on the left")
            .face()
            .id();
        let unblended = unblend(&mut world, &chamfer).expect("a band between two supports");
        assert!(world.check_topology(pm_topology::CheckScope::Operation).is_empty());
        assert_eq!(world.body(body).faces().count(), 6);
        assert!((volume(&world, body) - 8000.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        assert_eq!(spine.supports[0], left);
        assert!(matches!(spine.section.constant_offsets(), Some(offsets) if offsets == [1.0, 2.0]));
        name_all(&mut world);
        blended_again(&mut world, body, &unblended);
        let after = areas(&world, body);
        assert_eq!(after.len(), before.len());
        for (name, area) in &before {
            let again = after
                .iter()
                .find(|(n, _)| n == name)
                .map(|&(_, a)| a)
                .expect("the face, by its name");
            assert!((again - area).abs() < 1e-9, "{name:?}: {again} against {area}");
        }
    }

    #[test]
    fn taking_out_a_ring_round_brings_back_the_closed_edge_between_its_supports() {
        // The rim of the top of the cylinder of radius 10 and height 20 rounded by 2: a ring between the top and the
        // mantle. Taken out, the cylinder is whole again with the closed rim between them, and the ring built again on
        // it has the volume it had.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
        name_all(&mut world);
        let rim = world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(0.0).z > 10.0)
            .map(|e| e.id())
            .expect("the top rim");
        round(&mut world, body, &[rim], 2.0);
        let rounded = volume(&world, body);
        let ring = blends(&world, body);
        assert_eq!(world.face(ring[0]).loops().count(), 2, "a ring band");
        let unblended = unblend(&mut world, &ring).expect("a ring between two supports");
        name_all(&mut world);
        assert!(world.deep_check(None).is_empty());
        assert_eq!(world.body(body).faces().count(), 3);
        assert!((volume(&world, body) - PI * 100.0 * 20.0).abs() < 1e-6);
        let [spine] = &unblended.spines[..] else {
            panic!("one spine");
        };
        let [edge] = spine.edges[..] else {
            panic!("one closed edge");
        };
        assert!(world.edge(edge).is_ring());
        let mut faces: Vec<FaceId> = world.edge(edge).lanes().map(|l| l.face().id()).collect();
        let mut supports = spine.supports.to_vec();
        faces.sort();
        supports.sort();
        assert_eq!(faces, supports);
        blended_again(&mut world, body, &unblended);
        assert!((volume(&world, body) - rounded).abs() < 1e-6);
    }

    #[test]
    fn a_round_is_convex_where_its_surface_bends_away_from_its_outward_normal() {
        let mut world = World::new();
        let body = plate(&mut world);
        let e = top_rim(&world, body)[0];
        round(&mut world, body, &[e], 2.0);
        let f = world
            .body(body)
            .faces()
            .find(|f| f.blend().is_some())
            .expect("the round")
            .id();
        assert_eq!(round_is_convex(&world, f), Some(true));
    }

    #[test]
    fn the_rounds_in_the_way_are_those_at_the_chain_and_their_mitres() {
        let mut world = World::new();
        let body = plate(&mut world);
        let rim = top_rim(&world, body);
        round(&mut world, body, &rim, 1.0);
        let vertical = edge(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 9.0));
        let spec = |r: f64| {
            vec![BlendChainSpec {
                edges: vec![vertical],
                section: Arc::new(BlendSection::circular(Law::Constant(r))),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            }]
        };
        let chains =
            definition::chains_of_whole_edges(&world, body, &spec(3.0), (|_| false, NARROW_KINK)).expect("the chain");
        assert_eq!(
            older_rounds(&world, &chains).len(),
            4,
            "the rim goes as a whole, around its mitres"
        );
        let chains =
            definition::chains_of_whole_edges(&world, body, &spec(0.5), (|_| false, NARROW_KINK)).expect("the chain");
        assert!(
            older_rounds(&world, &chains).is_empty(),
            "a smaller ball rolls onto the rim"
        );
    }
}
