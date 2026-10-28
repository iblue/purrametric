//! Phase A of the blend, the definition: every edge checked (two lanes in different faces, an opening of one sign
//! along it, a radius above the minimum size), the chains continued along tangential edges with propagation, and
//! united where they continue each other.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, CurveEval};
use pm_numerics::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec3, cos};
use pm_topology::{BodyId, EdgeId, EdgeRef, FaceId, VertexId, World};

use super::{BlendChainSpec, BlendError, BlendOptions, BlendUnsupported, CONVEXITY_SAMPLES};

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
}

impl Chain {
    /// The part of the cross section of the chain over `edge`: every course restricted to the fraction of the arc
    /// length of the chain that the edge covers ([`BlendSection::restricted`]); a constant one stays itself.
    ///
    /// # Preconditions
    /// `edge` belongs to the chain.
    ///
    /// # Cost
    /// For a course that is not constant the arc length of every edge of the chain.
    pub fn section_of(&self, world: &World, edge: EdgeId) -> Arc<BlendSection> {
        if self.section.constant_size().is_some() {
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

/// What phase A found out about an edge: the sign of its opening and the largest angle of it at its vertices, for the
/// rule of tangency.
#[derive(Clone, Copy, Debug)]
struct Opening {
    convex: bool,
}

/// An edge to blend with its cross section and whether it was named explicitly.
#[derive(Clone, Debug)]
struct Chosen {
    section: Arc<BlendSection>,
    radius: f64,
    opening: Opening,
}

/// The chains of the blend, from the given ones: every edge checked, continued along tangential edges with
/// `propagate`, and united where chains continue each other.
///
/// # Preconditions
/// Every edge belongs to `body`, and an edge given in two chains has the same cross section in both.
///
/// # Errors
/// [`BlendError::LaminarEdge`], [`BlendError::SlitEdge`] and [`BlendError::SmoothEdge`] for an edge of a chain
/// without `skip_unblendable`; [`BlendError::TooSmall`]; [`BlendError::ChainConflict`] where chains of different
/// cross sections continue each other; [`BlendUnsupported::RunOut`] for an edge whose opening becomes smooth.
///
/// # Cost
/// Per edge [`CONVEXITY_SAMPLES`] + 1 openings; per vertex of a chain the openings and tangents of its edges.
pub(super) fn chains(
    world: &World,
    body: BodyId,
    specs: &[BlendChainSpec],
    options: &BlendOptions,
) -> Result<Vec<Chain>, BlendError> {
    let mut edges: BTreeMap<EdgeId, Chosen> = BTreeMap::new();
    for spec in specs {
        let radius = spec.section.max_size();
        let smallest = spec.section.min_size();
        for &edge in &spec.edges {
            assert!(
                world.edge(edge).lanes().all(|l| l.face().body().id() == body),
                "the edges of a blend belong to its body"
            );
            let opening = match check(world, edge, radius, smallest) {
                Ok(opening) => opening,
                Err(BlendError::LaminarEdge(_) | BlendError::SlitEdge(_) | BlendError::SmoothEdge(_))
                    if spec.skip_unblendable =>
                {
                    continue;
                }
                Err(error) => return Err(error),
            };
            if let Some(known) = edges.get(&edge) {
                assert!(
                    known.section == spec.section,
                    "an edge given in two chains has the same cross section in both"
                );
            }
            edges.insert(
                edge,
                Chosen {
                    section: spec.section.clone(),
                    radius,
                    opening,
                },
            );
        }
    }
    if options.propagate {
        propagate(world, &mut edges);
    }
    let links = links(world, &edges)?;
    Ok(order(world, &edges, &links))
}

/// The checks of one edge: two lanes in different faces, the radius above its minimum size, and an opening of one
/// sign along it.
///
/// The opening counts as zero where its angle times the radius is at most the tolerance of the edge: there the
/// contact points lie closer than the tolerance, and the blend has no width.
fn check(world: &World, edge: EdgeId, radius: f64, smallest: f64) -> Result<Opening, BlendError> {
    let e = world.edge(edge);
    let mut lanes = e.lanes();
    let (Some(a), Some(b)) = (lanes.next(), lanes.next()) else {
        return Err(BlendError::LaminarEdge(edge));
    };
    if a.face().id() == b.face().id() {
        return Err(BlendError::SlitEdge(edge));
    }
    if e.is_smooth() {
        return Err(BlendError::SmoothEdge(edge));
    }
    let tol = e.tolerance();
    let largest = e
        .vertices()
        .map(|v| v.tolerance())
        .fold(tol.max(LINEAR_RESOLUTION), f64::max);
    if smallest < MIN_FEATURE_FACTOR * largest {
        return Err(BlendError::TooSmall(edge));
    }
    let (t0, t1) = (e.t0(), e.t1());
    let mut convex = 0usize;
    let mut concave = 0usize;
    let mut zero = 0usize;
    for i in 0..CONVEXITY_SAMPLES {
        let t = t0 + (t1 - t0) * i as f64 / (CONVEXITY_SAMPLES - 1) as f64;
        match e.convexity(t) {
            Convexity::Convex(angle) if angle * radius > tol => convex += 1,
            Convexity::Concave(angle) if angle * radius > tol => concave += 1,
            _ => zero += 1,
        }
    }
    if zero == CONVEXITY_SAMPLES {
        return Err(BlendError::SmoothEdge(edge));
    }
    if zero > 0 || (convex > 0 && concave > 0) {
        return Err(BlendError::Unsupported(BlendUnsupported::RunOut(edge)));
    }
    Ok(Opening { convex: convex > 0 })
}

/// The parameter of the edge at its vertex `v` and the tangent there pointing away from the vertex along the edge.
fn leaving(edge: EdgeRef<'_>, v: VertexId) -> (f64, Vec3) {
    let at_start = edge.start().map(|s| s.id()) == Some(v);
    let t = if at_start { edge.t0() } else { edge.t1() };
    let d = edge.curve().derivative(t);
    (t, if at_start { d } else { -d })
}

/// The faces of an edge with two lanes.
fn faces(edge: EdgeRef<'_>) -> Vec<FaceId> {
    edge.lanes().map(|l| l.face().id()).collect()
}

/// Whether `f` continues the blend along `e` at their common vertex `v`: `f` is an edge with two lanes in different
/// faces that is not smooth and opens to the same side at `v`; its tangent continues that of `e` (the angle between
/// them times the lever L = r / cos(φ/2) at most the tolerance of `v`, at least the angular resolution, with φ the
/// opening there: by that lever the cross sections of both blends move apart); each of its faces is a face of `e` or
/// joins one across a smooth edge at `v`; and every other edge at `v` is smooth, a change of support and not an end.
fn continues(world: &World, e: EdgeId, f: EdgeId, v: VertexId, radius: f64) -> bool {
    let (ea, fa) = (world.edge(e), world.edge(f));
    if e == f || fa.lanes().count() != 2 || fa.is_smooth() || fa.is_slit() {
        return false;
    }
    let (te, de) = leaving(ea, v);
    let (tf, df) = leaving(fa, v);
    let (oe, of) = (ea.convexity(te), fa.convexity(tf));
    let phi = match (oe, of) {
        (Convexity::Convex(a), Convexity::Convex(_)) | (Convexity::Concave(a), Convexity::Concave(_)) => a,
        _ => return false,
    };
    let lever = radius / cos(phi / 2.0);
    let allowed = (world.vertex(v).tolerance() / lever).max(ANGULAR_RESOLUTION);
    if de.angle(-df) > allowed {
        return false;
    }
    let (fe, ff) = (faces(ea), faces(fa));
    let smooth_neighbours = |face: FaceId| {
        world.vertex(v).edges().any(|x| {
            x.id() != e
                && x.id() != f
                && x.is_smooth()
                && faces(x).contains(&face)
                && faces(x).iter().any(|g| fe.contains(g))
        })
    };
    if !ff.iter().all(|&g| fe.contains(&g) || smooth_neighbours(g)) {
        return false;
    }
    world.vertex(v).edges().all(|x| {
        x.id() == e || x.id() == f || x.is_smooth() || {
            let (t, _) = leaving(x, v);
            x.lanes().count() == 2 && !x.is_slit() && x.convexity(t) == Convexity::Smooth
        }
    })
}

/// Adds every edge that continues a chain at a vertex where it is the only edge that does, until none is added. An
/// edge whose own check fails ends the chain there.
fn propagate(world: &World, edges: &mut BTreeMap<EdgeId, Chosen>) {
    let mut queue: Vec<EdgeId> = edges.keys().copied().collect();
    while let Some(e) = queue.pop() {
        let blended = edges[&e].clone();
        let vertices: Vec<VertexId> = world.edge(e).vertices().map(|v| v.id()).collect();
        for v in vertices {
            let candidates: Vec<EdgeId> = world
                .vertex(v)
                .edges()
                .map(|f| f.id())
                .filter(|&f| f != e && !edges.contains_key(&f) && continues(world, e, f, v, blended.radius))
                .collect();
            if let [f] = candidates[..]
                && let Ok(opening) = check(world, f, blended.radius, blended.section.min_size())
                && opening.convex == blended.opening.convex
            {
                edges.insert(
                    f,
                    Chosen {
                        opening,
                        ..blended.clone()
                    },
                );
                queue.push(f);
            }
        }
        queue.sort_unstable_by(|a, b| b.cmp(a));
        queue.dedup();
    }
}

/// An end of an edge: the edge and whether it is its end (t1) rather than its start (t0).
pub(super) type End = (EdgeId, bool);

/// The links between edges to blend that continue each other at a vertex: per end of an edge the end of the other
/// edge it continues into. An end with more than one candidate is an end of a chain.
///
/// # Errors
/// [`BlendError::ChainConflict`] for linked edges with different cross sections.
fn links(world: &World, edges: &BTreeMap<EdgeId, Chosen>) -> Result<BTreeMap<End, End>, BlendError> {
    let mut vertices: BTreeSet<VertexId> = BTreeSet::new();
    for &e in edges.keys() {
        vertices.extend(world.edge(e).vertices().map(|v| v.id()));
    }
    let mut links = BTreeMap::new();
    for v in vertices {
        let ends: Vec<End> = edges
            .keys()
            .flat_map(|&e| {
                let edge = world.edge(e);
                let mut at = Vec::new();
                if edge.start().map(|s| s.id()) == Some(v) {
                    at.push((e, false));
                }
                if edge.end().map(|s| s.id()) == Some(v) {
                    at.push((e, true));
                }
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
                if edges[&a.0].section != edges[&b.0].section {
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
            at = (next.0, !next.1);
        }
        let ring = world.edge(first).is_ring();
        (list, joints, closed || ring)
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
        let (list, joints, closed) = walk(e, !at_end, &mut done);
        chains.push(chain(edges, list, joints, closed));
    }
    for &e in edges.keys() {
        if !done.contains(&e) {
            let (list, joints, closed) = walk(e, true, &mut done);
            chains.push(chain(edges, list, joints, closed));
        }
    }
    chains
}

/// The chain of `list` with the cross section and the opening of its first edge, shared by all by the links.
fn chain(edges: &BTreeMap<EdgeId, Chosen>, list: Vec<EdgeId>, joints: Vec<Joint>, closed: bool) -> Chain {
    let first = &edges[&list[0]];
    Chain {
        section: first.section.clone(),
        radius: first.radius,
        convex: first.opening.convex,
        edges: list,
        joints,
        closed,
    }
}
