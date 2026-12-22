//! Imprinting: the building blocks that enter the results of intersections into the topology. Points that fall
//! together within their tolerances become groups, edges are split at the vertices of the groups, and chains of new
//! edges are inserted into a face. The module knows nothing of the operation that calls it: it gets points, edges and
//! chains as data, and what they mean (the events of a boolean) only the caller knows.

use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::Containment;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::LoopPiece;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{PCurve, PCurveEval, Surface, SurfaceEval, representative_from};
use pm_numerics::{
    DisjointSets, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Placement, Range, Vec2, Vec3, clamp_exact, compare_exact,
    is_tangent_within, larger_exact, largest_tolerance, same_parameter, sin_cos, smaller_exact,
};
use pm_oriented_geometry::bounds_from_below;
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    Direction, EdgeId, FaceId, FaceRef, Facing, LaneId, LaneRef, LaneSpec, LoopId, LoopRef, LoopSpec, VertexId, World,
};
use pm_trace::Module;

use crate::align::aligned;

/// A point to be grouped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroupMember {
    /// Where it lies.
    pub position: Vec3,
    /// Its tolerance, at least the linear resolution.
    pub tol: f64,
    /// The existing vertex that is the member or on which it lies; empty for a new point.
    pub vertex: Option<VertexId>,
    /// To which body `vertex` belongs, as a number of the caller (e.g. 0 for the target, 1 for the tool). Empty: the
    /// vertex may fall together with any other.
    pub owner: Option<usize>,
}

/// Points that are one vertex.
///
/// Invariant: `members` ascend; `tol` is at least the linear resolution and at most `MAX_LOCAL_TOL`. Established by
/// [`PointGroups::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct PointGroup {
    /// The indices of the members, ascending.
    pub members: Vec<usize>,
    /// Where the group lies.
    pub position: Vec3,
    /// Its tolerance.
    pub tol: f64,
    /// The vertex that stays for the group, if a member has one.
    pub vertex: Option<VertexId>,
}

/// Why points cannot be grouped.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GroupError {
    /// The group at this position would need this tolerance, above `MAX_LOCAL_TOL`.
    ToleranceExceeded(Vec3, f64),
    /// Two vertices with the same owner fall into one group: the body has a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
}

/// The groups of a set of points.
///
/// Invariant: every member is in exactly one group, `group_of` names it; the groups are numbered by their smallest
/// member. Established by [`PointGroups::new`].
#[derive(Clone, Debug, PartialEq)]
pub struct PointGroups {
    /// The groups.
    pub groups: Vec<PointGroup>,
    /// The group of every member, same index as the members.
    pub group_of: Vec<usize>,
}

impl PointGroups {
    /// Groups the members, decided once for all of them and independent of their order:
    ///
    /// 1. **Connected without distance:** members with the same vertex, and the pairs of `links` (members known to be
    ///    the same point, e.g. the end of a cut piece and the event it ends at).
    /// 2. **Connected by distance:** two members whose distance is at most the sum of their tolerances, their spheres
    ///    of tolerance meeting ([`DisjointSets::unite_touching`]).
    /// 3. **Groups** are the connected components, numbered by their smallest member.
    /// 4. **Position:** with vertices, the vertex of the smallest owner stays (an empty owner after every set one), on
    ///    equal owners the smallest ID, and its point is the position: existing geometry stays where it is. Without
    ///    vertices the mean of the members, summed in their order.
    /// 5. **Tolerance:** the largest distance of a member from the position plus its tolerance, at least the linear
    ///    resolution.
    ///
    /// # Preconditions
    /// Every index in `links` is below the number of members; every tolerance is at least the linear resolution.
    ///
    /// # Errors
    /// [`GroupError::ToleranceExceeded`] for a group whose tolerance would exceed `MAX_LOCAL_TOL`;
    /// [`GroupError::BelowMinimumSize`] with the two smallest IDs for two different vertices with the same owner in a
    /// group.
    ///
    /// # Cost
    /// O(n log n) for the tree and its queries, O(n α(n)) for the components; one allocation each for the tree, the
    /// union-find and the groups.
    pub fn new(members: &[GroupMember], links: &[(usize, usize)]) -> Result<PointGroups, GroupError> {
        let n = members.len();
        let mut sets = DisjointSets::new(n);
        let mut first_of: BTreeMap<VertexId, usize> = BTreeMap::new();
        for (i, m) in members.iter().enumerate() {
            if let Some(v) = m.vertex {
                match first_of.get(&v) {
                    Some(&j) => sets.union(j, i),
                    None => {
                        first_of.insert(v, i);
                    }
                }
            }
        }
        for &(a, b) in links {
            assert!(a < n && b < n, "a link joins two members, got ({a}, {b}) of {n}");
            sets.union(a, b);
        }
        sets.unite_touching(|i| (members[i].position, members[i].tol));
        let group_of = sets.labels();
        let groups = sets
            .groups()
            .into_iter()
            .map(|indices| group(members, indices))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(PointGroups { groups, group_of })
    }
}

/// The group of the members at `indices` (ascending): position, tolerance and the vertex that stays.
fn group(members: &[GroupMember], indices: Vec<usize>) -> Result<PointGroup, GroupError> {
    let rank = |m: &GroupMember| (m.owner.is_none(), m.owner, m.vertex);
    let keeper = indices
        .iter()
        .map(|&i| &members[i])
        .filter(|m| m.vertex.is_some())
        .min_by(|a, b| rank(a).cmp(&rank(b)));
    let position = match keeper {
        Some(m) => m.position,
        None => {
            let sum = indices.iter().fold(Vec3::ZERO, |s, &i| s + members[i].position);
            sum * (1.0 / indices.len() as f64)
        }
    };
    let tol = largest_tolerance(
        indices
            .iter()
            .map(|&i| members[i].position.dist(position) + members[i].tol),
    );
    if compare_exact(
        tol,
        MAX_LOCAL_TOL,
        "a tolerance against the bound of the model: the bound is the contract, a tolerance at it is kept",
    ) == Ordering::Greater
    {
        return Err(GroupError::ToleranceExceeded(position, tol));
    }
    let mut by_owner: BTreeMap<usize, BTreeSet<VertexId>> = BTreeMap::new();
    for &i in &indices {
        if let (Some(owner), Some(v)) = (members[i].owner, members[i].vertex) {
            by_owner.entry(owner).or_default().insert(v);
        }
    }
    for vertices in by_owner.values() {
        let mut it = vertices.iter();
        if let (Some(&a), Some(&b)) = (it.next(), it.next()) {
            return Err(GroupError::BelowMinimumSize(a, b));
        }
    }
    Ok(PointGroup {
        members: indices,
        position,
        tol,
        vertex: keeper.and_then(|m| m.vertex),
    })
}

/// A place at which an edge is split.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeSplit {
    /// The edge.
    pub edge: EdgeId,
    /// The parameter of the place on the curve of the edge.
    pub t: f64,
    /// The vertex of the group at this place.
    pub vertex: VertexId,
}

/// The pieces of a split edge.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgePieces {
    /// The edge before the split; it keeps its ID for the first piece.
    pub edge: EdgeId,
    /// All pieces in the direction of the curve, the first is `edge`.
    pub pieces: Vec<EdgeId>,
}

/// A new edge to be inserted into a face.
#[derive(Clone, Debug, PartialEq)]
pub struct ImprintEdge {
    /// The edge, created, without a lane in this face.
    pub edge: EdgeId,
    /// The curve of the edge on the surface of the face, in the parameter of the curve.
    pub pcurve: PCurve,
}

/// The order of the places of splits on one edge by their parameters: exact, since a tolerance is not transitive, and
/// places of one group are one place already.
fn by_parameter(a: &EdgeSplit, b: &EdgeSplit) -> Ordering {
    compare_exact(
        a.t,
        b.t,
        "parameters on one edge, sorted exactly: a tolerance is not transitive",
    )
}

/// See [`crate::OperationsWorld::split_edges`].
pub(crate) fn split_edges(world: &mut World, splits: &[EdgeSplit]) -> Vec<EdgePieces> {
    let mut by_edge: BTreeMap<EdgeId, Vec<EdgeSplit>> = BTreeMap::new();
    for s in splits {
        by_edge.entry(s.edge).or_default().push(*s);
    }
    let mut result = Vec::new();
    for (edge, mut places) in by_edge {
        let e = world.edge(edge);
        let ends: Vec<VertexId> = e.vertices().map(|v| v.id()).collect();
        places.retain(|p| !ends.contains(&p.vertex));
        places.sort_by(|a, b| a.vertex.cmp(&b.vertex).then(by_parameter(a, b)));
        places.dedup_by(|a, b| a.vertex == b.vertex);
        if places.is_empty() {
            continue;
        }
        let ring = e.is_ring();
        let (t0, t1) = (e.t0(), e.t1());
        if ring {
            let period = t1 - t0;
            for p in &mut places {
                p.t = representative_from(p.t, t0, period);
            }
        }
        places.sort_by(by_parameter);
        if ring {
            // The first of the representatives from t0 is the start of the opened ring: the others, sorted, follow it
            // within one period.
            let first = places.remove(0);
            world.split_edge(edge, first.t, first.vertex);
        }
        let mut pieces = Vec::with_capacity(places.len() + 1);
        for p in places.iter().rev() {
            let piece = world
                .split_edge(edge, p.t, p.vertex)
                .expect("an edge with vertices splits into two");
            pieces.push(piece);
        }
        pieces.push(edge);
        pieces.reverse();
        result.push(EdgePieces { edge, pieces });
    }
    result
}

/// A chain of new edges in a face: a path between two nodes without a node inside, or a cycle without nodes.
#[derive(Clone, Debug)]
struct Chain {
    lanes: Vec<LaneSpec>,
    closed: bool,
}

impl Chain {
    /// The chain run the other way.
    fn reversed(&self) -> Chain {
        Chain {
            lanes: LaneSpec::backwards(&self.lanes).collect(),
            closed: self.closed,
        }
    }
}

/// The chain with the curves of its lanes moved by multiples of the periods of the surface of `face`, so that every
/// lane begins where the one before ends and the first at `start` (where the chain attaches; where it lies if empty).
/// Each creator of a curve in the parameter plane picks one of its representations, and a loop must form a chain.
fn attached(world: &World, face: FaceId, chain: &Chain, start: Option<Vec2>) -> Chain {
    let first = &chain.lanes[0];
    let anchor = start.unwrap_or_else(|| first.pcurve.eval(first.range(world).0));
    let lanes = chain
        .lanes
        .iter()
        .map(|lane| {
            let e = world.edge(lane.edge);
            (lane.clone(), e.t0(), e.t1())
        })
        .collect();
    Chain {
        lanes: aligned(
            world,
            world.face(face).surface(),
            lanes,
            Some(anchor),
            world.face(face).facing(),
        ),
        closed: chain.closed,
    }
}

/// Aligns every loop of `face` as a face needs it (see [`GeometricAlgorithmsSurface::align_loop`]): the curves of its
/// lanes moved by multiples of the periods so that they form a chain whose first lane begins in [0, P). After a split
/// the lanes of a loop come from the old loops and from the chains, and a chain that winds around the surface ends a
/// period away from where the old lanes continue.
pub(crate) fn align_loops(world: &mut World, face: FaceId) {
    if !world.face(face).surface().is_periodic() {
        return;
    }
    let loops: Vec<LoopId> = world.face(face).loops().map(|l| l.id()).collect();
    for l in loops {
        align_loop(world, l, false);
    }
}

/// Aligns one loop as [`align_loops`] does every loop of a face, or with `in_place` only so that its curves form a
/// chain, the first lane where it lies: between the steps of [`imprint_face`] a loop stays in the copy of the
/// parameter plane its piece was tested in, and only the end puts every loop of every piece into [0, P).
///
/// # Cost
/// O(1) on a surface without periods, else O(lanes of the loop) evaluations and a clone of every curve.
fn align_loop(world: &mut World, l: LoopId, in_place: bool) {
    let surface = world.r#loop(l).face().surface().clone();
    if !surface.is_periodic() {
        return;
    }
    let anchor = in_place.then(|| world.r#loop(l).lanes().next().expect("a loop has a lane").start_uv());
    let lanes: Vec<(LaneId, LoopPiece)> = world
        .r#loop(l)
        .lanes()
        .map(|lane| {
            let e = lane.edge();
            let piece = LoopPiece {
                pcurve: lane.pcurve().clone(),
                t0: e.t0(),
                t1: e.t1(),
                reversed: lane.direction() == Direction::Against,
            };
            (lane.id(), piece)
        })
        .collect();
    let pieces: Vec<LoopPiece> = lanes.iter().map(|(_, p)| p.clone()).collect();
    let r#loop = world.r#loop(l);
    let left = r#loop.face().facing() == Facing::Outward;
    let tol = largest_tolerance(r#loop.lanes().map(|lane| lane.edge().largest_vertex_tolerance()));
    for ((id, piece), aligned) in lanes.into_iter().zip(surface.align_loop(&pieces, anchor, left, tol)) {
        if aligned != piece.pcurve {
            world.lane_mut(id).set_pcurve(aligned);
        }
    }
}

/// Aligns the loops that run along the edges just inserted into `pieces` (the piece split or joined and the new one,
/// if any) in place and checks that every loop of these pieces is aligned ([`World::check_aligned`]), so that every
/// decision of the next step reads windings and tests points against aligned loops. Called right after each
/// insertion: one chain cannot be aligned in both loops it enters once the split changes a winding. Only the loops
/// along the inserted edges change their lanes; a moved loop keeps its own.
///
/// # Cost
/// O(1) on a surface without periods (a plate with thousands of holes imprinted at once costs nothing here); else
/// O(lanes of the loops along the edges) for the alignment and O(lanes of the pieces) for the check, as for the
/// classification of the loops of the next step.
fn align_inserted(world: &mut World, edges: &[EdgeId], pieces: &[FaceId]) {
    let surface_has_periods = world.face(pieces[0]).surface().is_periodic();
    if !surface_has_periods {
        return;
    }
    let loops: BTreeSet<LoopId> = edges
        .iter()
        .flat_map(|&e| world.edge(e).lanes())
        .filter(|lane| pieces.contains(&lane.face().id()))
        .map(|lane| lane.r#loop().id())
        .collect();
    for l in loops {
        align_loop(world, l, true);
    }
    for &piece in pieces {
        world.check_aligned(piece);
    }
}

/// Where along the range of the first lane of a chain the chain is tested, in the order of trial: its middle, then the
/// two golden sections. A neighbour touches a chain at a symmetric place of it (holes in a square grid touch at the
/// middle of the half rims between their other contacts), and the golden sections share no simple ratio with these.
const CHAIN_PROBE_FRACTIONS: [f64; 3] = [0.5, 0.381_966_011_250_105_1, 0.618_033_988_749_894_9];

/// The points in the parameter plane where a chain is tested, along its first lane ([`CHAIN_PROBE_FRACTIONS`]).
fn chain_probes(world: &World, chain: &Chain) -> [Vec2; CHAIN_PROBE_FRACTIONS.len()] {
    let (a, b) = chain.lanes[0].range(world);
    CHAIN_PROBE_FRACTIONS.map(|fraction| chain.lanes[0].pcurve.eval(a + (b - a) * fraction))
}

/// The chains of the edges in `face`: a vertex is a node if it lies on a loop of the face or if not exactly two of the
/// edges end there. Numbered by their smallest edge, each run in the direction in which that edge runs along its
/// curve.
fn chains(world: &World, face: FaceId, edges: &[ImprintEdge]) -> Vec<Chain> {
    let mut edges: Vec<&ImprintEdge> = edges.iter().collect();
    edges.sort_by_key(|e| e.edge);
    let on_loop: BTreeSet<VertexId> = world
        .face(face)
        .lanes()
        .flat_map(|l| l.edge().vertices().map(|v| v.id()))
        .collect();
    let mut at: BTreeMap<VertexId, Vec<usize>> = BTreeMap::new();
    for (i, e) in edges.iter().enumerate() {
        let data = world.edge(e.edge);
        for v in [data.start(), data.end()].into_iter().flatten() {
            at.entry(v.id()).or_default().push(i);
        }
    }
    let is_node = |v: VertexId| on_loop.contains(&v) || at.get(&v).map_or(0, |l| l.len()) != 2;
    let lane = |i: usize, direction: Direction| LaneSpec {
        edge: edges[i].edge,
        direction,
        pcurve: edges[i].pcurve.clone(),
    };
    // The edge at `v` other than the one entry of `from` (a closed edge is listed twice at its vertex).
    let other = |v: VertexId, from: usize| -> usize {
        let list = &at[&v];
        let mut skipped = false;
        for &j in list {
            if j == from && !skipped {
                skipped = true;
                continue;
            }
            return j;
        }
        from
    };
    let mut used = vec![false; edges.len()];
    let mut result = Vec::new();
    for i in 0..edges.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let e = world.edge(edges[i].edge);
        let (Some(s), Some(t)) = (e.start().map(|v| v.id()), e.end().map(|v| v.id())) else {
            result.push(Chain {
                lanes: vec![lane(i, Direction::Along)],
                closed: true,
            });
            continue;
        };
        let mut lanes = vec![lane(i, Direction::Along)];
        let mut closed = false;
        let (mut v, mut current) = (t, i);
        while !is_node(v) {
            let j = other(v, current);
            if j == i {
                closed = true;
                break;
            }
            used[j] = true;
            let data = world.edge(edges[j].edge);
            let along = data.start().map(|x| x.id()) == Some(v);
            let direction = if along { Direction::Along } else { Direction::Against };
            lanes.push(lane(j, direction));
            v = if along { data.end() } else { data.start() }
                .expect("an edge of a chain has vertices")
                .id();
            current = j;
        }
        if !closed {
            let (mut v, mut current) = (s, i);
            while !is_node(v) {
                let k = other(v, current);
                used[k] = true;
                let data = world.edge(edges[k].edge);
                let along = data.end().map(|x| x.id()) == Some(v);
                let direction = if along { Direction::Along } else { Direction::Against };
                lanes.insert(0, lane(k, direction));
                v = if along { data.start() } else { data.end() }
                    .expect("an edge of a chain has vertices")
                    .id();
                current = k;
            }
        }
        result.push(Chain { lanes, closed });
    }
    result
}

/// What insertion a chain needs in its piece.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Insertion {
    /// From one loop to another.
    Join,
    /// From a loop to the same loop.
    Split,
    /// Closed, touching no loop.
    Ring,
    /// From a loop into the piece, ending where no other chain goes on (found by [`leftmost_path`]).
    Slit,
}

/// The loops of `piece` on which `v` lies (the loops of the lanes that begin there), found through the edges at `v`.
///
/// # Cost
/// O(edges at `v`), independent of the size of the piece: a plate with thousands of holes imprinted at once asks
/// this for every pending chain after every insertion.
fn loops_at(world: &World, piece: FaceId, v: VertexId) -> BTreeSet<LoopId> {
    world
        .vertex(v)
        .edges()
        .flat_map(|e| e.lanes())
        .filter(|l| l.face().id() == piece && l.start_vertex().map(|x| x.id()) == Some(v))
        .map(|l| l.r#loop().id())
        .collect()
}

/// The insertion a chain needs in `piece`, empty if it cannot be inserted yet (it ends inside the piece). The loop at an
/// end is the loop of the lane the chain attaches to there ([`attachment`]); a vertex on one loop only spares the
/// departure.
///
/// # Cost
/// O(edges at both ends); where an end lies on several loops, its departure and its attachment.
fn insertion(world: &World, piece: FaceId, chain: &Chain) -> Option<Insertion> {
    let first = &chain.lanes[0];
    let last = &chain.lanes[chain.lanes.len() - 1];
    let (Some(s), Some(t)) = (first.start_vertex(world), last.end_vertex(world)) else {
        return Some(Insertion::Ring);
    };
    let (ls, lt) = (loops_at(world, piece, s), loops_at(world, piece, t));
    if chain.closed && ls.is_empty() {
        return Some(Insertion::Ring);
    }
    if ls.is_empty() || lt.is_empty() {
        return None;
    }
    let face = world.face(piece);
    let loop_at = |v: VertexId, loops: &BTreeSet<LoopId>, lane: &LaneSpec, reversed: bool| match loops.first() {
        Some(&only) if loops.len() == 1 => only,
        _ => world
            .lane(attachment(
                world,
                piece,
                v,
                Departure::of_spec(face, world, lane, reversed),
            ))
            .r#loop()
            .id(),
    };
    let (a, b) = (loop_at(s, &ls, first, false), loop_at(t, &lt, last, true));
    Some(if a == b { Insertion::Split } else { Insertion::Join })
}

/// How a curve leaves a vertex in the parameter plane: its unit tangent there, its signed curvature in that direction
/// (positive bending left), and the tolerance of its edge across it, in the parameter plane. Seen so that the face
/// lies left of its loops: on a face whose (u, v) are mirrored ([`OrientedFaceRef::is_uv_mirrored`]), mirrored
/// across the u axis, so that every order counterclockwise from a lane runs into the face as on any other face. The
/// tangent is mirrored, not taken as the tangent with the face on the left ([`OrientedLaneRef::uv_tangent`]), which
/// on a mirrored face points back along the curve.
///
/// Curves that leave along the same tangent (an intersection touching a boundary, e.g. where it reaches furthest
/// towards an edge and turns back) lie in the order of their curvatures: the one bending more to the left lies
/// counterclockwise of the other. Two departures count as tangent when their angle Δθ is within what the tolerance
/// leaves open at the distance at which their curvatures part them by the tolerance ([`is_tangent_within`],
/// |Δθ| ≤ √(|Δκ| · tol / 2), at least the angular resolution).
#[derive(Clone, Copy, Debug)]
struct Departure {
    /// Where the curve leaves the vertex in the parameter plane: on a face whose two loops run along one edge (the side
    /// face of a twisted sweep on both rims of one side edge) a vertex of that edge lies at two places of the face.
    at: Vec2,
    tangent: Vec2,
    curvature: f64,
    across: f64,
}

impl Departure {
    /// The departure at the first parameter of the directed range. The tangent and curvature are oriented
    /// with the Face on the left. At a spherical pole the comparison uses a polar chart centred at the pole,
    /// with meridian distance as the radius and oriented longitude as the angle.
    ///
    /// The order of the departures at a vertex is that of a plane in which the curves leave the vertex with the face
    /// on the left of the direction of travel: the parameter plane itself, or its mirror image for a face seen mirrored
    /// in it ([`OrientedFaceRef::is_uv_mirrored`]), on which the face lies right of the direction of travel. The
    /// oriented geometry gives the tangent there negated (the face then lies left of it), which turns every curve at
    /// the vertex by a half turn: their order around the vertex stays that of the parameter plane, where the corners
    /// of the face run clockwise. Mirroring the negated tangent across the v axis gives the direction of travel
    /// mirrored across the u axis, and the curvature of the negated tangent is that of the mirrored curve.
    fn along(
        face: FaceRef<'_>,
        pcurve: &PCurve,
        (t, other): (f64, f64),
        tangent: Vec2,
        curvature: f64,
        tolerance: f64,
    ) -> Departure {
        let uv = pcurve.eval(t);
        if let Surface::Sphere(sphere) = face.surface()
            && same_parameter(uv.y.abs(), FRAC_PI_2)
        {
            // At a pole the meridians share a tangent in the parameter plane. In the tangent plane of the
            // sphere their angles are the longitudes, increasing clockwise at the south pole.
            let north = same_parameter(uv.y, FRAC_PI_2);
            let forward = north != face.is_uv_mirrored();
            let ray = |u: f64| {
                let (y, x) = sin_cos(if forward { u } else { -u });
                Vec2::new(x, y)
            };
            let tangent = ray(uv.x);
            let departure = Departure {
                at: uv,
                tangent,
                curvature: 0.0,
                across: tolerance,
            };
            return departure.resolved(tangent, t, other, |s| {
                let q = pcurve.eval(s);
                ray(q.x) * (sphere.radius() * (q.y - uv.y).abs())
            });
        }
        let unit = tangent.normalized().unwrap_or(tangent);
        let d = face.surface().derivatives(uv.x, uv.y, 1);
        // The length in space of a unit step across the tangent in the parameter plane, before mirroring.
        let step = (d.at(1, 0) * -unit.y + d.at(0, 1) * unit.x).length();
        Departure {
            at: uv,
            tangent: if face.is_uv_mirrored() {
                Vec2::new(-unit.x, unit.y)
            } else {
                unit
            },
            curvature,
            // A step of exactly zero (a pole) gives no reach across; any other gives the reach of the tolerance.
            across: match compare_exact(
                step,
                0.0,
                "a length, not negative: only zero leaves the reach undefined",
            ) {
                Ordering::Greater => tolerance / step,
                Ordering::Less | Ordering::Equal => 0.0,
            },
        }
        .resolved(tangent, t, other, |s| pcurve.eval(s) - uv)
    }

    /// How the lane `lane` of `face` leaves its start, or, `reversed`, how it leaves its end run backwards. A curve
    /// without a tangent there has no curvature to tell.
    fn of_spec(face: FaceRef<'_>, world: &World, lane: &LaneSpec, reversed: bool) -> Departure {
        let (start, end) = lane.range(world);
        let (t, other) = if reversed { (end, start) } else { (start, end) };
        let sign = if reversed { -1.0 } else { 1.0 };
        let tangent = face.spec_uv_tangent(lane, t) * sign;
        Departure::along(
            face,
            &lane.pcurve,
            (t, other),
            tangent,
            face.spec_uv_curvature(lane, t).unwrap_or(0.0) * sign,
            world.edge(lane.edge).tolerance(),
        )
    }

    /// As [`Departure::of_spec`] for a lane of the world.
    fn of_lane(lane: LaneRef<'_>, reversed: bool) -> Departure {
        let (start, end) = lane.range();
        let (t, other) = if reversed { (end, start) } else { (start, end) };
        let sign = if reversed { -1.0 } else { 1.0 };
        let tangent = lane.uv_tangent(t) * sign;
        Departure::along(
            lane.face(),
            lane.pcurve(),
            (t, other),
            tangent,
            lane.uv_curvature(t).unwrap_or(0.0) * sign,
            lane.edge().tolerance(),
        )
    }

    /// The departure with the curvature the curve shows where it leaves its tangent by the tolerance across it: twice
    /// the deviation of the chord from the tangent over the square of the chord, at the shortest chord from the vertex
    /// (halving the piece of the lane from `t` towards `other`) whose end lies at least `across` off the tangent,
    /// signed as the curvature of `tangent` (the face-left tangent in the direction of travel, before mirroring). As
    /// it is if the lane stays within `across` of its tangent (a straight lane).
    ///
    /// Where a curve touches its neighbour to a higher order than the second, its curvature at the vertex is 0 up to
    /// rounding, and the sign of that rounding tells nothing (a hole whose rim touches the tangent line of a fillet on
    /// the face it is drilled into has its intersection with the fillet leave the rim with a contact of the fourth
    /// order). Measured at the distance at which the curve
    /// leaves its tangent by the tolerance, the curvature tells the side the curve lies on where the tolerance can tell
    /// it, and for a curve of nonzero curvature it is that curvature within the change of the curvature over that
    /// distance. The distance is the one the tolerance fixes, unlike a fixed chord, which no length of the model fixes.
    ///
    /// # Cost
    /// About log₂(length of the lane / `across`) evaluations of the curve in the parameter plane.
    fn resolved(self, tangent: Vec2, t: f64, other: f64, chord_at: impl Fn(f64) -> Vec2) -> Departure {
        let Some(unit) = tangent.normalized() else {
            return self;
        };
        let without_reach = compare_exact(
            self.across,
            0.0,
            "a reach that is zero exactly where the surface gave no step, and positive otherwise",
        ) != Ordering::Greater;
        if without_reach {
            return self;
        }
        let mut fraction = 1.0;
        let mut found: Option<f64> = None;
        loop {
            // Clamped to the range: the rounding of the step must not leave it, where a curve may end.
            let s = clamp_exact(
                t + (other - t) * fraction,
                smaller_exact(
                    t,
                    other,
                    "the ends of the range of a lane, of which the smaller is its start",
                ),
                larger_exact(
                    t,
                    other,
                    "the ends of the range of a lane, of which the larger is its end",
                ),
                "a parameter and the ends of the range it is computed in, whose rounding is clamped to it",
            );
            let chord = chord_at(s);
            let length = chord.length();
            // The search halves the chord until it is shorter than the reach across: that bound ends it, and a chord
            // at it is still searched.
            let shorter = compare_exact(
                length,
                self.across,
                "a chord against the reach that ends the search: the reach is the decision, a chord at it is searched",
            ) == Ordering::Less;
            if shorter {
                break;
            }
            let deviation = unit.cross(chord);
            // The curve leaves its tangent by the tolerance across where the end of the chord lies at least the reach
            // off it: the reach is the measure itself, and an end at it has left.
            let left = compare_exact(
                deviation.abs(),
                self.across,
                "an offset against the reach of the tolerance across the tangent, which defines where the curve has \
                 left it: an offset at it has",
            ) != Ordering::Less;
            if left {
                found = Some(2.0 * deviation / (length * length));
            }
            fraction /= 2.0;
        }
        match found {
            Some(curvature) => Departure { curvature, ..self },
            None => self,
        }
    }

    /// True if the two leave along the same tangent within the tolerance (see the type and [`is_tangent_within`]).
    fn is_tangent_to(self, other: Departure) -> bool {
        is_tangent_within(
            self.tangent.angle(other.tangent),
            self.curvature - other.curvature,
            larger_exact(
                self.across,
                other.across,
                "the reaches of the tolerances of two departures, the larger of which bounds both; a tie changes nothing",
            ),
        )
    }

    /// The angle from `self` to `other` counterclockwise, in [0, 2π]. Tangent to `self` it is 0 if `other` bends at
    /// least as much to the left (it lies at the start of the corner that begins with `self`), and 2π if it bends less
    /// (it lies just before `self`, at the end of the corner that ends there).
    fn turn_to(self, other: Departure) -> f64 {
        if self.is_tangent_to(other) {
            return if other.bends_at_least(self) { 0.0 } else { TAU };
        }
        representative_from(self.tangent.angle(other.tangent), 0.0, TAU)
    }

    /// True if `x` comes before `y` counterclockwise from `self`: by their angles, and where the two are tangent, by
    /// their curvatures, the one bending less to the left first, unless they are tangent to `self` on its two sides.
    fn before(self, x: Departure, y: Departure) -> bool {
        let left = |d: Departure| d.bends_at_least(self);
        let sides = self.is_tangent_to(x) && self.is_tangent_to(y) && left(x) != left(y);
        if x.is_tangent_to(y) && !sides {
            !x.bends_at_least(y)
        } else {
            compare_exact(
                self.turn_to(x),
                self.turn_to(y),
                "angles of departures around one vertex, an order: exact, since a tolerance is not transitive",
            ) == Ordering::Less
        }
    }

    /// True if `self` bends at least as much to the left as `other`: the order of departures along one tangent by
    /// their curvatures, measured where each leaves its tangent by its tolerance ([`Departure::resolved`]). An order of
    /// the departures around a vertex, exact, since a tolerance is not transitive; departures of equal curvature are
    /// the same curve near the vertex, whose order the angles decide.
    fn bends_at_least(self, other: Departure) -> bool {
        compare_exact(
            self.curvature,
            other.curvature,
            "curvatures of departures along one tangent, an order: exact, since a tolerance is not transitive",
        ) != Ordering::Less
    }
}

/// The lane of `piece` that begins at `v` where a chain leaving `v` as `leaving` (in the parameter plane, the face on
/// its left) attaches: among the lanes that begin there at the place the chain leaves from, the only one, or the one
/// between whose beginning lane and the reversed ending lane before it the chain lies, counterclockwise from the
/// beginning lane, on the side of the face. The place is compared first, within the minimum size of the tolerance of
/// `v` ([`SurfaceEval::is_same_place`]), then the angles.
fn attachment(world: &World, piece: FaceId, v: VertexId, leaving: Departure) -> LaneId {
    let face = world.face(piece);
    let reach = MIN_FEATURE_FACTOR * world.vertex(v).tolerance();
    let candidates: Vec<LaneId> = face
        .lanes()
        .filter(|l| l.start_vertex().map(|x| x.id()) == Some(v))
        .filter(|l| face.surface().is_same_place(l.start_uv(), leaving.at, reach))
        .map(|l| l.id())
        .collect();
    if let [only] = candidates[..] {
        return only;
    }
    for &c in &candidates {
        let lane = world.lane(c);
        let out = Departure::of_lane(lane, false);
        let back = Departure::of_lane(lane.previous(), true);
        if out.before(leaving, back) {
            return c;
        }
    }
    *candidates
        .first()
        .unwrap_or_else(|| inconsistent(world, piece, "a chain attaches at a vertex of no loop"))
}

/// The planned lanes of a loop of the world from `from` to before `to`, the whole loop if they are equal.
///
/// # Preconditions
/// `from` and `to` lie in the same loop.
fn arc(world: &World, from: LaneId, to: LaneId) -> Vec<LaneSpec> {
    let mut lanes = Vec::new();
    let mut lane = world.lane(from);
    loop {
        lanes.push(lane.spec());
        lane = lane.next();
        if lane.id() == to {
            break;
        }
        assert!(
            lane.id() != from,
            "the two ends of an arc of a loop lie in the same loop"
        );
    }
    lanes
}

/// The loops of `piece` other than `except` whose middle of the first lane lies inside the region `planned` would
/// bound: they fall into the new piece. On a surface without periods, if the region lies within the box of its loop
/// (a place beyond the box is outside it, [`FaceAlgorithmsFaceRef::try_lies_within_against`]), a middle outside that
/// box is outside the region without classifying it:
/// a new hole in a plate with thousands of holes then classifies only the loops near it. If instead the region is
/// the outside of its loop (the plate around a hole cut into it), its complement, bounded by the loop run the other
/// way, lies within the box: a middle outside the box is inside the region, and one within it is inside exactly when
/// it is outside the complement.
///
/// Two answers follow from the topology of a periodic surface, without classifying (the loops of a face do not cross
/// the planned one, so each lies wholly on one side):
/// - **Band.** On a surface periodic in one direction only, a planned loop that winds around it splits it into the
///   parts beyond either end of its range in the other direction: a middle beyond that range lies on the left of the
///   loop in the parameter plane where the loop runs that way ([`bounds_from_below`]), and the left is
///   inside unless the face is seen mirrored in the parameter plane ([`OrientedFaceRef::is_uv_mirrored`]).
/// - **Disc.** A planned loop that does not wind bounds a disc or its complement; every loop that winds lies in the
///   complement. So does a probe outside every copy of the bounding box of the disc.
///   All these probes are on the same side of the planned Loop.
/// - **Closed surface.** On a surface periodic in both directions (a torus) a planned loop that winds bounds nothing
///   alone, and classifying against it depends on the copy of the parameter plane the middle lies in. It separates
///   only a face with loops that wind as well ([`World::cut_ring`]): a band between two of them, which run the
///   other way round each other. The new piece is the band between the planned loop and the one that runs against
///   it, which therefore falls into it (whatever the facing, both bound the band on their left); the other loops are
///   classified against that band, against which every copy gives the same answer. Without such loops nothing moves.
///
/// # Cost
/// A classification per loop whose middle neither the box nor the topology decides, plus one or two for the place
/// beyond the box.
fn loops_inside(
    world: &World,
    piece: FaceId,
    planned: &[LaneSpec],
    except: Option<LoopId>,
) -> Result<Vec<LoopId>, NoRing> {
    let face = world.face(piece);
    let surface = face.surface();
    let ring = LoopSpec {
        lanes: planned.to_vec(),
    };
    let degenerate = Cell::new(false);
    let against = |loops: &[LoopSpec], uv: Vec2| {
        face.try_classify_against(loops, uv).unwrap_or_else(|| {
            degenerate.set(true);
            Containment::Outside
        })
    };
    let winding = ring.winding(world, surface, face.facing());
    if matches!(surface.periods(), (Some(_), Some(_))) && winding != (0, 0) {
        return loops_inside_band(face, ring, winding, except);
    }
    // Where the place beyond the box is undecided, every path to it runs along the lanes: the loops bound no area, as
    // for a probe.
    let region = [ring];
    let reach = face.spec_uv_box(&region);
    let within_box = |loops: &[LoopSpec]| {
        face.try_lies_within_against(loops, reach).unwrap_or_else(|| {
            degenerate.set(true);
            true
        })
    };
    let bounded = within_box(&region);
    let complement = if bounded || surface.is_periodic() {
        None
    } else {
        let reversed = [region[0].reversed()];
        within_box(&reversed).then_some(reversed)
    };
    let band = |probe: Vec2| -> Option<bool> {
        let (along, turns) = match (surface.periods(), winding) {
            ((Some(_), None), (k, 0)) if k != 0 => (0, k),
            ((None, Some(_)), (0, k)) if k != 0 => (1, k),
            _ => return None,
        };
        let o = 1 - along;
        let range = Range::new(reach.min.component(o), reach.max.component(o));
        // Within the range of the loop across, up to the parameter resolution at its ends, the probe lies neither
        // above nor below it, and the classification decides.
        let above = match range.holds(probe.component(o)) {
            Placement::Beyond => true,
            Placement::Before => false,
            Placement::Within => return None,
        };
        // The planned loop, run in the parameter plane as planned, has its left above where it would bound a face
        // from below; the left is inside unless the face is seen mirrored.
        let left = above == bounds_from_below(along, turns);
        Some(left != face.is_uv_mirrored())
    };
    let mut exterior: Option<bool> = None;
    let inside = face
        .loops()
        .filter(|l| Some(l.id()) != except)
        .filter(|l| {
            let lane = l.lanes().next().expect("a loop has a lane");
            let e = lane.edge();
            let probe = lane.pcurve().eval((e.t0() + e.t1()) / 2.0);
            if bounded && !reach.contains(probe) {
                return false;
            }
            if let Some(reversed) = &complement {
                return !reach.contains(probe) || against(reversed, probe) == Containment::Outside;
            }
            if let Some(inside) = band(probe) {
                return inside;
            }
            let outside_disc = winding == (0, 0)
                && (l.winding() != (0, 0) || reach.is_finite() && !surface.region_holds(reach, probe));
            if outside_disc && let Some(inside) = exterior {
                return inside;
            }
            let place = against(&region, probe);
            let inside = place == Containment::Inside;
            if outside_disc && !matches!(place, Containment::Boundary(..)) {
                exterior = Some(inside);
            }
            inside
        })
        .map(|l| l.id())
        .collect();
    if degenerate.get() {
        Err(NoRing(piece))
    } else {
        Ok(inside)
    }
}

/// [`loops_inside`] for a planned loop `ring` that winds (`winding`) on a surface periodic in both directions: the
/// loops of `face` other than `except` that wind against it, and of those that do not wind the ones inside the band
/// it bounds with them. None if no loop winds against it: the ring does not separate the face.
///
/// # Cost
/// A classification per loop that does not wind, against the ring and the loops that wind against it.
fn loops_inside_band(
    face: FaceRef<'_>,
    ring: LoopSpec,
    winding: (i32, i32),
    except: Option<LoopId>,
) -> Result<Vec<LoopId>, NoRing> {
    // The loops of a face do not cross the ring, so those that wind run parallel to it, along or against it.
    let against = |w: (i32, i32)| w.0 * winding.0 + w.1 * winding.1 < 0;
    let others: Vec<LoopRef<'_>> = face.loops().filter(|l| Some(l.id()) != except).collect();
    let opposite: Vec<LoopRef<'_>> = others.iter().copied().filter(|l| against(l.winding())).collect();
    if opposite.is_empty() {
        return Ok(Vec::new());
    }
    let mut band = vec![ring];
    band.extend(opposite.iter().map(|l| LoopSpec {
        lanes: l.lanes().map(|lane| lane.spec()).collect(),
    }));
    let degenerate = Cell::new(false);
    let inside = others
        .iter()
        .filter(|l| {
            let w = l.winding();
            if w != (0, 0) {
                return against(w);
            }
            let lane = l.lanes().next().expect("a loop has a lane");
            let e = lane.edge();
            let probe = lane.pcurve().eval((e.t0() + e.t1()) / 2.0);
            face.try_classify_against(&band, probe).unwrap_or_else(|| {
                degenerate.set(true);
                Containment::Outside
            }) == Containment::Inside
        })
        .map(|l| l.id())
        .collect();
    if degenerate.get() {
        Err(NoRing(face.id()))
    } else {
        Ok(inside)
    }
}

/// What to insert of a net of chains that has no chain from a loop to a loop.
enum NetPart {
    /// A path from a loop to a loop through nodes of the net, inserted as one chain.
    Path(Vec<LaneSpec>, Vec<usize>),
    /// A ring of the net that touches no loop, cut as a ring.
    Ring(Vec<LaneSpec>, Vec<usize>),
    /// A path from a loop to a node where no other chain goes on, inserted as a slit.
    Slit(Vec<LaneSpec>, Vec<usize>),
    /// A path of a net that touches no loop, from a node of it to a node where no other chain goes on: inserted as a
    /// slit in a loop of its own ([`FreeNet::Slits`]).
    Free(Vec<LaneSpec>, Vec<usize>),
}

/// What a net of chains is to the caller that touches no loop of its piece and has a chain ending where no other
/// goes on: edges that lie inside the piece and bound nothing of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FreeNet {
    /// A contact, as a chain from a loop that ends inside the piece is: the path to that end becomes a slit in a
    /// loop of its own ([`World::insert_free_slit`]), and what branches off it slits of that loop. E.g. the line along
    /// which an edge of one body lies on a face of another.
    Slits,
    /// Edges that had to bound something: [`NoRing`]. E.g. the contact curves of a blend, which close around what
    /// the blend covers.
    Refused,
}

/// The next part of a net of chains that touches a loop of `piece`, where no chain alone runs from a loop to a loop:
/// from the first chain with one end on a loop, run away from it, at every node the chain that turns most to the
/// left. Reaching a loop, the path splits the piece or joins two of its loops as a chain would, and the chains that
/// remain reach loops at its nodes. Coming back to a node it passed, the part since then is a ring that touches no
/// loop (e.g. a loop hanging from a chain from the boundary). Reaching a node where no other chain goes on, the path
/// ends inside the piece and becomes a slit; the chains that branch off it reach a loop at its nodes then (e.g. an
/// intersection that touches the face along a curve ending inside it, see [`World::insert_slit`]). Empty if no chain
/// touches a loop (the net lies inside the piece, see [`leftmost_free`]). The lanes and the indices of the chains.
fn leftmost_path(world: &World, piece: FaceId, chains: &[Chain], pending: &[usize]) -> Option<NetPart> {
    let on_loop = |v: Option<VertexId>| v.is_some_and(|v| !loops_at(world, piece, v).is_empty());
    let (first, start) = pending.iter().find_map(|&c| {
        let chain = &chains[c];
        if chain.closed {
            return None;
        }
        [chain.clone(), chain.reversed()]
            .into_iter()
            .find(|candidate| on_loop(candidate.lanes[0].start_vertex(world)))
            .map(|candidate| (c, candidate))
    })?;
    let face = world.face(piece);
    let mut path: Vec<LaneSpec> = start.lanes.clone();
    let mut used = vec![first];
    // The free nodes passed, with the length of the path and the number of chains there.
    let mut passed: Vec<(VertexId, usize, usize)> = Vec::new();
    let mut current = start;
    for _ in 0..pending.len() {
        let last = &current.lanes[current.lanes.len() - 1];
        let v = last.end_vertex(world);
        if on_loop(v) {
            return Some(NetPart::Path(path, used));
        }
        let node = v.expect("a chain of a net ends at a node");
        if let Some(&(_, lanes, count)) = passed.iter().find(|(x, _, _)| *x == node) {
            return Some(NetPart::Ring(path[lanes..].to_vec(), used[count..].to_vec()));
        }
        passed.push((node, path.len(), used.len()));
        let Some((c, chain)) = leftmost_next(world, face, chains, pending, &used, last) else {
            return Some(NetPart::Slit(path, used));
        };
        path.extend(chain.lanes.iter().cloned());
        used.push(c);
        current = chain;
    }
    inconsistent(world, piece, "a path of chains from a loop reaches no loop")
}

/// Among the chains of `pending` not yet `used`, run either way, the one that leaves the end of `last` turning most
/// to the left: the last counterclockwise from the way back along `last`. Returns its index and the chain run so
/// that it leaves there; empty if no such chain leaves there.
fn leftmost_next(
    world: &World,
    face: FaceRef<'_>,
    chains: &[Chain],
    pending: &[usize],
    used: &[usize],
    last: &LaneSpec,
) -> Option<(usize, Chain)> {
    let node = last.end_vertex(world);
    let back = Departure::of_spec(face, world, last, true);
    let mut best: Option<(Departure, usize, Chain)> = None;
    for &c in pending.iter().filter(|c| !used.contains(c)) {
        for candidate in [chains[c].clone(), chains[c].reversed()] {
            let lane = &candidate.lanes[0];
            if lane.start_vertex(world) != node {
                continue;
            }
            let outgoing = Departure::of_spec(face, world, lane, false);
            if best.as_ref().is_none_or(|(b, _, _)| back.before(*b, outgoing)) {
                best = Some((outgoing, c, candidate));
            }
        }
    }
    best.map(|(_, c, chain)| (c, chain))
}

/// The next part of a net of chains that touches no loop: from the start of the first chain, at every node the chain
/// that turns most to the left, until the path comes back to a node it passed, the start or one after it; that is a
/// ring ([`NetPart::Ring`]), with the indices of the chains in it. Coming back to a later node, the chains before it
/// are no part of the ring and stay pending: e.g. a line that touches two circles of the net at their tangent points,
/// as the line along which a cylinder touches a plane runs between the circles where the cylinder meets two other
/// planes. From the line the path runs around the second circle back to its tangent point; that circle is the ring,
/// and the line joins the loops the circles become.
///
/// Reaching a node where no other chain goes on, the path lies inside the piece with both ends and bounds nothing
/// ([`NetPart::Free`]): it passed no node twice. The chains that branch off it reach a loop at its nodes once it is
/// inserted, also a ring of the net the path did not turn into, which then splits the piece from that loop back to
/// it.
fn leftmost_free(world: &World, piece: FaceId, chains: &[Chain], pending: &[usize]) -> NetPart {
    let face = world.face(piece);
    let first = &chains[pending[0]];
    let start = first.lanes[0].start_vertex(world).expect("a chain of a net has ends");
    let mut ring: Vec<LaneSpec> = first.lanes.clone();
    let mut used = vec![pending[0]];
    // The nodes passed, with the length of the path and the number of chains there.
    let mut passed: Vec<(VertexId, usize, usize)> = vec![(start, 0, 0)];
    let mut current = first.clone();
    for _ in 0..pending.len() {
        let last = &current.lanes[current.lanes.len() - 1];
        let v = last.end_vertex(world).expect("a chain of a net has ends");
        if let Some(&(_, lanes, count)) = passed.iter().find(|(x, _, _)| *x == v) {
            return NetPart::Ring(ring[lanes..].to_vec(), used[count..].to_vec());
        }
        passed.push((v, ring.len(), used.len()));
        let Some((c, chain)) = leftmost_next(world, face, chains, pending, &used, last) else {
            return NetPart::Free(ring, used);
        };
        ring.extend(chain.lanes.iter().cloned());
        used.push(c);
        current = chain;
    }
    inconsistent(world, piece, "a path of chains inside a piece neither closes nor ends")
}

/// See [`crate::OperationsWorld::imprint_face`].
pub(crate) fn imprint_face(world: &mut World, face: FaceId, edges: &[ImprintEdge]) -> Vec<FaceId> {
    try_imprint_face(world, face, edges, FreeNet::Slits)
        .unwrap_or_else(|NoRing(piece)| inconsistent(world, piece, "a net of chains in a face bounds no area"))
}

/// A net of chains in the piece of a face bounds nothing the imprint can insert: chains inside the piece whose ends
/// lie apart from each other and from its loops, for a caller that refuses them ([`FreeNet::Refused`]), or a piece
/// without area.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct NoRing(pub(crate) FaceId);

/// [`imprint_face`] for edges that need not bound anything, with what a net is that lies inside a piece and bounds
/// nothing of it (`free`): the contact of two bodies along an edge of one, or contact curves of a blend that do not
/// close around a face.
///
/// # Errors
/// [`NoRing`] for a net of chains inside a piece that has a chain ending where no other goes on, if `free` refuses
/// it; for a piece without area, against which nothing is inside or outside. The pieces inserted before it stay.
pub(crate) fn try_imprint_face(
    world: &mut World,
    face: FaceId,
    edges: &[ImprintEdge],
    free: FreeNet,
) -> Result<Vec<FaceId>, NoRing> {
    let chains = chains(world, face, edges);
    let mut pieces = vec![face];
    let mut piece_of = vec![face; chains.len()];
    let mut pending: Vec<usize> = (0..chains.len()).collect();
    while !pending.is_empty() {
        let next = pending
            .iter()
            .filter_map(|&c| insertion(world, piece_of[c], &chains[c]).map(|kind| (kind, c)))
            .min();
        let edges_of = |lanes: &[LaneSpec]| -> Vec<EdgeId> { lanes.iter().map(|l| l.edge).collect() };
        let (piece, new, inserted) = match next {
            Some((kind, c)) => {
                pending.retain(|&x| x != c);
                let piece = piece_of[c];
                (
                    piece,
                    insert(world, piece, &chains[c], kind)?,
                    edges_of(&chains[c].lanes),
                )
            }
            None => {
                let piece = piece_of[pending[0]];
                let in_piece: Vec<usize> = pending.iter().copied().filter(|&c| piece_of[c] == piece).collect();
                match leftmost_path(world, piece, &chains, &in_piece) {
                    Some(NetPart::Path(lanes, used)) => {
                        pending.retain(|c| !used.contains(c));
                        let chain = Chain { lanes, closed: false };
                        let kind = insertion(world, piece, &chain).expect("a path runs from a loop to a loop");
                        (piece, insert(world, piece, &chain, kind)?, edges_of(&chain.lanes))
                    }
                    Some(NetPart::Slit(lanes, used)) => {
                        pending.retain(|c| !used.contains(c));
                        let chain = Chain { lanes, closed: false };
                        (
                            piece,
                            insert(world, piece, &chain, Insertion::Slit)?,
                            edges_of(&chain.lanes),
                        )
                    }
                    part => match part.unwrap_or_else(|| leftmost_free(world, piece, &chains, &in_piece)) {
                        NetPart::Free(lanes, used) => {
                            if free == FreeNet::Refused {
                                return Err(NoRing(piece));
                            }
                            pending.retain(|c| !used.contains(c));
                            let lanes = attached(world, piece, &Chain { lanes, closed: false }, None).lanes;
                            let edges = edges_of(&lanes);
                            world.insert_free_slit(piece, lanes);
                            (piece, None, edges)
                        }
                        NetPart::Ring(ring, used) => {
                            pending.retain(|c| !used.contains(c));
                            let ring = attached(
                                world,
                                piece,
                                &Chain {
                                    lanes: ring,
                                    closed: true,
                                },
                                None,
                            )
                            .lanes;
                            let loops = loops_inside(world, piece, &ring, None)?;
                            let edges = edges_of(&ring);
                            (piece, world.cut_ring(piece, LoopSpec { lanes: ring }, &loops), edges)
                        }
                        NetPart::Path(..) | NetPart::Slit(..) => {
                            unreachable!("a path from a loop and a slit are inserted above")
                        }
                    },
                }
            }
        };
        match new {
            Some(new) => align_inserted(world, &inserted, &[piece, new]),
            None => align_inserted(world, &inserted, &[piece]),
        }
        if let Some(new) = new {
            pieces.push(new);
            let moved = moved_chains(
                world,
                piece,
                new,
                pending.iter().filter(|&&c| piece_of[c] == piece),
                |c| chain_probes(world, &chains[c]),
            )?;
            for c in moved {
                piece_of[c] = new;
            }
        }
    }
    for &piece in &pieces {
        align_loops(world, piece);
    }
    Ok(pieces)
}

/// The chains of `pending` (all in `piece` before it was split) that lie in the piece `new` split off it, by the
/// probes of each: those inside `new`. The two pieces share the inserted chain and part the old piece, so a probe off
/// that chain is inside `new` exactly when it is outside what is left of `piece`. A chain can touch the inserted chain
/// at a probe, which tells nothing about its side: the next probe of the chain decides. Library part 00398403 has a
/// grid of holes whose chamfers reach each other exactly, each half rim touching the next at its middle; taken as
/// lying on that side, a half rim stayed in the ring of its neighbour. A chain on the inserted chain at all its probes
/// stays where it is.
///
/// The piece with fewer Lanes supplies the classification. Both new pieces
/// partition the original bounded Face. Its actual layout includes the full
/// periods and the ends of the domain wherever the Loops leave a side open.
/// Only probes with a copy in that layout can lie inside the piece.
///
/// # Errors
/// A piece with no decision for a probe leaves the imprint unresolved.
///
/// # Cost
/// O(Lanes of both pieces) to count them, one layout, one classification per probe in it.
fn moved_chains<'a>(
    world: &World,
    piece: FaceId,
    new: FaceId,
    pending: impl Iterator<Item = &'a usize>,
    probes: impl Fn(usize) -> [Vec2; CHAIN_PROBE_FRACTIONS.len()],
) -> Result<Vec<usize>, NoRing> {
    let lanes = |f: FaceId| world.face(f).lanes().count();
    let against_new = lanes(new) <= lanes(piece);
    let face = world.face(if against_new { new } else { piece });
    let classify = |x: Vec2| face.try_classify(x).ok_or(NoRing(face.id()));
    let mut reach = None;
    let mut moved = Vec::new();
    for &c in pending {
        let region = *reach.get_or_insert_with(|| face.uv_box());
        let mut class = Containment::Outside;
        for p in probes(c) {
            class = if !region.is_finite() || face.surface().region_holds(region, p) {
                classify(p)?
            } else {
                Containment::Outside
            };
            if !matches!(class, Containment::Boundary(..)) {
                break;
            }
        }
        let moves = if against_new {
            class == Containment::Inside
        } else {
            class == Containment::Outside
        };
        if moves {
            moved.push(c);
        }
    }
    Ok(moved)
}

/// Inserts one chain into its piece with the method its kind needs; the new piece, if one arises. The chain is
/// attached first ([`attached`]): a ring where it lies, every other chain at the start of the lane it leaves from.
fn insert(world: &mut World, piece: FaceId, chain: &Chain, kind: Insertion) -> Result<Option<FaceId>, NoRing> {
    let face = world.face(piece);
    if kind == Insertion::Ring {
        let ring = attached(world, piece, chain, None).lanes;
        let loops = loops_inside(world, piece, &ring, None)?;
        return Ok(world.cut_ring(piece, LoopSpec { lanes: ring }, &loops));
    }
    if kind == Insertion::Slit {
        let first = &chain.lanes[0];
        let s = first.start_vertex(world).expect("a slit begins at a vertex of a loop");
        let at_start = attachment(world, piece, s, Departure::of_spec(face, world, first, false));
        let attached = attached(world, piece, chain, Some(world.lane(at_start).start_uv()));
        world.insert_slit(piece, at_start, attached.lanes);
        return Ok(None);
    }
    let ends = |chain: &Chain| {
        let first = &chain.lanes[0];
        let last = &chain.lanes[chain.lanes.len() - 1];
        let s = first.start_vertex(world).expect("an open chain has ends");
        let t = last.end_vertex(world).expect("an open chain has ends");
        let leaving = Departure::of_spec(face, world, first, false);
        let returning = Departure::of_spec(face, world, last, true);
        (
            attachment(world, piece, s, leaving),
            attachment(world, piece, t, returning),
            leaving,
            returning,
        )
    };
    let (mut at_start, mut at_end, leaving, returning) = ends(chain);
    let reversed;
    let mut chain = chain;
    if kind == Insertion::Split && at_start == at_end {
        // A chain from a vertex back to it: the new piece gets the chain and the whole loop, so it must lie left of
        // the chain. Its corner at the vertex runs counterclockwise from the lane that begins there to the returning
        // end of the chain, which must therefore come first; otherwise the chain runs the other way.
        let out = Departure::of_lane(world.lane(at_start), false);
        if out.before(leaving, returning) {
            reversed = chain.reversed();
            chain = &reversed;
            (at_start, at_end, _, _) = ends(chain);
        }
    }
    let attached = attached(world, piece, chain, Some(world.lane(at_start).start_uv()));
    let chain = &attached;
    Ok(match kind {
        Insertion::Join => {
            world.join_loops(piece, at_start, at_end, chain.lanes.clone());
            None
        }
        Insertion::Split => {
            let k = world.lane(at_start).r#loop().id();
            let mut planned = chain.lanes.clone();
            planned.extend(arc(world, at_end, at_start));
            let inner = loops_inside(world, piece, &planned, Some(k))?;
            Some(world.split_face(piece, at_start, at_end, chain.lanes.clone(), &inner))
        }
        Insertion::Ring | Insertion::Slit => unreachable!("rings and slits are inserted above"),
    })
}

/// Raises [`BugKind::Inconsistent`] for the face: the edges violate the preconditions of the insertion.
#[cold]
fn inconsistent(world: &World, face: FaceId, detail: &str) -> ! {
    Bug::raise(
        BugKind::Inconsistent,
        Module::Operations,
        vec![world.face(face).name().clone()],
        detail.to_string(),
    )
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Curve, Frame, Line, Plane, Surface};
    use pm_naming::{Name, Token};
    use pm_numerics::LINEAR_RESOLUTION;
    use pm_topology::{BodyId, CheckScope};

    use super::*;
    use crate::prelude::*;
    use crate::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd};

    fn member(x: f64, tol: f64) -> GroupMember {
        GroupMember {
            position: Vec3::new(x, 0.0, 0.0),
            tol,
            vertex: None,
            owner: None,
        }
    }

    #[test]
    fn departures_at_a_spherical_pole_follow_longitude_and_facing() {
        let mut world = World::new();
        let body = crate::boolean_tests::ball(&mut world, 1, Vec3::ZERO, 10.0);
        let id = world.body(body).faces().next().expect("the sphere").id();
        for facing in [Facing::Outward, Facing::Inward] {
            world.face_mut(id).set_facing(facing);
            let face = world.face(id);
            for pole in [-FRAC_PI_2, FRAC_PI_2] {
                let along = |longitude, slope| {
                    let direction = Vec2::new(slope, -pole);
                    let line = pm_geometry::Line2::new(Vec2::new(longitude, pole), direction);
                    let tangent = if face.is_uv_mirrored() { -direction } else { direction };
                    Departure::along(face, &PCurve::Line2(line), (0.0, 1.0), tangent, 0.0, LINEAR_RESOLUTION)
                };
                let forward = (pole > 0.0) == (facing == Facing::Outward);
                let start = along(0.0, 0.0);
                let next = along(FRAC_PI_2, 0.0);
                let last = along(-FRAC_PI_2, 0.0);
                assert_eq!(start.before(next, last), forward);
                assert_eq!(start.before(last, next), !forward);
                // One departure bends away from the same meridian towards increasing longitude.
                let curved = along(FRAC_PI_2, 1.0);
                assert_eq!(start.before(next, curved), forward);
            }
        }
    }

    #[test]
    fn points_within_the_sum_of_their_tolerances_are_one_group() {
        let tol = LINEAR_RESOLUTION;
        let members = [
            member(0.0, tol),
            member(1.5 * tol, tol),
            member(1.0, tol),
            member(1.0 + 5.0 * tol, tol),
        ];
        let g = PointGroups::new(&members, &[]).expect("small tolerances");
        assert_eq!(g.groups.len(), 3);
        assert_eq!(g.group_of, vec![0, 0, 1, 2]);
        assert!(
            (g.groups[0].position.x - 0.75 * tol).abs() < 1e-18,
            "the mean without a vertex"
        );
        assert!((g.groups[0].tol - 1.75 * tol).abs() < 1e-18);
        let linked = PointGroups::new(&members, &[(2, 3)]).expect("small tolerances");
        assert_eq!(linked.groups.len(), 2, "a link joins without measuring");
    }

    #[test]
    fn a_vertex_keeps_its_point_and_two_of_one_owner_are_too_small() {
        let mut world = World::new();
        let (a, b) = (
            world.add_vertex(Vec3::ZERO, None, None),
            world.add_vertex(Vec3::X, None, None),
        );
        let tol = LINEAR_RESOLUTION;
        let with = |v: VertexId, x: f64, owner: usize| GroupMember {
            vertex: Some(v),
            owner: Some(owner),
            ..member(x, tol)
        };
        let g = PointGroups::new(&[member(0.5 * tol, tol), with(a, 0.0, 1)], &[]).expect("one vertex");
        assert_eq!(g.groups[0].vertex, Some(a));
        assert_eq!(g.groups[0].position, Vec3::ZERO);
        let error = PointGroups::new(&[with(a, 0.0, 0), with(b, 0.5 * tol, 0)], &[]);
        assert_eq!(error, Err(GroupError::BelowMinimumSize(a, b)));
        let wide = PointGroups::new(&[member(0.0, MAX_LOCAL_TOL), member(MAX_LOCAL_TOL, MAX_LOCAL_TOL)], &[]);
        assert!(matches!(wide, Err(GroupError::ToleranceExceeded(..))));
    }

    /// A box of 4 × 2 × 3 from an extruded rectangle.
    fn plate(world: &mut World) -> BodyId {
        let corners = [
            Vec3::ZERO,
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(4.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let segments = (0..4)
            .map(|i| {
                let d = corners[(i + 1) % 4] - corners[i];
                ProfileSegment {
                    curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
                    t0: 0.0,
                    t1: d.length(),
                    direction: Direction::Along,
                    name: Name::numbered(None, Token::Line, i as u32 + 1),
                }
            })
            .collect();
        let profile = [ProfileLoop {
            segments,
            corners: corners.to_vec(),
        }];
        let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
        let name = |t| Name::numbered(None, t, 1);
        let sheet = world
            .planar_sheet(plane, &profile, name(Token::Region), name(Token::Body))
            .expect("valid");
        let body = world
            .extrude(
                sheet,
                Vec3::new(0.0, 0.0, 3.0),
                name(Token::Body),
                |w, cell| match cell {
                    SweepCell::Side(e, _) => w.edge(e).name().cloned(),
                    SweepCell::Cap(_, SweepEnd::Start) => Some(name(Token::Start)),
                    SweepCell::Cap(_, SweepEnd::End) => Some(name(Token::End)),
                    _ => None,
                },
            )
            .expect("a box");
        world.remove_body(sheet);
        body
    }

    /// The top of the plate, z = 3.
    fn top(world: &World, body: BodyId) -> FaceId {
        world
            .body(body)
            .faces()
            .find(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().z == 3.0)))
            .expect("the top")
            .id()
    }

    #[test]
    fn edges_split_from_the_back_keep_their_id_for_the_first_piece() {
        let mut world = World::new();
        let body = plate(&mut world);
        let edge = world
            .body(body)
            .edges()
            .find(|e| e.vertices().all(|v| v.point().y == 0.0 && v.point().z == 0.0))
            .expect("the long bottom edge")
            .id();
        let (p, q) = (
            world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None),
            world.add_vertex(Vec3::new(3.0, 0.0, 0.0), None, None),
        );
        let start = world.edge(edge).start().expect("a vertex").id();
        let splits = [
            EdgeSplit {
                edge,
                t: 3.0,
                vertex: q,
            },
            EdgeSplit {
                edge,
                t: 1.0,
                vertex: p,
            },
            EdgeSplit {
                edge,
                t: 0.0,
                vertex: start,
            },
        ];
        let pieces = world.split_edges(&splits);
        assert_eq!(pieces.len(), 1);
        assert_eq!(pieces[0].pieces.len(), 3);
        assert_eq!(pieces[0].pieces[0], edge);
        let ranges: Vec<(f64, f64)> = pieces[0]
            .pieces
            .iter()
            .map(|&e| (world.edge(e).t0(), world.edge(e).t1()))
            .collect();
        assert_eq!(ranges, vec![(0.0, 1.0), (1.0, 3.0), (3.0, 4.0)]);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn a_ring_edge_splits_first_into_a_closed_edge() {
        let mut world = World::new();
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let ring = world.add_edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None, None, None, None);
        let (a, b) = (
            world.add_vertex(Vec3::X, None, None),
            world.add_vertex(-Vec3::X, None, None),
        );
        let pieces = world.split_edges(&[
            EdgeSplit {
                edge: ring,
                t: std::f64::consts::PI,
                vertex: b,
            },
            EdgeSplit {
                edge: ring,
                t: TAU,
                vertex: a,
            },
        ]);
        let ranges: Vec<(f64, f64)> = pieces[0]
            .pieces
            .iter()
            .map(|&e| (world.edge(e).t0(), world.edge(e).t1()))
            .collect();
        assert_eq!(ranges, vec![(0.0, std::f64::consts::PI), (std::f64::consts::PI, TAU)]);
    }

    #[test]
    fn a_ring_and_a_chain_across_are_imprinted_into_a_face() {
        let mut world = World::new();
        let body = plate(&mut world);
        let face = top(&world, body);
        let Surface::Plane(plane) = world.face(face).surface().clone() else {
            panic!("a planar top");
        };
        let frame = Frame::new(Vec3::new(1.0, 1.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 0.5));
        let ring = world.add_edge(circle.clone(), 0.0, TAU, None, None, None, None);
        // A line across at x = 3 from the edge y = 0 to the edge y = 2, split into two edges at its middle.
        let edge_at = |w: &World, y: f64| {
            w.face(face)
                .lanes()
                .find(|l| l.edge().vertices().all(|v| v.point().y == y))
                .expect("a side")
                .edge()
                .id()
        };
        let (low, high) = (edge_at(&world, 0.0), edge_at(&world, 2.0));
        let (s, m, t) = (
            world.add_vertex(Vec3::new(3.0, 0.0, 3.0), None, None),
            world.add_vertex(Vec3::new(3.0, 1.0, 3.0), None, None),
            world.add_vertex(Vec3::new(3.0, 2.0, 3.0), None, None),
        );
        let t_low = world
            .edge(low)
            .curve()
            .project(Vec3::new(3.0, 0.0, 3.0), world.edge(low).t0(), world.edge(low).t1())
            .0;
        let t_high = world
            .edge(high)
            .curve()
            .project(Vec3::new(3.0, 2.0, 3.0), world.edge(high).t0(), world.edge(high).t1())
            .0;
        world.split_edges(&[
            EdgeSplit {
                edge: low,
                t: t_low,
                vertex: s,
            },
            EdgeSplit {
                edge: high,
                t: t_high,
                vertex: t,
            },
        ]);
        let line = Curve::Line(Line::new(Vec3::new(3.0, 0.0, 3.0), Vec3::Y));
        let first = world.add_edge(line.clone(), 0.0, 1.0, Some(s), Some(m), None, None);
        let second = world.add_edge(line.clone(), 1.0, 2.0, Some(m), Some(t), None, None);
        let edges = [
            ImprintEdge {
                edge: ring,
                pcurve: circle.on_plane(&plane, 0.0, TAU).0,
            },
            ImprintEdge {
                edge: second,
                pcurve: line.on_plane(&plane, 1.0, 2.0).0,
            },
            ImprintEdge {
                edge: first,
                pcurve: line.on_plane(&plane, 0.0, 1.0).0,
            },
        ];
        let pieces = world.imprint_face(face, &edges);
        assert_eq!(pieces.len(), 3, "the disk and the strip beyond x = 3");
        assert_eq!(pieces[0], face);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.body(body).outer_shell().expect("a shell").genus(), Ok(0));
        for e in [ring, first, second] {
            assert_eq!(world.edge(e).lanes().count(), 2);
        }
    }

    #[test]
    fn a_probe_on_the_inserted_chain_leaves_the_side_of_a_chain_to_its_next_probe() {
        let mut world = World::new();
        let body = plate(&mut world);
        let face = top(&world, body);
        let Surface::Plane(plane) = world.face(face).surface().clone() else {
            panic!("a planar top");
        };
        const RADIUS: f64 = 0.5;
        let centre = Vec3::new(1.0, 1.0, 3.0);
        let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, RADIUS));
        let ring = world.add_edge(circle.clone(), 0.0, TAU, None, None, None, None);
        let pieces = world.imprint_face(
            face,
            &[ImprintEdge {
                edge: ring,
                pcurve: circle.on_plane(&plane, 0.0, TAU).0,
            }],
        );
        let [outer, disc] = pieces[..] else {
            panic!("the disc and the rest of the face");
        };
        let surface = Surface::Plane(plane);
        let uv = |p: Vec3| surface.uv_of(p, Vec2::ZERO).expect("a point of the plane");
        let on_ring = uv(centre + Vec3::X * RADIUS);
        let beyond = uv(centre + Vec3::X * (RADIUS * 2.0));
        let within = uv(centre);
        let moved = |piece: FaceId, new: FaceId, probes: [Vec2; 3]| {
            moved_chains(&world, piece, new, [0].iter(), |_| probes).expect("the pieces have area")
        };
        // Whichever piece is the new one, and so whichever the probes are classified against.
        assert_eq!(
            moved(disc, outer, [on_ring, beyond, beyond]),
            vec![0],
            "beyond the ring"
        );
        assert_eq!(
            moved(outer, disc, [on_ring, beyond, beyond]),
            Vec::<usize>::new(),
            "stays beyond"
        );
        assert_eq!(
            moved(outer, disc, [on_ring, within, within]),
            vec![0],
            "within the ring"
        );
        assert_eq!(
            moved(disc, outer, [on_ring, within, within]),
            Vec::<usize>::new(),
            "stays within"
        );
        // All its probes on the chain tell nothing.
        assert_eq!(moved(disc, outer, [on_ring; 3]), Vec::<usize>::new(), "stays");
        assert_eq!(moved(outer, disc, [on_ring; 3]), Vec::<usize>::new(), "stays");
    }

    /// Straight edges between the points `points` of the top of the plate, one vertex per point and one edge per pair
    /// of `ends` in that order, as edges to imprint into `face`.
    fn lines_on_top(
        world: &mut World,
        face: FaceId,
        points: &[(f64, f64)],
        ends: &[(usize, usize)],
    ) -> Vec<ImprintEdge> {
        let Surface::Plane(plane) = world.face(face).surface().clone() else {
            panic!("a planar top");
        };
        let vertices: Vec<VertexId> = points
            .iter()
            .map(|&(x, y)| world.add_vertex(Vec3::new(x, y, 3.0), None, None))
            .collect();
        ends.iter()
            .map(|&(a, b)| {
                let (p, q) = (world.vertex(vertices[a]).point(), world.vertex(vertices[b]).point());
                let line = Curve::Line(Line::new(p, (q - p).normalized().expect("apart")));
                let edge = world.add_edge(
                    line.clone(),
                    0.0,
                    p.dist(q),
                    Some(vertices[a]),
                    Some(vertices[b]),
                    None,
                    None,
                );
                ImprintEdge {
                    edge,
                    pcurve: line.on_plane(&plane, 0.0, p.dist(q)).0,
                }
            })
            .collect()
    }

    /// The loop of the face in which both lanes of the edge lie; a bug of the test if it is no slit.
    fn slit_loop(world: &World, edge: EdgeId) -> LoopId {
        assert!(world.edge(edge).is_slit(), "{edge:?} is a slit");
        world.edge(edge).lanes().next().expect("a lane").r#loop().id()
    }

    #[test]
    fn chains_that_lie_inside_a_face_are_imprinted_as_slits_in_a_loop_of_their_own() {
        let mut world = World::new();
        let body = plate(&mut world);
        let face = top(&world, body);
        // A line with both ends inside the top, and beside it a tree: a path of two edges with a branch at its middle.
        let points = [(0.5, 0.5), (0.5, 1.5), (1.5, 1.0), (2.5, 1.0), (3.5, 1.0), (2.5, 1.5)];
        let edges = lines_on_top(&mut world, face, &points, &[(0, 1), (2, 3), (3, 4), (3, 5)]);
        let pieces = world.imprint_face(face, &edges);
        assert_eq!(pieces, vec![face], "slits split nothing");
        assert_eq!(world.face(face).loops().count(), 3, "the rim, the line and the tree");
        for e in &edges {
            let faces: Vec<FaceId> = world.edge(e.edge).faces().map(|f| f.id()).collect();
            assert_eq!(faces, vec![face, face], "both sides of every edge in the face");
        }
        let line = slit_loop(&world, edges[0].edge);
        let tree = slit_loop(&world, edges[1].edge);
        assert_ne!(line, tree, "two nets, two loops");
        assert_eq!(world.r#loop(line).lanes().count(), 2, "out and back");
        assert_eq!(slit_loop(&world, edges[2].edge), tree);
        assert_eq!(
            slit_loop(&world, edges[3].edge),
            tree,
            "the branch hangs on the loop of its path"
        );
        assert_eq!(
            world.r#loop(tree).lanes().count(),
            6,
            "each of its three edges out and back"
        );
        let rim: Vec<LoopId> = world
            .face(face)
            .loops()
            .map(|l| l.id())
            .filter(|&l| l != line && l != tree)
            .collect();
        assert_eq!(rim.len(), 1);
        assert_eq!(world.r#loop(rim[0]).lanes().count(), 4, "the rim stays as it was");
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.body(body).outer_shell().expect("a shell").genus(), Ok(0));
        // A point beside the slits is inside the face, whichever side of them it lies on.
        let f = world.face(face);
        for (x, y) in [(0.4, 1.0), (0.6, 1.0), (2.0, 0.9), (2.0, 1.1), (2.6, 1.2)] {
            let uv = f.surface().project(Vec3::new(x, y, 3.0), f.uv_box()).0;
            assert_eq!(f.classify(uv), Containment::Inside, "({x}, {y})");
        }
    }

    /// A ring with a tail, inside the top of the plate and touching none of its sides, whichever of them comes first:
    /// the ring is cut out as a piece of its own, and the tail is a slit of the hole it leaves.
    #[test]
    fn a_ring_with_a_tail_inside_a_face_is_cut_out_whichever_of_them_comes_first() {
        // The triangle (1.5, 1), (2.5, 0.5), (2.5, 1.5) and a tail from its corner at (1.5, 1) to (0.5, 1).
        let points = [(1.5, 1.0), (0.5, 1.0), (2.5, 0.5), (2.5, 1.5)];
        let tail = (0, 1);
        let ring = [(0, 2), (2, 3), (3, 0)];
        for tail_first in [true, false] {
            let mut world = World::new();
            let body = plate(&mut world);
            let face = top(&world, body);
            let ends: Vec<(usize, usize)> = if tail_first {
                std::iter::once(tail).chain(ring).collect()
            } else {
                ring.into_iter().chain(std::iter::once(tail)).collect()
            };
            let edges = lines_on_top(&mut world, face, &points, &ends);
            let (tail_edge, ring_edges): (EdgeId, Vec<EdgeId>) = if tail_first {
                (edges[0].edge, edges[1..].iter().map(|e| e.edge).collect())
            } else {
                (edges[3].edge, edges[..3].iter().map(|e| e.edge).collect())
            };
            let pieces = world.imprint_face(face, &edges);
            assert_eq!(
                pieces.len(),
                2,
                "the triangle and the top around it, tail first: {tail_first}"
            );
            let triangle = *pieces
                .iter()
                .find(|&&f| world.face(f).lanes().count() == 3)
                .expect("the triangle");
            let around = *pieces.iter().find(|&&f| f != triangle).expect("the top around it");
            assert_eq!(world.face(triangle).loops().count(), 1);
            assert_eq!(
                world.face(around).loops().count(),
                2,
                "the rim and the hole with its tail"
            );
            let hole = slit_loop(&world, tail_edge);
            assert_eq!(world.r#loop(hole).face().id(), around);
            assert_eq!(
                world.r#loop(hole).lanes().count(),
                5,
                "the three sides of the triangle and the tail out and back"
            );
            for &e in &ring_edges {
                let mut faces: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
                faces.sort_unstable();
                let mut both = vec![triangle, around];
                both.sort_unstable();
                assert_eq!(faces, both, "a side of the triangle between the two pieces");
            }
            assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
            assert_eq!(world.body(body).outer_shell().expect("a shell").genus(), Ok(0));
            let inside = |f: FaceId, x: f64, y: f64| {
                let f = world.face(f);
                f.classify(f.surface().project(Vec3::new(x, y, 3.0), f.uv_box()).0) == Containment::Inside
            };
            assert!(inside(triangle, 2.2, 1.0) && !inside(around, 2.2, 1.0));
            assert!(inside(around, 1.0, 1.1) && inside(around, 1.0, 0.9) && !inside(triangle, 1.0, 1.1));
        }
    }

    /// A caller whose edges had to bound something gets a net inside a face back as one that closes no ring; with a
    /// ring in the net the ring is cut, and only the chain that hangs on nothing is refused.
    #[test]
    fn a_net_inside_a_face_that_bounds_nothing_is_refused_where_the_caller_says_so() {
        let mut world = World::new();
        let body = plate(&mut world);
        let face = top(&world, body);
        let edges = lines_on_top(&mut world, face, &[(1.0, 1.0), (3.0, 1.0)], &[(0, 1)]);
        let before = world.face(face).lanes().count();
        assert_eq!(
            try_imprint_face(&mut world, face, &edges, FreeNet::Refused),
            Err(NoRing(face))
        );
        assert_eq!(world.face(face).lanes().count(), before, "nothing was inserted");
        assert_eq!(world.edge(edges[0].edge).lanes().count(), 0);
        assert_eq!(
            try_imprint_face(&mut world, face, &edges, FreeNet::Slits),
            Ok(vec![face]),
            "the same edges as a contact"
        );
        assert!(world.edge(edges[0].edge).is_slit());
    }

    #[test]
    fn chains_that_end_inside_a_face_are_imprinted_as_slits() {
        let mut world = World::new();
        let body = plate(&mut world);
        let face = top(&world, body);
        let Surface::Plane(plane) = world.face(face).surface().clone() else {
            panic!("a planar top");
        };
        // A spur from the edge y = 2 at x = 1, and a tree from the edge y = 0 at x = 3: a chain to a node with two
        // branches that end inside the face.
        let edge_at = |w: &World, y: f64| {
            w.face(face)
                .lanes()
                .find(|l| l.edge().vertices().all(|v| v.point().y == y))
                .expect("a side")
                .edge()
                .id()
        };
        let mut splits = Vec::new();
        let mut on_rim = Vec::new();
        for (y, x) in [(2.0, 1.0), (0.0, 3.0)] {
            let edge = edge_at(&world, y);
            let p = Vec3::new(x, y, 3.0);
            let vertex = world.add_vertex(p, None, None);
            let e = world.edge(edge);
            let t = e.curve().project(p, e.t0(), e.t1()).0;
            splits.push(EdgeSplit { edge, t, vertex });
            on_rim.push(vertex);
        }
        world.split_edges(&splits);
        let point = |w: &mut World, x: f64, y: f64| w.add_vertex(Vec3::new(x, y, 3.0), None, None);
        let (spur_end, node) = (point(&mut world, 1.0, 1.0), point(&mut world, 3.0, 1.0));
        let (left, right) = (point(&mut world, 2.5, 1.5), point(&mut world, 3.5, 1.5));
        let mut edges = Vec::new();
        for (a, b) in [(on_rim[0], spur_end), (on_rim[1], node), (node, left), (node, right)] {
            let (p, q) = (world.vertex(a).point(), world.vertex(b).point());
            let line = Curve::Line(Line::new(p, (q - p).normalized().expect("apart")));
            let edge = world.add_edge(line.clone(), 0.0, p.dist(q), Some(a), Some(b), None, None);
            edges.push(ImprintEdge {
                edge,
                pcurve: line.on_plane(&plane, 0.0, p.dist(q)).0,
            });
        }
        let pieces = world.imprint_face(face, &edges);
        assert_eq!(pieces, vec![face], "slits split nothing");
        assert_eq!(world.face(face).loops().count(), 1);
        for e in &edges {
            let faces: Vec<FaceId> = world.edge(e.edge).faces().map(|f| f.id()).collect();
            assert_eq!(faces, vec![face, face], "both sides of every edge in the face");
        }
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(world.body(body).outer_shell().expect("a shell").genus(), Ok(0));
        // With the face on its left, the loop comes up the chain from the rim, runs round the branch on the left,
        // then round the one on the right, and goes back down.
        let order: Vec<(EdgeId, Direction)> = world
            .face(face)
            .lanes()
            .map(|l| (l.edge().id(), l.direction()))
            .collect();
        let (stem, to_left, to_right) = (edges[1].edge, edges[2].edge, edges[3].edge);
        let up = order
            .iter()
            .position(|&lane| lane == (stem, Direction::Along))
            .expect("the chain from the rim");
        let round: Vec<(EdgeId, Direction)> = (0..6).map(|k| order[(up + k) % order.len()]).collect();
        assert_eq!(
            round,
            vec![
                (stem, Direction::Along),
                (to_left, Direction::Along),
                (to_left, Direction::Against),
                (to_right, Direction::Along),
                (to_right, Direction::Against),
                (stem, Direction::Against),
            ]
        );
    }

    /// Imprints into the cap of the plate at height `z` a square hole from (1, 0.5) to (3, 1.5), then two chains from
    /// its corner (1, 0.5) to the boundary, down to (1, 0) and left to (0, 0.5); the piece of the two with fewer lanes,
    /// which is the corner they cut off.
    fn corner_under_a_hole(world: &mut World, body: BodyId, z: f64) -> FaceId {
        let face = world
            .body(body)
            .faces()
            .find(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().z == z)))
            .expect("a cap")
            .id();
        let Surface::Plane(plane) = world.face(face).surface().clone() else {
            panic!("a planar cap");
        };
        let point = |x: f64, y: f64| Vec3::new(x, y, z);
        let line = |w: &mut World, a: VertexId, b: VertexId| {
            let (p, q) = (w.vertex(a).point(), w.vertex(b).point());
            let curve = Curve::Line(Line::new(p, (q - p).normalized().expect("apart")));
            let edge = w.add_edge(curve.clone(), 0.0, p.dist(q), Some(a), Some(b), None, None);
            ImprintEdge {
                edge,
                pcurve: curve.on_plane(&plane, 0.0, p.dist(q)).0,
            }
        };
        let corners = [(1.0, 0.5), (3.0, 0.5), (3.0, 1.5), (1.0, 1.5)].map(|(x, y)| point(x, y));
        let hole: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
        let square: Vec<ImprintEdge> = (0..4).map(|i| line(world, hole[i], hole[(i + 1) % 4])).collect();
        let pieces = world.imprint_face(face, &square);
        assert_eq!(pieces.len(), 2, "the square and the cap with the hole");
        let face = *pieces
            .iter()
            .find(|&&f| world.face(f).loops().count() == 2)
            .expect("the cap with the hole");
        let mut splits = Vec::new();
        let mut on_rim = Vec::new();
        for p in [point(1.0, 0.0), point(0.0, 0.5)] {
            let edge = world
                .face(face)
                .edges()
                .find(|e| e.curve().project(p, e.t0(), e.t1()).1 < LINEAR_RESOLUTION)
                .expect("a side through the point")
                .id();
            let vertex = world.add_vertex(p, None, None);
            let e = world.edge(edge);
            let t = e.curve().project(p, e.t0(), e.t1()).0;
            splits.push(EdgeSplit { edge, t, vertex });
            on_rim.push(vertex);
        }
        world.split_edges(&splits);
        let chains = [line(world, on_rim[0], hole[0]), line(world, on_rim[1], hole[0])];
        let pieces = world.imprint_face(face, &chains);
        assert_eq!(pieces.len(), 2, "the corner and the rest of the cap");
        for chain in &chains {
            let mut faces: Vec<FaceId> = world.edge(chain.edge).faces().map(|f| f.id()).collect();
            faces.sort_unstable();
            assert_eq!(
                faces,
                vec![pieces[0], pieces[1]],
                "a chain between the two pieces, no slit"
            );
        }
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        *pieces
            .iter()
            .min_by_key(|&&f| world.face(f).lanes().count())
            .expect("two pieces")
    }

    #[test]
    fn chains_from_a_corner_of_a_hole_cut_off_the_corner_of_either_cap() {
        // The chains attach at the corner of the hole that the first one joined to the boundary, which the loop then
        // passes twice. The bottom is seen mirrored in its parameter plane, the top is not: the corner pieces are the
        // same.
        let mut world = World::new();
        let body = plate(&mut world);
        let mut mirrored = Vec::new();
        for z in [3.0, 0.0] {
            let corner = corner_under_a_hole(&mut world, body, z);
            let face = world.face(corner);
            mirrored.push(face.is_uv_mirrored());
            assert_eq!(face.lanes().count(), 4, "the corner is a rectangle");
            for lane in face.lanes() {
                let p = lane.start_vertex().expect("a corner").point();
                assert!(p.x <= 1.0 && p.y <= 0.5, "{p:?} lies in the corner");
            }
        }
        assert_eq!(mirrored, vec![false, true]);
    }

    #[test]
    fn a_chain_from_a_corner_back_to_it_cuts_off_the_region_it_encloses_on_both_sides_of_a_plate() {
        // The triangle (0, 0), (1, 0.5), (0.5, 1) hanging at the corner (0, 0) of the top and of the bottom of the
        // plate: a chain from a vertex of the loop back to it. The bottom faces down, its (u, v) are mirrored: the
        // same split as on the top, the triangle a piece of its own with its middle inside and the rest outside it.
        for z in [3.0, 0.0] {
            let mut world = World::new();
            let body = plate(&mut world);
            let face = world
                .body(body)
                .faces()
                .find(|f| f.lanes().all(|l| l.start_vertex().is_some_and(|v| v.point().z == z)))
                .expect("a cap")
                .id();
            assert_eq!(world.face(face).is_uv_mirrored(), z == 0.0, "the bottom faces down");
            let Surface::Plane(plane) = world.face(face).surface().clone() else {
                panic!("a planar cap");
            };
            let corner = world
                .face(face)
                .lanes()
                .filter_map(|l| l.start_vertex())
                .find(|v| v.point() == Vec3::new(0.0, 0.0, z))
                .expect("the corner")
                .id();
            let (p, q) = (
                world.add_vertex(Vec3::new(1.0, 0.5, z), None, None),
                world.add_vertex(Vec3::new(0.5, 1.0, z), None, None),
            );
            let mut edges = Vec::new();
            for (a, b) in [(corner, p), (p, q), (q, corner)] {
                let (x, y) = (world.vertex(a).point(), world.vertex(b).point());
                let line = Curve::Line(Line::new(x, (y - x).normalized().expect("apart")));
                let edge = world.add_edge(line.clone(), 0.0, x.dist(y), Some(a), Some(b), None, None);
                edges.push(ImprintEdge {
                    edge,
                    pcurve: line.on_plane(&plane, 0.0, x.dist(y)).0,
                });
            }
            let pieces = world.imprint_face(face, &edges);
            assert_eq!(pieces.len(), 2, "z = {z}");
            assert_eq!(world.check_topology(CheckScope::Operation), vec![], "z = {z}");
            let middle = Surface::Plane(plane)
                .uv_of(Vec3::new(0.5, 0.5, z), Vec2::ZERO)
                .expect("a plane is analytic");
            let triangle = pieces
                .iter()
                .copied()
                .find(|&f| world.face(f).lanes().count() == 3)
                .expect("the triangle");
            for &f in &pieces {
                let expected = if f == triangle {
                    Containment::Inside
                } else {
                    Containment::Outside
                };
                assert_eq!(world.face(f).classify(middle), expected, "z = {z}, piece {f:?}");
            }
        }
    }

    /// A cylinder of radius 2 about z from z = 0 to 3: its mantle, with the loops of the bottom and of the top.
    fn column(world: &mut World) -> FaceId {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let profile = [ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, 2.0)),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: vec![],
        }];
        let plane = Plane::new(frame);
        let name = |t| Name::numbered(None, t, 1);
        let sheet = world
            .planar_sheet(plane, &profile, name(Token::Region), name(Token::Body))
            .expect("valid");
        let body = world
            .extrude(
                sheet,
                Vec3::new(0.0, 0.0, 3.0),
                name(Token::Body),
                |w, cell| match cell {
                    SweepCell::Side(e, _) => w.edge(e).name().cloned(),
                    SweepCell::Cap(_, SweepEnd::Start) => Some(name(Token::Start)),
                    SweepCell::Cap(_, SweepEnd::End) => Some(name(Token::End)),
                    _ => None,
                },
            )
            .expect("a cylinder");
        world.remove_body(sheet);
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the mantle")
            .id()
    }

    /// The loops of `face` whose middle of the first lane the classification puts inside `region`: what
    /// [`loops_inside`] decides, without its shortcuts.
    fn classified(world: &World, face: FaceId, region: &[LoopSpec]) -> Vec<LoopId> {
        let face = world.face(face);
        face.loops()
            .filter(|l| {
                let lane = l.lanes().next().expect("a lane");
                let e = lane.edge();
                let probe = lane.pcurve().eval((e.t0() + e.t1()) / 2.0);
                face.try_classify_against(region, probe) == Some(Containment::Inside)
            })
            .map(|l| l.id())
            .collect()
    }

    #[test]
    fn a_band_decides_the_loops_inside_as_the_classification() {
        // A ring around the mantle at mid height, planned in both directions, its curve in the parameter plane a whole
        // period off: the loop of the top or that of the bottom lies on its left, as the classification says.
        let mut world = World::new();
        let mantle = column(&mut world);
        let Surface::Cylinder(cylinder) = world.face(mantle).surface().clone() else {
            unreachable!("the mantle is a cylinder");
        };
        let f = cylinder.frame();
        let height = 1.5;
        let ring_frame = Frame::from_axes(f.origin() + f.z() * height, f.x(), f.y(), f.z());
        let ring = world.add_edge(
            Curve::Circle(Circle::new(ring_frame, cylinder.radius())),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        );
        let mut inside_loops = Vec::new();
        for (direction, turns) in [(Direction::Along, 1), (Direction::Against, -1)] {
            let planned = [LaneSpec {
                edge: ring,
                direction,
                pcurve: PCurve::Line2(pm_geometry::Line2::new(Vec2::new(TAU, height), Vec2::new(1.0, 0.0))),
            }];
            let region = [LoopSpec {
                lanes: planned.to_vec(),
            }];
            let face = world.face(mantle);
            assert_eq!(region[0].winding(&world, face.surface(), face.facing()), (turns, 0));
            let inside =
                loops_inside(&world, mantle, &planned, None).expect("the probes of a mantle are not degenerate");
            assert_eq!(inside, classified(&world, mantle, &region));
            assert_eq!(inside.len(), 1, "one of the two ends lies on the left");
            inside_loops.push(inside[0]);
        }
        assert_ne!(
            inside_loops[0], inside_loops[1],
            "the other direction has the other end on its left"
        );
    }

    /// A disc on a cylinder, described in the parameter plane at mid-height.
    fn disc(world: &mut World, mantle: FaceId, longitude: f64, radius: f64) -> ImprintEdge {
        let surface = world.face(mantle).surface().clone();
        let around = pm_geometry::Frame2::new(Vec2::new(longitude, 1.5), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(around, radius));
        let curve = Curve::Surface(std::sync::Arc::new(pm_geometry::SurfaceCurve::new(
            surface,
            pcurve.clone(),
        )));
        let edge = world.add_edge(curve, 0.0, TAU, None, None, None, None);
        ImprintEdge { edge, pcurve }
    }

    #[test]
    fn disjoint_and_nested_rims_are_assigned_as_by_classification_in_every_turn() {
        let mut world = World::new();
        let mantle = column(&mut world);
        let holes = [0.0, 2.0, 4.0].map(|u| disc(&mut world, mantle, u, 0.25));
        let pieces = world.imprint_face(mantle, &holes);
        let rest = pieces
            .iter()
            .copied()
            .find(|&f| world.face(f).loops().count() == 5)
            .unwrap();
        let centre = Vec2::new(0.0, 1.5);
        let hole = pieces
            .iter()
            .copied()
            .find(|&f| world.face(f).classify(centre) == Containment::Inside)
            .unwrap();
        for shift in [-TAU, 0.0, TAU] {
            let outer = disc(&mut world, rest, shift, 0.5);
            for direction in [Direction::Along, Direction::Against] {
                let lanes = vec![LaneSpec {
                    edge: outer.edge,
                    direction,
                    pcurve: outer.pcurve.clone(),
                }];
                let kept = loops_inside(&world, rest, &lanes, None).unwrap();
                assert_eq!(kept, classified(&world, rest, &[LoopSpec { lanes }]));
                assert!(kept.len() == 1 || kept.len() == 4);
            }
            let probes = [0.0, 0.125, -0.125, 0.375, -0.375, 1.0].map(|u| Vec2::new(u + shift, centre.y));
            let indices: Vec<_> = (0..probes.len()).collect();
            for (a, b) in [(rest, hole), (hole, rest)] {
                let moved = moved_chains(&world, a, b, indices.iter(), |i| {
                    [probes[i]; CHAIN_PROBE_FRACTIONS.len()]
                })
                .unwrap();
                let expected: Vec<_> = indices
                    .iter()
                    .copied()
                    .filter(|&i| world.face(b).classify(probes[i]) == Containment::Inside)
                    .collect();
                assert_eq!(moved, expected);
            }
        }
    }

    #[test]
    fn every_winding_loop_lies_on_the_side_of_a_disc_the_classification_gives() {
        // A circle in the parameter plane of the mantle bounds a disc on its left, run the other way the rest of the
        // mantle: both ends lie outside the disc, inside the rest.
        let mut world = World::new();
        let mantle = column(&mut world);
        let surface = world.face(mantle).surface().clone();
        let ImprintEdge { edge, pcurve } = disc(&mut world, mantle, 1.0, 0.5);
        for (direction, expected) in [(Direction::Along, 0), (Direction::Against, 2)] {
            let planned = [LaneSpec {
                edge,
                direction,
                pcurve: pcurve.clone(),
            }];
            let region = [LoopSpec {
                lanes: planned.to_vec(),
            }];
            assert_eq!(region[0].winding(&world, &surface, world.face(mantle).facing()), (0, 0));
            let inside =
                loops_inside(&world, mantle, &planned, None).expect("the probes of a mantle are not degenerate");
            assert_eq!(inside, classified(&world, mantle, &region));
            assert_eq!(inside.len(), expected);
        }
    }

    /// A circle of radius 1 about (3, 0, 0) in the ground plane revolved about the y axis by 5 rad: the face on the
    /// torus, a band between the two rim circles, each a loop of one ring edge.
    fn torus_band(world: &mut World) -> FaceId {
        let frame = Frame::new(Vec3::new(3.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let profile = [ProfileLoop {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, 1.0)),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: vec![],
        }];
        let name = |t| Name::numbered(None, t, 1);
        let sheet = world
            .planar_sheet(Plane::new(frame), &profile, name(Token::Region), name(Token::Body))
            .expect("valid");
        let body = world
            .revolve(
                sheet,
                &Line::new(Vec3::ZERO, Vec3::Y),
                5.0,
                name(Token::Body),
                |w, cell| match cell {
                    SweepCell::Side(e, _) => w.edge(e).name().cloned(),
                    SweepCell::Cap(_, SweepEnd::Start) => Some(name(Token::Start)),
                    SweepCell::Cap(_, SweepEnd::End) => Some(name(Token::End)),
                    _ => None,
                },
            )
            .expect("a piece of a torus");
        world.remove_body(sheet);
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Torus(_)))
            .expect("the band")
            .id()
    }

    /// Splits the ring edge of the rim loop `rim` of `face` where the parameter plane has (u, v) = (`u`, `v` ∓ 1/2)
    /// and returns an edge on the surface from one place to the other: half a circle in (u, v), bulging into the face
    /// along u by `into` · 1/2, run from v − 1/2 to v + 1/2 or, with `up` false, the other way.
    fn chain_at_rim(world: &mut World, face: FaceId, rim: LoopId, u: f64, v: f64, into: f64, up: bool) -> ImprintEdge {
        let surface = world.face(face).surface().clone();
        let ring = world.r#loop(rim).lanes().next().expect("a rim lane").edge().id();
        let half = 0.5;
        let flip = if up { 1.0 } else { -1.0 };
        let around = pm_geometry::Frame2::new(Vec2::new(u, v), Vec2::new(into, 0.0), Vec2::new(0.0, flip));
        let pcurve = PCurve::Circle2(pm_geometry::Circle2::new(around, half));
        let (t0, t1) = (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2);
        let ends = [t0, t1].map(|t| {
            let uv = pcurve.eval(t);
            let p = surface.eval(uv.x, uv.y);
            let vertex = world.add_vertex(p, None, None);
            let e = world.edge(ring);
            let (at, _) = e.curve().project(p, e.t0(), e.t1());
            (vertex, at)
        });
        world.split_edges(&ends.map(|(vertex, t)| EdgeSplit { edge: ring, t, vertex }));
        let curve = Curve::Surface(std::sync::Arc::new(pm_geometry::SurfaceCurve::new(
            surface,
            pcurve.clone(),
        )));
        let edge = world.add_edge(curve, t0, t1, Some(ends[0].0), Some(ends[1].0), None, None);
        ImprintEdge { edge, pcurve }
    }

    #[test]
    fn a_band_on_a_torus_keeps_both_rims_when_a_pocket_and_a_lens_are_cut_off_them() {
        // A pocket cut off one rim of the band, then a lens off the other: the band between them keeps what is left of
        // both rims, each piece cut off keeps its arc of its rim. Inserted one after the other, the rim that lost the
        // pocket still winds once around the tube, and the lens must leave it with the band, whichever way the chains
        // run. Read from the ends of the curves of an unaligned rim it did not wind, and the band took no rim along.
        for up in [true, false] {
            let mut world = World::new();
            let face = torus_band(&mut world);
            let rims: Vec<(LoopId, f64)> = world
                .face(face)
                .loops()
                .map(|l| (l.id(), l.lanes().next().expect("a lane").start_uv().x))
                .collect();
            assert_eq!(rims.len(), 2, "a band between two rims");
            let ((first, u0), (second, u1)) = (rims[0], rims[1]);
            let into = (u1 - u0).signum();
            let pocket = chain_at_rim(&mut world, face, first, u0, 1.0, into, up);
            let lens = chain_at_rim(&mut world, face, second, u1, 1.0, -into, !up);
            let pieces = world.imprint_face(face, &[pocket, lens]);
            assert_eq!(world.check_topology(CheckScope::Operation), vec![], "up = {up}");
            assert_eq!(pieces.len(), 3, "up = {up}");
            let windings: Vec<Vec<(i32, i32)>> = pieces
                .iter()
                .map(|&f| world.face(f).loops().map(|l| l.winding()).collect())
                .collect();
            let band: Vec<FaceId> = pieces
                .iter()
                .zip(&windings)
                .filter(|(_, w)| w.len() == 2 && w.iter().all(|&w| w != (0, 0)))
                .map(|(&f, _)| f)
                .collect();
            assert_eq!(
                band.len(),
                1,
                "up = {up}: one band with both rims, windings {windings:?}"
            );
            let others = windings.iter().filter(|w| w.as_slice() == [(0, 0)]).count();
            assert_eq!(
                others, 2,
                "up = {up}: two discs cut off the rims, windings {windings:?}"
            );
            let middle = Vec2::new((u0 + u1) / 2.0, 1.0);
            assert_eq!(world.face(band[0]).classify(middle), Containment::Inside, "up = {up}");
        }
    }
}
