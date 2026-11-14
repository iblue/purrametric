//! Joining, the last phase of the arrangement, after the operation has removed the faces it drops: every pair of an
//! edge and its counterpart ([`EdgePair`]) of which both sides still have lanes, two together, becomes one edge: first
//! the vertices at its ends, then the edges, the edge of the first participant surviving. A pair that would get more
//! than two lanes stays apart, and so do groups at which no joined edge ends; whether such a touch is allowed, the
//! operation decides by the bodies the sides end in. Of a pair, the first participant is the one of `edges[0]`, the
//! one with the smaller index (in a boolean, the target), the second the other.
//!
//! **Touching pieces.** Where four faces meet along a pair, two of each participant, the lanes of each participant
//! bound a wedge of material only if the pieces touch from outside, as two cubes united along a common edge; where a
//! subtraction leaves two pieces touching along an edge of the tool, each participant's edge holds a face of either
//! piece, and joined by participant the pieces would hang together. Such a pair is paired anew by the wedges of
//! material around the line ([`paired_by_participant`]): each lane of the first participant with the lane of the
//! second that bounds the same wedge, on two edges side by side ([`pair_anew`]). Then every vertex where the
//! participants were joined that has more than one fan of faces around it gets a vertex per fan
//! ([`separate_fans`]), so that regrouping the shells parts the pieces.
//!
//! Decision: pairs that would get more than two lanes stay apart, and two solids that touch are two bodies; but
//! left as they are, such pairs keep the pieces of a subtraction together through the edges of each participant.
//! Pairing by the material is what makes them two bodies. Rejected: one body with two shells, where the first shell of
//! a body is its outer one and every further one a cavity; deciding by the operation alone, which does not know
//! whether the participant's own pairing bounds material (a union of two touching solids) or empty space (a
//! subtraction leaving two pieces); and exchanging lanes between the two edges of the pair, which would need curves in
//! the parameter plane of the faces of the first participant on the curve of the edge of the second, which the table
//! does not compute: detached onto a copy of its own edge ([`World::detach_lane`]), every lane of the first
//! participant stays on its curve, and the lanes of the second get the curves that joining gives them anyway.
//!
//! Last, the operation removes every slit among the cut edges ([`remove_slits`]): a cut edge with the same face on
//! both sides, because its chain ends inside the face (the end of a cylinder that touches a column of equal radius
//! along a line from its rim to its middle) or bridges two loops of the face, while the faces of the other
//! participant at it are gone. Such an edge separates nothing; left in place, the same shape would have a different
//! topology depending on how it was built, and a blend could not round it.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, classify, compare_with_tolerance, larger_tolerance, largest_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, LaneId, LaneRef, VertexId, World};

use crate::arrangement::stamp::{EdgePair, Stamped};
use crate::arrangement::{ArrangementError, inconsistent};
use crate::imprint::align_loops;

/// What joining leaves for the checks of the operation.
///
/// Invariant: the edges of `apart` and `anew` and the vertices of `at` existed when [`join`] returned. Established by
/// [`join`].
#[derive(Clone, Debug)]
pub(crate) struct Joined {
    /// The pairs of edges whose sides stay apart: the pairs that would get more than two lanes, and the two edges of
    /// every pair paired anew. Whether their sides may end in one body, the operation decides.
    pub(crate) apart: Vec<[EdgeId; 2]>,
    /// The kept vertices at the ends of the joined pairs and of the pairs paired anew, where the faces of both
    /// participants now meet.
    pub(crate) at: BTreeSet<VertexId>,
    /// The second edge of every pair paired anew.
    pub(crate) anew: Vec<EdgeId>,
}

/// Joins every pair whose sides survive with two lanes together: the vertices at its ends (the first participant's
/// kept, the tolerance enclosing both points), then the edges. A pair whose sides keep two lanes each is paired anew by
/// the wedges of material where the lanes of each participant bound empty space ([`paired_by_participant`],
/// [`pair_anew`]); otherwise, and where the wedges cannot be told apart, it stays apart.
///
/// A lane that moves to the kept edge with a new curve in the parameter plane gets the representation its pair was
/// computed in, which on a periodic surface may lie a period away from where its neighbours in the loop continue; the
/// loops of the faces of such lanes are aligned again after all joins ([`align_loops`]). Decision (the moved lanes
/// kept the curves of the pair as they were, and a loop on a cylinder whose rim follows arcs of the other participant
/// on the same circle jumped by 2π between every two lanes): aligning the whole loop is the rule the imprinting and the
/// merging of faces already follow. Rejected: moving each new curve next to the curve of the lane it replaces, a
/// second way of aligning curves beside the one of the loops.
///
/// # Preconditions
/// `stamped` comes from stamping the world as it was before the operation removed the faces it drops; nothing else
/// changed the edges of its pairs since.
///
/// # Cost
/// Per pair a lookup of both edges; per joined pair a merge of two vertices and two edges, O(lanes at them); per pair
/// with two lanes on each side a projection and three normals; an alignment per face with moved lanes.
pub(crate) fn join(world: &mut World, stamped: &Stamped) -> Joined {
    let mut joined = Joined {
        apart: Vec::new(),
        at: BTreeSet::new(),
        anew: Vec::new(),
    };
    let mut moved: BTreeSet<FaceId> = BTreeSet::new();
    for pair in &stamped.pairs {
        let [a, b] = pair.edges;
        if world.edges().try_get(a).is_none() || world.edges().try_get(b).is_none() {
            continue;
        }
        let counts = [a, b].map(|e| world.edge(e).data().lane_count());
        if counts == [2, 2] && paired_by_participant(world, pair) == Some(false) {
            joined.at.extend(merge_ends(world, pair));
            let second = pair_anew(world, stamped, pair, &mut moved);
            joined.apart.push([a, second]);
            joined.anew.push(second);
            continue;
        }
        let lanes = counts[0] + counts[1];
        if lanes > 2 {
            joined.apart.push([a, b]);
            continue;
        }
        if lanes < 2 {
            continue;
        }
        joined.at.extend(merge_ends(world, pair));
        merge_pair(world, stamped, pair, [a, b], &mut moved);
    }
    for face in moved {
        if world.faces().try_get(face).is_some() {
            align_loops(world, face);
        }
    }
    joined
}

/// What separating the fans of faces at the vertices of a join leaves.
///
/// Invariant: every list of `separated` holds the vertices one vertex was separated into, at least two, each with one
/// fan; `edges` holds the edges at them when they were separated. Established by [`separate_fans`].
#[derive(Clone, Debug)]
pub(crate) struct Fans {
    /// Per vertex with several fans the vertices it was separated into.
    pub(crate) separated: Vec<Vec<VertexId>>,
    /// The edges at the separated vertices, which moved to another vertex.
    pub(crate) edges: Vec<EdgeId>,
}

/// Gives every vertex of `at` (the vertices where [`join`] met the participants) that still exists and has more than
/// one fan of faces around it a vertex per fan ([`World::separate_fans`]), in ascending order: cones of faces that
/// touch at their tips, two pieces that touch in a point or the ends of a line along which they touch. Regrouping the
/// shells then parts the pieces; whether separated vertices may end in one body, the operation decides.
///
/// # Errors
/// [`ArrangementError::NotManifold`] with the edges at the separated vertices if one of them still has more than one
/// fan: fans joined by a closed edge, one shell pinched there.
///
/// # Cost
/// Per vertex of `at` a count of its fans, O(edges at it); a separation per vertex with several.
pub(crate) fn separate_fans(world: &mut World, at: &BTreeSet<VertexId>) -> Result<Fans, ArrangementError> {
    let mut fans = Fans {
        separated: Vec::new(),
        edges: Vec::new(),
    };
    for &v in at {
        if world.vertices().try_get(v).is_some() && world.vertex(v).fans() > 1 {
            let vertices = world.separate_fans(v);
            if vertices.iter().any(|&p| world.vertex(p).fans() > 1) {
                // E.g. the loops of a figure eight whose crossing the material leaves in opposite wedges only.
                return Err(ArrangementError::NotManifold(
                    vertices
                        .iter()
                        .flat_map(|&p| world.vertex(p).edges().map(|e| e.id()))
                        .collect(),
                ));
            }
            for &piece in &vertices {
                fans.edges.extend(world.vertex(piece).edges().map(|e| e.id()));
            }
            fans.separated.push(vertices);
        }
    }
    Ok(fans)
}

/// Merges the vertices at the ends of the second edge of `pair` into those of the first, the tolerance enclosing both
/// points, and returns the kept vertices; none for ring edges.
fn merge_ends(world: &mut World, pair: &EdgePair) -> Vec<VertexId> {
    let [a, b] = pair.edges;
    let ends = |e: EdgeId| {
        let e = world.edge(e);
        e.start().zip(e.end()).map(|(s, t)| (s.id(), t.id()))
    };
    let (Some((sa, ta)), Some((sb, tb))) = (ends(a), ends(b)) else {
        return Vec::new();
    };
    let (sb, tb) = if pair.opposite { (tb, sb) } else { (sb, tb) };
    for (keep, remove) in [(sa, sb), (ta, tb)] {
        if keep == remove || world.vertices().try_get(remove).is_none() {
            continue;
        }
        let (k, r) = (world.vertex(keep), world.vertex(remove));
        let tol = larger_tolerance(k.tolerance(), r.tolerance() + k.point().dist(r.point()));
        world.merge_vertices(keep, remove, tol);
    }
    vec![sa, ta]
}

/// Merges `edges[1]` of the second participant, whose ends are merged already, into `edges[0]` of the first, together
/// at most two lanes, as the sides of `pair`: the moved lanes get the curves of the pair on their faces (which then go
/// into `moved`), and the edge is smooth exactly if the pair is tangential.
///
/// The joined edge keeps the curve of the first participant's edge, so it lies on the faces of the second only as near
/// as the two edges lie to each other: its tolerance is at least the deviation of the pair. Two edges of tolerance 10⁻⁵
/// whose sketches lie 1.1 · 10⁻⁵ apart, within the sum of their tolerances, became an edge of tolerance 10⁻⁵ off the
/// face of a boolean's tool.
fn merge_pair(world: &mut World, stamped: &Stamped, pair: &EdgePair, edges: [EdgeId; 2], moved: &mut BTreeSet<FaceId>) {
    let [a, b] = edges;
    let pcurves: Vec<PCurve> = if pair.pcurves.is_empty() {
        Vec::new()
    } else {
        world
            .edge(b)
            .lanes()
            .map(|lane| {
                let root = stamped.root[&lane.face().id()];
                pair.pcurves
                    .iter()
                    .find(|(f, _)| *f == root)
                    .map(|(_, p)| p.clone())
                    .unwrap_or_else(|| {
                        inconsistent(
                            vec![lane.face().name().clone()],
                            "a joined lane has no curve on its face".to_string(),
                        )
                    })
            })
            .collect()
    };
    if !pcurves.is_empty() {
        moved.extend(world.edge(b).faces().map(|f| f.id()));
    }
    let tol = largest_tolerance([world.edge(a).tolerance(), world.edge(b).tolerance(), pair.deviation]);
    world.merge_edges(a, b, pair.opposite, pcurves, tol);
    // The edge lies between other faces now: what it stored for its faces before says nothing about them. The contact
    // curve of a round on a wall, cut off along it by a plane, stayed smooth and refused the next round.
    world.edge_mut(a).set_smooth(pair.tangential);
}

/// The direction of a lane at `pair` relative to the edge of the first participant: that of a lane of the second
/// switched where the edges run against each other.
fn relative(pair: &EdgePair, lane: LaneRef<'_>) -> Direction {
    if pair.opposite && pair.edges[1] == lane.edge().id() {
        lane.direction().reversed()
    } else {
        lane.direction()
    }
}

/// Whether the lanes of each participant at `pair`, whose edges both have two lanes, bound a wedge of material: true
/// where the pieces of both participants touch from outside (a union of two cubes along a common edge), false where
/// the lanes of each participant bound empty space and the wedges of material lie across the participants (a
/// subtraction that leaves two pieces touching along an edge of the tool). Empty if the geometry cannot tell.
///
/// Around the line the faces of solids alternate between lanes along and against it, and a wedge of material lies
/// between a lane and the next one of the other direction, turning from its face into its material. So for the first
/// lane p of the first participant's edge its other lane and the lane of the second participant running against p are
/// the candidates; the one whose face makes the smaller [`OrientedLaneRef::material_angle`] from p, at the middle of
/// the first edge, bounds the wedge of p. Within [`ANGULAR_RESOLUTION`] of each other, or of the face of p itself, the
/// faces are tangent there (a hole touching a wall from inside) and their order is unknown; such a pair stays apart,
/// as every pair of more than two lanes, and the operation decides whether its sides may end in one body.
///
/// Where the own faces of p and q alone are tangent (a cusp of an edge of the same participant) their curvatures across
/// the edge tell the wedge between them ([`wedge_of_a_cusp`]). Decision: a tool made of two regions that meet in a
/// tangent point of a circle (library part 00418760: a column between two plates, each touching it along a line after
/// the corners around it are cut away) has such edges on both sides of its pair, and the bodies it leaves apart hung
/// together through the two lanes of each cusp. Rejected: leaving the pair apart, which fails with the bodies whole.
///
/// # Cost
/// A projection onto the curve of the second edge and three normals; two second derivatives at a cusp.
fn paired_by_participant(world: &World, pair: &EdgePair) -> Option<bool> {
    let [a, b] = pair.edges.map(|e| world.edge(e));
    let t = (a.t0() + a.t1()) / 2.0;
    let (tb, _) = b.curve().project(a.curve().eval(t), b.t0(), b.t1());
    let mut own = a.lanes();
    let (p, q) = (own.next()?, own.next()?);
    let w = b.lanes().find(|&l| relative(pair, l) != p.direction())?;
    let to_own = p.material_angle(t, q.inward(t));
    let to_tool = p.material_angle(t, w.inward(tb));
    // An angle in [0, 2π] apart from the face of p by more than the angular resolution on both sides.
    let apart = |angle: f64| {
        classify(angle, ANGULAR_RESOLUTION) == Comparison::Greater
            && compare_with_tolerance(angle, TAU, ANGULAR_RESOLUTION) == Comparison::Less
    };
    if !apart(to_tool) {
        return None;
    }
    if !apart(to_own) {
        return wedge_of_a_cusp(p, q, t, a.tolerance() + b.tolerance(), a.space_box().diagonal());
    }
    match compare_with_tolerance(to_own, to_tool, ANGULAR_RESOLUTION) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        // The faces are tangent there, and their order is unknown.
        Comparison::Within => None,
    }
}

/// Whether the lanes `p` and `q` of one edge, whose faces are tangent along it at the parameter `t` with their
/// directions into the faces alike, bound a wedge of material of no angle (true) or of a full turn (false), as
/// [`paired_by_participant`] asks. The tangent planes do not tell a knife from a crack. Their normals are opposite
/// (else the directions into the faces would be), and the faces part to the side of the normal of p where the normal
/// curvatures across the edge add up to less than zero: the wedge of empty space lies between them, and the material
/// takes the full turn. Empty if the faces do not part within `tol` over the size `size` of the edge, or the normals
/// are not opposite or do not exist.
fn wedge_of_a_cusp(p: LaneRef<'_>, q: LaneRef<'_>, t: f64, tol: f64, size: f64) -> Option<bool> {
    let normals = [p, q].map(|l| OrientedLaneRef::normal(l, t));
    match normals[0].side_within(normals[1], size, tol) {
        Comparison::Less => {}
        Comparison::Within | Comparison::Greater => return None,
    }
    let parting = p.normal_curvature_across(t)? + q.normal_curvature_across(t)?;
    match classify(parting, 2.0 * tol / (size * size)) {
        Comparison::Less => Some(false),
        Comparison::Greater => Some(true),
        Comparison::Within => None,
    }
}

/// Pairs the lanes of `pair` anew, whose ends are merged and whose edges both have two lanes: the first lane of the
/// first participant's edge stays and gets the lane of the second participant running against it; the second moves to
/// a new edge ([`World::detach_lane`]) and gets the other lane of the second participant. Returns the new edge, which
/// shares the vertices of the first edge until the fans there are separated ([`separate_fans`]).
fn pair_anew(world: &mut World, stamped: &Stamped, pair: &EdgePair, moved: &mut BTreeSet<FaceId>) -> EdgeId {
    let [a, b] = pair.edges;
    let own: Vec<LaneId> = world.edge(a).data().lanes().collect();
    let direction = world.lane(own[0]).direction();
    // The lane of the second participant running like the first lane of the first bounds a wedge with the second one.
    let like_first = world
        .edge(b)
        .lanes()
        .find(|&l| relative(pair, l) == direction)
        .expect("the lanes of an edge with two run against each other, an invariant of the topology")
        .id();
    let second = world.detach_lane(own[1]);
    let other_second = world.detach_lane(like_first);
    merge_pair(world, stamped, pair, [a, b], moved);
    merge_pair(world, stamped, pair, [second, other_second], moved);
    second
}

/// Removes every cut edge that has become a slit (see [`pm_topology::EdgeRef::is_slit`]) with
/// [`World::remove_slit`], in the order of the pairs and then of the lonely edges. Only cut edges can be slits: every
/// edge imprinting inserts is one, and a participant, the result of an operation, has no slits. Removing a slit leaves
/// every other slit a slit, so the order does not change the result, except on a surface periodic in both
/// directions, where two slits can cross in their loop (a meridian and a longitude of a torus, both with the face on
/// either side): removing one leaves the other with its lanes in two loops, a winding ring that is no slit and stays.
/// The fixed order keeps that deterministic.
///
/// # Cost
/// O(cut edges · length of their loops); a loop per bridge.
pub(crate) fn remove_slits(world: &mut World, stamped: &Stamped) {
    let cut = stamped
        .pairs
        .iter()
        .flat_map(|p| p.edges)
        .chain(stamped.lonely.iter().copied());
    for edge in cut {
        if world.edges().try_get(edge).is_some() && world.edge(edge).is_slit() {
            world.remove_slit(edge);
        }
    }
}
