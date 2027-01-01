//! Joining, the last phase of the arrangement, after the operation has removed the faces it drops: every pair of an
//! edge and its counterpart ([`EdgePair`]) of which both sides still have lanes, two together, becomes one edge: first
//! the vertices at its ends, then the edges, the edge of the first participant surviving. A pair that would get more
//! than two lanes stays apart, and so do groups at which no joined edge ends; whether such a touch is allowed, the
//! operation decides by the bodies the sides end in. Of a pair, the first participant is the one of `edges[0]`, the
//! one with the smaller index (in a boolean, the target), the second the other; both are one participant for a cut
//! between two of its faces (two pieces of the sheet of a blend), which joins like any other pair.
//!
//! **Touching pieces.** Where four faces meet along a pair, two of each participant, the lanes of each participant
//! bound a wedge of material only if the pieces touch from outside, as two cubes united along a common edge; where a
//! subtraction leaves two pieces touching along an edge of the tool, each participant's edge holds a face of either
//! piece, and joined by participant the pieces would hang together. Such a pair is paired anew by the wedges of
//! material around the line ([`paired_by_participant`]): each lane of the first participant with the lane of the
//! second that bounds the same wedge, on two edges side by side ([`pair_anew`]): every lane of the first participant
//! stays on its curve, detached onto a copy of its own edge ([`World::detach_lane`]), and the lanes of the second get
//! the curves that joining gives them. Then every vertex where the
//! participants were joined that has more than one fan of faces around it gets a vertex per fan
//! ([`separate_fans`]), so that regrouping the shells parts the pieces.
//!
//! Last, the operation removes every slit among the cut edges ([`remove_slits`]): a cut edge with the same face on
//! both sides, because its chain ends inside the face (the end of a cylinder that touches a column of equal radius
//! along a line from its rim to its middle) or bridges two loops of the face, while the faces of the other
//! participant at it are gone. Such an edge separates nothing; left in place, the same shape would have a different
//! topology depending on how it was built, and a blend could not round it.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_face_algorithms::Cusp;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_with_tolerance,
    exceeds_local_tolerance, larger_tolerance, largest_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, FaceId, LaneId, LaneRef, LoopId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::align::{align_loop, align_loops};
use crate::arrangement::stamp::{EdgePair, Stamped};
use crate::arrangement::{ArrangementError, inconsistent};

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
/// loops of the faces of such lanes are aligned again after all joins ([`align_loops`]).
///
/// # Preconditions
/// `stamped` comes from stamping the world as it was before the operation removed the faces it drops; nothing else
/// changed the edges of its pairs since.
///
/// # Cost
/// Per pair a lookup of both edges; per joined pair a merge of two vertices and two edges, O(lanes at them); per pair
/// with two lanes on each side a projection and three normals; an alignment per face with moved lanes.
pub(crate) fn join(world: &mut World, stamped: &Stamped) -> Joined {
    Trace::span(Span::ArrangementJoin, Module::Operations, || {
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
                joined
                    .at
                    .extend(merge_ends(world, pair.edges, pair.opposite).into_iter().flatten());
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
            joined
                .at
                .extend(merge_ends(world, pair.edges, pair.opposite).into_iter().flatten());
            merge_pair(world, stamped, pair, [a, b], &mut moved);
        }
        for face in moved {
            if world.faces().try_get(face).is_some() {
                align_loops(world, face);
            }
        }
        joined
    })
}

/// What separating the fans of faces at the vertices of a join leaves.
///
/// Invariant: every list of `separated` holds the vertices one vertex was separated into, at least two, each with one
/// fan; `edges` holds the edges at them when they were separated. Established by [`separate_fans`].
#[derive(Clone, Debug)]
pub(crate) struct Fans {
    /// Per vertex with several fans the vertices it was separated into.
    pub(crate) separated: Vec<Vec<VertexId>>,
    /// The edges at the separated vertices once separated: those that moved to a new vertex and those that stayed at
    /// the vertex that was separated.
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

/// An Edge and its exact copy, with one retained Lane in each direction.
/// Established by [`CopyJoin::between`]. Both Lanes can be on the copy when
/// the first Edge was created to carry the common Curve.
pub(crate) struct CopyJoin {
    edges: [EdgeId; 2],
    /// In order along and against the common Curve.
    pub(crate) lanes: [LaneId; 2],
    tangential: bool,
}

impl CopyJoin {
    /// Bind the two retained Lanes. An absent Edge or an open boundary
    /// leaves no pair to join.
    ///
    /// # Preconditions
    /// The two Edges have the same Curve, direction, parameter interval and
    /// corresponding ends. Selection is complete and no direction is occupied twice.
    ///
    /// # Cost
    /// Two Edge lookups and at most two Lanes. No allocation.
    pub(crate) fn between(world: &World, edges: [EdgeId; 2], tangential: bool) -> Option<Self> {
        let mut uses = [None; 2];
        for edge in edges {
            for id in world.edges().try_get(edge)?.lanes() {
                let lane = world.lane(id);
                let slot = &mut uses[lane.direction().ordered(0, 1).0];
                if let Some(other) = slot.replace(id) {
                    inconsistent(
                        [lane, world.lane(other)].map(|l| l.face().name().clone()).into(),
                        format!("two retained Lanes in the same direction on {edges:?}"),
                    );
                }
            }
        }
        Some(Self {
            edges,
            lanes: [uses[0]?, uses[1]?],
            tangential,
        })
    }

    /// Join the assigned Lanes on the first Edge. Each keeps its PCurve.
    ///
    /// # Preconditions
    /// The Edges and Lanes are unchanged since binding, except for joining
    /// corresponding end Vertices on neighbouring Edges.
    ///
    /// # Cost
    /// One Edge merge and up to two Vertex merges per pair.
    pub(crate) fn apply(world: &mut World, pairs: impl IntoIterator<Item = Self>) {
        Trace::span(Span::ArrangementJoin, Module::Operations, || {
            for pair in pairs {
                merge_ends(world, pair.edges, false);
                merge_curves(world, pair.edges, false, Vec::new(), 0.0, pair.tangential);
                debug_assert!(pair.lanes.iter().all(|&l| world.lane(l).edge().id() == pair.edges[0]));
            }
        });
    }
}

/// Merges the vertices at the ends of the second Edge into those of the first, the tolerance enclosing both
/// points, and returns the kept vertices; none for ring edges. Where the tolerance of the second about its own point
/// reaches farther than a Vertex may store, the kept one keeps its own, that of the group of both: what the ends of
/// the Edges need there is measured once all are joined ([`seal_tolerances`]), which refuses what lies farther.
fn merge_ends(world: &mut World, [a, b]: [EdgeId; 2], opposite: bool) -> Option<[VertexId; 2]> {
    let ends = |e: EdgeId| {
        let e = world.edge(e);
        e.start().zip(e.end()).map(|(s, t)| (s.id(), t.id()))
    };
    let (Some((sa, ta)), Some((sb, tb))) = (ends(a), ends(b)) else {
        return None;
    };
    let (sb, tb) = if opposite { (tb, sb) } else { (sb, tb) };
    for (keep, remove) in [(sa, sb), (ta, tb)] {
        if keep == remove || world.vertices().try_get(remove).is_none() {
            continue;
        }
        let (k, r) = (world.vertex(keep), world.vertex(remove));
        // Both have the tolerance of their group, which holds the way between them already: the sum counts it twice.
        let both = larger_tolerance(k.tolerance(), r.tolerance() + k.point().dist(r.point()));
        let tol = match compare_exact(
            both,
            world.tolerance_bound(),
            "a tolerance against the largest the world stores, which itself it stores",
        ) {
            Ordering::Less | Ordering::Equal => both,
            Ordering::Greater => k.tolerance(),
        };
        world.merge_vertices(keep, remove, tol);
    }
    Some([sa, ta])
}

/// Merges `edges[1]` of the second participant (or of the first, for a cut between two of its faces), whose ends are
/// merged already, into `edges[0]` of the first, together at most two lanes, as the sides of `pair`: the moved lanes
/// get the curves of the pair on their faces (which then go into `moved`), and the edge is smooth exactly if the pair
/// is tangential.
///
/// The joined edge keeps the curve of the first participant's edge, so it lies on the faces of the second only as near
/// as the two edges lie to each other: its tolerance is at least the deviation of the pair. Two edges of tolerance 10⁻⁵
/// whose sketches lie 1.1 · 10⁻⁵ apart, within the sum of their tolerances, became an edge of tolerance 10⁻⁵ off the
/// face of a boolean's tool.
fn merge_pair(world: &mut World, stamped: &Stamped, pair: &EdgePair, edges: [EdgeId; 2], moved: &mut BTreeSet<FaceId>) {
    let [_, b] = edges;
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
    merge_curves(world, edges, pair.opposite, pcurves, pair.deviation, pair.tangential);
}

/// Apply a correspondence with coincident ends. Keep the first Curve with
/// a tolerance enclosing both Edges and the deviation between them.
fn merge_curves(
    world: &mut World,
    [a, b]: [EdgeId; 2],
    opposite: bool,
    pcurves: Vec<PCurve>,
    deviation: f64,
    tangential: bool,
) {
    let tol = largest_tolerance([world.edge(a).tolerance(), world.edge(b).tolerance(), deviation]);
    world.merge_edges(a, b, opposite, pcurves, tol);
    // The edge lies between other faces now: what it stored for its faces before says nothing about them. The contact
    // curve of a round on a wall, cut off along it by a plane, stayed smooth and refused the next round.
    world.edge_mut(a).set_smooth(tangential);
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
/// the edge tell the wedge between them ([`FaceAlgorithmsEdgeRef::cusp_at`]).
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
        return a
            .cusp_at(t, a.tolerance() + b.tolerance())
            .map(|cusp| cusp == Cusp::Knife);
    }
    match compare_with_tolerance(to_own, to_tool, ANGULAR_RESOLUTION) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        // The faces are tangent there, and their order is unknown.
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

/// Removes every cut edge that has become a slit ([`remove_slits_among`]), in the order of the pairs and then of the
/// lonely edges. Only cut edges can be slits: every edge imprinting inserts is one, and a participant, the result of an
/// operation, has no slits (so the pieces of its own edges among the lonely edges are none).
///
/// # Cost
/// That of [`remove_slits_among`] over the cut edges.
pub(crate) fn remove_slits(world: &mut World, stamped: &Stamped) {
    let cut = stamped
        .pairs
        .iter()
        .flat_map(|p| p.edges)
        .chain(stamped.lonely.keys().copied());
    remove_slits_among(world, cut);
}

/// Removes every edge of `edges` that is a slit (see [`pm_topology::EdgeRef::is_slit`]) with [`World::remove_slit`],
/// in their order, and returns the vertices of the removed slits that are left, each once: a slit separates nothing,
/// and left in place the same shape would have another topology depending on how it was built. Removing a slit leaves
/// every other slit a slit, so the order does not change the result, except on a surface periodic in both directions,
/// where two slits can cross in their loop (a meridian and a longitude of a torus, both with the face on either side):
/// removing one leaves the other with its lanes in two loops, a winding ring that is no slit and stays. The fixed
/// order keeps that deterministic. An edge of `edges` that is gone is passed over.
///
/// The loops left form chains ([`pm_topology::LoopRef::is_aligned`]) as those before did: a loop around a periodic
/// surface closes a whole period away from where it begins, and what is left of it begins behind the slit, with that
/// place among its lanes.
///
/// # Cost
/// O(edges · length of their loops); a loop per bridge. On a periodic surface two evaluations per lane of the faces
/// the slits lay in.
pub(crate) fn remove_slits_among(world: &mut World, edges: impl IntoIterator<Item = EdgeId>) -> Vec<VertexId> {
    let mut left: Vec<VertexId> = Vec::new();
    let mut faces: BTreeSet<FaceId> = BTreeSet::new();
    for edge in edges {
        if world.edges().try_get(edge).is_some() && world.edge(edge).is_slit() {
            let ends: Vec<VertexId> = world.edge(edge).vertices().map(|v| v.id()).collect();
            faces.extend(world.edge(edge).faces().map(|face| face.id()));
            world.remove_slit(edge);
            for v in ends {
                if world.vertices().try_get(v).is_some() && !left.contains(&v) {
                    left.push(v);
                }
            }
        }
    }
    for face in faces {
        let parted: Vec<LoopId> = world
            .face(face)
            .loops()
            .filter(|l| !l.is_aligned())
            .map(|l| l.id())
            .collect();
        for l in parted {
            align_loop(world, l, true);
        }
    }
    left
}

/// A place where an edge or a vertex deviates from its faces by more than a stored tolerance may hold
/// ([`pm_numerics::MAX_LOCAL_TOL`]), found by [`seal_tolerances`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Unsealed {
    /// The vertex, or the start of the edge.
    pub(crate) position: Vec3,
    /// The deviation there, in mm.
    pub(crate) deviation: f64,
}

impl From<Unsealed> for ArrangementError {
    fn from(at: Unsealed) -> ArrangementError {
        ArrangementError::ToleranceExceeded(at.position, at.deviation)
    }
}

/// Grows the tolerances of the edges `edges` an operation touched (what stamping and joining created or changed,
/// [`Stamped::touched`], gathered over its steps) and of their vertices to what the finished topology deviates: the
/// last step of every operation on the arrangement and of a blend, after the joins and its own changes of the topology.
/// The groups of points and the sections know the places they joined; the ends of the curves on their faces are known
/// only once the pieces stand, with a period chosen, and may lie farther: three cylinders that meet in one point,
/// rounding beyond the measured deviation of a section, or two points of a group, each within the linear resolution of
/// the vertex, that lie on either side of it.
///
/// Every vertex is measured, and every edge but an analytic one ([`Curve::is_analytic`]) at the floor of the
/// tolerances, whose deviation is a rounding, far below the floor. A local tolerance was set to a measured value, and
/// the deviation of a curve found by iterating is known from samples only: neither has a margin against the samples of
/// the piece the edge became. The measure is that of the full check, so a result the check would refuse by a rounding
/// or by the end of a curve carries its real tolerance.
///
/// # Errors
/// [`Unsealed`] where a deviation lies above [`pm_numerics::MAX_LOCAL_TOL`].
///
/// # Cost
/// A few evaluations per lane of a measured edge, and one per lane at each of the vertices.
pub(crate) fn seal_tolerances(world: &mut World, edges: &[EdgeId]) -> Result<(), Unsealed> {
    let mut vertices = BTreeSet::new();
    for &e in edges {
        let edge = world.edge(e);
        vertices.extend(edge.vertices().map(|v| v.id()));
        let at_the_floor = compare_exact(
            edge.tolerance(),
            LINEAR_RESOLUTION,
            "a stored tolerance against the floor of the tolerances, which is a stored value too",
        ) != Ordering::Greater;
        if at_the_floor && edge.curve().is_analytic() {
            continue;
        }
        let deviation = edge.deviation();
        let position = edge.curve().eval(edge.t0());
        if exceeds_local_tolerance(deviation) {
            return Err(Unsealed { position, deviation });
        }
        let off = compare_exact(
            deviation,
            edge.tolerance(),
            "a deviation against the stored tolerance, which the full check compares the same way",
        ) == Ordering::Greater;
        if off {
            world.edge_mut(e).set_tol(deviation);
        }
    }
    seal_vertices(world, vertices)
}

/// Raises the tolerance of each of `vertices` to the farthest end of the curve of an edge or of a lane at it: the
/// second half of [`seal_tolerances`], also for an operation that knows the tolerances of its edges.
///
/// # Errors
/// [`Unsealed`] with the first of them that would need more than [`pm_numerics::MAX_LOCAL_TOL`]; those before it are
/// raised.
///
/// # Cost
/// One evaluation per edge and per lane at each of the vertices.
pub(crate) fn seal_vertices(world: &mut World, vertices: impl IntoIterator<Item = VertexId>) -> Result<(), Unsealed> {
    for v in vertices {
        let vertex = world.vertex(v);
        let deviation = vertex.deviation();
        if exceeds_local_tolerance(deviation) {
            return Err(Unsealed {
                position: vertex.point(),
                deviation,
            });
        }
        world.vertex_mut(v).raise_tol(deviation);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::f64::consts::PI;

    use pm_face_algorithms::Containment3;
    use pm_geometry::{Curve, Frame, Line, Line2, Surface, SurfaceEval};
    use pm_numerics::{Transform, Vec2};
    use pm_topology::{BodyId, BodyKind, CheckScope, FaceRef, LaneSpec, ShellId};

    use super::*;
    use crate::arrangement::Participants;
    use crate::arrangement::stamp::Stamping;
    use crate::arrangement::table::{Neighbours, Table};
    use crate::arrangement::tests::imprinted;
    use crate::boolean_tests::{block, column, column_on, extruded, prism_at};
    use crate::tests::{corner_tip, segment};
    use crate::{ProfileLoop, ProfileSegment};

    /// Phases 1 to 5 on the faces of `bodies`, the first body the first participant, both imprinted.
    fn stamp(world: &mut World, bodies: [BodyId; 2]) -> Stamped {
        let participants = Participants::new(world, imprinted(world.faces_of_bodies(&bodies)));
        let table = Table::build(world, &participants, Neighbours::Intersected).expect("the table of the bodies");
        Stamping::plan(world, &participants, &table)
            .expect("planned")
            .imprint(world)
            .expect("imprinted")
    }

    /// In place of the selection of an operation: removes every face of `bodies` for which `keep` refuses the index of
    /// its body and the place of an inner point of it in the other body, all classified before any is removed.
    fn select(world: &mut World, bodies: [BodyId; 2], keep: impl Fn(usize, Containment3) -> bool) {
        let mut dropped = Vec::new();
        for (k, faces) in world.faces_of_bodies(&bodies).into_iter().enumerate() {
            let other = world.body(bodies[1 - k]);
            for f in faces {
                let face = world.face(f);
                if !keep(k, other.classify(face.point(face.inner_point()), None)) {
                    dropped.push(f);
                }
            }
        }
        for f in dropped {
            world.remove_face(f);
        }
    }

    /// The selection of a union: the faces of either body outside the other.
    fn unite(world: &mut World, bodies: [BodyId; 2]) {
        select(world, bodies, |_, place| place == Containment3::Outside);
    }

    /// The selection of a subtraction: the faces of the first body outside the second and those of the second inside
    /// the first, the shells of the second reversed.
    fn subtract(world: &mut World, bodies: [BodyId; 2]) {
        select(world, bodies, |k, place| {
            place
                == if k == 0 {
                    Containment3::Outside
                } else {
                    Containment3::Inside
                }
        });
        let shells: Vec<ShellId> = world.body(bodies[1]).shells().map(|s| s.id()).collect();
        for s in shells {
            world.reverse_shell(s);
        }
    }

    /// Moves the faces of `bodies` into one shell of the first, regroups them by their edges and gives every shell
    /// after the first a body of its own; the second body, left without shells, is removed. Returns the bodies, one
    /// per shell.
    fn regrouped(world: &mut World, bodies: [BodyId; 2]) -> Vec<BodyId> {
        let [home, other] = bodies;
        let shells: Vec<ShellId> = world.body(other).shells().map(|s| s.id()).collect();
        for s in shells {
            world.move_shell(s, home);
        }
        let first = world.body(home).shells().next().expect("a shell").id();
        let faces: Vec<FaceId> = world.body(home).faces().map(|f| f.id()).collect();
        for f in faces {
            world.move_face(f, first);
        }
        let shells = world.regroup_shells(home);
        world.remove_body(other);
        let mut result = vec![home];
        for &s in &shells[1..] {
            let name = world.body(home).name().clone();
            let piece = world.add_body(BodyKind::Solid, name);
            world.move_shell(s, piece);
            result.push(piece);
        }
        result
    }

    /// The bodies of the faces of the lanes of `edge`.
    fn bodies_at(world: &World, edge: EdgeId) -> Vec<BodyId> {
        world.edge(edge).lanes().map(|l| l.face().body().id()).collect()
    }

    /// The pairs of `stamped` whose edges both exist with two lanes each.
    fn pairs_of_four(world: &World, stamped: &Stamped) -> Vec<EdgePair> {
        let two = |e: EdgeId| world.edges().try_get(e).is_some() && world.edge(e).data().lane_count() == 2;
        stamped
            .pairs
            .iter()
            .filter(|p| p.edges.iter().all(|&e| two(e)))
            .cloned()
            .collect()
    }

    /// The vertices at the ends of `edge`, none for a ring edge.
    fn ends(world: &World, edge: EdgeId) -> Vec<VertexId> {
        let e = world.edge(edge);
        e.start()
            .zip(e.end())
            .map(|(s, t)| vec![s.id(), t.id()])
            .unwrap_or_default()
    }

    /// A block of 2 with a smaller one poking out of its face x = 2, united: the cut curves are a ring of four lines on
    /// that face, each a pair of one lane per participant.
    fn overlapping_blocks() -> (World, [BodyId; 2], Stamped) {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let b = block(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
        let stamped = stamp(&mut world, [a, b]);
        unite(&mut world, [a, b]);
        (world, [a, b], stamped)
    }

    /// The cube of 10 and the block over [10, 20]² of the same height, which touch along the line x = y = 10: each has
    /// an edge with two faces there, bounding its own wedge of material. Nothing lies inside the other. With `mirrored`
    /// the block is reflected in its middle plane z = 5, onto itself, so that its edges run the other way.
    fn cubes_touching_along_an_edge(mirrored: bool) -> (World, [BodyId; 2], Stamped) {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let b = block(&mut world, 2, Vec3::new(10.0, 10.0, 0.0), Vec3::new(20.0, 20.0, 10.0));
        if mirrored {
            world
                .transform_body(b, &Transform::from_reflection(Vec3::new(0.0, 0.0, 5.0), Vec3::Z))
                .expect("a rigid motion has an image of every body");
        }
        let stamped = stamp(&mut world, [a, b]);
        unite(&mut world, [a, b]);
        (world, [a, b], stamped)
    }

    /// The ell [0, 20]² without [10, 20] × [0, 10], 10 high, less the block over x ≤ 10, y ≥ 10: what is left are
    /// the cubes [0, 10]² and [10, 20]², which touch along x = y = 10. There each body has an edge whose two faces
    /// belong to either cube, and the lanes of each bound empty space.
    fn cubes_left_touching_along_an_edge() -> (World, [BodyId; 2], Stamped) {
        let mut world = World::new();
        let corners = [
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (20.0, 10.0),
            (20.0, 20.0),
            (0.0, 20.0),
        ];
        let ell = prism_at(&mut world, 1, &corners, 0.0, 10.0);
        let tool = block(&mut world, 2, Vec3::new(-10.0, 10.0, -5.0), Vec3::new(10.0, 30.0, 15.0));
        let stamped = stamp(&mut world, [ell, tool]);
        subtract(&mut world, [ell, tool]);
        (world, [ell, tool], stamped)
    }

    /// The cube of 10 less a column of radius 2 about x = 2, y = 5 through it, which touches the face x = 0 from inside
    /// along a line: the face is split along it, and the side of the column has a cut edge there that bridges the
    /// circles of its cuts with the top and the bottom.
    fn bore_touching_a_wall() -> (World, [BodyId; 2], Stamped) {
        let mut world = World::new();
        let cube = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let bore = column(&mut world, 2, 2.0, 5.0, 2.0, -1.0, 12.0);
        let stamped = stamp(&mut world, [cube, bore]);
        subtract(&mut world, [cube, bore]);
        (world, [cube, bore], stamped)
    }

    #[test]
    fn join_merges_every_pair_of_two_lanes_into_the_edge_of_the_first_participant() {
        let (mut world, bodies, stamped) = overlapping_blocks();
        assert_eq!(stamped.pairs.len(), 4, "the ring of four cut lines");
        let seconds: Vec<VertexId> = stamped.pairs.iter().flat_map(|p| ends(&world, p.edges[1])).collect();
        // What an edge stored as smooth before says nothing about the faces it lies between once joined.
        world.edge_mut(stamped.pairs[0].edges[0]).set_smooth(true);
        let joined = join(&mut world, &stamped);
        assert!(joined.apart.is_empty());
        assert!(joined.anew.is_empty());
        let mut at = BTreeSet::new();
        for pair in &stamped.pairs {
            let [a, b] = pair.edges;
            assert!(
                world.edges().try_get(b).is_none(),
                "the edge of the second participant is merged away"
            );
            let mut faces = bodies_at(&world, a);
            faces.sort_unstable();
            assert_eq!(faces, bodies.to_vec(), "a lane of either participant");
            assert_eq!(world.edge(a).is_smooth(), pair.tangential);
            assert!(!pair.tangential, "the blocks cross at right angles");
            at.extend(ends(&world, a));
        }
        assert_eq!(joined.at, at, "the ends of the joined edges");
        assert_eq!(at.len(), 4, "the corners of the ring");
        for v in seconds {
            assert!(
                at.contains(&v) || world.vertices().try_get(v).is_none(),
                "the vertices of the second participant are merged into those of the first"
            );
        }
        assert_eq!(regrouped(&mut world, bodies).len(), 1, "one body");
        assert_eq!(
            world.body(bodies[0]).faces().count(),
            6 + 5,
            "the faces of both blocks outside the other"
        );
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn join_merges_a_pair_of_ring_edges_without_vertices_at_their_ends() {
        // The column pokes out of the top of the cube: its cut with the top is a circle, one ring edge per body.
        let mut world = World::new();
        let cube = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let pin = column(&mut world, 2, 5.0, 5.0, 2.0, 5.0, 10.0);
        let stamped = stamp(&mut world, [cube, pin]);
        unite(&mut world, [cube, pin]);
        assert_eq!(stamped.pairs.len(), 1, "the circle");
        let [a, b] = stamped.pairs[0].edges;
        assert_eq!(ends(&world, a), vec![], "a ring edge");
        let joined = join(&mut world, &stamped);
        assert!(joined.apart.is_empty() && joined.anew.is_empty());
        assert!(joined.at.is_empty(), "a ring has no vertices to merge");
        assert!(world.edges().try_get(b).is_none());
        assert_eq!(world.edge(a).data().lane_count(), 2);
        assert_eq!(regrouped(&mut world, [cube, pin]).len(), 1);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn a_pair_whose_participants_bound_their_own_wedges_stays_apart() {
        // The special case against the one below: united, the lanes of each block bound its own wedge of material, so
        // the pair would get four lanes and stays apart as it is; with the edges running alike or against each other.
        for mirrored in [false, true] {
            let (mut world, bodies, stamped) = cubes_touching_along_an_edge(mirrored);
            let four = pairs_of_four(&world, &stamped);
            assert_eq!(four.len(), 1, "the line x = y = 10");
            let pair = &four[0];
            assert_eq!(pair.opposite, mirrored);
            assert_eq!(paired_by_participant(&world, pair), Some(true));
            // Relative to the edge of the first participant, a lane runs along it exactly if it travels the way that
            // edge runs, whichever edge it lies on.
            let first = world.edge(pair.edges[0]);
            let along = first.curve().eval(first.t1()) - first.curve().eval(first.t0());
            for e in pair.edges {
                for lane in world.edge(e).lanes() {
                    let travel = lane.end_point() - lane.start_point();
                    let want = if travel.dot(along) > 0.0 {
                        Direction::Along
                    } else {
                        Direction::Against
                    };
                    assert_eq!(relative(pair, lane), want, "{:?} on {e:?}", lane.id());
                }
            }
            let edges = world.edges().live();
            let joined = join(&mut world, &stamped);
            assert_eq!(joined.apart, vec![pair.edges]);
            assert!(joined.anew.is_empty());
            assert!(joined.at.is_empty(), "no joined edge ends anywhere");
            assert_eq!(world.edges().live(), edges, "nothing is joined");
            for (e, body) in pair.edges.into_iter().zip(bodies) {
                assert_eq!(
                    bodies_at(&world, e),
                    vec![body, body],
                    "each edge keeps the lanes of its own body"
                );
            }
            assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        }
    }

    #[test]
    fn a_pair_whose_participants_bound_empty_space_is_paired_anew_by_the_wedges() {
        let (mut world, bodies, stamped) = cubes_left_touching_along_an_edge();
        let four = pairs_of_four(&world, &stamped);
        assert_eq!(four.len(), 1, "the line x = y = 10");
        let pair = four[0].clone();
        assert_eq!(paired_by_participant(&world, &pair), Some(false));
        let live: Vec<EdgeId> = stamped
            .pairs
            .iter()
            .filter(|p| p.edges.iter().all(|&e| world.edges().try_get(e).is_some()))
            .map(|p| p.edges[0])
            .collect();
        let joined = join(&mut world, &stamped);
        let [a, b] = pair.edges;
        assert_eq!(joined.anew.len(), 1);
        let second = joined.anew[0];
        assert_eq!(joined.apart, vec![[a, second]], "only the pair paired anew is apart");
        assert!(
            world.edges().try_get(b).is_none(),
            "the edge of the second participant is merged away"
        );
        let at: BTreeSet<VertexId> = live.iter().flat_map(|&e| ends(&world, e)).collect();
        assert_eq!(
            joined.at, at,
            "the ends of the joined pairs and of the pair paired anew"
        );
        assert_eq!(
            ends(&world, second),
            ends(&world, a),
            "the new edge shares the vertices until they are separated"
        );
        for e in [a, second] {
            let mut of = bodies_at(&world, e);
            of.sort_unstable();
            assert_eq!(of, bodies.to_vec(), "a lane of either participant");
            // The faces of the cube [0, 10]² at the line lie below x + y = 20, those of [10, 20]² above.
            let sides: Vec<bool> = world
                .edge(e)
                .faces()
                .map(|f| {
                    let p = f.point(f.inner_point());
                    p.x + p.y < 20.0
                })
                .collect();
            assert_eq!(sides[0], sides[1], "the faces of {e:?} bound one cube");
        }
    }

    #[test]
    fn separate_fans_gives_each_piece_its_own_vertices_at_the_ends_of_a_line() {
        let (mut world, bodies, stamped) = cubes_left_touching_along_an_edge();
        let line = pairs_of_four(&world, &stamped)[0].edges[0];
        let joined = join(&mut world, &stamped);
        let pinched: Vec<VertexId> = joined
            .at
            .iter()
            .copied()
            .filter(|&v| world.vertex(v).fans() > 1)
            .collect();
        let mut ends_of_line = ends(&world, line);
        ends_of_line.sort_unstable();
        assert_eq!(
            pinched, ends_of_line,
            "the two cubes meet at the ends of the line, elsewhere one fan"
        );
        assert!(pinched.iter().all(|&v| world.vertex(v).fans() == 2));
        let fans = separate_fans(&mut world, &joined.at).expect("each piece is a manifold");
        assert_eq!(fans.separated.len(), 2, "both ends of the line, in ascending order");
        let mut edges = Vec::new();
        for (vertices, &v) in fans.separated.iter().zip(&pinched) {
            assert_eq!(vertices.len(), 2);
            assert_eq!(vertices[0], v, "the vertex keeps the first fan");
            for &p in vertices {
                assert_eq!(world.vertex(p).fans(), 1);
                assert_eq!(world.vertex(p).point(), world.vertex(v).point());
                edges.extend(world.vertex(p).edges().map(|e| e.id()));
            }
        }
        edges.sort_unstable();
        let mut listed = fans.edges.clone();
        listed.sort_unstable();
        assert_eq!(listed, edges, "the edges at the separated vertices");
        let pieces = regrouped(&mut world, bodies);
        assert_eq!(pieces.len(), 2, "two cubes");
        let mut all = Vec::new();
        for &piece in &pieces {
            let body = world.body(piece);
            let counts = (body.faces().count(), body.edges().count(), body.vertices().count());
            assert_eq!(counts, (6, 12, 8), "a cube");
            all.extend(body.vertices().map(|v| v.id()));
        }
        all.sort_unstable();
        all.dedup();
        assert_eq!(all.len(), 16, "no vertex is shared");
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn separate_fans_leaves_vertices_of_one_fan_and_vertices_that_are_gone() {
        let (mut world, _, stamped) = overlapping_blocks();
        let gone: Vec<VertexId> = stamped.pairs.iter().flat_map(|p| ends(&world, p.edges[1])).collect();
        let mut joined = join(&mut world, &stamped);
        assert!(
            gone.iter().all(|&v| world.vertices().try_get(v).is_none()),
            "merged away"
        );
        let vertices = world.vertices().live();
        joined.at.extend(gone);
        let fans = separate_fans(&mut world, &joined.at).expect("nothing to separate");
        assert!(fans.separated.is_empty() && fans.edges.is_empty());
        assert_eq!(world.vertices().live(), vertices);
        let empty = separate_fans(&mut world, &BTreeSet::new()).expect("nothing to separate");
        assert!(empty.separated.is_empty() && empty.edges.is_empty());
    }

    #[test]
    fn a_tangential_pair_of_two_lanes_each_stays_apart() {
        // The side of the column is tangent to the face x = 0 along the touch line: the wedges cannot be told apart.
        let (mut world, _, stamped) = bore_touching_a_wall();
        let four = pairs_of_four(&world, &stamped);
        assert_eq!(four.len(), 1, "the touch line");
        let pair = four[0].clone();
        assert_eq!(paired_by_participant(&world, &pair), None);
        let joined = join(&mut world, &stamped);
        assert!(joined.apart.contains(&pair.edges), "{:?}", joined.apart);
        assert!(joined.anew.is_empty());
        for e in pair.edges {
            assert_eq!(world.edge(e).data().lane_count(), 2);
        }
    }

    #[test]
    fn a_joined_edge_is_smooth_exactly_if_its_pair_is_tangential() {
        // The pairs are data: the same joins with one pair marked tangential, as a tangential cut piece marks it.
        let (mut world, _, mut stamped) = overlapping_blocks();
        stamped.pairs[1].tangential = true;
        join(&mut world, &stamped);
        let smooth: Vec<bool> = stamped
            .pairs
            .iter()
            .map(|p| world.edge(p.edges[0]).is_smooth())
            .collect();
        assert_eq!(smooth, vec![false, true, false, false]);
    }

    #[test]
    fn a_vertex_pinched_by_closed_edges_is_not_manifold() {
        // A cylinder of radius 10 about z less one of radius 5 about the x-parallel axis at y = 5, which touches its
        // wall from inside at (0, 10, 0): the intersection is a figure eight crossing itself there, its loops closed
        // edges, and the material is left in two opposite wedges at the crossing only.
        let mut world = World::new();
        let big = column(&mut world, 1, 0.0, 0.0, 10.0, -20.0, 40.0);
        let axis = Frame::new(Vec3::new(-20.0, 5.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let small = column_on(&mut world, 2, axis, 5.0, 40.0);
        let stamped = stamp(&mut world, [big, small]);
        subtract(&mut world, [big, small]);
        assert_eq!(stamped.pairs.len(), 2, "the loops of the eight");
        for pair in &stamped.pairs {
            assert!(world.edge(pair.edges[0]).is_closed(), "a closed edge");
        }
        let joined = join(&mut world, &stamped);
        assert!(joined.apart.is_empty());
        assert_eq!(joined.at.len(), 1, "the crossing");
        let crossing = world.vertex(*joined.at.first().expect("the crossing"));
        assert!(crossing.point().dist(Vec3::new(0.0, 10.0, 0.0)) <= crossing.tolerance());
        let point = crossing.point();
        let Err(ArrangementError::NotManifold(edges)) = separate_fans(&mut world, &joined.at) else {
            panic!("the crossing stays pinched");
        };
        assert!(!edges.is_empty());
        for e in edges {
            let at_crossing = world.edge(e).vertices().any(|v| v.point() == point);
            assert!(at_crossing, "{e:?} ends at the crossing");
        }
    }

    /// The edges of the world that are slits.
    fn slits(world: &World) -> Vec<EdgeId> {
        world
            .edges()
            .iter()
            .map(|(e, _)| e)
            .filter(|&e| world.edge(e).is_slit())
            .collect()
    }

    #[test]
    fn remove_slits_removes_a_cut_edge_that_ends_inside_its_face() {
        // A column of radius 10 about z from z = 0 and a cylinder of radius 10 about the x axis from x = -10 to 10,
        // united: each end of the cylinder touches the column along a line from its rim to its middle, where the
        // bottom ring of the column touches it. The face of the column there is gone, and the line is a slit of
        // the end.
        let mut world = World::new();
        let upright = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 30.0);
        let axis = Frame::new(Vec3::new(-10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let across = column_on(&mut world, 2, axis, 10.0, 20.0);
        let stamped = stamp(&mut world, [upright, across]);
        unite(&mut world, [upright, across]);
        join(&mut world, &stamped);
        let before = slits(&world);
        assert_eq!(before.len(), 2, "a slit in either end");
        let cut: BTreeSet<EdgeId> = stamped.pairs.iter().flat_map(|p| p.edges).collect();
        assert!(before.iter().all(|e| cut.contains(e)), "only cut edges are slits");
        remove_slits(&mut world, &stamped);
        assert_eq!(slits(&world), vec![]);
        assert!(before.iter().all(|&e| world.edges().try_get(e).is_none()));
        assert_eq!(regrouped(&mut world, [upright, across]).len(), 1);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn remove_slits_removes_a_cut_edge_that_bridges_two_loops_and_keeps_its_counterpart() {
        // The touch line of the bore bridges the circles of its cuts with the top and the bottom on the side of the
        // column; on the face x = 0 it separates two pieces and stays.
        let (mut world, _, stamped) = bore_touching_a_wall();
        let [wall, bridge] = pairs_of_four(&world, &stamped)[0].edges;
        join(&mut world, &stamped);
        assert_eq!(slits(&world), vec![bridge]);
        let face = world.edge(bridge).faces().next().expect("a lane").id();
        assert_eq!(
            world.face(face).loops().count(),
            1,
            "the bridge joins the two circles into one loop"
        );
        remove_slits(&mut world, &stamped);
        assert_eq!(slits(&world), vec![]);
        assert!(world.edges().try_get(bridge).is_none());
        assert_eq!(world.face(face).loops().count(), 2, "the circles bound the face again");
        assert_eq!(world.edge(wall).data().lane_count(), 2);
    }

    #[test]
    fn remove_slits_among_returns_the_vertices_its_slits_leave_and_passes_over_other_and_gone_edges() {
        // The bridge of the bore ends on the two circles, whose vertices stay with them; the wall is no slit, and an
        // edge given twice is gone the second time.
        let (mut world, _, stamped) = bore_touching_a_wall();
        let [wall, bridge] = pairs_of_four(&world, &stamped)[0].edges;
        join(&mut world, &stamped);
        let mut ends: Vec<VertexId> = world.edge(bridge).vertices().map(|v| v.id()).collect();
        ends.dedup();
        assert_eq!(ends.len(), 2, "a bridge between two circles");
        let left = remove_slits_among(&mut world, [wall, bridge, bridge]);
        assert_eq!(left, ends);
        assert!(world.edges().try_get(bridge).is_none());
        assert_eq!(world.edge(wall).data().lane_count(), 2);
        assert_eq!(remove_slits_among(&mut world, [wall]), vec![]);
    }

    #[test]
    fn a_loop_around_its_surface_stays_a_chain_when_a_slit_leaves_it() {
        // The mantle of a column of radius 2, whose lower ring is divided at the angles 1 and 3. A slit goes up from
        // each of the two vertices, and the one put in last comes last in the loop, which begins where that one stands:
        // the other lies between the two pieces of the ring.
        let mut world = World::new();
        let body = column(&mut world, 1, 0.0, 0.0, 2.0, 0.0, 10.0);
        let is_mantle = |face: &FaceRef<'_>| matches!(face.surface(), Surface::Cylinder(_));
        let mantle = world.body(body).faces().find(is_mantle).expect("a mantle").id();
        let ring = world
            .face(mantle)
            .edges()
            .find(|edge| edge.curve().eval(0.0).z.abs() < 1e-9)
            .expect("a lower ring")
            .id();
        let at = |world: &World, angle: f64, z: f64| {
            let Surface::Cylinder(cylinder) = world.face(mantle).surface() else {
                panic!("a mantle");
            };
            cylinder.eval(angle, z)
        };
        let mut feet = Vec::new();
        for angle in [1.0, 3.0] {
            let foot = at(&world, angle, 0.0);
            let vertex = world.add_vertex(foot, None, None);
            let edges: Vec<EdgeId> = world.face(mantle).edges().map(|edge| edge.id()).collect();
            let through = |&edge: &EdgeId| {
                let edge = world.edge(edge);
                edge.curve().eval(edge.project(foot).0).dist(foot) < 1e-9
            };
            let edge = edges.into_iter().find(through).expect("a piece of the ring");
            let t = world.edge(edge).project(foot).0;
            world.split_edge(edge, t, vertex);
            feet.push((angle, vertex));
        }
        assert!(world.edges().try_get(ring).is_some());
        let mut slits = Vec::new();
        for &(angle, foot) in &feet {
            let line = Line::new(at(&world, angle, 0.0), Vec3::Z);
            let tip = world.add_vertex(at(&world, angle, 4.0), None, None);
            let slit = world.add_edge(Curve::Line(line), 0.0, 4.0, Some(foot), Some(tip), None, None);
            let from = world
                .face(mantle)
                .lanes()
                .find(|lane| lane.start_vertex().map(|v| v.id()) == Some(foot));
            let from = from.expect("a lane from each foot").id();
            let up = LaneSpec {
                edge: slit,
                direction: Direction::Along,
                pcurve: PCurve::Line2(Line2::new(Vec2::new(angle, 0.0), Vec2::new(0.0, 1.0))),
            };
            world.insert_slit(mantle, from, vec![up]);
            slits.push(slit);
        }
        align_loops(&mut world, mantle);
        let lower = world.edge(slits[0]).lanes().next().expect("a slit").r#loop();
        assert_eq!(lower.lanes().count(), 6);
        assert!(world.face(mantle).loops().all(|l| l.is_aligned()));
        let (lower, winding) = (lower.id(), lower.winding());

        // Without the alignment the loop begins where the slit taken out last stood, with the end of a turn among its
        // lanes.
        let order = [slits[1], slits[0]];
        let mut parted = world.clone();
        for slit in order {
            parted.remove_slit(slit);
        }
        assert!(!parted.r#loop(lower).is_aligned());

        assert_eq!(remove_slits_among(&mut world, order).len(), 2);
        assert_eq!(world.r#loop(lower).lanes().count(), 2);
        assert!(world.face(mantle).loops().all(|l| l.is_aligned()), "a chain once round");
        assert_eq!(world.r#loop(lower).winding(), winding);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn remove_slits_without_slits_changes_nothing() {
        let (mut world, _, stamped) = overlapping_blocks();
        join(&mut world, &stamped);
        let counts = |w: &World| (w.faces().live(), w.edges().live(), w.vertices().live());
        let before = counts(&world);
        remove_slits(&mut world, &stamped);
        assert_eq!(counts(&world), before);
    }

    /// The loop run the other way round: the region on the other side.
    fn reversed(profile: ProfileLoop) -> ProfileLoop {
        let ProfileLoop { segments, mut corners } = profile;
        // The corner at the start of a segment is the end of the one before; reversed, it starts that one.
        corners[1..].reverse();
        ProfileLoop {
            segments: segments
                .into_iter()
                .rev()
                .map(|s| ProfileSegment {
                    direction: s.direction.reversed(),
                    ..s
                })
                .collect(),
            corners,
        }
    }

    /// Every edge of `body` along z between a plane and a cylinder, with the middle of its range: the cusps where the
    /// arc of a corner tip meets its lines.
    fn cusps(world: &World, body: BodyId) -> Vec<(EdgeId, f64)> {
        world
            .body(body)
            .edges()
            .filter(|e| matches!(e.curve(), Curve::Line(_)))
            .filter(|e| e.faces().any(|f| matches!(f.surface(), Surface::Cylinder(_))))
            .map(|e| (e.id(), (e.t0() + e.t1()) / 2.0))
            .collect()
    }

    #[test]
    fn the_wedge_of_a_cusp_is_a_knife_where_the_faces_bend_apart_and_a_crack_where_they_bend_together() {
        // The corner between the x and the y axis cut off by a circle of radius 5 tangent to both: at the tangent
        // points the material between line and arc has no angle. A square with that tip as a hole: the empty space
        // has none, and the material takes the full turn.
        let tip = corner_tip(0.0, PI / 2.0, 5.0, 0.0);
        let mut world = World::new();
        let knife = extruded(&mut world, 1, 0.0, std::slice::from_ref(&tip), 3.0);
        let square = [(-5.0, -5.0), (10.0, -5.0), (10.0, 10.0), (-5.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let outer = ProfileLoop {
            segments: (0..4)
                .map(|i| segment(square[i], square[(i + 1) % 4], i as u32 + 1))
                .collect(),
            corners: square.to_vec(),
        };
        let crack = extruded(&mut world, 2, 0.0, &[outer, reversed(tip)], 3.0);
        for (body, want) in [(knife, Cusp::Knife), (crack, Cusp::Crack)] {
            let cusps = cusps(&world, body);
            assert_eq!(cusps.len(), 2, "both tangent points");
            for (edge, t) in cusps {
                let edge = world.edge(edge);
                assert_eq!(edge.cusp_at(t, 2.0 * edge.tolerance()), Some(want));
            }
        }
    }

    #[test]
    fn a_pair_at_the_cusps_of_two_knives_touching_tip_to_tip_stays_apart() {
        // The special case of a pair whose participants bound their own wedges, at cusps: the corner tip at the axes
        // and the same turned by π about its tangent point (5, 0), united. Along x = 5, y = 0 all four faces are
        // tangent to the plane y = 0; the own faces of each tip bound a wedge of no angle, told by their curvatures.
        let mut world = World::new();
        let a = extruded(&mut world, 1, 0.0, &[corner_tip(0.0, PI / 2.0, 5.0, 0.0)], 3.0);
        let b = extruded(&mut world, 2, 0.0, &[corner_tip(PI, PI / 2.0, 5.0, 0.0)], 3.0);
        world
            .transform_body(b, &Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)))
            .expect("a rigid motion has an image of every body");
        let stamped = stamp(&mut world, [a, b]);
        unite(&mut world, [a, b]);
        let four = pairs_of_four(&world, &stamped);
        assert_eq!(four.len(), 1, "the line where the tips touch");
        let pair = &four[0];
        assert_eq!(paired_by_participant(&world, pair), Some(true));
        let joined = join(&mut world, &stamped);
        assert_eq!(joined.apart, vec![pair.edges]);
        assert!(joined.anew.is_empty());
        for (e, body) in pair.edges.into_iter().zip([a, b]) {
            assert_eq!(
                bodies_at(&world, e),
                vec![body, body],
                "each edge keeps the lanes of its own body"
            );
        }
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    #[test]
    fn a_pair_of_two_edges_of_one_participant_joins_like_any_other() {
        // A cut between two faces of one participant has an edge in each: here an edge of a block whose lanes were
        // parted onto two edges, one lane each, as the two pieces of a sheet hold a cut between them.
        let mut world = World::new();
        let cube = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let first = world.body(cube).edges().next().expect("an edge").id();
        let lane = world.edge(first).data().lanes().nth(1).expect("two lanes");
        let second = world.detach_lane(lane);
        let faces: BTreeSet<FaceId> = [first, second]
            .iter()
            .flat_map(|&e| world.edge(e).faces().map(|f| f.id()))
            .collect();
        let pair = EdgePair {
            edges: [first, second],
            opposite: false,
            pcurves: Vec::new(),
            tangential: false,
            deviation: 0.0,
        };
        let stamped = Stamped {
            pairs: vec![pair],
            root: BTreeMap::new(),
            group_vertex: vec![BTreeMap::new()],
            lonely: BTreeMap::new(),
        };
        let mut by_copy = world.clone();
        let bound = CopyJoin::between(&by_copy, [first, second], false).expect("two opposite Lanes");
        let lanes = bound.lanes;
        assert_eq!(
            lanes.map(|l| world.lane(l).direction()),
            [Direction::Along, Direction::Against]
        );
        CopyJoin::apply(&mut by_copy, [bound]);
        assert!(CopyJoin::between(&by_copy, [first, second], false).is_none());
        assert_eq!(lanes.map(|l| by_copy.lane(l).edge().id()), [first, first]);
        assert_eq!(by_copy.check_topology(CheckScope::Operation), vec![]);
        let joined = join(&mut world, &stamped);
        assert!(joined.apart.is_empty() && joined.anew.is_empty());
        assert!(world.edges().try_get(second).is_none(), "the second edge goes");
        assert_eq!(
            by_copy.edge(first).data().lanes().collect::<Vec<_>>(),
            world.edge(first).data().lanes().collect::<Vec<_>>()
        );
        let at: BTreeSet<FaceId> = world.edge(first).faces().map(|f| f.id()).collect();
        assert_eq!(at, faces, "the first edge holds the lanes of both");
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    }

    /// A block whose edge `e` (a line of a face on a plane) has one of its lanes moved by `offset` across in the
    /// parameter plane, so that the edge deviates by that much from that face, with the tolerance `tol`.
    fn deviating(offset: f64, tol: Option<f64>) -> (World, EdgeId) {
        let mut world = World::new();
        let body = crate::boolean_tests::block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (e, lane) = (edge.id(), edge.lanes().next().expect("two lanes").id());
        let PCurve::Line2(line) = world.lane(lane).pcurve().clone() else {
            unreachable!("the lanes of a block are lines in the planes of its faces")
        };
        let across = pm_numerics::Vec2::new(-line.direction().y, line.direction().x);
        let moved = pm_geometry::Line2::new(line.origin() + across * offset, line.direction());
        world.lane_mut(lane).set_pcurve(PCurve::Line2(moved));
        if let Some(tol) = tol {
            world.edge_mut(e).set_tol(tol);
        }
        (world, e)
    }

    #[test]
    fn a_kept_vertex_holds_both_as_far_as_a_vertex_may() {
        // Two edges side by side, their vertices with the tolerance `tol` and `apart` from each other: the kept ones
        // reach over both. Where that is farther than a vertex may store, they keep theirs, which as that of a group
        // holds the way between them.
        let limit = pm_numerics::MAX_LOCAL_TOL;
        for (tol, apart, kept) in [
            (0.2 * limit, 0.1 * limit, 0.3 * limit),
            (0.7 * limit, 0.35 * limit, 0.7 * limit),
        ] {
            let mut world = World::new();
            let mut edge = |y: f64| {
                let ends = [Vec3::new(0.0, y, 0.0), Vec3::new(1.0, y, 0.0)];
                let [start, end] = ends.map(|p| world.add_vertex(p, Some(tol), None));
                let line = Curve::Line(pm_geometry::Line::new(ends[0], Vec3::X));
                world.add_edge(line, 0.0, 1.0, Some(start), Some(end), None, None)
            };
            let edges = [edge(0.0), edge(apart)];
            let ends = merge_ends(&mut world, edges, false).expect("edges with vertices");
            for v in ends {
                assert!((world.vertex(v).tolerance() - kept).abs() < 1e-12);
            }
            assert_eq!(world.vertices().live(), 2);
        }
    }

    #[test]
    fn sealing_grows_the_tolerance_to_what_the_edge_deviates() {
        // From a local tolerance and, for a curve that is not analytic, from the floor of the tolerances alike. An
        // analytic edge at the floor is not measured, only its vertices. Beyond the bound of the model the operation
        // fails.
        let (offset, measured) = (3.0 * LINEAR_RESOLUTION, 2.0 * LINEAR_RESOLUTION);
        let sealed = |(mut world, e): (World, EdgeId)| {
            seal_tolerances(&mut world, &[e]).expect("within the model");
            let edge = world.edge(e);
            let of_vertices = edge.vertices().map(|v| v.tolerance()).collect::<Vec<_>>();
            assert_eq!(of_vertices.len(), 2);
            assert!(
                of_vertices.iter().all(|tol| (tol - offset).abs() < 1e-9),
                "{of_vertices:?}"
            );
            edge.tolerance()
        };
        assert!((sealed(deviating(offset, Some(measured))) - offset).abs() < 1e-9);
        assert_eq!(sealed(deviating(offset, None)), LINEAR_RESOLUTION);
        let (mut world, e) = deviating(offset, None);
        let edge = world.edge(e);
        let ends = [edge.t0(), edge.t1()].map(|t| edge.curve().eval(t));
        assert_eq!((edge.t0(), edge.t1()), (0.0, 1.0), "the range of a segment of a spline");
        let spline = pm_geometry::NurbsCurve::bezier(ends.to_vec()).expect("a segment");
        world.edge_mut(e).set_curve(Curve::Nurbs(std::sync::Arc::new(spline)));
        assert!((sealed((world, e)) - offset).abs() < 1e-9);
        let (mut world, e) = deviating(2.0 * pm_numerics::MAX_LOCAL_TOL, Some(measured));
        assert!(matches!(seal_tolerances(&mut world, &[e]), Err(Unsealed { .. })));
    }
}
