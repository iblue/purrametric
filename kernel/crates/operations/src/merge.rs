//! Merging faces after an operation: faces side by side on one surface become one face, and two edges left at a
//! vertex between them alone, on one curve, become one edge. A boolean leaves such faces where the operands meet on
//! a common plane or cylinder (the cap of an extrusion beside the face it was sketched on, two pieces of a face whose
//! counterpart between them went), and such vertices where the edge that ended there went with the merge.
//!
//! Not part of the boolean, which does not clean up: merging joins the names of the faces, so the feature decides to
//! call it, after its booleans.
//!
//! Only what the operation touched is looked at: the faces across the edges it passes, the vertices of those edges
//! and the vertices of the edges the merges remove, so the cost does not depend on the size of the bodies.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::FaceExtent;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::DistanceCheck;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveContinuation, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval, unroll};
use pm_numerics::{
    Box2, Comparison, DisjointSets, MAX_LOCAL_TOL, Vec3, classify, compare_exact, compare_parameters,
    compare_with_tolerance, exceeds_stored_tolerance, larger_tolerance, largest_exact, same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, VertexId, VertexRef, World};
use pm_trace::{Module, Span, Trace};

use crate::CONVEXITY_SAMPLES;
use crate::align::align_loops;

/// See [`crate::OperationsWorld::merge_blended`].
pub(crate) fn merge_blended(world: &mut World, faces: &[FaceId]) {
    let mut edges: Vec<EdgeId> = faces
        .iter()
        .flat_map(|&f| world.face(f).edges().map(|e| e.id()))
        .collect();
    edges.sort_unstable();
    edges.dedup();
    merge_faces_along(world, &edges);
}

/// See [`crate::OperationsWorld::merge_faces_along`].
pub(crate) fn merge_faces_along(world: &mut World, edges: &[EdgeId]) {
    Trace::span(Span::MergeFaces, Module::Operations, || {
        let mut pending = groups(world, edges);
        let mut ends: BTreeSet<VertexId> = edges
            .iter()
            .copied()
            .filter(|&e| world.edges().try_get(e).is_some())
            .flat_map(|e| world.edge(e).vertices().map(|v| v.id()))
            .collect();
        // Removing a Face exposes ends at which two Edges can become one. Removing such a Vertex in turn changes
        // the lanes a Face must transfer, so a group still apart must be considered on the remaining Edges.
        loop {
            pending.retain_mut(|group| {
                let keep = group[0];
                let initial = group.len();
                loop {
                    let before = group.len();
                    group.retain(|&m| {
                        if m == keep || !adjacent(world, keep, m) {
                            return true;
                        }
                        let Some(pcurves) = curves_on(world, keep, m) else {
                            return true;
                        };
                        // Equal blend definitions can have data over different intervals. Preserve the data
                        // under the incoming Lanes before transferring their unchanged PCurves.
                        let surface = world.face(keep).surface();
                        if pcurves.is_empty()
                            && matches!(surface, Surface::Blend(_))
                            && let Some(larger) = surface.with_data_over(world.face(m).uv_box())
                        {
                            world.face_mut(keep).set_surface(larger);
                        }
                        ends.extend(world.merge_faces(keep, m, pcurves));
                        false
                    });
                    if group.len() == before {
                        break;
                    }
                }
                if group.len() < initial {
                    align_loops(world, keep);
                }
                group.len() > 1
            });
            let mut changed = false;
            for v in std::mem::take(&mut ends) {
                if world.vertices().try_get(v).is_some() {
                    merge_edges_at(world, v);
                    changed |= world.vertices().try_get(v).is_none();
                }
            }
            if pending.is_empty() || !changed {
                break;
            }
        }
    });
}

/// See [`crate::OperationsWorld::close_empty_faces`]. `grow_to` is the tolerance up to which the edge that stays and
/// its vertices may grow where the face beyond needs it, as an import allows for what a file joins; none for an
/// operation, whose edges keep the tolerances they have.
///
/// # Preconditions
/// The faces across `edges` belong to a valid body; `edges` may contain edges that no longer exist. `grow_to` is
/// finite and not negative.
///
/// # Cost
/// As [`crate::OperationsWorld::close_empty_faces`].
pub(crate) fn close_empty_faces(world: &mut World, edges: &[EdgeId], grow_to: Option<f64>) -> Vec<EdgeId> {
    let faces: BTreeSet<FaceId> = edges
        .iter()
        .filter(|&&e| world.edges().try_get(e).is_some())
        .flat_map(|&e| world.edge(e).faces().map(|f| f.id()))
        .collect();
    let mut kept = Vec::new();
    for f in faces {
        if world.faces().try_get(f).is_none() {
            continue;
        }
        let Some(closing) = Closing::of(world, f, grow_to) else {
            continue;
        };
        kept.push(closing.apply(world));
    }
    kept
}

/// How a face that bounds nothing is closed: what [`Closing::of`] decides and [`Closing::apply`] does.
///
/// Invariant: `keep` and `remove` are the two edges of the only loop of `face`, each with its other lane in another
/// face; `across` is the face of the other lane of `remove`, and `pcurve` the curve of `keep` in its parameter plane
/// over the range of `keep`, within `tol` of the curve; `ends` are the vertices of `keep` with the tolerance the ends
/// of that curve need. Established by [`Closing::of`], for the world it read.
struct Closing {
    /// The face that goes.
    face: FaceId,
    /// The edge that stays, the one with the smaller ID.
    keep: EdgeId,
    /// The edge that goes into it.
    remove: EdgeId,
    /// Whether the two edges run against each other.
    opposite: bool,
    /// The face beyond `remove`, in which `keep` takes its lane.
    across: FaceId,
    /// The curve of `keep` in the parameter plane of `across`.
    pcurve: PCurve,
    /// The tolerance of `keep` afterwards.
    tol: f64,
    /// The start and the end vertex of `keep`, each with the tolerance it has afterwards.
    ends: [(VertexId, f64); 2],
}

impl Closing {
    /// How `f` is closed if it bounds nothing: its only loop has two edges with the same ends, each with a lane in
    /// another face, that lie on each other ([`two_edges_on_each_other`]). The edge with the smaller ID stays and takes
    /// the lane of the other in the face beyond, with its own curve laid onto that surface: the section in closed form
    /// where there is one ([`section`]), otherwise fitted ([`GeometricAlgorithmsCurve::pcurve_on`]). Its tolerance is
    /// what it then deviates there (the deviation of the section, or the one measured for the fit as the full check
    /// measures it), at least the larger of the two it joins.
    ///
    /// None where the face bounds something, and where the edge that stays or one of its vertices would need more than
    /// the limit: the larger of the tolerances of the two edges, or `grow_to` where that is given and larger.
    ///
    /// # Cost
    /// Two measurements of the largest distance of one edge from the other; for a face that closes a closed form of
    /// curve × surface or a fit, and the deviation of the curve from the surface.
    fn of(world: &World, f: FaceId, grow_to: Option<f64>) -> Option<Closing> {
        let (keep, remove, opposite) = two_edges_on_each_other(world, f)?;
        let across = world.edge(remove).lanes().find(|l| l.face().id() != f)?.face();
        let e = world.edge(keep);
        let (t0, t1) = (e.t0(), e.t1());
        let held = larger_tolerance(e.tolerance(), world.edge(remove).tolerance());
        let limit = grow_to.map_or(held, |grown| larger_tolerance(held, grown));
        let surface = across.surface();
        let (pcurve, deviation) = measured_section(e, (t0, t1), surface, across.uv_box(), limit).or_else(|| {
            let (fitted, _) = e.curve().pcurve_on(surface, t0, t1, false).ok()?;
            let deviation = e.curve().deviation_on_surface(surface, &fitted, t0, t1);
            Some((fitted, deviation))
        })?;
        let tol = larger_tolerance(held, deviation);
        let end = |v: VertexRef<'_>, t: f64| holding(v, [pcurve.eval_on(surface, t)], limit);
        let ends = [end(e.start()?, t0)?, end(e.end()?, t1)?];
        may_grow_to(tol, limit).then(|| Closing {
            face: f,
            keep,
            remove,
            opposite,
            across: across.id(),
            pcurve,
            tol,
            ends,
        })
    }

    /// Closes the face in `world`: the face goes, the two edges become the one that stays, between the faces beyond
    /// them, with the tolerances [`Closing::of`] found, which the world admits ([`World::raise_tolerance_bound`], only
    /// more than it did where a tolerance grows). The edge is smooth or not as its faces now meet at its middle, and
    /// the loops of the face that got its lane are aligned again. Returns the edge that stays.
    ///
    /// # Preconditions
    /// `world` is the world the closing was decided for, unchanged since.
    ///
    /// # Cost
    /// O(lanes of the face and of the loops of the face beyond).
    fn apply(self, world: &mut World) -> EdgeId {
        world.raise_tolerance_bound(self.tol);
        world.remove_face(self.face);
        world.merge_edges(self.keep, self.remove, self.opposite, vec![self.pcurve], self.tol);
        hold(world, self.ends);
        world.edge_mut(self.keep).set_smooth(false);
        let smooth = world.edge(self.keep).joins_smoothly_along(CONVEXITY_SAMPLES);
        world.edge_mut(self.keep).set_smooth(smooth);
        align_loops(world, self.across);
        self.keep
    }
}

/// `vertex` with the tolerance with which it holds `ends`, the points where what ends at it ends: its own if they lie
/// within that as the full check judges it ([`exceeds_stored_tolerance`]), otherwise the distance of the farthest. None
/// where that is more than `limit`.
///
/// # Cost
/// O(points).
fn holding(vertex: VertexRef<'_>, ends: impl IntoIterator<Item = Vec3>, limit: f64) -> Option<(VertexId, f64)> {
    let off = largest_exact(
        ends.into_iter().map(|end| end.dist(vertex.point())),
        0.0,
        "distances of one vertex, the largest of which its tolerance covers; a tie changes nothing",
    );
    if !exceeds_stored_tolerance(off, vertex.tolerance()) {
        return Some((vertex.id(), vertex.tolerance()));
    }
    may_grow_to(off, limit).then_some((vertex.id(), off))
}

/// Whether a tolerance may grow to `tol`, bounded by `limit`.
fn may_grow_to(tol: f64, limit: f64) -> bool {
    compare_exact(
        tol,
        limit,
        "a tolerance against the limit it may grow to: the limit is the contract, a tolerance at it is kept",
    ) != Ordering::Greater
}

/// Gives the vertices `ends` the tolerances [`holding`] found for them, which the world admits
/// ([`World::raise_tolerance_bound`]).
///
/// # Cost
/// O(1).
fn hold(world: &mut World, ends: [(VertexId, f64); 2]) {
    for (vertex, tol) in ends {
        world.raise_tolerance_bound(tol);
        world.vertex_mut(vertex).raise_tol(tol);
    }
}

/// The two edges of the only loop of `f`, the one with the smaller ID first, with whether they run against each other,
/// if they have the same two ends, each has a lane in another face, and they lie on each other: every point of each
/// lies within the sum of their largest tolerances of the other, as far as each edge may lie from its exact place, its
/// ends included ([`EdgeRef::largest_tolerance`]). Measured both ways
/// ([`GeometricAlgorithmsCurve::max_distance_to_piece`]): an edge that bulges away from the other between their ends
/// bounds an area with it.
///
/// # Cost
/// Two measurements of the largest distance of a curve from a piece of another.
fn two_edges_on_each_other(world: &World, f: FaceId) -> Option<(EdgeId, EdgeId, bool)> {
    let face = world.face(f);
    let mut loops = face.loops();
    let only = loops.next()?;
    if loops.next().is_some() {
        return None;
    }
    let lanes: Vec<_> = only.lanes().collect();
    let [p, q] = lanes[..] else {
        return None;
    };
    let (a, b) = (p.edge(), q.edge());
    if a.id() == b.id() || a.lanes().count() != 2 || b.lanes().count() != 2 {
        return None;
    }
    let (Some(a0), Some(a1), Some(b0), Some(b1)) = (a.start(), a.end(), b.start(), b.end()) else {
        return None;
    };
    if a0.id() == a1.id() {
        return None;
    }
    let opposite = if (a0.id(), a1.id()) == (b0.id(), b1.id()) {
        false
    } else if (a0.id(), a1.id()) == (b1.id(), b0.id()) {
        true
    } else {
        return None;
    };
    let reach = a.largest_tolerance() + b.largest_tolerance();
    let on = |x: EdgeRef<'_>, y: EdgeRef<'_>| {
        matches!(
            x.curve()
                .max_distance_to_piece(y.curve(), x.t0(), x.t1(), y.t0(), y.t1(), reach),
            DistanceCheck::Within(_)
        )
    };
    (on(a, b) && on(b, a)).then(|| (a.id().min(b.id()), a.id().max(b.id()), opposite))
}

/// See [`crate::OperationsWorld::merges_faces`].
pub(crate) fn merges_faces(world: &World, a: FaceId, b: FaceId) -> bool {
    matches!(world.face(a).shares_surface(world.face(b)), Ok(true)) && curves_on(world, a.min(b), a.max(b)).is_some()
}

/// The groups of faces across `edges` that lie on one surface, each sorted, ordered by their first face: every pair
/// of faces across one of the edges is asked once whether it shares its surface, and the pairs that do are joined
/// into groups together, so that the result does not depend on the order of the edges. A pair whose question fails
/// ([`pm_geometric_algorithms::IntersectionError`] from the closed form) stays apart, as faces side by side on one
/// surface are allowed.
///
/// # Cost
/// O(edges · log) for the pairs and [`FaceAlgorithmsFaceRef::shares_surface_with`] per pair, with what the extent of
/// a face computes kept for its further pairs.
fn groups(world: &World, edges: &[EdgeId]) -> Vec<Vec<FaceId>> {
    let mut pairs: BTreeSet<(FaceId, FaceId)> = BTreeSet::new();
    for &e in edges {
        if world.edges().try_get(e).is_none() {
            continue;
        }
        let faces: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
        if let [a, b] = faces[..]
            && a != b
        {
            pairs.insert((a.min(b), a.max(b)));
        }
    }
    // One extent per face: a plate with a thousand holes is in a pair with every hole.
    let mut extents: BTreeMap<FaceId, FaceExtent<'_>> = BTreeMap::new();
    let shared: Vec<(FaceId, FaceId)> = pairs
        .into_iter()
        .filter(|&(a, b)| {
            let (fa, fb) = (world.face(a), world.face(b));
            extents.entry(a).or_insert_with(|| FaceExtent::new(fa));
            extents.entry(b).or_insert_with(|| FaceExtent::new(fb));
            matches!(fa.shares_surface_with(fb, [&extents[&a], &extents[&b]]), Ok(true))
        })
        .collect();
    let faces: Vec<FaceId> = shared
        .iter()
        .flat_map(|&(a, b)| [a, b])
        .collect::<BTreeSet<FaceId>>()
        .into_iter()
        .collect();
    let index = |f: FaceId| faces.binary_search(&f).expect("a face of a pair");
    let mut sets = DisjointSets::new(faces.len());
    for &(a, b) in &shared {
        sets.union(index(a), index(b));
    }
    sets.groups_of(&faces)
}

/// True if an edge has one lane in each face at one place: there the faces continue each other. Two pieces of a face
/// that meets itself along an edge (the side face of a twisted sweep on both rims of one side edge, cut across the
/// ring) lie on one surface and share pieces of that edge at two places of it
/// ([`pm_topology::EdgeRef::lies_at_two_places`]), where they meet at the angle of the profile: merged across it, the
/// boolean of a cut across such a ring joined their loops where nothing joins them.
fn adjacent(world: &World, a: FaceId, b: FaceId) -> bool {
    world
        .face(b)
        .lanes()
        .any(|l| l.partner().is_some_and(|p| p.face().id() == a) && !l.edge().lies_at_two_places())
}

/// The curves in the parameter plane of `keep` for the lanes of `remove`, in the order of its loops and their lanes,
/// as [`World::merge_faces`] takes them: empty if both have the same surface and facing; otherwise a lane on an edge
/// shared with `keep` takes the curve of the lane of `keep` there, and every other lane the curve of the section of
/// its Edge on the surface of `keep`. Every object the lane belongs to must hold it within its own tolerance:
/// the Edge over the whole range and the Vertices at its ends. The distance from a Vertex to the end of the lane
/// includes both the offset of the Edge from the Vertex and the offset of the lane from the Edge. Empty if any
/// lane cannot move without growing a tolerance.
///
/// # Cost
/// An intersection of Curve and Surface and at most two endpoint evaluations per lane away from the shared Edges.
fn curves_on(world: &World, keep: FaceId, remove: FaceId) -> Option<Vec<PCurve>> {
    let (k, r) = (world.face(keep), world.face(remove));
    if k.surface() == r.surface() && k.facing() == r.facing() {
        return Some(Vec::new());
    }
    let uv = k.uv_box();
    r.lanes()
        .map(|lane| {
            if let Some(p) = lane.partner().filter(|p| p.face().id() == keep) {
                return Some(p.pcurve().clone());
            }
            let e = lane.edge();
            section(e, (e.t0(), e.t1()), k.surface(), uv, e.tolerance()).filter(|pcurve| {
                e.vertices()
                    .zip([e.t0(), e.t1()])
                    .all(|(v, t)| v.point().coincides(pcurve.eval_on(k.surface(), t), v.tolerance()))
            })
        })
        .collect()
}

/// The curve in the parameter plane of `surface` of the curve of `edge` over `range`, if the curve lies on it over the
/// whole range within `tol`: by the curve of a lane of the edge whose face lies on `surface` (the topology knows the
/// surfaces the curve of an edge lies on, the curve does not, e.g. the data of an intersection), otherwise by the
/// intersection of Curve and Surface ([`FaceAlgorithmsEdgeRef::intersect_surface`]). The requested section must
/// fit the Edge itself. A section within the combined tolerances of two objects need not fit either of them.
/// `uv` is the range of the Face, which bounds the points the intersection drops.
///
/// # Preconditions
/// `range` lies in the domain of the curve of the edge and of the curves of its lanes.
pub(crate) fn section(
    edge: EdgeRef<'_>,
    (t0, t1): (f64, f64),
    surface: &Surface,
    uv: Box2,
    tol: f64,
) -> Option<PCurve> {
    measured_section(edge, (t0, t1), surface, uv, tol).map(|(pcurve, _)| pcurve)
}

/// [`section`] with the largest distance of the curve from the surface over the range, at most `tol`.
///
/// # Preconditions
/// As for [`section`].
fn measured_section(
    edge: EdgeRef<'_>,
    (t0, t1): (f64, f64),
    surface: &Surface,
    uv: Box2,
    tol: f64,
) -> Option<(PCurve, f64)> {
    let x = edge.intersect_surface(surface, t0, t1, uv, tol).ok()?;
    match x.sections.as_slice() {
        [s] if covers(s, (t0, t1), tol) => Some((s.pcurve.clone(), s.deviation)),
        _ => None,
    }
}

/// True if the section `s` covers the whole range [t0, t1] it was asked over and lies within `tol` of the surface.
/// The ends of a section over the whole range are those of the range, which the intersection passes on as given.
fn covers(s: &pm_geometric_algorithms::CurveSurfaceSection, (t0, t1): (f64, f64), tol: f64) -> bool {
    compare_exact(
        s.t0,
        t0,
        "the ends of a section against the range it was asked over, whose ends the intersection passes on",
    ) == Ordering::Equal
        && compare_exact(
            s.t1,
            t1,
            "the ends of a section against the range it was asked over, whose ends the intersection passes on",
        ) == Ordering::Equal
        && compare_exact(
            s.deviation,
            tol,
            "a deviation against the tolerance it is checked against: the tolerance is the contract, a deviation at \
             it holds",
        ) != Ordering::Greater
}

/// Merges the two edges at `vertex` into one if it has no other edge, both run between the same faces, and the
/// second lies on the curve of the first (the one with the smaller ID, which keeps it), continuing it beyond the
/// vertex; see [`continuation`]. The lanes of the kept edge keep their curves in the parameter plane where the lanes
/// of the other edge in the same face have the same curve (the pieces of a split edge share it), otherwise they get
/// the section of the grown edge on the surface of their face, as for a merge of faces; without one the edges stay
/// apart. On a periodic surface the loops are aligned again. A kept edge that closes over one period of its curve
/// becomes a ring edge ([`ring`]), as does a closed edge found alone at `vertex`.
///
/// The vertices at the ends of the grown edge hold it ([`holding`]). The pieces of one curve end where they did. Where
/// the kept edge runs on to the far vertex with other curves than the second edge had there, it ends beside that vertex
/// by up to the tolerance of an edge, which may be more than that of the vertex. The vertex then takes the distance as
/// its tolerance, at most [`pm_numerics::MAX_LOCAL_TOL`], what an operation leaves. Farther off, the edges stay apart.
///
/// # Cost
/// O(1) closed forms and a projection, plus the loops of the lanes of the edges.
pub(crate) fn merge_edges_at(world: &mut World, vertex: VertexId) {
    let edges: Vec<EdgeId> = world.vertex(vertex).edges().map(|e| e.id()).collect();
    let (keep, other) = match edges[..] {
        [a, b] => (a.min(b), a.max(b)),
        [e] => {
            ring(world, e);
            return;
        }
        _ => return,
    };
    let faces = |e: EdgeId| {
        let mut f: Vec<FaceId> = world.edge(e).faces().map(|f| f.id()).collect();
        f.sort_unstable();
        f
    };
    if faces(keep) != faces(other) || world.edge(keep).is_closed() || world.edge(other).is_closed() {
        return;
    }
    let Some((t, shared, joined)) = continuation(world, vertex, keep, other) else {
        return;
    };
    let t = closing_end(world, vertex, keep, other, t);
    let (k, o) = (world.edge(keep), world.edge(other));
    let at_end = k.end().map(|v| v.id()) == Some(vertex);
    let far = o.vertices().find(|v| v.id() != vertex);
    let (range, ends) = if at_end {
        ((k.t0(), t), [k.start(), far])
    } else {
        ((t, k.t1()), [far, k.end()])
    };
    let tol = larger_tolerance(k.tolerance(), o.tolerance());
    // The lanes of the edge they become run through the vertex in the domains of their surfaces: a vertex where the
    // run passes a pole stays, since no curve in the parameter plane passes the pole.
    let held = |pcurves: &[PCurve]| {
        k.lanes()
            .zip(pcurves)
            .all(|(lane, pcurve)| lane.face().surface().holds_pcurve(pcurve, range, tol))
    };
    // The vertices at its ends with the tolerances with which they hold `curve` and `pcurves` there.
    let held_at_ends = |curve: &Curve, pcurves: &[PCurve]| {
        let end = |v: Option<VertexRef<'_>>, t: f64| {
            let lanes = k.lanes().zip(pcurves);
            let on_faces = lanes.map(|(lane, pcurve)| pcurve.eval_on(lane.face().surface(), t));
            holding(v?, on_faces.chain([curve.eval(t)]), MAX_LOCAL_TOL)
        };
        Some([end(ends[0], range.0)?, end(ends[1], range.1)?])
    };
    // The data of an intersection continued by those of another trace of the same branch: the edge takes the curve
    // joined over both, and its lanes the curves joined in their parameter planes.
    if let Some(joined) = joined {
        if !held(&joined.pcurves) {
            return;
        }
        let Some(ends) = held_at_ends(&joined.curve, &joined.pcurves) else {
            return;
        };
        let touched: Vec<FaceId> = faces(keep);
        world.merge_edges_at_along(vertex, keep, t, joined.curve, joined.pcurves.to_vec(), tol);
        hold(world, ends);
        for f in touched {
            align_loops(world, f);
        }
        ring(world, keep);
        return;
    }
    let at = if at_end { k.t1() } else { k.t0() };
    let (mut changed, mut moved) = (false, false);
    let mut pcurves = Vec::with_capacity(2);
    for lane in k.lanes() {
        let face = lane.face();
        // The pieces of a split edge share the curve of each lane, but aligning a loop that winds about a periodic
        // surface moves the curves of single lanes by a period: the kept curve then still holds over the other range,
        // because the surface repeats, and the loop is aligned again after the merge.
        let along = o.lane_in(face.id()).map(|l| l.pcurve());
        let same = along.filter(|&a| face.surface().unrolled_pcurve(lane.pcurve(), at, a.eval(at)) == *a);
        if shared && let Some(a) = same {
            moved |= a != lane.pcurve();
            pcurves.push(lane.pcurve().clone());
            continue;
        }
        let Some(pcurve) = section(k, range, face.surface(), face.uv_box(), tol) else {
            return;
        };
        pcurves.push(pcurve);
        changed = true;
    }
    if !held(&pcurves) {
        return;
    }
    // The pieces of one curve whose lanes share their curves end where they did, and so does the edge they become.
    let ends = if shared && !changed {
        None
    } else {
        let Some(ends) = held_at_ends(k.curve(), &pcurves) else {
            return;
        };
        Some(ends)
    };
    let touched: Vec<FaceId> = faces(keep);
    world.merge_edges_at(vertex, keep, t, if changed { pcurves } else { Vec::new() }, tol);
    if let Some(ends) = ends {
        hold(world, ends);
    }
    if changed || moved {
        for f in touched {
            align_loops(world, f);
        }
    }
    ring(world, keep);
}

/// The end `t` on the curve of `keep` of the edge that `keep` and `other` merged at `vertex` make, where it closes: the
/// far vertex of `other` is the other end of `keep`, and the curve of `keep` has a period. Then both are parameters of
/// that one vertex on one curve, and where `t` lies within the reach of twice its tolerance of that end one period on
/// (as [`continuation`] takes the two ends at `vertex` for one place), the edge ends there exactly: it runs over one
/// period of its curve. Otherwise, and for an edge that does not close, `t` as found.
///
/// # Cost
/// O(1).
fn closing_end(world: &World, vertex: VertexId, keep: EdgeId, other: EdgeId, t: f64) -> f64 {
    let (k, o) = (world.edge(keep), world.edge(other));
    let id = |v: Option<VertexRef<'_>>| v.map(|x| x.id());
    let at_end = id(k.end()) == Some(vertex);
    let far = if id(o.start()) == Some(vertex) {
        o.end()
    } else {
        o.start()
    };
    let (own_far, from) = if at_end { (k.start(), k.t0()) } else { (k.end(), k.t1()) };
    let (Some(far), Some(own_far), Some(period)) = (far, own_far, k.curve().period()) else {
        return t;
    };
    if far.id() != own_far.id() {
        return t;
    }
    let closed = if at_end { from + period } else { from - period };
    let reach = k.curve().parameter_reach(closed, far.tolerance() + far.tolerance());
    match compare_with_tolerance(t, closed, reach) {
        Comparison::Within => closed,
        Comparison::Less | Comparison::Greater => t,
    }
}

/// Turns `edge` into a ring edge ([`World::make_ring`]) if it is closed, alone at its vertex, runs over one period
/// of its curve, within the parameter resolution, and it and the curves of its lanes repeat over its range
/// ([`pm_topology::EdgeRef::repeats_over_range`]): then the vertex marks no place of the curve, and a split of the
/// ring anywhere keeps every curve over its range.
fn ring(world: &mut World, edge: EdgeId) {
    if !world.edge(edge).is_closed() {
        return;
    }
    let e = world.edge(edge);
    let alone = e.start().is_some_and(|v| v.edges().count() == 1);
    let one_period = e.curve().period().is_some_and(|p| same_parameter(e.t1() - e.t0(), p));
    if alone && one_period && e.repeats_over_range() {
        world.make_ring(edge);
    }
}

/// Where `other` ends on the curve of `keep` beyond `vertex`: the parameter t of its far vertex on the curve of
/// `keep`, and whether both describe the same curve object, so that the curves of their lanes may be shared. Empty
/// if `other` does not continue `keep`.
///
/// - **Pieces of one curve:** both have the same curve (equal values) and their ranges meet at the vertex: t is the far
///   end of `other`, exactly. Any kind of curve. The ranges meet where the parameters of both ends at the vertex are
///   one place of the curve: each end lies within the tolerance of the vertex of its point, so the two lie within the
///   change of the parameter that covers twice that tolerance. The pieces of a split edge share the parameter exactly;
///   two edges that came to lie on one curve from two intersections (two cuts of one ellipse that end at one point
///   of both) share it within what each intersection resolves. On a closed curve they also meet where the ends lie
///   whole periods apart (the last and the first piece of an ellipse cut at its start): t is then the far end of
///   `other` moved by these periods, and the curves of the lanes do not count as shared.
/// - **The same curve twice:** two lines or two circles, `other` lying on the curve of `keep` within the sum of their
///   tolerances (the largest distance of its points from the whole curve), and its far vertex on the curve beyond
///   the vertex within that sum: e.g. two edges on one line from two operands of a boolean. The projection onto the
///   whole line, or onto one period of the circle beyond the vertex and then the middle of `other` on the grown
///   piece, so that `other` is not the arc the other way round. Other curves are left apart: their projection needs
///   Newton from start values at every vertex of degree two (where two branches of an intersection meet, too), and
///   a curve that ends would need the range beyond its edge.
///
/// The special case of the pieces of one curve gives the same parameter as the general one, up to the projection.
fn continuation(
    world: &World,
    vertex: VertexId,
    keep: EdgeId,
    other: EdgeId,
) -> Option<(f64, bool, Option<CurveContinuation>)> {
    let (k, o) = (world.edge(keep), world.edge(other));
    let id = |v: Option<VertexRef<'_>>| v.map(|x| x.id());
    let at_end = id(k.end()) == Some(vertex);
    let starts_here = id(o.start()) == Some(vertex);
    if let Some(joined) = traces_of_one_branch(k, o, at_end, starts_here) {
        return Some((if at_end { o.t1() } else { o.t0() }, false, Some(joined)));
    }
    let curve = k.curve();
    let at = if at_end { k.t1() } else { k.t0() };
    if curve == o.curve() {
        // Two parameters of the vertex on one curve, each within the tolerance of the vertex of its point.
        let reach = curve.parameter_reach(at, world.vertex(vertex).tolerance() + world.vertex(vertex).tolerance());
        let shared = |a: f64| match compare_with_tolerance(a, at, reach) {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => false,
        };
        if at_end == starts_here {
            let (here, far) = if starts_here {
                (o.t0(), o.t1())
            } else {
                (o.t1(), o.t0())
            };
            if shared(here) {
                return Some((far, true, None));
            }
            // On a closed curve the parameters whole periods apart are one place. The curves of the lanes of `other`
            // need not repeat with it, so those of `keep` do not count as shared.
            if let Some(period) = curve.period() {
                let turned = unroll(here, at, period);
                if shared(turned) {
                    return Some((far + (turned - here), false, None));
                }
            }
        }
    }
    let far = if starts_here { o.end() } else { o.start() }?.point();
    let tol = k.tolerance() + o.tolerance();
    let t = beyond_on(curve, o.curve(), at, at_end, far, tol)?;
    // Within the sum of the tolerances, a point lies on the curve. A distance is not negative.
    let off = |distance: f64| match classify(distance, tol) {
        Comparison::Less | Comparison::Within => false,
        Comparison::Greater => true,
    };
    if !matches!(
        o.curve().max_distance_to_curve(curve, o.t0(), o.t1(), tol),
        DistanceCheck::Within(_)
    ) {
        return None;
    }
    if let Some(p) = curve.period() {
        let middle = o.middle();
        let (lo, hi) = if at_end { (at, t) } else { (t, at) };
        let (t0, t1) = if at_end { (k.t0(), t) } else { (t, k.t1()) };
        // A grown range longer than a period by more than the parameter resolution winds.
        if off(curve.project(middle, lo, hi).1) || compare_parameters(t1 - t0, p) == Comparison::Greater {
            return None;
        }
    }
    Some((t, false, None))
}

/// The parameter on `curve` of `point`, a point of `other`, beyond the place `at` of `curve` (after it where `forward`,
/// before it otherwise): on a line anywhere, on a circle within one period beyond `at`. None where the two are not two
/// lines or two circles, the point lies farther from `curve` than `tol`, or it does not lie beyond `at` by more than
/// the resolution of the parameter.
///
/// # Cost
/// One projection in closed form.
fn beyond_on(curve: &Curve, other: &Curve, at: f64, forward: bool, point: Vec3, tol: f64) -> Option<f64> {
    let window = match (curve, other, curve.period()) {
        (Curve::Line(_), Curve::Line(_), _) => (f64::NEG_INFINITY, f64::INFINITY),
        (Curve::Circle(_), Curve::Circle(_), Some(p)) if forward => (at, at + p),
        (Curve::Circle(_), Curve::Circle(_), Some(p)) => (at - p, at),
        _ => return None,
    };
    let (t, distance) = curve.project(point, window.0, window.1);
    let beyond = compare_parameters(t, at) == if forward { Comparison::Greater } else { Comparison::Less };
    match classify(distance, tol) {
        Comparison::Less | Comparison::Within => beyond.then_some(t),
        Comparison::Greater => None,
    }
}

/// Where `other` runs on along the curve of `keep` beyond a gap between the two: the parameter on the curve of `keep`
/// of the end `other_end` of `other` (0 its start, 1 its end), the end nearer to the end `keep_end` of `keep`, which
/// it lies beyond. None where `other` does not run on so.
///
/// - **One edge and its two ends:** an edge on a closed curve that is shorter than a period runs on into itself: its
///   other end lies a period on from that end, less its own length.
/// - **Pieces of one curve:** both have the same curve (equal values): the parameter of that end of `other`, on a
///   periodic curve in the period beyond the end of `keep`; the far end of `other` lies beyond it.
/// - **The same curve twice:** two lines or two circles, `other` lying on the curve of `keep` within the sum of their
///   tolerances, its near end beyond the end of `keep` and its far end beyond the near one, on a circle within one
///   period; as for two edges that meet in a vertex ([`continuation`]).
///
/// The special case of the pieces of one curve gives the same parameter as the general one, up to the projection.
///
/// # Preconditions
/// `keep_end` and `other_end` are 0 or 1; for one edge they differ.
///
/// # Cost
/// O(1) closed forms and two projections.
pub(crate) fn across_gap(world: &World, keep: EdgeId, keep_end: usize, other: EdgeId, other_end: usize) -> Option<f64> {
    let (k, o) = (world.edge(keep), world.edge(other));
    let curve = k.curve();
    let forward = keep_end == 1;
    let at = [k.t0(), k.t1()][keep_end];
    // Beyond `from` by more than the parameter resolution, on the side away from `keep`.
    let beyond =
        |t: f64, from: f64| compare_parameters(t, from) == if forward { Comparison::Greater } else { Comparison::Less };
    if keep == other {
        assert!(
            keep_end != other_end,
            "an edge runs on into itself from one end to the other"
        );
        let period = curve.period()?;
        let t = if forward { k.t0() + period } else { k.t1() - period };
        return beyond(t, at).then_some(t);
    }
    let (near, far) = ([o.t0(), o.t1()][other_end], [o.t1(), o.t0()][other_end]);
    if curve == o.curve() {
        // The turn of the periodic curve in which the end of `other` lies beyond that of `keep`.
        let turns = |t: f64| match curve.period() {
            Some(period) if forward => at + (t - at).rem_euclid(period),
            Some(period) => at - (at - t).rem_euclid(period),
            None => t,
        };
        let (t, t_far) = (turns(near), turns(near) + (far - near));
        return (beyond(t, at) && beyond(t_far, t)).then_some(t);
    }
    let ends = [o.start()?.point(), o.end()?.point()];
    let tol = k.tolerance() + o.tolerance();
    let t = beyond_on(curve, o.curve(), at, forward, ends[other_end], tol)?;
    let t_far = beyond_on(curve, o.curve(), at, forward, ends[1 - other_end], tol)?;
    if !beyond(t_far, t) {
        return None;
    }
    matches!(
        o.curve().max_distance_to_curve(curve, o.t0(), o.t1(), tol),
        DistanceCheck::Within(_)
    )
    .then_some(t)
}

/// The curve of `k` joined with that of `o` where both edges are traces of one branch of an intersection that meet at
/// the vertex (`k` ending there where `at_end`, `o` starting there where `starts_here`, both in the order of their
/// curves): `o` continues `k` as the same curve ([`CurveContinuation::continues`], with the curves of their lanes in
/// the same faces), and the triple is joined over both ([`CurveContinuation::joined`]), the curves in the parameter
/// planes in the order of the lanes of `k`. Empty otherwise: edges whose curves run the other way at the vertex, other
/// curves, lanes in other faces, or curves whose parameters differ at the vertex (the last and the first piece of one
/// closed trace, whose data have no period): the joined curve has one parameter.
///
/// # Cost
/// O(1) for curves other than data; otherwise the 2-jets at the joint and the joins.
fn traces_of_one_branch(k: EdgeRef<'_>, o: EdgeRef<'_>, at_end: bool, starts_here: bool) -> Option<CurveContinuation> {
    if at_end != starts_here || k.lanes().count() != 2 || !matches!(k.curve(), Curve::Nurbs(_)) {
        return None;
    }
    let ends = if at_end { (k.t1(), o.t0()) } else { (k.t0(), o.t1()) };
    if !same_parameter(ends.0, ends.1) {
        return None;
    }
    let triple = |e: EdgeRef<'_>, faces: &[FaceId]| -> Option<CurveContinuation> {
        let pcurves: Vec<PCurve> = faces
            .iter()
            .map(|&f| e.lane_in(f).map(|l| l.pcurve().clone()))
            .collect::<Option<_>>()?;
        Some(CurveContinuation {
            curve: e.curve().clone(),
            pcurves: pcurves.try_into().ok()?,
        })
    };
    let faces: Vec<FaceId> = k.lanes().map(|l| l.face().id()).collect();
    let (own, next) = (triple(k, &faces)?, triple(o, &faces)?);
    let end = usize::from(at_end);
    if own == next {
        return None;
    }
    // The curves of `o` where those of `k` lie at the joint: aligning a loop may have moved one of them by a period.
    let surfaces: Vec<&Surface> = k.lanes().map(|l| l.face().surface()).collect();
    let next = next.laid_after(&own, end, [surfaces[0], surfaces[1]]);
    if !own.continues(&next, end) {
        return None;
    }
    own.joined(&next, end).ok()
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_analysis::prelude::*;
    use pm_geometry::{KnotVector, Line, Line2, NurbsSurface, Surface};
    use pm_naming::{Name, Token};
    use pm_numerics::{LINEAR_RESOLUTION, MAX_IMPORT_TOL, Vec2, Vec3};
    use pm_topology::{BodyId, Facing};

    use super::*;
    use crate::OperationsWorld;
    use crate::boolean_tests::name_all;
    use crate::sweep_tests::square_ring_cut_by;

    /// The twisted square ring less a block across its path, and the edges where a face of the block meets a side
    /// face: the data of an intersection of a plane with a sweep, which no closed form of curve × surface gives.
    fn ring_cut_across() -> (World, Vec<EdgeId>) {
        let mut world = World::new();
        let (body, _) = square_ring_cut_by(&mut world, Vec3::new(-0.2, -3.0, -3.0), Vec3::new(0.2, 3.0, 3.0));
        let data: Vec<EdgeId> = world
            .body(body)
            .edges()
            .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Sweep(_))))
            .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Plane(_))))
            .map(|e| e.id())
            .collect();
        (world, data)
    }

    /// An edge on `curve` over [t0, t1] between new vertices at its ends.
    fn edge_on(world: &mut World, curve: Curve, t0: f64, t1: f64) -> EdgeId {
        let (p, q) = (curve.eval(t0), curve.eval(t1));
        let (start, end) = (world.add_vertex(p, None, None), world.add_vertex(q, None, None));
        world.add_edge(curve, t0, t1, Some(start), Some(end), None, None)
    }

    #[test]
    fn merging_a_blend_with_its_continuation_keeps_the_data_under_both_faces() {
        use crate::OperationsWorld;
        use pm_face_algorithms::test_support::{ROUND_RANGE, top_and_round};
        use pm_naming::{Name, Token};
        use pm_numerics::Vec2;
        use pm_topology::Facing;

        let mut source = World::new();
        let (_, rim) = top_and_round(&mut source);
        let short = source.edge(rim).lanes().next().unwrap().face().surface();
        let (lo, hi) = ROUND_RANGE;
        let past = hi + (hi - lo) / 2.0;
        let uv = |a, b| Box2::new(Vec2::new(a, 0.0), Vec2::new(b, 1.0));
        let long = short.with_data_over(uv(hi, past)).unwrap();
        let mut world = World::new();
        let mut sheet = |s: Surface, rect: Box2, n| {
            let [a, b, d, c] = rect.corners();
            world
                .surface_sheet(
                    s,
                    &[vec![a, b, c, d]],
                    Facing::Outward,
                    Name::numbered(None, Token::Face, n),
                    Name::numbered(None, Token::Body, n),
                )
                .expect("a strip of the round")
        };
        let a = sheet(short.clone(), uv(lo, hi), 1);
        let b = sheet(long.clone(), uv(hi, past), 2);
        let knit = world.knit(&[a, b], false, None).expect("a shared cross section");
        world.merge_faces_along(&knit.joined);
        let body = world.body(knit.body);
        assert_eq!(body.faces().count(), 1);
        let merged = body.faces().next().unwrap().surface();
        for u in [lo, hi, past] {
            assert!(
                merged
                    .eval(u, 0.0)
                    .coincides(long.eval(u, 0.0), pm_numerics::LINEAR_RESOLUTION)
            );
        }
    }

    #[test]
    fn an_edge_runs_on_across_a_gap_along_the_curve_of_another() {
        // Two lines along x: [0, 2] and [5, 8]. From the end of the first the second lies beyond, its start at 5; from
        // the start of the second the first lies before it, its end at 2 on the second line. Not from the other ends.
        let mut world = World::new();
        let line = |origin: Vec3| Curve::Line(pm_geometry::Line::new(origin, Vec3::X));
        let a = edge_on(&mut world, line(Vec3::ZERO), 0.0, 2.0);
        let b = edge_on(&mut world, line(Vec3::new(5.0, 0.0, 0.0)), 0.0, 3.0);
        let t = across_gap(&world, a, 1, b, 0).expect("the second runs on beyond the first");
        assert!((t - 5.0).abs() < 1e-12, "{t}");
        let s = across_gap(&world, b, 0, a, 1).expect("the first runs on before the second");
        assert!((s + 3.0).abs() < 1e-12, "{s}");
        assert_eq!(across_gap(&world, a, 0, b, 1), None);
        // A line beside it does not run on.
        let c = edge_on(&mut world, line(Vec3::new(5.0, 1.0, 0.0)), 0.0, 3.0);
        assert_eq!(across_gap(&world, a, 1, c, 0), None);
    }

    #[test]
    fn pieces_of_one_curve_run_on_across_a_gap_by_their_parameters() {
        // Two pieces of one circle, [0, 1] and [2, 3]: the special case of the same curve gives the parameter of the
        // general one, the projection; beyond the end of the first the second starts at 2, and before the start of the
        // first it ends at 3 − 2π.
        let mut world = World::new();
        let frame = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(pm_geometry::Circle::new(frame, 2.0));
        let a = edge_on(&mut world, circle.clone(), 0.0, 1.0);
        let b = edge_on(&mut world, circle.clone(), 2.0, 3.0);
        let t = across_gap(&world, a, 1, b, 0).expect("beyond the end");
        assert!((t - 2.0).abs() < 1e-12, "{t}");
        let s = across_gap(&world, a, 0, b, 1).expect("before the start");
        assert!((s - (3.0 - std::f64::consts::TAU)).abs() < 1e-12, "{s}");
        // The general case: a circle of its own on the same place.
        let c = edge_on(
            &mut world,
            Curve::Circle(pm_geometry::Circle::new(frame, 2.0)),
            2.0,
            3.0,
        );
        let general = across_gap(&world, a, 1, c, 0).expect("the same circle");
        assert!((general - t).abs() < 1e-9, "{general} against {t}");
    }

    #[test]
    fn an_edge_on_a_closed_curve_runs_on_into_itself() {
        // An arc of [0, 5] on a circle: from its end it runs on into its start a period on, at 2π; a line does not.
        let mut world = World::new();
        let frame = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let arc = edge_on(
            &mut world,
            Curve::Circle(pm_geometry::Circle::new(frame, 2.0)),
            0.0,
            5.0,
        );
        let t = across_gap(&world, arc, 1, arc, 0).expect("into itself");
        assert!((t - std::f64::consts::TAU).abs() < 1e-12, "{t}");
        let s = across_gap(&world, arc, 0, arc, 1).expect("into itself the other way");
        assert!((s - (5.0 - std::f64::consts::TAU)).abs() < 1e-12, "{s}");
        let line = edge_on(
            &mut world,
            Curve::Line(pm_geometry::Line::new(Vec3::ZERO, Vec3::X)),
            0.0,
            1.0,
        );
        assert_eq!(across_gap(&world, line, 1, line, 0), None);
    }

    #[test]
    fn two_traces_of_one_branch_join_in_either_order_of_the_edges() {
        // The two cuts of the tube on the two faces of the plane of the slab, traced from the seed where the cut
        // crosses the seam at the least y: the edge that ends there and the edge that starts there continue each other,
        // whichever is kept (the kept one ending at the vertex, or starting there), and give the same curve. At the
        // other crossing of the seam they end apart on their parameter line, and do not.
        let (mut world, body, _) = crate::boolean_tests::slab_less_a_tube_split_at(0.0);
        let cuts = crate::boolean_tests::cuts_of_the_tube(&world, body);
        let [a, b] = cuts[..] else {
            panic!("a cut on each face of the plane, got {cuts:?}");
        };
        // The faces of the plane merged, as merge_faces_along does before it merges the edges.
        let plane_of = |e: EdgeId| {
            world
                .edge(e)
                .faces()
                .find(|f| matches!(f.surface(), Surface::Plane(_)))
                .expect("a face of the plane")
                .id()
        };
        let (fa, fb) = (plane_of(a), plane_of(b));
        assert!(adjacent(&world, fa, fb));
        let pcurves = curves_on(&world, fa, fb).expect("the faces lie on one plane");
        world.merge_faces(fa, fb, pcurves);
        let (a, b) = (world.edge(a), world.edge(b));
        let shared: Vec<VertexRef<'_>> = a
            .vertices()
            .filter(|v| b.vertices().any(|w| w.id() == v.id()))
            .collect();
        let [first, second] = shared[..] else {
            panic!("the cuts share both crossings of the seam");
        };
        let (seed, other) = if first.point().y < second.point().y {
            (first.id(), second.id())
        } else {
            (second.id(), first.id())
        };
        let id = |v: Option<VertexRef<'_>>| v.map(|x| x.id());
        let joined_at = |k: EdgeRef<'_>, o: EdgeRef<'_>, at: VertexId| {
            traces_of_one_branch(k, o, id(k.end()) == Some(at), id(o.start()) == Some(at))
        };
        let ab = joined_at(a, b, seed).expect("one branch from one seed");
        let ba = joined_at(b, a, seed).expect("one branch from one seed");
        assert_ne!(
            id(a.end()) == Some(seed),
            id(b.end()) == Some(seed),
            "one ends at the seed, the other starts"
        );
        assert_eq!(ab.curve, ba.curve);
        // The curves in the parameter planes in the order of the lanes of the kept edge: the same on each face.
        let on = |k: EdgeRef<'_>, joined: &CurveContinuation, f: FaceId| {
            let at = k.lanes().position(|l| l.face().id() == f).expect("a face of both");
            joined.pcurves[at].clone()
        };
        for lane in a.lanes() {
            let f = lane.face().id();
            assert_eq!(on(a, &ab, f), on(b, &ba, f), "on {f:?}");
        }
        assert!(joined_at(a, b, other).is_none() && joined_at(b, a, other).is_none());
    }

    #[test]
    fn the_section_of_an_edge_of_data_on_the_surface_of_one_of_its_faces_is_the_curve_of_its_lane() {
        // On the sweep curve × surface has no section (no inverse to fit on), on the plane it would fit one: the lanes
        // know the curves, and the section is the curve of the lane over the whole edge, up to whole periods of the
        // surface (it starts at the representative from which a fit would unroll).
        let (world, data) = ring_cut_across();
        assert!(!data.is_empty());
        for e in data {
            let edge = world.edge(e);
            assert!(matches!(edge.curve(), Curve::Nurbs(_)), "the data of an intersection");
            for lane in edge.lanes() {
                let face = lane.face();
                let found = section(
                    edge,
                    (edge.t0(), edge.t1()),
                    face.surface(),
                    face.uv_box(),
                    edge.tolerance(),
                )
                .expect("a section over the whole edge");
                let near = found.eval(edge.t0());
                assert!(
                    face.surface().unrolled_pcurve(lane.pcurve(), edge.t0(), near) == found,
                    "{e:?} on {}: {found:?}",
                    face.surface()
                );
            }
        }
    }

    /// Two edges without faces on one ellipse of the semi-axes 5 and 3.5 that meet at the vertex at the parameter 1:
    /// the first over [0, 1], the second over [`from`, `to`]. The world, the vertex and the first edge.
    fn two_edges_on_one_ellipse(from: f64, to: f64) -> (World, VertexId, EdgeId) {
        let ellipse = pm_geometry::Ellipse::new(
            pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            5.0,
            3.5,
        );
        let curve = Curve::Ellipse(ellipse);
        let mut world = World::new();
        let at = |world: &mut World, t: f64| world.add_vertex(curve.eval(t), None, None);
        let (start, middle, end) = (at(&mut world, 0.0), at(&mut world, 1.0), at(&mut world, to));
        let first = world.add_edge(curve.clone(), 0.0, 1.0, Some(start), Some(middle), None, None);
        world.add_edge(curve, from, to, Some(middle), Some(end), None, None);
        (world, middle, first)
    }

    #[test]
    fn two_edges_on_one_curve_whose_parameters_at_the_vertex_differ_within_its_tolerance_merge_as_the_pieces_of_one() {
        // The general case: the pieces of a split edge, which share the parameter exactly.
        let (mut exact, vertex, first) = two_edges_on_one_ellipse(1.0, 2.0);
        merge_edges_at(&mut exact, vertex);
        assert!(exact.vertices().try_get(vertex).is_none());
        let general = (exact.edge(first).t0(), exact.edge(first).t1());
        assert_eq!(general, (0.0, 2.0));
        // Two cuts of one ellipse that end at one point, each cut off where its region ends: a few 10⁻¹² short of
        // the parameter of the point, or beyond it. The same edge.
        for from in [1.0 + 6e-12, 1.0 - 6e-12, 1.0 + 1e-7] {
            let (mut world, vertex, first) = two_edges_on_one_ellipse(from, 2.0);
            merge_edges_at(&mut world, vertex);
            assert!(world.vertices().try_get(vertex).is_none(), "from {from}");
            assert_eq!((world.edge(first).t0(), world.edge(first).t1()), general, "from {from}");
        }
    }

    #[test]
    fn two_arcs_that_close_an_ellipse_merge_into_a_ring_where_they_end_at_its_vertex_within_its_tolerance() {
        // The ellipse of the semi-axes 5 and 3.5 split at the parameters 0 and 1: the first arc over [0, 1], the second
        // from 1 on round to the vertex at 0, ending one period on with a deviation `off`. Merged at the vertex at 1,
        // the edge closes at the vertex at 0; where it ends there within the reach of the tolerance of that vertex, it
        // runs over one period exactly and becomes a ring, as the general case with the exact end does. Ended a
        // thousandth beyond, it is no period of the ellipse: a closed edge that keeps its vertex.
        let tau = std::f64::consts::TAU;
        for (off, ring) in [(0.0, true), (1e-7, true), (-1e-7, true), (1e-3, false)] {
            let ellipse = pm_geometry::Ellipse::new(
                pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                5.0,
                3.5,
            );
            let curve = Curve::Ellipse(ellipse);
            let mut world = World::new();
            let (start, middle) = (
                world.add_vertex(curve.eval(0.0), None, None),
                world.add_vertex(curve.eval(1.0), None, None),
            );
            let first = world.add_edge(curve.clone(), 0.0, 1.0, Some(start), Some(middle), None, None);
            world.add_edge(curve, 1.0, tau + off, Some(middle), Some(start), None, None);
            merge_edges_at(&mut world, middle);
            assert!(world.vertices().try_get(middle).is_none(), "{off}");
            let edge = world.edge(first);
            assert_eq!(edge.is_ring(), ring, "{off}");
            assert_eq!(world.vertices().try_get(start).is_none(), ring, "{off}");
            if ring {
                assert_eq!((edge.t0(), edge.t1()), (0.0, tau), "{off}");
            }
        }
    }

    #[test]
    fn two_edges_on_one_curve_whose_ranges_do_not_meet_at_the_vertex_stay_apart() {
        // The second edge starts a tenth of a micrometre from the vertex along the curve, in the range of the first and
        // a period on: another place of the curve than the end of the first.
        for from in [1.0 + 2.5e-5, 1.0 + 2.5e-5 + std::f64::consts::TAU] {
            let (mut world, vertex, first) = two_edges_on_one_ellipse(from, from + 1.0);
            merge_edges_at(&mut world, vertex);
            assert!(world.vertices().try_get(vertex).is_some(), "from {from}");
            assert_eq!(
                (world.edge(first).t0(), world.edge(first).t1()),
                (0.0, 1.0),
                "from {from}"
            );
        }
    }

    #[test]
    fn two_edges_on_one_closed_curve_merge_where_their_parameters_lie_periods_apart() {
        // The place of the curve at the end of the first edge, whole periods on or back.
        for turns in [-2.0, -1.0, 1.0, 2.0] {
            let from = 1.0 + turns * std::f64::consts::TAU;
            let (mut world, vertex, first) = two_edges_on_one_ellipse(from, from + 1.0);
            merge_edges_at(&mut world, vertex);
            assert!(world.vertices().try_get(vertex).is_none(), "{turns} periods");
            let edge = world.edge(first);
            assert_eq!(edge.t0(), 0.0, "{turns} periods");
            assert!((edge.t1() - 2.0).abs() < 1e-12, "{turns} periods: {}", edge.t1());
        }
    }

    #[test]
    fn two_arcs_merge_at_the_start_of_the_range_of_their_ellipse() {
        // The ellipse of the semi-axes 5 and 3.5 without the part between the parameters 4 and 5: [0, 4] and [5, 2 pi],
        // which meet where its range starts.
        let tau = std::f64::consts::TAU;
        let curve = Curve::Ellipse(pm_geometry::Ellipse::new(
            pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            5.0,
            3.5,
        ));
        let mut world = World::new();
        let at = |world: &mut World, t: f64| world.add_vertex(curve.eval(t), None, None);
        let (start, end, far) = (at(&mut world, 0.0), at(&mut world, 4.0), at(&mut world, 5.0));
        let first = world.add_edge(curve.clone(), 0.0, 4.0, Some(start), Some(end), None, None);
        let second = world.add_edge(curve.clone(), 5.0, tau, Some(far), Some(start), None, None);
        merge_edges_at(&mut world, start);
        assert!(world.vertices().try_get(start).is_none() && world.edges().try_get(second).is_none());
        let edge = world.edge(first);
        assert!((edge.t0() - (5.0 - tau)).abs() < 1e-12);
        assert_eq!(
            (edge.t1(), edge.start().map(|v| v.id()), edge.end().map(|v| v.id())),
            (4.0, Some(far), Some(end))
        );
    }

    /// Where the first of the two edges of [`side_of_two_edges`] lies off the side.
    #[derive(Clone, Copy, Debug)]
    enum Off {
        /// Its curve leaves the ground; its lane stays on the side.
        Curve,
        /// Its lane leaves the side on the ground; its curve stays on it.
        Lane,
    }

    /// A sheet of 40 by 20 on the ground plane with a side along the x axis of two edges on lines, which meet at
    /// x = 10. The first of them, which a merge keeps, lies from x = 0 to there if `before`, otherwise from there to
    /// x = 40. It has the tolerance `tol` and leaves the side from its other end on, by `by` at the far end of the
    /// second edge, and its vertices hold it. The surface is one of data: a line on it has no section in closed form,
    /// and the lane of the first edge, run on, is the section. The body, the vertex between the two edges and that far
    /// end.
    fn side_of_two_edges(world: &mut World, before: bool, off: Off, by: f64, tol: f64) -> (BodyId, [VertexId; 2]) {
        let knots = |lo: f64, hi: f64| Arc::new(KnotVector::new(1, vec![lo, lo, hi, hi], false).expect("a span"));
        let corners = [(-20.0, -20.0), (-20.0, 40.0), (60.0, -20.0), (60.0, 40.0)];
        let points = corners.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        let ground = NurbsSurface::new(knots(-20.0, 60.0), knots(-20.0, 40.0), points, Vec::new());
        let ground = Surface::Nurbs(Arc::new(ground.expect("regular")));
        // The edges are made in the order of the corners.
        let mut corners =
            [(0.0, 0.0), (10.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec2::new(x, y));
        corners.rotate_left(if before { 0 } else { 1 });
        let named = [Token::Face, Token::Body].map(|token| Name::numbered(None, token, 1));
        let [face, body] = named;
        let body = world
            .surface_sheet(ground, &[corners.to_vec()], Facing::Outward, face, body)
            .expect("corners apart");
        let at = |world: &World, x: f64| {
            let mut vertices = world.body(body).vertices();
            let found = vertices.find(|v| v.point().coincides(Vec3::X * x, LINEAR_RESOLUTION));
            found.expect("a vertex on the side").id()
        };
        let (own, far) = if before { (0.0, 40.0) } else { (40.0, 0.0) };
        let (middle, end) = (at(world, 10.0), at(world, far));
        let mut two: Vec<EdgeId> = world.vertex(middle).edges().map(|e| e.id()).collect();
        two.sort_unstable();
        let first = two[0];
        assert!(world.vertex(at(world, own)).edges().any(|e| e.id() == first));
        for &edge in &two {
            let side = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
            for (v, t) in world
                .edge(edge)
                .vertices()
                .zip([world.edge(edge).t0(), world.edge(edge).t1()])
            {
                assert!(
                    side.eval(t).coincides(v.point(), LINEAR_RESOLUTION),
                    "the parameter is x"
                );
            }
            world.edge_mut(edge).set_curve(side);
        }
        // The line with the parameter x through the own end and the point `by` beside the far end.
        let through = |beside: Vec3| {
            let run = (Vec3::X * (far - own) + beside * by) * (1.0 / (far - own));
            let direction = run.normalized().expect("not zero");
            (Vec3::X * own - direction * own, direction)
        };
        match off {
            Off::Curve => {
                let (origin, direction) = through(Vec3::Z);
                let line = Curve::Line(Line::new(origin, direction));
                world.edge_mut(first).set_curve(line);
            }
            Off::Lane => {
                let (origin, direction) = through(Vec3::Y);
                let flat = |v: Vec3| Vec2::new(v.x, v.y);
                let line = PCurve::Line2(Line2::new(flat(origin), flat(direction)));
                let lane = world.edge(first).lanes().next().expect("a lane").id();
                world.lane_mut(lane).set_pcurve(line);
            }
        }
        world.edge_mut(first).set_tol(tol);
        let ends: Vec<VertexId> = world.edge(first).vertices().map(|v| v.id()).collect();
        for v in ends {
            let deviation = world.vertex(v).deviation();
            world.vertex_mut(v).raise_tol(deviation);
        }
        name_all(world);
        assert_eq!(world.deep_check(Some(body)), vec![], "each edge within its tolerance");
        (body, [middle, end])
    }

    #[test]
    fn the_vertices_at_the_ends_of_a_merged_edge_hold_its_curve_and_its_lanes() {
        // The first edge holds the line of both within its tolerance, and the vertex where the second ends lies on that
        // edge alone: it held the second exactly, and the first run on ends twice the linear resolution beside it.
        let by = 2.0 * LINEAR_RESOLUTION;
        for (before, off) in [
            (true, Off::Curve),
            (true, Off::Lane),
            (false, Off::Curve),
            (false, Off::Lane),
        ] {
            let mut world = World::new();
            let (body, [middle, far]) = side_of_two_edges(&mut world, before, off, by, 2.0 * by);
            assert_eq!(world.vertex(far).tolerance(), LINEAR_RESOLUTION);
            merge_edges_at(&mut world, middle);
            assert!(world.vertices().try_get(middle).is_none(), "{before} {off:?}: one edge");
            let tol = world.vertex(far).tolerance();
            assert!((tol - by).abs() < 1e-9, "{before} {off:?}: {tol}");
            assert_eq!(world.deep_check(Some(body)), vec![], "{before} {off:?}");
        }
    }

    #[test]
    fn two_edges_stay_apart_where_a_vertex_would_need_more_than_an_operation_leaves() {
        // A sheet of a file whose first edge, run on, ends twice the largest local tolerance beside the far vertex. At
        // the linear resolution that vertex does not hold it, and an operation gives it no more than the largest local
        // tolerance: two edges. With a tolerance of the file that holds it: one edge, and the vertex keeps what it has.
        let by = 2.0 * MAX_LOCAL_TOL;
        for (given, one) in [(LINEAR_RESOLUTION, false), (MAX_IMPORT_TOL, true)] {
            let mut world = World::new();
            world.raise_tolerance_bound(MAX_IMPORT_TOL);
            let (body, [middle, far]) = side_of_two_edges(&mut world, true, Off::Lane, by, MAX_IMPORT_TOL);
            world.vertex_mut(far).raise_tol(given);
            let before = world.clone();
            merge_edges_at(&mut world, middle);
            assert_eq!(world.vertices().try_get(middle).is_none(), one, "{given}");
            assert_eq!(
                world.same_version(&before),
                !one,
                "{given}: what stays apart is not written"
            );
            assert_eq!(world.vertex(far).tolerance(), given);
            assert_eq!(world.deep_check(Some(body)), vec![], "{given}");
        }
    }

    #[test]
    fn an_edge_of_data_split_and_merged_at_its_vertex_is_the_edge_it_was() {
        // The pieces of one curve: the merge takes the far end of the other piece exactly and keeps the curves of the
        // lanes, as for any curve; the data are asked only within their range.
        let (mut world, data) = ring_cut_across();
        let e = data[0];
        let (curve, range, pcurves) = {
            let edge = world.edge(e);
            let pcurves: Vec<PCurve> = edge.lanes().map(|l| l.pcurve().clone()).collect();
            (edge.curve().clone(), (edge.t0(), edge.t1()), pcurves)
        };
        let middle = (range.0 + range.1) / 2.0;
        let vertex = world.add_vertex(curve.eval(middle), None, None);
        world.split_edge(e, middle, vertex).expect("a piece beyond the middle");
        assert_eq!(world.vertex(vertex).edges().count(), 2);
        merge_edges_at(&mut world, vertex);
        assert!(
            world.vertices().try_get(vertex).is_none(),
            "the vertex went with the merge"
        );
        let edge = world.edge(e);
        assert_eq!((edge.curve(), (edge.t0(), edge.t1())), (&curve, range));
        assert_eq!(edge.lanes().map(|l| l.pcurve().clone()).collect::<Vec<_>>(), pcurves);
    }

    #[test]
    fn a_vertex_where_a_run_passes_a_pole_stays_and_one_beside_the_pole_goes() {
        // A ball united with a column wider than it whose start lies in the plane through the poles of the ball: the
        // circle in which the start cuts the sphere is split at the poles, where no curve of the sphere passes. Those
        // vertices carry no shape and stay. The edge between the poles split again beside them, at its middle, is the
        // general case: two pieces of one circle, merged into the edge they were.
        let layout = crate::local_sweep_tests::layouts()
            .into_iter()
            .find(|(name, _)| *name == "wide")
            .expect("the wide layout")
            .1;
        let mut world = World::new();
        let body = layout.united(&mut world).expect("the ball and the column unite")[0];
        let poles: Vec<VertexId> = world
            .body(body)
            .vertices()
            .filter(|v| v.carries_no_shape())
            .map(|v| v.id())
            .collect();
        assert_eq!(poles.len(), 2, "the two poles of the ball");
        assert!(poles.iter().all(|&pole| world.vertex(pole).lies_on_a_pole()));
        assert!(
            world
                .body(body)
                .vertices()
                .filter(|v| !poles.contains(&v.id()))
                .all(|v| !v.lies_on_a_pole()),
            "the corners where the ball, the start and the side meet lie on no pole"
        );
        for &pole in &poles {
            merge_edges_at(&mut world, pole);
            assert!(world.vertices().try_get(pole).is_some(), "a vertex at a pole stays");
            assert_eq!(world.vertex(pole).edges().count(), 2);
        }
        // The edge between the two poles.
        let between = world
            .vertex(poles[0])
            .edges()
            .find(|e| e.vertices().all(|v| poles.contains(&v.id())))
            .expect("the edge from pole to pole")
            .id();
        let (curve, range) = {
            let edge = world.edge(between);
            (edge.curve().clone(), (edge.t0(), edge.t1()))
        };
        let t = (range.0 + range.1) / 2.0;
        let middle = world.add_vertex(curve.eval(t), None, None);
        world.split_edge(between, t, middle).expect("an edge with vertices");
        assert!(world.vertex(middle).carries_no_shape());
        merge_edges_at(&mut world, middle);
        assert!(
            world.vertices().try_get(middle).is_none(),
            "a vertex beside the poles goes"
        );
        let edge = world.edge(between);
        assert_eq!((edge.t0(), edge.t1()), range);
    }
}
