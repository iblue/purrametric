//! Phase 7 of the boolean: choose the pieces by the operation, join the operands along their seams, and arrange the
//! shells into bodies.
//!
//! | operation | of the target | of the tool | on, same orientation | on, opposite orientation |
//! |---|---|---|---|---|
//! | `Unite` | outside | outside | kept once (the target's) | removed |
//! | `Subtract` | outside | inside, reversed | removed | kept once (the target's) |
//! | `Intersect` | inside | inside | kept once (the target's) | removed |
//!
//! A sheet counts as described in the module of the boolean: behind it is its inside, so the table holds for a sheet
//! tool. A sheet target keeps no face of its solid tool, which has no faces to cap a sheet with, and every connected
//! piece of a sheet becomes a body of its own (a sheet has one shell).
//!
//! A pair that would get more than two lanes stays apart, and so do groups at which no joined edge ends; whether such a
//! touch is allowed decides the body the sides end in.
//!
//! **Touching pieces.** Two pieces of the result that touch along a line or in a point are two bodies, as two bodies
//! that touch are; in one body the touch fails the boolean. Where four faces meet along a pair, two of each operand,
//! the lanes of each operand bound a wedge of material only if the pieces touch from outside, as two cubes united
//! along a common edge; where a subtraction leaves two pieces touching along an edge of the tool, each operand's edge
//! holds a face of either piece, and joined by operand the pieces would hang together. Such a pair is paired anew by
//! the wedges of material around the line ([`paired_by_operand`]): each lane of the target with the lane of the tool
//! that bounds the same wedge, on two edges side by side ([`pair_anew`]). Then every vertex where the operands were
//! joined that has more than one fan of faces around it gets a vertex per fan ([`World::separate_fans`]), so that
//! regrouping the shells parts the pieces; separated vertices that still end in one body fail it, a wall of no
//! thickness in a point.
//!
//! Decision: pairs that would get more than two lanes stay apart, and two solids that touch are two bodies; but
//! left as they are, such pairs keep the pieces of a subtraction together through the edges of each operand. Pairing
//! by the material is what makes them two bodies. Rejected: one body with two shells, where the first shell of a body
//! is its outer one and every further one a cavity; deciding by the operation alone, which does not know whether the
//! operand's own pairing bounds material (a union of two touching solids) or empty space (a subtraction leaving two
//! pieces); and exchanging lanes between the two edges of the pair, which would need curves in the parameter plane of
//! the faces of the target on the curve of the tool edge, which the table does not compute: detached onto a copy of
//! its own edge ([`World::detach_lane`]), every lane of the target stays on its curve, and the lanes of the tool get
//! the curves that joining gives them anyway.
//!
//! Last, every slit among the cut edges is removed ([`World::remove_slit`]): a cut edge with the same face on both
//! sides, because its chain ends inside the face (the end of a cylinder that touches a column of equal radius along
//! a line from its rim to its middle) or bridges two loops of the face, while the faces of the other operand at it
//! are gone. Such an edge separates nothing; left in place, the same shape would have a different topology depending
//! on how it was built, and a blend could not round it. Removed only after the checks: a slit whose counterpart
//! still has two lanes, so that the pair cannot be joined, marks a wall without thickness (a hole touching a wall
//! from inside, whose touch line bridges the rims of the hole) and must fail them.
//!
//! Deviation from the rule that the boolean does not clean up: that rule keeps edges between two faces that could be
//! merged, because merging joins their names; a slit has one face and nothing to merge. Rejected: removing slits at
//! the end of the feature, which would leave them in results that later operations of the same feature take as
//! operands; and not imprinting them, which would lose the vertices at which the cut curves of the neighbouring
//! faces end.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, FaceIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PCurve};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, classify, compare_exact, compare_with_tolerance, larger_tolerance,
    largest_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, LaneId, LaneRef, ShellId, VertexId, World};

use crate::arrangement::inconsistent;
use crate::arrangement::stamp::{EdgePair, Stamped};
use crate::arrangement::table::Table;
use crate::boolean::regions::{Class, Classes};
use crate::boolean::{BoolOp, BooleanError, Operands};
use crate::imprint::align_loops;

/// Whether a piece of `side` (0 the target, 1 the tool) with `class` stays for `op`, by the table of the module.
fn kept(op: BoolOp, side: usize, class: Class) -> bool {
    match (op, class) {
        (BoolOp::Unite, Class::Outside) => true,
        (BoolOp::Subtract, Class::Outside) => side == 0,
        (BoolOp::Subtract, Class::Inside) => side == 1,
        (BoolOp::Intersect, Class::Inside) => true,
        (BoolOp::Unite | BoolOp::Intersect, Class::On(Orientation::Same)) => side == 0,
        (BoolOp::Subtract, Class::On(Orientation::Opposite)) => side == 0,
        (BoolOp::Unite, Class::Inside)
        | (BoolOp::Intersect, Class::Outside)
        | (BoolOp::Unite | BoolOp::Intersect, Class::On(Orientation::Opposite))
        | (BoolOp::Subtract, Class::On(Orientation::Same)) => false,
    }
}

/// What phase 7 leaves.
#[derive(Clone, Debug)]
pub(crate) struct Assembled {
    /// The bodies of the result.
    pub(crate) bodies: Vec<BodyId>,
    /// The edges phase 7 created or moved to another vertex, which [`Stamped::touched`] does not reach: the second
    /// edge of every pair paired anew, and the edges at every vertex given to a fan of its own.
    pub(crate) edges: Vec<EdgeId>,
}

/// Phase 7, see the module.
///
/// # Errors
/// [`BooleanError::NotManifold`] if the two sides of a pair that could not be joined, or the two edges of a pair
/// paired anew, end in the same body, or two of the vertices a vertex with several fans of faces was separated into;
/// [`BooleanError::Touching`] if two faces that touch without an imprinted edge end in the same body.
pub(crate) fn assemble(
    world: &mut World,
    ops: &Operands,
    table: &Table,
    stamped: &Stamped,
    classes: &Classes,
    op: BoolOp,
) -> Result<Assembled, BooleanError> {
    for (&face, &(side, class)) in &classes.of_face {
        if !kept(op, side, class) || (ops.sheets[0] && side == 1) {
            world.remove_face(face);
        }
    }
    if op == BoolOp::Subtract {
        for &tool in ops.tools() {
            let shells: Vec<ShellId> = world.body(tool).shells().map(|s| s.id()).collect();
            for shell in shells {
                world.reverse_shell(shell);
            }
        }
    }
    let joined = join(world, stamped);
    let mut edges = joined.anew;
    let mut separated: Vec<Vec<VertexId>> = Vec::new();
    for v in joined.at {
        if world.vertices().try_get(v).is_some() && world.vertex(v).fans() > 1 {
            // Cones of faces that touch at their tips: two pieces that touch in a point, or the ends of a line along
            // which they touch.
            let vertices = world.separate_fans(v);
            if vertices.iter().any(|&p| world.vertex(p).fans() > 1) {
                // Fans joined by a closed edge, e.g. the loops of a figure eight whose crossing the material leaves
                // in opposite wedges only: one shell, pinched there.
                return Err(BooleanError::NotManifold(
                    vertices
                        .iter()
                        .flat_map(|&p| world.vertex(p).edges().map(|e| e.id()))
                        .collect(),
                ));
            }
            for &piece in &vertices {
                edges.extend(world.vertex(piece).edges().map(|e| e.id()));
            }
            separated.push(vertices);
        }
    }
    let pieces = arrange(world, ops, stamped);
    for [a, b] in joined.apart {
        if body_of_edge(world, a).is_some() && body_of_edge(world, a) == body_of_edge(world, b) {
            return Err(BooleanError::NotManifold(vec![a, b]));
        }
    }
    for vertices in separated {
        let bodies: BTreeSet<BodyId> = vertices.iter().filter_map(|&v| body_of_vertex(world, v)).collect();
        if bodies.len() < vertices.len() {
            // E.g. two cubes touching at a corner that hang together through a bar elsewhere: a wall of no thickness
            // in a point.
            return Err(BooleanError::NotManifold(
                vertices
                    .iter()
                    .flat_map(|&v| world.vertex(v).edges().map(|e| e.id()))
                    .collect(),
            ));
        }
    }
    for touch in &table.touches {
        let bodies = |root: FaceId| -> BTreeSet<BodyId> {
            stamped
                .root
                .iter()
                .filter(|&(&f, &r)| r == root && world.faces().try_get(f).is_some())
                .filter(|&(&f, _)| {
                    let face = world.face(f);
                    let (uv, distance) = face.surface().project(touch.position, face.uv_box());
                    // Within the largest tolerance of a touch, the point lies on the surface. A distance is not
                    // negative.
                    let on_surface = match classify(distance, MAX_TOUCH_TOL) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    };
                    on_surface && face.classify(uv) != Containment::Outside
                })
                .map(|(&f, _)| world.face(f).body().id())
                .collect()
        };
        if bodies(touch.faces[0])
            .intersection(&bodies(touch.faces[1]))
            .next()
            .is_some()
        {
            return Err(BooleanError::Touching(touch.faces[0], touch.faces[1]));
        }
    }
    remove_slits(world, stamped);
    edges.retain(|&e| world.edges().try_get(e).is_some());
    Ok(Assembled { bodies: pieces, edges })
}

/// [`arrange`] for sheets of the target, whose solid tool has lost every face: every target body regrouped by the
/// connectivity of its faces, each piece after the first a new sheet named after it; the tool and target bodies left
/// without faces removed.
fn arrange_sheets(world: &mut World, ops: &Operands) -> Vec<BodyId> {
    let mut result = Vec::new();
    for &b in &ops.bodies {
        if world.body(b).faces().next().is_none() {
            world.remove_body(b);
            continue;
        }
        let shells = world.regroup_shells(b);
        result.push(b);
        for &s in &shells[1..] {
            let name = world.body(b).name().clone();
            let piece = world.add_body(BodyKind::Sheet, name);
            world.move_shell(s, piece);
            result.push(piece);
        }
    }
    result
}

/// The largest distance at which a surviving piece of a face counts as carrying a touch: the largest local
/// tolerance, since the point of the touch lies within the tolerance of the surfaces of both faces.
const MAX_TOUCH_TOL: f64 = pm_numerics::MAX_LOCAL_TOL;

/// The body of an edge through one of its lanes; empty for an edge that no longer exists.
fn body_of_edge(world: &World, edge: EdgeId) -> Option<BodyId> {
    world.edges().try_get(edge)?;
    world.edge(edge).lanes().next().map(|l| l.face().body().id())
}

/// The body of a vertex through the lanes of its edges; empty for a vertex without lanes at it.
pub(crate) fn body_of_vertex(world: &World, vertex: VertexId) -> Option<BodyId> {
    world
        .vertex(vertex)
        .edges()
        .find_map(|e| e.lanes().next())
        .map(|l| l.face().body().id())
}

/// What joining leaves for the checks.
struct Joined {
    /// The pairs of edges whose sides must end in different bodies: the pairs that would get more than two lanes and
    /// stay apart, and the two edges of every pair paired anew.
    apart: Vec<[EdgeId; 2]>,
    /// The kept vertices at the ends of the joined pairs and of the pairs paired anew, where the faces of both
    /// operands now meet.
    at: BTreeSet<VertexId>,
    /// The second edge of every pair paired anew.
    anew: Vec<EdgeId>,
}

/// Joins every pair whose sides survive with two lanes together: the vertices at its ends (the target's kept, the
/// tolerance enclosing both points), then the edges. A pair whose sides keep two lanes each is paired anew by the
/// wedges of material where the lanes of each operand bound empty space ([`paired_by_operand`], [`pair_anew`]);
/// otherwise, and where the wedges cannot be told apart, it stays apart.
///
/// A lane that moves to the kept edge with a new curve in the parameter plane gets the representation its pair was
/// computed in, which on a periodic surface may lie a period away from where its neighbours in the loop continue; the
/// loops of the faces of such lanes are aligned again after all joins ([`align_loops`]). Decision (the moved lanes
/// kept the curves of the pair as they were, and a loop on a cylinder whose rim follows arcs of the other operand on
/// the same circle jumped by 2π between every two lanes): aligning the whole loop is the rule the imprinting and the
/// merging of faces already follow. Rejected: moving each new curve next to the curve of the lane it replaces, a
/// second way of aligning curves beside the one of the loops.
fn join(world: &mut World, stamped: &Stamped) -> Joined {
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
        if counts == [2, 2] && paired_by_operand(world, pair) == Some(false) {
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

/// Merges the vertices at the ends of the tool edge of `pair` into those of the target edge, the tolerance
/// enclosing both points, and returns the kept vertices; none for ring edges.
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

/// Merges `edges[1]` of the tool, whose ends are merged already, into `edges[0]` of the target, together at most two
/// lanes, as the sides of `pair`: the moved lanes get the curves of the pair on their faces (which then go into
/// `moved`), and the edge is smooth exactly if the pair is tangential.
///
/// The joined edge keeps the curve of the target, so it lies on the faces of the tool only as near as the two edges lie
/// to each other: its tolerance is at least the deviation of the pair. Two edges of tolerance 10⁻⁵ whose sketches lie
/// 1.1 · 10⁻⁵ apart, within the sum of their tolerances, became an edge of tolerance 10⁻⁵ off the face of the tool.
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

/// The direction of a lane at `pair` relative to the edge of the target: that of a lane of the tool switched where
/// the edges run against each other.
fn relative(pair: &EdgePair, lane: LaneRef<'_>) -> Direction {
    if pair.opposite && pair.edges[1] == lane.edge().id() {
        lane.direction().reversed()
    } else {
        lane.direction()
    }
}

/// Whether the lanes of each operand at `pair`, whose edges both have two lanes, bound a wedge of material: true
/// where the pieces of both operands touch from outside (a union of two cubes along a common edge), false where the
/// lanes of each operand bound empty space and the wedges of material lie across the operands (a subtraction that
/// leaves two pieces touching along an edge of the tool). Empty if the geometry cannot tell.
///
/// Around the line the faces of solids alternate between lanes along and against it, and a wedge of material lies
/// between a lane and the next one of the other direction, turning from its face into its material. So for the first
/// lane p of the target the other lane of the target and the lane of the tool running against p are the candidates;
/// the one whose face makes the smaller [`OrientedLaneRef::material_angle`] from p, at the middle of the target edge,
/// bounds the wedge of p. Within [`ANGULAR_RESOLUTION`] of each other, or of the face of p itself, the faces are
/// tangent there (a hole touching a wall from inside) and their order is unknown; such a pair stays apart, as every
/// pair of more than two lanes did before, and fails if its sides end in one body.
///
/// Where the own faces of p and q alone are tangent (a cusp of an edge of the same operand) their curvatures across the
/// edge tell the wedge between them ([`wedge_of_a_cusp`]). Decision: a tool made of two regions that meet in a tangent
/// point of a circle (library part 00418760: a column between two plates, each touching it along a line after the
/// corners around it are cut away) has such edges on both sides of its pair, and the bodies it leaves apart hung
/// together through the two lanes of each cusp. Rejected: leaving the pair apart, which fails with the bodies whole.
///
/// # Cost
/// A projection onto the curve of the tool edge and three normals; two second derivatives at a cusp.
fn paired_by_operand(world: &World, pair: &EdgePair) -> Option<bool> {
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
/// [`paired_by_operand`] asks. The tangent planes do not tell a knife from a crack. Their normals are opposite (else
/// the directions into the faces would be), and the faces part to the side of the normal of p where the normal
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
/// target edge stays and gets the lane of the tool running against it; the second moves to a new edge
/// ([`World::detach_lane`]) and gets the other lane of the tool. Returns the new edge, which shares the vertices of
/// the target edge until the fans there are separated.
fn pair_anew(world: &mut World, stamped: &Stamped, pair: &EdgePair, moved: &mut BTreeSet<FaceId>) -> EdgeId {
    let [a, b] = pair.edges;
    let own: Vec<LaneId> = world.edge(a).data().lanes().collect();
    let direction = world.lane(own[0]).direction();
    // The lane of the tool running like the first lane of the target bounds a wedge with the second one.
    let like_first = world
        .edge(b)
        .lanes()
        .find(|&l| relative(pair, l) == direction)
        .expect("the lanes of an edge with two run against each other, an invariant of the topology")
        .id();
    let second = world.detach_lane(own[1]);
    let tool_second = world.detach_lane(like_first);
    merge_pair(world, stamped, pair, [a, b], moved);
    merge_pair(world, stamped, pair, [second, tool_second], moved);
    second
}

/// Removes every cut edge that has become a slit (see [`pm_topology::EdgeRef::is_slit`]) with
/// [`World::remove_slit`], in the order of the pairs and then of the lonely edges. Only cut edges can be slits: every
/// edge imprinting inserts is one, and an operand, the result of an operation, has no slits. Removing a slit leaves
/// every other slit a slit, so the order does not change the result, except on a surface periodic in both
/// directions, where two slits can cross in their loop (a meridian and a longitude of a torus, both with the face on
/// either side): removing one leaves the other with its lanes in two loops, a winding ring that is no slit and stays.
/// The fixed order keeps that deterministic.
///
/// # Cost
/// O(cut edges · length of their loops); a loop per bridge.
fn remove_slits(world: &mut World, stamped: &Stamped) {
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

/// Moves every face of the operands into one shell of the first body of the target, regroups its shells by the
/// connectivity of the faces, tells outer shells from cavities by their orientation, puts every cavity into the
/// innermost outer shell that contains it, and gives every piece a body: the first piece with faces of an operand
/// body keeps that body (the target first), further pieces become new bodies named after the first operand body
/// (target, then tool) whose faces they contain. Bodies left without shells are removed.
fn arrange(world: &mut World, ops: &Operands, stamped: &Stamped) -> Vec<BodyId> {
    if ops.sheets[0] {
        return arrange_sheets(world, ops);
    }
    let home = ops.bodies[0];
    for &b in &ops.bodies[1..] {
        let shells: Vec<ShellId> = world.body(b).shells().map(|s| s.id()).collect();
        for s in shells {
            world.move_shell(s, home);
        }
    }
    let first = world.body(home).shells().next().map(|s| s.id());
    if let Some(first) = first {
        let faces: Vec<FaceId> = world.body(home).faces().map(|f| f.id()).collect();
        for f in faces {
            world.move_face(f, first);
        }
    }
    let shells = world.regroup_shells(home);
    let mut outer: Vec<(ShellId, Vec<ShellId>)> = Vec::new();
    let mut cavities = Vec::new();
    for &s in &shells {
        // A single shell of a solid is its outer shell; only among several does the geometry decide.
        if shells.len() == 1 || world.shell(s).points_outward(None) {
            outer.push((s, Vec::new()));
        } else {
            cavities.push(s);
        }
    }
    let indices: Vec<FaceIndex> = if cavities.is_empty() {
        Vec::new()
    } else {
        outer
            .iter()
            .map(|(s, _)| FaceIndex::of_shell(world.shell(*s)))
            .collect()
    };
    for c in cavities {
        let face = world.shell(c).faces().next().expect("a shell has faces");
        let x = face.point(face.inner_point());
        let container = outer
            .iter()
            .enumerate()
            .filter(|&(i, (s, _))| world.shell(*s).classify(x, Some(&indices[i])) == Containment3::Inside)
            .min_by(|(i, _), (j, _)| {
                let size = |k: usize| shell_size(world, outer[k].0);
                compare_exact(
                    size(*i),
                    size(*j),
                    "sizes of the shells around a cavity, the smallest of which holds it; a tie keeps the first",
                )
                .then(i.cmp(j))
            })
            .map(|(i, _)| i)
            .unwrap_or_else(|| inconsistent(vec![face.name().clone()], "a cavity lies in no outer shell".to_string()));
        outer[container].1.push(c);
    }
    let mut taken: BTreeSet<usize> = BTreeSet::new();
    let mut result = Vec::with_capacity(outer.len());
    for (shell, holes) in outer {
        let origin = world
            .shell(shell)
            .faces()
            .map(|f| ops.origin[&stamped.root[&f.id()]])
            .min()
            .expect("a shell has faces");
        let body = if taken.insert(origin) {
            ops.bodies[origin]
        } else {
            let name = world.body(ops.bodies[origin]).name().clone();
            world.add_body(BodyKind::Solid, name)
        };
        world.move_shell(shell, body);
        for h in holes {
            world.move_shell(h, body);
        }
        world.set_outer_shell(shell);
        result.push(body);
    }
    for &b in &ops.bodies {
        if world.body(b).shells().next().is_none() {
            world.remove_body(b);
        }
    }
    result
}

/// The diagonal of the box of the faces of a shell: of two outer shells that contain a cavity, the inner one is the
/// smaller.
fn shell_size(world: &World, shell: ShellId) -> f64 {
    world.shell(shell).space_box().diagonal()
}
