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

use std::collections::BTreeSet;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, FaceIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, ShellId, VertexId, World};

use crate::boolean::regions::{Class, Classes};
use crate::boolean::stamp::Stamped;
use crate::boolean::table::Table;
use crate::boolean::{BoolOp, BooleanError, Operands, inconsistent};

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

/// Phase 7, see the module. Returns the bodies of the result.
///
/// # Errors
/// [`BooleanError::NotManifold`] if the two sides of a pair that could not be joined end in the same body, or the
/// faces around a vertex where the operands were joined form more than one fan;
/// [`BooleanError::Touching`] if two faces that touch without an imprinted edge end in the same body.
pub(crate) fn assemble(
    world: &mut World,
    ops: &Operands,
    table: &Table,
    stamped: &Stamped,
    classes: &Classes,
    op: BoolOp,
) -> Result<Vec<BodyId>, BooleanError> {
    for (&face, &(side, class)) in &classes.of_face {
        if !kept(op, side, class) || (ops.sheets[0] && side == 1) {
            world.remove_face(face);
        }
    }
    let tool = ops.bodies[ops.bodies.len() - 1];
    if op == BoolOp::Subtract {
        let shells: Vec<ShellId> = world.body(tool).shells().map(|s| s.id()).collect();
        for shell in shells {
            world.reverse_shell(shell);
        }
    }
    let (unjoined, joined_at) = join(world, stamped);
    for v in joined_at {
        if world.vertices().try_get(v).is_some() && world.vertex(v).fans() > 1 {
            // Cones of faces that touch at their tips: e.g. where two branches of an intersection cross and the
            // material is left in opposite wedges only, a wall of no thickness.
            return Err(BooleanError::NotManifold(
                world.vertex(v).edges().map(|e| e.id()).collect(),
            ));
        }
    }
    let pieces = arrange(world, ops, stamped);
    for [a, b] in unjoined {
        if body_of_edge(world, a).is_some() && body_of_edge(world, a) == body_of_edge(world, b) {
            return Err(BooleanError::NotManifold(vec![a, b]));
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
                    distance <= MAX_TOUCH_TOL && face.classify(uv) != Containment::Outside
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
    Ok(pieces)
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

/// Joins every pair whose sides survive with two lanes together: the vertices at its ends (the target's kept, the
/// tolerance enclosing both points), then the edges. Returns the pairs that would get more than two lanes, and the
/// kept vertices at the ends of the joined pairs, where the faces of both operands now meet.
fn join(world: &mut World, stamped: &Stamped) -> (Vec<[EdgeId; 2]>, BTreeSet<VertexId>) {
    let mut unjoined = Vec::new();
    let mut joined_at = BTreeSet::new();
    for pair in &stamped.pairs {
        let [a, b] = pair.edges;
        if world.edges().try_get(a).is_none() || world.edges().try_get(b).is_none() {
            continue;
        }
        let lanes = world.edge(a).data().lane_count() + world.edge(b).data().lane_count();
        if lanes > 2 {
            unjoined.push([a, b]);
            continue;
        }
        if lanes < 2 {
            continue;
        }
        let ends = |e: EdgeId| {
            let e = world.edge(e);
            e.start().zip(e.end()).map(|(s, t)| (s.id(), t.id()))
        };
        if let (Some((sa, ta)), Some((sb, tb))) = (ends(a), ends(b)) {
            let (sb, tb) = if pair.opposite { (tb, sb) } else { (sb, tb) };
            joined_at.extend([sa, ta]);
            for (keep, remove) in [(sa, sb), (ta, tb)] {
                if keep == remove || world.vertices().try_get(remove).is_none() {
                    continue;
                }
                let (k, r) = (world.vertex(keep), world.vertex(remove));
                let tol = k.tolerance().max(r.tolerance() + k.point().dist(r.point()));
                world.merge_vertices(keep, remove, tol);
            }
        }
        let pcurves = if pair.pcurves.is_empty() {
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
        let tol = world.edge(a).tolerance().max(world.edge(b).tolerance());
        world.merge_edges(a, b, pair.opposite, pcurves, tol);
        if pair.tangential {
            world.edge_mut(a).set_smooth(true);
        }
    }
    (unjoined, joined_at)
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
                size(*i).total_cmp(&size(*j)).then(i.cmp(j))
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
    world
        .shell(shell)
        .faces()
        .fold(pm_numerics::Box3::empty(), |b, f| b.union(&f.space_box()))
        .diagonal()
}
