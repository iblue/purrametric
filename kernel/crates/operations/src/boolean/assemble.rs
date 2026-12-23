//! Phase 7 of the boolean: choose the pieces by the operation, join the operands along their seams (the joining of
//! the arrangement, module `arrangement::join`), check the touches, and arrange the shells into bodies.
//!
//! | operation | of the target | of the tool | on, same orientation | on, opposite orientation |
//! |---|---|---|---|---|
//! | `Unite` | outside | outside | kept once (the target's) | removed |
//! | `Subtract` | outside | inside, reversed | removed | kept once (the target's) |
//! | `Intersect` | inside | inside | kept once (the target's) | removed |
//!
//! A sheet counts as described in the module of the boolean: behind it is its inside, so the table holds for a sheet
//! tool. A sheet target keeps no face of its tool, solid or sheet, which has no faces to cap a sheet with, and every
//! connected piece of a sheet becomes a body of its own (a sheet has one shell).
//!
//! Joined is every pair of an edge and its counterpart of which both sides still have lanes, two together
//! ([`join`]), the target's edge surviving because the target is the first participant and keeps its names.
//! A pair that would get more than two lanes stays apart, and so do
//! groups at which no joined edge ends; whether such a touch is allowed decides the body the sides end in.
//!
//! **Touching pieces.** Two pieces of the result that touch along a line or in a point are two bodies, as two bodies
//! that touch are; in one body the touch fails the boolean. Joining pairs the lanes of four faces along a pair anew by
//! the wedges of material, and gives every vertex where the operands were joined a vertex per fan of faces around it
//! ([`separate_fans`]), so that regrouping the shells parts the pieces; separated vertices that still end in one body
//! fail the boolean, a wall of no thickness in a point, and so do the two edges of a pair paired anew.
//!
//! Last, every slit among the cut edges is removed ([`remove_slits`]), only after the checks: a slit whose
//! counterpart still has two lanes, so that the pair cannot be joined, marks a wall without thickness (a hole
//! touching a wall from inside, whose touch line bridges the rims of the hole) and must fail them.

use std::collections::BTreeSet;

use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, Containment3, FaceIndex};
use pm_geometric_algorithms::Orientation;
use pm_geometric_algorithms::prelude::*;
use pm_numerics::{Box3, Comparison, Vec3, classify, compare_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeId, FaceId, FaceRef, ShellId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::arrangement::join::{join, remove_slits, separate_fans};
use crate::arrangement::stamp::Stamped;
use crate::arrangement::table::Table;
use crate::boolean::regions::{Class, Classes};
use crate::boolean::{BoolOp, BooleanError, Operands};
use crate::product::sheet_bodies;

/// Whether a piece of `side` (0 the target, 1 the tool) with `class` stays for `op`, by the table of the module.
pub(crate) fn kept(op: BoolOp, side: usize, class: Class) -> bool {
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
    /// The pairs of bodies of the result that touch each other without sharing material: along the two edges of a
    /// pair that stayed apart, at the vertices a vertex with several fans of faces was separated into, or where two
    /// faces touch without an imprinted edge. Each pair once, the smaller ID first, in ascending order.
    pub(crate) touching: Vec<[BodyId; 2]>,
}

/// Phase 7, see the module.
///
/// # Errors
/// [`BooleanError::NotManifold`] if the two sides of a pair that could not be joined, or the two edges of a pair
/// paired anew, end in the same body, or two of the vertices a vertex with several fans of faces was separated into,
/// or such a vertex keeps several fans; [`BooleanError::Touching`] if two faces that touch without an imprinted edge
/// end in the same body. Where they end in different bodies, those bodies touch ([`Assembled::touching`]).
pub(crate) fn assemble(
    world: &mut World,
    ops: &Operands,
    table: &Table,
    stamped: &Stamped,
    classes: &Classes,
    op: BoolOp,
) -> Result<Assembled, BooleanError> {
    Trace::span(Span::BooleanAssemble, Module::Operations, || {
        for (&face, &(side, class)) in &classes.of_face {
            if !kept(op, side, class) || (ops.sheet_result && side == 1) {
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
        let fans = separate_fans(world, &joined.at)?;
        let mut edges = joined.anew;
        edges.extend(fans.edges);
        let pieces = arrange(world, ops, stamped)?;
        let mut touching: BTreeSet<[BodyId; 2]> = BTreeSet::new();
        let mut touch = |a: BodyId, b: BodyId| {
            if a != b {
                touching.insert(if a < b { [a, b] } else { [b, a] });
            }
        };
        for [a, b] in joined.apart {
            if body_of_edge(world, a).is_some() && body_of_edge(world, a) == body_of_edge(world, b) {
                return Err(BooleanError::NotManifold(vec![a, b]));
            }
            if let (Some(of_a), Some(of_b)) = (body_of_edge(world, a), body_of_edge(world, b)) {
                touch(of_a, of_b);
            }
        }
        for vertices in fans.separated {
            let bodies: BTreeSet<BodyId> = vertices.iter().filter_map(|&v| body_of_vertex(world, v)).collect();
            for &a in &bodies {
                for &b in &bodies {
                    touch(a, b);
                }
            }
            if bodies.len() < vertices.len() {
                // E.g. two cubes touching at a corner that hang together through a bar elsewhere: a wall of no
                // thickness in a point.
                return Err(BooleanError::NotManifold(
                    vertices
                        .iter()
                        .flat_map(|&v| world.vertex(v).edges().map(|e| e.id()))
                        .collect(),
                ));
            }
        }
        for at in &table.touches {
            let bodies = |root: FaceId| -> BTreeSet<BodyId> {
                stamped
                    .root
                    .iter()
                    .filter(|&(&f, &r)| r == root && world.faces().try_get(f).is_some())
                    .filter(|&(&f, _)| carries(world.face(f), at.position))
                    .map(|(&f, _)| world.face(f).body().id())
                    .collect()
            };
            let (first, second) = (bodies(at.faces[0]), bodies(at.faces[1]));
            if first.intersection(&second).next().is_some() {
                return Err(BooleanError::Touching(at.faces[0], at.faces[1]));
            }
            for &a in &first {
                for &b in &second {
                    touch(a, b);
                }
            }
        }
        remove_slits(world, stamped);
        edges.retain(|&e| world.edges().try_get(e).is_some());
        Ok(Assembled {
            bodies: pieces,
            edges,
            touching: touching.into_iter().collect(),
        })
    })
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
        result.extend(sheet_bodies(world, b));
    }
    result
}

/// The largest distance at which a surviving piece of a face counts as carrying a touch: the largest local
/// tolerance, since the point of the touch lies within the tolerance of the surfaces of both faces.
const MAX_TOUCH_TOL: f64 = pm_numerics::MAX_LOCAL_TOL;

/// Whether the piece `face` of an imprinted operand carries the point `at` where the operands touch: the point lies
/// within [`MAX_TOUCH_TOL`] of its surface, at a place of its parameter plane not outside it.
///
/// # Cost
/// A projection onto the surface over the range of the face and a classification in it.
pub(crate) fn carries(face: FaceRef<'_>, at: Vec3) -> bool {
    let (uv, distance) = face.surface().project(at, face.uv_box());
    // Within the largest tolerance of a touch, the point lies on the surface. A distance is not negative.
    let on_surface = match classify(distance, MAX_TOUCH_TOL) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    };
    on_surface && face.classify(uv) != Containment::Outside
}

/// The box in which every point a face carries ([`carries`]) lies: its box grown by [`MAX_TOUCH_TOL`].
///
/// # Cost
/// The box of the face.
pub(crate) fn carrying_box(face: FaceRef<'_>) -> Box3 {
    face.space_box().expanded(MAX_TOUCH_TOL)
}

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

/// Moves every face of the operands into one shell of the first body of the target, regroups its shells by the
/// connectivity of the faces, tells outer shells from cavities by their orientation, puts every cavity into the
/// innermost outer shell that contains it, and gives every piece a body: the first piece with faces of an operand
/// body keeps that body (the target first), further pieces become new bodies named after the first operand body
/// (target, then tool) whose faces they contain. Bodies left without shells are removed.
///
/// # Errors
/// [`BooleanError::Unresolved`] with the face of an operand: on a piece of a torus whose loops bound no region
/// ([`OrientedFaceRef::windings_cancel`]), since a cut around its tube was not found; or on a cavity that lies in no
/// outer shell, where the pieces that were kept bound no material together.
fn arrange(world: &mut World, ops: &Operands, stamped: &Stamped) -> Result<Vec<BodyId>, BooleanError> {
    if ops.sheet_result {
        return Ok(arrange_sheets(world, ops));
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
    if let Some(face) = world.body(home).faces().find(|f| !f.windings_cancel()) {
        return Err(BooleanError::Unresolved(stamped.root[&face.id()]));
    }
    let shells = world.regroup_shells(home);
    let mut outer: Vec<(ShellId, Vec<ShellId>)> = Vec::new();
    let mut cavities = Vec::new();
    for &s in &shells {
        // A single shell of a solid is its outer shell; only among several does the geometry decide.
        let is_outer = if shells.len() == 1 {
            Some(true)
        } else {
            world.shell(s).try_points_outward(None)
        };
        match is_outer {
            Some(true) => outer.push((s, Vec::new())),
            Some(false) => cavities.push(s),
            // It encloses nothing thicker than the tolerances: what the operands leave where they only touch.
            None => {
                let face = world.shell(s).faces().next().expect("a shell has faces");
                return Err(BooleanError::Unresolved(stamped.root[&face.id()]));
            }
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
        // The cavity lies in the smallest outer shell that holds a point of it. A point of the cavity on an outer shell
        // decides nothing, since the cavity may only touch that shell there (a ball in a cylinder of its diameter, along
        // its equator): the next inner point of its faces is asked.
        let first = world.shell(c).faces().next().expect("a shell has faces");
        let decided = world
            .shell(c)
            .faces()
            .flat_map(|face| face.inner_points().map(move |uv| face.point(uv)))
            .find_map(|x| {
                let classes: Vec<Containment3> = outer
                    .iter()
                    .enumerate()
                    .map(|(i, (s, _))| world.shell(*s).classify(x, Some(&indices[i])))
                    .collect();
                let on_a_shell = classes.iter().any(|class| matches!(class, Containment3::OnFace(..)));
                (!on_a_shell).then_some(classes)
            });
        let container = decided
            .and_then(|classes| {
                (0..outer.len())
                    .filter(|&i| classes[i] == Containment3::Inside)
                    .min_by(|i, j| {
                        let size = |k: usize| shell_size(world, outer[k].0);
                        compare_exact(
                            size(*i),
                            size(*j),
                            "sizes of the shells around a cavity, the smallest of which holds it; a tie keeps the first",
                        )
                        .then(i.cmp(j))
                    })
            })
            .ok_or_else(|| BooleanError::Unresolved(stamped.root[&first.id()]))?;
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
    Ok(result)
}

/// The diagonal of the box of the faces of a shell: of two outer shells that contain a cavity, the inner one is the
/// smaller.
fn shell_size(world: &World, shell: ShellId) -> f64 {
    world.shell(shell).space_box().diagonal()
}
