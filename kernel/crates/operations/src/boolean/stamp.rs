//! Phase 5 of the boolean: every operand is imprinted on its own. It gets its own vertices at the groups, its own edges
//! for the cut curves and for the edges of the other operand lying on its faces, and its faces are split along them.
//! The boolean remembers for every new edge its counterpart in the other operand.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Contact;
use pm_geometry::{Curve, CurveEval, PCurve, representative_in};
use pm_numerics::compare_exact;
use pm_topology::{EdgeId, FaceId, VertexId, World};

use crate::OperationsWorld;
use crate::arrangement::table::{Carrier, SectionPartner, Table};
use crate::arrangement::{face_names, inconsistent, names_at};
use crate::boolean::{BooleanError, Operands};
use crate::imprint::{EdgeSplit, ImprintEdge, NoRing, try_imprint_face};

/// An edge of the target and its counterpart in the tool: the same cut piece, or an edge and the section on it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct EdgePair {
    /// The edge of the target and the edge of the tool.
    pub(crate) edges: [EdgeId; 2],
    /// The edges run against each other.
    pub(crate) opposite: bool,
    /// For an edge of the target on an edge of the tool: the curve of the target edge on the faces of the tool, by
    /// the original face; empty where both edges share curve and range.
    pub(crate) pcurves: Vec<(FaceId, PCurve)>,
    /// The pair comes from a tangential cut piece: where both faces survive, the joined edge is smooth.
    pub(crate) tangential: bool,
    /// How far apart the two edges lie, the deviation of the piece or the section they come from: the edge joined from
    /// them lies on the faces of both within it.
    pub(crate) deviation: f64,
}

/// What phase 5 leaves for the phases after it.
#[derive(Clone, Debug)]
pub(crate) struct Stamped {
    /// The pairs of counterparts.
    pub(crate) pairs: Vec<EdgePair>,
    /// The original face of every face of both operands; a face that was not split maps to itself.
    pub(crate) root: BTreeMap<FaceId, FaceId>,
    /// Per side the vertex of every used group.
    pub(crate) group_vertex: [BTreeMap<usize, VertexId>; 2],
    /// The cut edges of a sheet target, which have no counterpart on its solid tool: seams that do not decide.
    pub(crate) lonely: BTreeSet<EdgeId>,
}

impl Stamped {
    /// The edges that still exist at the cut edges and their counterparts, and at the vertices of the groups: what
    /// the boolean created or changed, see [`crate::BooleanResult::edges`].
    ///
    /// # Cost
    /// O(pairs + groups · edges at their vertices).
    pub(crate) fn touched(&self, world: &World) -> Vec<EdgeId> {
        let mut edges: Vec<EdgeId> = self
            .pairs
            .iter()
            .flat_map(|p| p.edges)
            .chain(self.lonely.iter().copied())
            .filter(|&e| world.edges().try_get(e).is_some())
            .collect();
        for &v in self.group_vertex.iter().flat_map(|side| side.values()) {
            if world.vertices().try_get(v).is_some() {
                edges.extend(world.vertex(v).edges().map(|e| e.id()));
            }
        }
        edges
    }
}

/// Phase 5 for both operands: vertices, split edges, cut edges, edges from sections, split faces.
///
/// # Errors
/// [`BooleanError::NotDividing`] if a chain of cut edges ends in a face of the target, against a sheet tool: the rim
/// of the sheet crosses the target, so the sheet does not divide it (against a solid the chains close, and a loose end
/// is a bug of the imprinting); [`BooleanError::SeamedRing`] for a ring edge to be split on a curve that does not
/// repeat.
pub(crate) fn stamp(world: &mut World, ops: &Operands, table: &Table) -> Result<Stamped, BooleanError> {
    // A sheet target keeps no face of its solid tool (see below): the tool gets vertices only where its edges are
    // split, so that none is left without edges.
    let on_tool_edge: BTreeSet<usize> = (0..table.events.len())
        .filter(|&i| matches!(table.events[i].on[1], Carrier::OnEdge(..)))
        .map(|i| table.group_of_event(i))
        .collect();
    let tool_needs = |g: usize| !ops.sheets[0] || on_tool_edge.contains(&g);
    let group_vertex = [
        group_vertices(world, table, 0, |_| true),
        group_vertices(world, table, 1, tool_needs),
    ];
    let group_at: [BTreeMap<VertexId, usize>; 2] =
        [0, 1].map(|s| group_vertex[s].iter().map(|(&g, &v)| (v, g)).collect());
    let pieces = split(world, table, &group_vertex)?;
    let mut stamped = Stamped {
        pairs: Vec::new(),
        root: ops
            .participants
            .list
            .iter()
            .flat_map(|p| &p.faces)
            .map(|&f| (f, f))
            .collect(),
        group_vertex,
        lonely: BTreeSet::new(),
    };
    let mut imprints: [BTreeMap<FaceId, Vec<ImprintEdge>>; 2] = [BTreeMap::new(), BTreeMap::new()];
    // A sheet target keeps no face of its solid tool: the tool is not imprinted, and the pieces of the sheet have no
    // counterparts on it (the point in body classifies them).
    let sides = if ops.sheets[0] { 1 } else { 2 };
    for piece in table.pieces.iter().filter(|p| p.imprinted) {
        let ends = piece
            .ends
            .map(|(s, e)| (table.group_of_event(s), table.group_of_event(e)));
        let mut created = Vec::with_capacity(2);
        for (side, imprint) in imprints.iter_mut().enumerate().take(sides) {
            let (start, end) = match ends {
                Some((s, e)) => (
                    Some(stamped.group_vertex[side][&s]),
                    Some(stamped.group_vertex[side][&e]),
                ),
                None => (None, None),
            };
            let edge = world.add_edge(
                piece.curve.clone(),
                piece.t0,
                piece.t1,
                start,
                end,
                Some(piece.deviation),
                None,
            );
            created.push(edge);
            imprint.entry(piece.faces[side]).or_default().push(ImprintEdge {
                edge,
                pcurve: piece.pcurves[side].clone(),
            });
        }
        if sides == 2 {
            stamped.pairs.push(EdgePair {
                edges: [created[0], created[1]],
                opposite: false,
                pcurves: Vec::new(),
                tangential: piece.contact == Contact::Tangential,
                deviation: piece.deviation,
            });
        } else {
            stamped.lonely.insert(created[0]);
        }
    }
    for s in &table.sections {
        let own = ops
            .side_of_edge(s.edge)
            .expect("a section lies on an edge of the operands");
        if sides == 1 && (own == 0 || matches!(s.partner, SectionPartner::OnEdge { .. })) {
            // Only an edge of the solid tool lying on the sheet imprints it, without a counterpart.
            continue;
        }
        let own_pieces = within(world, &pieces, s.edge, s.t0, s.t1);
        match &s.partner {
            SectionPartner::OnFace { face, pcurve } => {
                let other = 1 - own;
                let curve: Curve = world.edge(s.edge).curve().clone();
                for p in own_pieces {
                    let e = world.edge(p);
                    let ends = e.start().zip(e.end()).map(|(a, b)| {
                        let group = |v: VertexId| {
                            group_at[own].get(&v).copied().unwrap_or_else(|| {
                                inconsistent(
                                    face_names(world, [*face]),
                                    "a piece of an edge on a face ends at no group".to_string(),
                                )
                            })
                        };
                        (group(a.id()), group(b.id()))
                    });
                    let (t0, t1) = (e.t0(), e.t1());
                    let (start, end) = match ends {
                        Some((a, b)) => (
                            Some(stamped.group_vertex[other][&a]),
                            Some(stamped.group_vertex[other][&b]),
                        ),
                        None => (None, None),
                    };
                    let new = world.add_edge(curve.clone(), t0, t1, start, end, Some(s.deviation), None);
                    imprints[other].entry(*face).or_default().push(ImprintEdge {
                        edge: new,
                        pcurve: pcurve.clone(),
                    });
                    let mut edges = [p, new];
                    if own == 1 {
                        edges.swap(0, 1);
                    }
                    if sides == 2 {
                        stamped.pairs.push(EdgePair {
                            edges,
                            opposite: false,
                            pcurves: Vec::new(),
                            tangential: false,
                            deviation: s.deviation,
                        });
                    } else {
                        stamped.lonely.insert(new);
                    }
                }
            }
            SectionPartner::OnEdge {
                edge,
                same_direction,
                pcurves,
            } => {
                let tool_pieces = pieces.get(edge).cloned().unwrap_or_else(|| vec![*edge]);
                for p in own_pieces {
                    let ends = |w: &World, e: EdgeId, side: usize| {
                        let e = w.edge(e);
                        e.start().zip(e.end()).map(|(a, b)| {
                            (
                                group_at[side].get(&a.id()).copied(),
                                group_at[side].get(&b.id()).copied(),
                            )
                        })
                    };
                    let (partner, opposite) = match ends(world, p, 0) {
                        None => (*edge, !same_direction),
                        Some((a, b)) => {
                            // The ends alone are ambiguous on a closed curve: a ring of the tool split at the two
                            // groups of the piece has two pieces between them, on either side of the ring. The
                            // counterpart is the one that runs along the piece, through its middle. Rejected: the
                            // parameter range of the section, which on a ring is a representative modulo the period
                            // and so would need the same disambiguation.
                            let middle = world.edge(p).middle();
                            let found = tool_pieces
                                .iter()
                                .filter_map(|&q| match ends(world, q, 1) {
                                    Some((x, y)) if (x, y) == (a, b) && a != b => Some((q, false)),
                                    Some((x, y)) if (x, y) == (b, a) && a != b => Some((q, true)),
                                    Some((x, y)) if (x, y) == (a, b) => Some((q, !same_direction)),
                                    _ => None,
                                })
                                .map(|(q, opposite)| (world.edge(q).project(middle).1, q, opposite))
                                .min_by(|x, y| {
                                    compare_exact(
                                        x.0,
                                        y.0,
                                        "distances to the candidates, the nearest of which wins; a tie keeps the first",
                                    )
                                })
                                .map(|(_, q, opposite)| (q, opposite));
                            found.unwrap_or_else(|| {
                                inconsistent(
                                    names_at(world, *edge),
                                    "a piece of an edge on an edge has no counterpart".to_string(),
                                )
                            })
                        }
                    };
                    stamped.pairs.push(EdgePair {
                        edges: [p, partner],
                        opposite,
                        pcurves: pcurves.clone(),
                        tangential: false,
                        deviation: s.deviation,
                    });
                }
            }
        }
    }
    if ops.sheets[1] {
        for (&face, edges) in &imprints[0] {
            if loose_end(world, face, edges) {
                return Err(BooleanError::NotDividing(ops.tools()[0]));
            }
        }
    }
    for faces in imprints {
        for (face, edges) in faces {
            let pieces =
                try_imprint_face(world, face, &edges).map_err(|NoRing(piece)| BooleanError::Unresolved(piece))?;
            for piece in pieces {
                stamped.root.insert(piece, face);
            }
        }
    }
    Ok(stamped)
}

/// True if a chain of the cut edges `edges` ends in the interior of `face`: at a vertex with one of them that lies on
/// no loop of the face.
fn loose_end(world: &World, face: FaceId, edges: &[ImprintEdge]) -> bool {
    let on_loop: BTreeSet<VertexId> = world
        .face(face)
        .lanes()
        .flat_map(|l| l.edge().vertices().map(|v| v.id()).collect::<Vec<_>>())
        .collect();
    let mut count: BTreeMap<VertexId, usize> = BTreeMap::new();
    for e in edges {
        let edge = world.edge(e.edge);
        for v in [edge.start(), edge.end()].into_iter().flatten() {
            *count.entry(v.id()).or_default() += 1;
        }
    }
    count.iter().any(|(v, &n)| n == 1 && !on_loop.contains(v))
}

/// The vertex of every used group on `side`: the vertex of that side in the group, its tolerance grown to that of
/// the group, or a new vertex at the position of the group with its tolerance where `needed` holds for the group.
fn group_vertices(
    world: &mut World,
    table: &Table,
    side: usize,
    needed: impl Fn(usize) -> bool,
) -> BTreeMap<usize, VertexId> {
    let mut vertices = BTreeMap::new();
    for (g, group) in table.groups.groups.iter().enumerate() {
        if !table.used[g] {
            continue;
        }
        let own = group
            .members
            .iter()
            .map(|&m| table.members[m])
            .find(|m| m.owner == Some(side) && m.vertex.is_some())
            .and_then(|m| m.vertex);
        let vertex = match own {
            Some(v) => {
                world.vertex_mut(v).raise_tol(group.tol);
                v
            }
            None if needed(g) => world.add_vertex(group.position, Some(group.tol), None),
            None => continue,
        };
        vertices.insert(g, vertex);
    }
    vertices
}

/// Splits the edges of both operands at every used group that carries them in its interior, at the parameter of the
/// first event of the group on that edge. Returns the pieces of every split edge.
///
/// # Errors
/// [`BooleanError::SeamedRing`] for a ring edge to be split whose curve does not repeat over its range: closed over
/// [t, t + (t1 − t0)] at its first place, it would run beyond its range, where its curve has no points of the ring.
fn split(
    world: &mut World,
    table: &Table,
    group_vertex: &[BTreeMap<usize, VertexId>; 2],
) -> Result<BTreeMap<EdgeId, Vec<EdgeId>>, BooleanError> {
    let mut seen: BTreeMap<(EdgeId, usize), ()> = BTreeMap::new();
    let mut splits = Vec::new();
    for (i, ev) in table.events.iter().enumerate() {
        let g = table.group_of_event(i);
        if !table.used[g] {
            continue;
        }
        for (carrier, vertices) in ev.on.iter().zip(group_vertex) {
            if let Carrier::OnEdge(edge, t) = *carrier
                && seen.insert((edge, g), ()).is_none()
            {
                splits.push(EdgeSplit {
                    edge,
                    t,
                    vertex: vertices[&g],
                });
            }
        }
    }
    if let Some(s) = splits.iter().find(|s| {
        let e = world.edge(s.edge);
        e.is_ring() && !e.repeats_over_range()
    }) {
        return Err(BooleanError::SeamedRing(s.edge));
    }
    Ok(world
        .split_edges(&splits)
        .into_iter()
        .map(|p| (p.edge, p.pieces))
        .collect())
}

/// The pieces of `edge` (itself if it was not split) whose middle lies in [t0, t1], in the order of the curve; on a
/// closed curve moved by its period into the range.
fn within(world: &World, pieces: &BTreeMap<EdgeId, Vec<EdgeId>>, edge: EdgeId, t0: f64, t1: f64) -> Vec<EdgeId> {
    let all = pieces.get(&edge).cloned().unwrap_or_else(|| vec![edge]);
    all.into_iter()
        .filter(|&p| {
            let e = world.edge(p);
            let middle = (e.t0() + e.t1()) / 2.0;
            representative_in(middle, t0, t1, e.curve().period()).is_some()
        })
        .collect()
}
