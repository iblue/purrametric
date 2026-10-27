//! Phase 5 of the boolean: every operand is imprinted on its own. It gets its own vertices at the groups, its own edges
//! for the cut curves and for the edges of the other operand lying on its faces, and its faces are split along them.
//! The boolean remembers for every new edge its counterpart in the other operand.

use std::collections::BTreeMap;

use pm_geometric_algorithms::Contact;
use pm_geometry::{Curve, CurveEval, PCurve, representative_in};
use pm_topology::{EdgeId, FaceId, VertexId, World};

use crate::OperationsWorld;
use crate::boolean::table::{Carrier, SectionPartner, Table};
use crate::boolean::{Operands, inconsistent};
use crate::imprint::{EdgeSplit, ImprintEdge};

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
}

/// Phase 5 for both operands: vertices, split edges, cut edges, edges from sections, split faces.
pub(crate) fn stamp(world: &mut World, ops: &Operands, table: &Table) -> Stamped {
    let group_vertex = [group_vertices(world, table, 0), group_vertices(world, table, 1)];
    let group_at: [BTreeMap<VertexId, usize>; 2] =
        [0, 1].map(|s| group_vertex[s].iter().map(|(&g, &v)| (v, g)).collect());
    let pieces = split(world, table, &group_vertex);
    let mut stamped = Stamped {
        pairs: Vec::new(),
        root: ops.faces.iter().flatten().map(|&f| (f, f)).collect(),
        group_vertex,
    };
    let mut imprints: [BTreeMap<FaceId, Vec<ImprintEdge>>; 2] = [BTreeMap::new(), BTreeMap::new()];
    for piece in table.pieces.iter().filter(|p| p.imprinted) {
        let ends = piece
            .ends
            .map(|(s, e)| (table.group_of_event(s), table.group_of_event(e)));
        let mut created = Vec::with_capacity(2);
        for (side, imprint) in imprints.iter_mut().enumerate() {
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
        stamped.pairs.push(EdgePair {
            edges: [created[0], created[1]],
            opposite: false,
            pcurves: Vec::new(),
            tangential: piece.contact == Contact::Tangential,
        });
    }
    for s in &table.sections {
        let own = ops
            .side_of_edge(s.edge)
            .expect("a section lies on an edge of the operands");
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
                                inconsistent("a piece of an edge on a face ends at no group".to_string())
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
                    stamped.pairs.push(EdgePair {
                        edges,
                        opposite: false,
                        pcurves: Vec::new(),
                        tangential: false,
                    });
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
                            let found = tool_pieces.iter().find_map(|&q| match ends(world, q, 1) {
                                Some((x, y)) if (x, y) == (a, b) && a != b => Some((q, false)),
                                Some((x, y)) if (x, y) == (b, a) && a != b => Some((q, true)),
                                Some((x, y)) if (x, y) == (a, b) => Some((q, !same_direction)),
                                _ => None,
                            });
                            found.unwrap_or_else(|| {
                                inconsistent("a piece of an edge on an edge has no counterpart".to_string())
                            })
                        }
                    };
                    stamped.pairs.push(EdgePair {
                        edges: [p, partner],
                        opposite,
                        pcurves: pcurves.clone(),
                        tangential: false,
                    });
                }
            }
        }
    }
    for faces in imprints {
        for (face, edges) in faces {
            for piece in world.imprint_face(face, &edges) {
                stamped.root.insert(piece, face);
            }
        }
    }
    stamped
}

/// The vertex of every used group on `side`: the vertex of that side in the group, its tolerance grown to that of
/// the group, or a new vertex at the position of the group with its tolerance.
fn group_vertices(world: &mut World, table: &Table, side: usize) -> BTreeMap<usize, VertexId> {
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
                if world.vertex(v).tolerance() < group.tol {
                    world.vertex_mut(v).set_tol(group.tol);
                }
                v
            }
            None => world.add_vertex(group.position, Some(group.tol), None),
        };
        vertices.insert(g, vertex);
    }
    vertices
}

/// Splits the edges of both operands at every used group that carries them in its interior, at the parameter of the
/// first event of the group on that edge. Returns the pieces of every split edge.
fn split(
    world: &mut World,
    table: &Table,
    group_vertex: &[BTreeMap<usize, VertexId>; 2],
) -> BTreeMap<EdgeId, Vec<EdgeId>> {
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
    world
        .split_edges(&splits)
        .into_iter()
        .map(|p| (p.edge, p.pieces))
        .collect()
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
