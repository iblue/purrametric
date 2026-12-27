//! Phase 5 of the arrangement, stamping: every participant is imprinted on its own. It gets its own vertices at the
//! groups, its own edges for the cut curves and for the edges of other participants lying on its faces, and its
//! faces are split along them. The participants are joined only after the operation has chosen what it keeps: an edge would
//! otherwise have four lanes before the choice. Stamping remembers for every new edge its counterpart in the other
//! participant of its pair. Participants are stamped in the order of their indices.
//!
//! Stamping has two halves, [`Stamping::plan`] and [`Stamping::imprint`], so that the operation can look at the edges
//! planned for the faces before they are inserted: the boolean refuses a sheet tool whose cut edges end inside a face
//! of a solid target.
//!
//! A participant stamped [`Imprint::EdgesOnly`] keeps its faces as they are: its edges are split where events lie on
//! them, and it gets vertices only there, so that none is left without edges. The edges stamped into another
//! participant have no counterpart on it; they are `lonely`, and each keeps what it lies on there ([`Against`]). So do
//! the pieces of the edges of an imprinted participant that lie on a face of such a participant: they are cuts of its
//! faces at the edge, where the faces on either side of the edge go to different sides of the other participant.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Contact;
use pm_geometry::{Curve, CurveEval, PCurve, representative_in};
use pm_numerics::{DisjointSets, compare_exact};
use pm_topology::{Direction, EdgeId, FaceId, LaneRef, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::OperationsWorld;
use crate::arrangement::table::{Carrier, SectionPartner, Table};
use crate::arrangement::{ArrangementError, Imprint, ParticipantId, Participants, face_names, inconsistent, names_at};
use crate::imprint::{EdgeSplit, FreeNet, ImprintEdge, NoRing, try_imprint_face};

/// An edge of one participant and its counterpart in another: the same cut piece, or an edge and the section on it.
///
/// Invariant: the participant of `edges[0]` has an index not larger than that of `edges[1]`, the same for a cut between
/// two faces of one participant (two pieces of the sheet of a blend, whose sewing builds its pairs itself until it
/// stamps through this module). Established by [`Stamping::plan`], which pairs edges of different participants only.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct EdgePair {
    /// The two edges, the one of the participant with the smaller index first.
    pub(crate) edges: [EdgeId; 2],
    /// The edges run against each other.
    pub(crate) opposite: bool,
    /// For an edge on an edge of another participant: the curve of the first edge on the faces of the second, by the
    /// original face; empty where both edges share curve and range.
    pub(crate) pcurves: Vec<(FaceId, PCurve)>,
    /// The pair comes from a tangential cut piece: where both faces survive, the joined edge is smooth.
    pub(crate) tangential: bool,
    /// How far apart the two edges lie, the deviation of the piece or the section they come from: the edge joined from
    /// them lies on the faces of both within it.
    pub(crate) deviation: f64,
}

/// What a cut edge lies on in the other participant: where the selection of the operation looks to decide on which
/// side of that participant a piece at the cut edge goes.
///
/// Invariant: the object belongs to a participant and the cut edge lies on it within the tolerances. Established by
/// [`Stamping::plan`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Against {
    /// An edge: the counterpart of the cut edge, or the edge of a participant stamped [`Imprint::EdgesOnly`] whose
    /// section it is.
    Edge(EdgeId),
    /// The interior of a face of a participant stamped [`Imprint::EdgesOnly`], with the curve of the cut edge on its
    /// surface, in the parameter of the cut edge.
    Face { face: FaceId, pcurve: PCurve },
}

/// What phase 5 leaves for the selection of the operation and for joining.
///
/// Invariant: `root` maps every face of the participants after imprinting to its face before; `group_vertex[p]` holds
/// the vertex of the participant p at every used group it needs: where it takes part, and where an edge stamped into
/// it ends; every edge of `pairs` and `lonely` belongs to a
/// participant. Established by [`Stamping::plan`] and [`Stamping::imprint`].
#[derive(Clone, Debug)]
pub(crate) struct Stamped {
    /// The pairs of counterparts.
    pub(crate) pairs: Vec<EdgePair>,
    /// The original face of every face of the participants; a face that was not split maps to itself.
    pub(crate) root: BTreeMap<FaceId, FaceId>,
    /// Per participant the vertex of every used group.
    pub(crate) group_vertex: Vec<BTreeMap<usize, VertexId>>,
    /// The edges of a participant whose counterpart would lie on a participant stamped [`Imprint::EdgesOnly`], each
    /// with what it lies on there: the cut edges stamped into the participant and the pieces of its own edges that lie
    /// on a face of the other. Not joined.
    pub(crate) lonely: BTreeMap<EdgeId, Against>,
}

impl Stamped {
    /// What stamping nothing leaves: the faces `faces`, each as it was.
    ///
    /// # Cost
    /// O(faces · log).
    pub(crate) fn untouched(faces: Vec<FaceId>) -> Stamped {
        Stamped {
            pairs: Vec::new(),
            root: faces.into_iter().map(|face| (face, face)).collect(),
            group_vertex: Vec::new(),
            lonely: BTreeMap::new(),
        }
    }

    /// Per edge that a participant was cut or met another one along, what it lies on there: its counterpart of every
    /// pair, and what a lonely edge lies on.
    ///
    /// # Cost
    /// O(pairs + lonely edges) · log.
    pub(crate) fn seams(&self) -> BTreeMap<EdgeId, Vec<Against>> {
        let mut seams: BTreeMap<EdgeId, Vec<Against>> = BTreeMap::new();
        for p in &self.pairs {
            seams.entry(p.edges[0]).or_default().push(Against::Edge(p.edges[1]));
            seams.entry(p.edges[1]).or_default().push(Against::Edge(p.edges[0]));
        }
        for (&edge, against) in &self.lonely {
            seams.entry(edge).or_default().push(against.clone());
        }
        seams
    }

    /// The curves along which `faces` have edges, each as the lanes of all its edges with whether they run along it: an
    /// edge of its own, or the edges the pairs of counterparts join. The direction of a curve is that of its first
    /// edge.
    ///
    /// # Preconditions
    /// Every lane at an edge of `faces` is of one of them; nothing changed the edges of the pairs since the stamping
    /// but the removal of faces.
    ///
    /// # Cost
    /// O(lanes + pairs) · log.
    pub(crate) fn curves<'w>(&self, world: &'w World, faces: &[FaceId]) -> Vec<Vec<(LaneRef<'w>, bool)>> {
        let lanes = faces.iter().flat_map(|&face| world.face(face).lanes());
        let mut edges: Vec<EdgeId> = lanes.map(|lane| lane.edge().id()).collect();
        edges.sort_unstable();
        edges.dedup();
        let mut curves = DisjointSets::new(edges.len());
        for pair in &self.pairs {
            if let [Ok(a), Ok(b)] = pair.edges.map(|edge| edges.binary_search(&edge)) {
                curves.union_oriented(a, b, !pair.opposite);
            }
        }
        let groups = curves.groups();
        groups
            .into_iter()
            .map(|group| {
                let mut lanes = Vec::with_capacity(group.len());
                for member in group {
                    let (_, against) = curves.find_oriented(member);
                    let of_edge = world.edge(edges[member]).lanes();
                    lanes.extend(of_edge.map(|lane| (lane, (lane.direction() == Direction::Along) != against)));
                }
                lanes
            })
            .collect()
    }

    /// What stamping left as it holds for copies of some of the faces: the pairs of which both edges have a copy in
    /// `edges`, and the vertices of the groups that have one in `vertices`, `root` giving every copied face the face
    /// before imprinting. Lonely edges have none: they are cut edges on a body that is not joined.
    ///
    /// # Cost
    /// O(pairs + groups) · log.
    pub(crate) fn copied(
        &self,
        edges: &BTreeMap<EdgeId, EdgeId>,
        vertices: &BTreeMap<VertexId, VertexId>,
        root: BTreeMap<FaceId, FaceId>,
    ) -> Stamped {
        let pairs = self.pairs.iter().filter_map(|pair| {
            let [Some(&a), Some(&b)] = pair.edges.map(|edge| edges.get(&edge)) else {
                return None;
            };
            Some(EdgePair {
                edges: [a, b],
                ..pair.clone()
            })
        });
        let of_groups = |groups: &BTreeMap<usize, VertexId>| {
            let copies = groups
                .iter()
                .filter_map(|(&group, vertex)| Some((group, *vertices.get(vertex)?)));
            copies.collect()
        };
        Stamped {
            pairs: pairs.collect(),
            root,
            group_vertex: self.group_vertex.iter().map(of_groups).collect(),
            lonely: BTreeMap::new(),
        }
    }

    /// The faces after imprinting whose face before is one of the participant `participant`, ascending.
    ///
    /// # Preconditions
    /// `participants` are those that were stamped.
    ///
    /// # Cost
    /// O(faces of all participants · log).
    pub(crate) fn faces_of(&self, participants: &Participants, participant: ParticipantId) -> Vec<FaceId> {
        self.root
            .iter()
            .filter(|&(_, root)| participants.of_face(*root) == Some(participant))
            .map(|(&f, _)| f)
            .collect()
    }

    /// The edges that still exist at the cut edges and their counterparts, and at the vertices of the groups: what
    /// stamping created or changed.
    ///
    /// # Cost
    /// O(pairs + groups · edges at their vertices).
    pub(crate) fn touched(&self, world: &World) -> Vec<EdgeId> {
        let mut edges: Vec<EdgeId> = self
            .pairs
            .iter()
            .flat_map(|p| p.edges)
            .chain(self.lonely.keys().copied())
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

/// Phase 5 between its two halves: the vertices and edges are created, the edges of the participants split, and the
/// edges to insert into each face are known.
///
/// Invariant: `imprints[p]` holds, under each face of the participant p, the edges created for it without a lane in
/// it, in the order they were created; no participant stamped [`Imprint::EdgesOnly`] has one. Established by
/// [`Stamping::plan`].
#[derive(Clone, Debug)]
pub(crate) struct Stamping {
    stamped: Stamped,
    imprints: Vec<BTreeMap<FaceId, Vec<ImprintEdge>>>,
}

impl Stamping {
    /// The first half of phase 5: for every used group the vertex of each participant that takes part in it (its own,
    /// or a new one; with two participants, both), the
    /// edges of the participants split at the groups, an edge per participant for every imprinted cut piece and an
    /// edge on every face that the edge of a section lies on, with the pairs of counterparts. Nothing is inserted into
    /// a face yet.
    ///
    /// # Errors
    /// [`ArrangementError::SeamedRing`] for a ring edge to be split on a curve that does not repeat.
    ///
    /// # Cost
    /// O(events + groups) to place vertices, a split per event on an edge, an edge per cut piece and per piece of an
    /// edge of a section.
    pub(crate) fn plan(
        world: &mut World,
        participants: &Participants,
        table: &Table,
    ) -> Result<Stamping, ArrangementError> {
        Trace::span(Span::ArrangementPlan, Module::Operations, || {
            let faces: Vec<bool> = participants.list.iter().map(|p| p.imprint == Imprint::Faces).collect();
            let mut group_vertex = Vec::with_capacity(participants.list.len());
            for (k, &imprinted) in faces.iter().enumerate() {
                group_vertex.push(if imprinted {
                    // Where it takes part: with more than two participants a group is not one of each of them, and a
                    // vertex of a participant that has nothing there would be left without edges.
                    group_vertices(world, table, k, |g| takes_part(table, g, k))
                } else {
                    // Not imprinted, the participant gets vertices only where its edges are split, so that none is left
                    // without edges.
                    let on_edge: BTreeSet<usize> = (0..table.events.len())
                        .filter(|&i| {
                            let event = &table.events[i];
                            (0..2).any(|j| event.of[j].0 == k && matches!(event.on[j], Carrier::OnEdge(..)))
                        })
                        .map(|i| table.group_of_event(i))
                        .collect();
                    group_vertices(world, table, k, |g| on_edge.contains(&g))
                });
            }
            let group_at: Vec<BTreeMap<VertexId, usize>> = group_vertex
                .iter()
                .map(|of| of.iter().map(|(&g, &v)| (v, g)).collect())
                .collect();
            let pieces = split(world, table, &group_vertex)?;
            let mut stamped = Stamped {
                pairs: Vec::new(),
                root: participants
                    .list
                    .iter()
                    .flat_map(|p| &p.faces)
                    .map(|&f| (f, f))
                    .collect(),
                group_vertex,
                lonely: BTreeMap::new(),
            };
            let mut imprints: Vec<BTreeMap<FaceId, Vec<ImprintEdge>>> = vec![BTreeMap::new(); participants.list.len()];
            for piece in table.pieces.iter().filter(|p| p.imprinted) {
                let ends = piece
                    .ends
                    .map(|(s, e)| (table.group_of_event(s), table.group_of_event(e)));
                let mut created: [Option<EdgeId>; 2] = [None, None];
                for (side, slot) in created.iter_mut().enumerate() {
                    let of = piece.of[side].0;
                    if !faces[of] {
                        continue;
                    }
                    let (start, end) = match ends {
                        Some((s, e)) => (
                            Some(vertex_at(world, table, &mut stamped.group_vertex, of, s)),
                            Some(vertex_at(world, table, &mut stamped.group_vertex, of, e)),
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
                    *slot = Some(edge);
                    let pcurve = piece.pcurves[side].clone();
                    imprints[of]
                        .entry(piece.faces[side])
                        .or_default()
                        .push(ImprintEdge { edge, pcurve });
                }
                match created {
                    [Some(a), Some(b)] => stamped.pairs.push(EdgePair {
                        edges: [a, b],
                        opposite: false,
                        pcurves: Vec::new(),
                        tangential: piece.contact == Contact::Tangential,
                        deviation: piece.deviation,
                    }),
                    _ => {
                        for (side, edge) in created.into_iter().enumerate() {
                            let Some(edge) = edge else {
                                continue;
                            };
                            let other = 1 - side;
                            let against = Against::Face {
                                face: piece.faces[other],
                                pcurve: piece.pcurves[other].clone(),
                            };
                            stamped.lonely.insert(edge, against);
                        }
                    }
                }
            }
            for s in &table.sections {
                let own = participants
                    .of_edge(s.edge)
                    .expect("a section lies on an edge of the participants")
                    .0;
                match &s.partner {
                    SectionPartner::OnFace { face, pcurve } => {
                        let other = participants
                            .of_face(*face)
                            .expect("a section lies on a face of the participants")
                            .0;
                        let own_pieces = within(world, &pieces, s.edge, s.t0, s.t1);
                        if !faces[other] {
                            // Its face is not imprinted, so no edge is stamped into it. The pieces of the edge that
                            // lie on it are cuts of the faces at the edge all the same, each keeping the face it lies
                            // on.
                            if faces[own] {
                                stamped.lonely.extend(own_pieces.into_iter().map(|p| {
                                    (
                                        p,
                                        Against::Face {
                                            face: *face,
                                            pcurve: pcurve.clone(),
                                        },
                                    )
                                }));
                            }
                            continue;
                        }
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
                                    Some(vertex_at(world, table, &mut stamped.group_vertex, other, a)),
                                    Some(vertex_at(world, table, &mut stamped.group_vertex, other, b)),
                                ),
                                None => (None, None),
                            };
                            let new = world.add_edge(curve.clone(), t0, t1, start, end, Some(s.deviation), None);
                            imprints[other].entry(*face).or_default().push(ImprintEdge {
                                edge: new,
                                pcurve: pcurve.clone(),
                            });
                            let mut edges = [p, new];
                            if own > other {
                                edges.swap(0, 1);
                            }
                            if faces[own] {
                                stamped.pairs.push(EdgePair {
                                    edges,
                                    opposite: false,
                                    pcurves: Vec::new(),
                                    tangential: false,
                                    deviation: s.deviation,
                                });
                            } else {
                                stamped.lonely.insert(new, Against::Edge(p));
                            }
                        }
                    }
                    SectionPartner::OnEdge {
                        edge,
                        same_direction,
                        pcurves,
                    } => {
                        let other = participants
                            .of_edge(*edge)
                            .expect("a section lies on an edge of the participants")
                            .0;
                        if !faces[own] || !faces[other] {
                            // A pair whose second edge would only go: nothing to join.
                            continue;
                        }
                        let own_pieces = within(world, &pieces, s.edge, s.t0, s.t1);
                        let other_pieces = pieces.get(edge).cloned().unwrap_or_else(|| vec![*edge]);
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
                            let (partner, opposite) = match ends(world, p, own) {
                                None => (*edge, !same_direction),
                                Some((a, b)) => {
                                    // The ends alone are ambiguous on a closed curve: a ring of the other participant
                                    // split at the two groups of the piece has two pieces between them, on either side
                                    // of the ring. The counterpart is the one that runs along the piece, through its
                                    // middle.
                                    let middle = world.edge(p).middle();
                                    let found = other_pieces
                                        .iter()
                                        .filter_map(|&q| match ends(world, q, other) {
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
                                                "distances to the candidates, the nearest of which wins; a tie keeps \
                                                 the first",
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
            Ok(Stamping { stamped, imprints })
        })
    }

    /// The edges planned for the faces of the participant `participant`, under each face, in the order they were
    /// created.
    pub(crate) fn imprints_of(&self, participant: ParticipantId) -> &BTreeMap<FaceId, Vec<ImprintEdge>> {
        &self.imprints[participant.0]
    }

    /// The second half of phase 5: inserts the planned edges into their faces, participant by participant and face by
    /// face in ascending order, and records the pieces of every split face under it.
    ///
    /// Edges that lie inside a face and bound nothing of it are a contact and become slits
    /// ([`FreeNet::Slits`]): the edge of one participant that lies on a face of another which its faces only
    /// touch there. The selection reads from both sides of a slit what it reads at any cut edge, and joining removes
    /// the slit where nothing joins it.
    ///
    /// # Errors
    /// [`ArrangementError::NoRing`] for edges in a piece of a face without area; the faces split before stay split.
    ///
    /// # Cost
    /// An imprint per face with planned edges, O(lanes of the face + edges).
    pub(crate) fn imprint(self, world: &mut World) -> Result<Stamped, ArrangementError> {
        Trace::span(Span::ArrangementImprint, Module::Operations, || {
            let Stamping { mut stamped, imprints } = self;
            for faces in imprints {
                for (face, edges) in faces {
                    let pieces = try_imprint_face(world, face, &edges, FreeNet::Slits)
                        .map_err(|NoRing(piece)| ArrangementError::NoRing(piece))?;
                    for piece in pieces {
                        stamped.root.insert(piece, face);
                    }
                }
            }
            Ok(stamped)
        })
    }
}

/// The pieces `faces` fall into along the edges for which `is_seam` holds: faces that hang together across other edges
/// are one piece. The pieces are in the order of their first face.
///
/// # Preconditions
/// `faces` are ascending.
///
/// # Cost
/// O(lanes of the faces · log).
pub(crate) fn pieces_between(world: &World, faces: &[FaceId], is_seam: impl Fn(EdgeId) -> bool) -> Vec<Vec<FaceId>> {
    let mut sets = DisjointSets::new(faces.len());
    for (i, &f) in faces.iter().enumerate() {
        for lane in world.face(f).lanes() {
            if !is_seam(lane.edge().id())
                && let Some(partner) = lane.partner()
                && let Ok(j) = faces.binary_search(&partner.face().id())
            {
                sets.union(i, j);
            }
        }
    }
    sets.groups_of(faces)
}

/// Whether the participant of the index `side` takes part in the group `g`: one of the events of the group lies on
/// an object of it. The members of a group below the number of the events are those events.
fn takes_part(table: &Table, g: usize, side: usize) -> bool {
    table.groups.groups[g]
        .members
        .iter()
        .any(|&member| member < table.events.len() && table.events[member].of.iter().any(|of| of.0 == side))
}

/// The vertex of every used group for the participant of the index `side`: its vertex in the group, its tolerance
/// grown to that of the group, or a new vertex at the position of the group with its tolerance where `needed` holds
/// for the group.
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

/// The vertex of the participant of the index `side` at the used group `g` for an edge stamped into a face of it that
/// ends there: its vertex of [`group_vertices`], or a new one at the position of the group with its tolerance where it
/// has none, because it takes part in the group only through that edge (two edges of another participant that lie on
/// the face cross there, a point in the interior of the face).
fn vertex_at(
    world: &mut World,
    table: &Table,
    group_vertex: &mut [BTreeMap<usize, VertexId>],
    side: usize,
    g: usize,
) -> VertexId {
    *group_vertex[side].entry(g).or_insert_with(|| {
        let group = &table.groups.groups[g];
        world.add_vertex(group.position, Some(group.tol), None)
    })
}

/// Splits the edges of the participants at every used group that carries them in its interior, at the parameter of
/// the first event of the group on that edge, with the vertex of their participant in `group_vertex`. Returns the
/// pieces of every split edge.
///
/// # Errors
/// [`ArrangementError::SeamedRing`] for a ring edge to be split whose curve does not repeat over its range: closed
/// over [t, t + (t1 − t0)] at its first place, it would run beyond its range, where its curve has no points of the
/// ring.
fn split(
    world: &mut World,
    table: &Table,
    group_vertex: &[BTreeMap<usize, VertexId>],
) -> Result<BTreeMap<EdgeId, Vec<EdgeId>>, ArrangementError> {
    let mut seen: BTreeMap<(EdgeId, usize), ()> = BTreeMap::new();
    let mut splits = Vec::new();
    for (i, ev) in table.events.iter().enumerate() {
        let g = table.group_of_event(i);
        if !table.used[g] {
            continue;
        }
        for (carrier, of) in ev.on.iter().zip(ev.of) {
            if let Carrier::OnEdge(edge, t) = *carrier
                && seen.insert((edge, g), ()).is_none()
            {
                splits.push(EdgeSplit {
                    edge,
                    t,
                    vertex: group_vertex[of.0][&g],
                });
            }
        }
    }
    if let Some(s) = splits.iter().find(|s| {
        let e = world.edge(s.edge);
        e.is_ring() && !e.repeats_over_range()
    }) {
        return Err(ArrangementError::SeamedRing(s.edge));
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
