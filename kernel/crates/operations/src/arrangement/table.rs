//! The table of an arrangement: all geometric answers between its participants, every question asked exactly once.
//! Phase 1 finds the candidate pairs, phase 2 answers the pairs of low dimension (events and sections of edges lying on
//! another participant), phase 3 the pairs of faces (cut pieces and faces lying on each other), phase 4 groups all
//! points.
//!
//! **Every place has one source.** The face algorithms deliver only what lies in the interior of both objects; the
//! same place comes from the pair of lower dimension. The ends of sections are the exception: they are always events,
//! also at a vertex, and phase 4 joins them with the events of that vertex.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_cache::{Cache, KeyedCache};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, EdgeFaceIntersection, EdgeFaceSection, FaceIntersection, LaneIndex};
use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Contact, CurveIntersection, CurveOverlap, DistanceCheck, Hints, IntersectionBranch, IntersectionPoint,
    Lying, Orientation, PointKind, Verify,
};
use pm_geometry::{Coincidence, Curve, CurveEval, PCurve, PCurveEval, SurfaceEval, representative_in};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Placement, Vec2, Vec3, classify,
    compare_exact, compare_parameters, first_order_reach, floored_tolerance, larger_exact, larger_tolerance,
    largest_tolerance, same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, VertexId, VertexRef, World};
use pm_trace::{Counter, Module, Span, Trace, map_slots_until};

use crate::arrangement::{
    ArrangementError, CandidatePair, Imprint, ParticipantId, Participants, face_names, inconsistent,
};
use crate::imprint::{GroupError, GroupMember, PointGroups};

/// Where a point lies on a participant.
#[derive(Clone, Copy, Debug, PartialEq)]
#[allow(
    clippy::enum_variant_names,
    reason = "the names of the documentation, read as \"on a vertex\" and so on"
)]
pub(crate) enum Carrier {
    /// On a vertex.
    OnVertex(VertexId),
    /// In the interior of an edge, at its parameter.
    OnEdge(EdgeId, f64),
    /// In the interior of a face, at (u, v).
    OnFace(FaceId, Vec2),
    /// In the interior of the cut piece of this index as phase 3 made it (before phase 4b splits it), at the
    /// parameter of its curve: where it meets a third face (phase 3b).
    OnCut(usize, f64),
}

impl Carrier {
    /// The faces the carrier lies on: the face, the faces at the edge, or the faces at the edges of the vertex; each
    /// once, ascending.
    ///
    /// # Cost
    /// O(edges at the vertex), one allocation.
    fn faces(self, world: &World) -> Vec<FaceId> {
        let mut faces: Vec<FaceId> = match self {
            // Its event comes after the pairs of faces, of which it is no hint.
            Carrier::OnCut(..) => return Vec::new(),
            Carrier::OnFace(f, _) => vec![f],
            Carrier::OnEdge(e, _) => world.edge(e).faces().map(|f| f.id()).collect(),
            Carrier::OnVertex(v) => return world.vertex(v).faces().map(|f| f.id()).collect(),
        };
        faces.sort_unstable();
        faces.dedup();
        faces
    }

    /// The edges the carrier lies on: the edge, or the edges at the vertex; none for a point in the interior of a face or
    /// of a cut piece.
    ///
    /// # Cost
    /// O(edges at the vertex), one allocation.
    fn edges(self, world: &World) -> Vec<EdgeId> {
        match self {
            Carrier::OnFace(..) | Carrier::OnCut(..) => Vec::new(),
            Carrier::OnEdge(e, _) => vec![e],
            Carrier::OnVertex(v) => world.vertex(v).edges().map(|e| e.id()).collect(),
        }
    }

    /// Where the carrier puts the point in space: on the curve of the edge at t or on the surface of the face at
    /// (u, v); empty for a vertex, whose point is a member of the group itself, and for a cut piece, whose event has
    /// the tolerance of the question that found it.
    ///
    /// # Cost
    /// One evaluation of a curve or a surface.
    pub(crate) fn point(self, world: &World) -> Option<Vec3> {
        match self {
            Carrier::OnVertex(_) | Carrier::OnCut(..) => None,
            Carrier::OnEdge(e, t) => Some(world.edge(e).curve().eval(t)),
            Carrier::OnFace(f, uv) => Some(world.face(f).surface().eval(uv.x, uv.y)),
        }
    }
}

/// A point where two participants meet, with where it lies on both.
///
/// Invariant: `of[0] <= of[1]` (equal for a pair inside one participant), and `on[k]` lies on an object of the
/// participant `of[k]`. Established by
/// [`Table::build`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Event {
    pub(crate) position: Vec3,
    /// The largest tolerance of the carriers, at least the linear resolution and the distance of `position` from the
    /// point of each carrier.
    pub(crate) tol: f64,
    pub(crate) on: [Carrier; 2],
    /// The participants the carriers lie on.
    pub(crate) of: [ParticipantId; 2],
}

impl Event {
    /// Reconcile the start or end of a Face intersection with this boundary crossing.
    /// The search tolerance of the Face pair can exceed the sum of the local tolerances.
    /// Return a new parameter only if the existing end misses the crossing, the foot agrees
    /// with it, and trimming to the foot discards no interval resolved by the search.
    ///
    /// # Preconditions
    /// The intersection used this event as a hint at the given end. `search` returns the tolerance
    /// of that intersection.
    ///
    /// # Cost
    /// One evaluation. An end outside its local tolerance also needs one projection on the piece
    /// and, for a close foot, the largest Edge tolerance of each Face.
    fn trim_parameter(
        &self,
        piece: &pm_face_algorithms::FacePiece,
        start: bool,
        search: impl FnOnce() -> f64,
    ) -> Option<f64> {
        let local = self.tol + piece.tolerance();
        let limit = if start { piece.t0 } else { piece.t1 };
        if piece.curve.eval(limit).coincides(self.position, local) {
            return None;
        }
        let (foot, distance) = piece.curve.project(self.position, piece.t0, piece.t1);
        let (lo, hi) = if start { (limit, foot) } else { (foot, limit) };
        match classify(distance, local) {
            Comparison::Within => (!piece.curve.is_longer_than(lo, hi, search())).then_some(foot),
            Comparison::Less | Comparison::Greater => None,
        }
    }
}

/// What a section lies on in the other participant.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum SectionPartner {
    /// An edge of a participant with a greater index than that of the section's edge, or another edge of the same
    /// participant where that is not embedded. `pcurves`: the curve of the section's edge on the surfaces of the faces
    /// of `edge`, by face, from the sections of edge against face along a lane; joining needs them to move the lanes of
    /// `edge` onto the section's edge.
    OnEdge {
        edge: EdgeId,
        same_direction: bool,
        pcurves: Vec<(FaceId, PCurve)>,
    },
    /// The interior of a face of the other participant, with the curve of the section's edge on its surface.
    OnFace { face: FaceId, pcurve: PCurve },
}

/// A place of an edge at which it meets another object: the events there, which are one point.
#[derive(Clone, Debug)]
struct PlaceOnEdge {
    /// The parameter on the edge.
    t: f64,
    /// The first of the events, by the parameter.
    event: usize,
    /// The faces that the other sides of the events lie on.
    faces: BTreeSet<FaceId>,
    /// The edges that the other sides of the events lie on, each with whether this edge is the one a section of the two
    /// is told of: that of the first side of the event.
    edges: BTreeMap<EdgeId, bool>,
    /// Whether one of the events is among those asked for ([`Table::sections_between_events`]).
    is_new: bool,
}

/// A piece of an edge that lies on an edge or a face of another participant.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Section {
    /// The edge; of the participant with the smaller index for a partner on an edge.
    pub(crate) edge: EdgeId,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) partner: SectionPartner,
    /// The events at the start and the end; empty for a whole ring edge.
    pub(crate) ends: Option<(usize, usize)>,
    pub(crate) deviation: f64,
}

/// A piece of a cut curve that lies in a face of each of two participants.
///
/// Invariant: `of[0] <= of[1]` (equal for two faces of one participant), and `faces[k]` belongs to the participant
/// `of[k]`. Established by [`Table::build`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CutPiece {
    /// The faces it lies in.
    pub(crate) faces: [FaceId; 2],
    /// The participants of the faces.
    pub(crate) of: [ParticipantId; 2],
    pub(crate) curve: Curve,
    /// The curve on the surface of each face, in the parameter of `curve`.
    pub(crate) pcurves: [PCurve; 2],
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    /// The events at the ends; empty for a closed piece.
    pub(crate) ends: Option<(usize, usize)>,
    pub(crate) contact: Contact,
    pub(crate) deviation: f64,
    /// Whether the piece becomes edges: every transversal piece, a tangential one only where a transversal one ends
    /// at it (a mere touch creates no topology).
    pub(crate) imprinted: bool,
}

/// Faces of two participants, the one of the smaller index first, that lie on each other in a region bounded by
/// sections.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CoincidentFaces {
    pub(crate) faces: [FaceId; 2],
    pub(crate) orientation: Orientation,
}

/// Faces that touch without a common edge that will be imprinted: a point where the surfaces only touch, or a
/// tangential piece no transversal piece ends at. Allowed if the faces end in different bodies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Touch {
    pub(crate) faces: [FaceId; 2],
    pub(crate) position: Vec3,
}

/// The intersections required between different participants. A shared
/// section of their boundaries can already establish adjacency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Neighbours {
    /// As every pair of faces: the boolean, which needs their cut pieces.
    Intersected,
    /// Not intersected; they are asked by their boundaries only (each edge and vertex of one against the other face,
    /// as for every pair). Knitting, which only asks whether faces cross: near the join the faces lie within the
    /// tolerance of each other over a band as wide as the join is close to tangent, over which an intersection decides
    /// nothing, and a curve along which they cross away from the join leaves them through an edge of one of them,
    /// unless it is a ring inside both, which is not seen.
    ByBoundaries,
    /// Only match Vertices and Edges. The caller knows the expected joins
    /// and checks the Faces for crossings in the completed Body.
    Rims,
}

/// All answers of one step.
#[derive(Clone, Debug)]
pub(crate) struct Table {
    pub(crate) events: Vec<Event>,
    pub(crate) sections: Vec<Section>,
    pub(crate) pieces: Vec<CutPiece>,
    pub(crate) coincident: Vec<CoincidentFaces>,
    pub(crate) touches: Vec<Touch>,
    /// The members of the groups: first the events (same index), then the vertices near them.
    pub(crate) members: Vec<GroupMember>,
    pub(crate) groups: PointGroups,
    /// Per group whether a section or an imprinted piece ends at it.
    pub(crate) used: Vec<bool>,
    /// The lane indices of the faces tested for lying on each other, built when first needed, once, by whichever
    /// thread asks first: the faces do not change while the table is built, and a face with many loops is tested
    /// against many small faces (the ends of a pattern of holes on a plate).
    lane_indices: KeyedCache<FaceId, Arc<Cache<LaneIndex>>>,
    /// The sections that lie on a pair of faces, under the pair with the smaller face first, built once the sections
    /// are complete (after phase 2): a section on a face under that face with each face at its edge, a section on an
    /// edge under each face at its edge with each face at the other edge. Ascending.
    sections_by_pair: BTreeMap<(FaceId, FaceId), Vec<usize>>,
    /// Per participant, the events whose carrier on that participant lies on a face, under that face: built after
    /// phase 2 and kept up to date as phase 3 adds events, so that a pair of faces finds the events it carries without
    /// testing all of them. Ascending.
    events_by_face: Option<Vec<BTreeMap<FaceId, Vec<usize>>>>,
}

/// What the geometry says of a pair of faces.
enum Cut {
    /// The faces lie on each other inside the ring of the sections on them, with this orientation.
    Coincident(Orientation),
    /// The cut of the two surfaces, with what the table needs of the question to take it.
    Crossing {
        /// The events at which the cut is asked to pass, those of the pair followed by those at the ends of the sections
        /// on the pair, and the vertices that follow them as hints: the points of [`FaceIntersection::points`] with
        /// a hint number their indices.
        through: Vec<usize>,
        /// The vertices of the pair that the faces of one participant share, in the order of their hints.
        vertex_hints: Vec<VertexId>,
        /// The intersection.
        x: FaceIntersection,
    },
}

/// The most rounds in which pairs of faces are asked again because the cuts of others brought them new places
/// ([`Table::cut_all`]). A place found on one pair reaches the pairs of the neighbouring faces in the next round, and
/// their cuts then end at it: one round, or two where such a cut brings another place. 8 leaves room for a chain of
/// places across several faces; a pair that still learns of places then does so from the noise of cuts that never agree.
/// Depends on nothing else.
const MOST_CUT_ROUNDS: usize = 8;

/// A pair of faces whose answer the table has, with what it knew of the pair then.
struct TakenPair {
    /// The faces, that of the participant with the smaller index first.
    faces: [FaceId; 2],
    /// The events of the pair with those its own pieces added, ascending.
    events: Vec<usize>,
}

/// The question of phase 3 for a pair of faces and its answer. The question depends on the world, the participants, the
/// sections (those of phases 2 and 2a; phase 3 adds none) and the events of the pair. All pairs ask at once, from the
/// events phase 2 found; a pair taken earlier can bring events to a pair taken later (a vertex where a piece of the
/// earlier one ends), which [`Table::cut`] finds by the events of the pair and asks again for, and one taken later to a
/// pair taken earlier ([`Table::cut_all`]).
struct AskedCut {
    /// The events of the pair when the question was asked ([`Table::events_on`]).
    events: Vec<usize>,
    cut: Result<Cut, IntersectionError>,
}

/// What the geometry answers to a pair below faces against faces, asked before the table takes any answer. A question
/// depends on the world and the participants only, never on what another pair found, so that all pairs ask at once
/// ([`map_slots_until`]) and the table then takes the answers in the order of the pairs, as it would have asked them.
enum Asked {
    /// The pair asks no question of the geometry, or none that is needed: the same edge twice, or an edge along the
    /// rim of the face.
    Nothing,
    /// The edges of a [`CandidatePair::EdgeEdge`] that are not the same edge.
    Edges(Result<CurveIntersection, IntersectionError>),
    /// The edge of a [`CandidatePair::EdgeFace`] against the face.
    EdgeFace(Result<EdgeFaceIntersection, IntersectionError>),
}

impl Asked {
    /// Whether the question failed: the table fails with the first pair that does, so the pairs behind it need no
    /// answer.
    fn fails(&self) -> bool {
        matches!(self, Asked::Edges(Err(_)) | Asked::EdgeFace(Err(_)))
    }
}

/// Whether the pair asks a question of the geometry that [`ask`] answers ahead: of two edges, or of an edge and a face.
/// The pairs with a vertex are answered by a projection, inside the table.
fn asks_geometry(pair: CandidatePair) -> bool {
    matches!(pair, CandidatePair::EdgeEdge(..) | CandidatePair::EdgeFace(..))
}

/// The questions of phase 2 for one pair that [`asks_geometry`]: the curves of two edges against each other, or the
/// edge against the face.
///
/// # Cost
/// One curve × curve, or one curve × surface over the face.
fn ask(world: &World, pair: CandidatePair) -> Asked {
    match pair {
        CandidatePair::EdgeEdge(a, b) => {
            let (ea, eb) = (world.edge(a), world.edge(b));
            // The same edge (a copy) lies on the other over its whole range, known without the question.
            if ea.is_same_edge_as(eb) {
                Asked::Nothing
            } else {
                Asked::Edges(ea.intersect_edge(eb))
            }
        }
        CandidatePair::EdgeFace(e, f) => {
            let (edge, face) = (world.edge(e), world.face(f));
            // An edge that is the same edge as one of the face's own lies along its rim: its pair of edges answers.
            if face.lanes().any(|l| l.edge().is_same_edge_as(edge)) {
                return Asked::Nothing;
            }
            Asked::EdgeFace(edge.intersect_face(face))
        }
        _ => Asked::Nothing,
    }
}

impl Table {
    /// A table without answers, which the phases fill.
    fn empty() -> Table {
        Table {
            events: Vec::new(),
            sections: Vec::new(),
            pieces: Vec::new(),
            coincident: Vec::new(),
            touches: Vec::new(),
            members: Vec::new(),
            groups: PointGroups {
                groups: Vec::new(),
                group_of: Vec::new(),
            },
            used: Vec::new(),
            lane_indices: KeyedCache::new(),
            sections_by_pair: BTreeMap::new(),
            events_by_face: None,
        }
    }

    /// Phases 1 to 4 for the participants. Every question is one of a pair of objects of two participants, or of one
    /// participant that is not embedded, asked in the order of the pairs ([`CandidatePair`]); with two embedded
    /// participants that is the order of the boolean. Two faces of one participant meet along their common edges and at
    /// their common vertices by the topology: the edges are known branches of their pair, the vertices hints, and a
    /// point of two of its edges, or of an edge and a face, at a common vertex is no event.
    ///
    /// Where the faces are intersected, phase 2a adds the stretches of edges between two neighbouring events that lie on
    /// a face ([`Table::sections_between_events`]), and phase 3 asks a pair of faces again to which another one brought
    /// a new place ([`Table::cut_all`]).
    ///
    /// Phase 3b asks every cut piece against every third face whose box meets it ([`Table::events_on_cuts`]), and
    /// phase 4 splits the pieces at the groups of those events: afterwards two pieces on one face meet only at the
    /// groups at their ends, so the net of the pieces on every face is a planar graph.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] for a pair whose intersection fails, and for a cut piece against a
    /// third face ([`CandidatePair::CutFace`]); the errors of the groups.
    ///
    /// Pairs of faces that joins of boundary edges make neighbours are intersected or not as `neighbours` says.
    ///
    /// # Cost
    /// Phase 1 O(N log N) for N objects; per pair one question; phase 2a a projection per stretch between two events and
    /// face they share; phase 3 another question per pair of faces and round in which it learned of a new place, usually
    /// none; phase 3b one curve × surface per cut piece and third face whose boxes meet, none for two embedded
    /// participants; phase 4 O(events · log vertices).
    pub(crate) fn build(
        world: &World,
        participants: &Participants,
        neighbours: Neighbours,
    ) -> Result<Table, ArrangementError> {
        Trace::span(Span::ArrangementTable, Module::Operations, || {
            let mut pairs = candidates(world, participants);
            if neighbours == Neighbours::Rims {
                pairs.retain(|p| {
                    matches!(
                        p,
                        CandidatePair::VertexVertex(..) | CandidatePair::VertexEdge(..) | CandidatePair::EdgeEdge(..)
                    )
                });
            }
            Trace::count(Counter::CandidatePairs, pairs.len() as u64);
            let mut table = Table::empty();
            let mut faces = Vec::new();
            let asking: Vec<CandidatePair> = pairs.iter().copied().filter(|&p| asks_geometry(p)).collect();
            let mut asked = map_slots_until(
                Module::Operations,
                &asking,
                |&pair| Trace::span(Span::ArrangementEvents, Module::Operations, || ask(world, pair)),
                Asked::fails,
            )
            .into_iter();
            for &pair in &pairs {
                let fail = |e| ArrangementError::IntersectionFailed(pair, e);
                match pair {
                    CandidatePair::FaceFace(a, b) => faces.push((a, b)),
                    _ => {
                        let asked = if asks_geometry(pair) {
                            asked.next().expect("every pair that asks has its answer")
                        } else {
                            Asked::Nothing
                        };
                        table.answer(world, participants, pair, asked).map_err(fail)?;
                    }
                }
            }
            table.parameterize_sections(world)?;
            table.index_sections(world);
            if neighbours == Neighbours::Intersected {
                table.sections_between_events(world, 0)?;
            }
            table.index_events(world, participants.list.len());
            if neighbours == Neighbours::ByBoundaries {
                table.leave_out_neighbours(world, &mut faces);
            }
            table.retain_possible_cuts(world, participants, &mut faces);
            let events_of_edges = table.events.len();
            table.cut_all(world, participants, &faces)?;
            if neighbours == Neighbours::Intersected {
                table.sections_between_events(world, events_of_edges)?;
            }
            Trace::span(Span::ArrangementEventsOnCuts, Module::Operations, || {
                table.events_on_cuts(world, participants)
            })?;
            Trace::span(Span::ArrangementGroup, Module::Operations, || {
                table.group(world, participants)
            })?;
            Ok(table)
        })
    }

    /// Excludes pairs whose interiors are disjoint by the embedding of a participant. On identical
    /// Surfaces, the connected interior of one Face lies inside the other if one interior point does
    /// and no boundary of the other runs through that interior. Such a boundary would have a section
    /// on the Face from phase 2, including where a whole hole lies inside it.
    ///
    /// The containing Face is then the only Face of that participant whose interior can meet this one.
    /// Keep that pair for coincidence. All contacts with its neighbours are already events or sections.
    ///
    /// # Preconditions
    /// Sections have been indexed for all participants.
    ///
    /// # Cost
    /// One Surface comparison per candidate. For each identical pair the sections of the pair and
    /// at most two interior points and classifications. Space linear in the containments found.
    fn retain_possible_cuts(&self, world: &World, participants: &Participants, faces: &mut Vec<(FaceId, FaceId)>) {
        let mut within = BTreeMap::new();
        for &(a, b) in faces.iter() {
            if world.face(a).surface() != world.face(b).surface() {
                continue;
            }
            let [pa, pb] = [a, b].map(|f| side(participants.of_face(f)));
            if pa == pb {
                continue;
            }
            let sections = self.sections_on(a, b);
            for (inner, outer, participant) in [(a, b, pb), (b, a, pa)] {
                let crossed = || {
                    sections.iter().any(
                        |&i| matches!(self.sections[i].partner, SectionPartner::OnFace { face, .. } if face == inner),
                    )
                };
                if participants.list[participant.0].embedded
                    && !crossed()
                    && let Some(uv) = world.face(inner).inner_points().next()
                    && world.face(outer).try_classify(uv) == Some(Containment::Inside)
                {
                    within.insert((inner, participant), outer);
                }
            }
        }
        if !within.is_empty() {
            let possible = |a, b| {
                let p = side(participants.of_face(b));
                within.get(&(a, p)).is_none_or(|&f| f == b)
            };
            faces.retain(|&(a, b)| possible(a, b) && possible(b, a));
        }
    }

    /// Takes out of `faces` the pairs that joins of boundary edges (sections of two edges with one lane each) make
    /// neighbours:
    ///
    /// | The two faces | Neighbours |
    /// |---|---|
    /// | at the two edges of a join | yes, if they leave it on different sides ([`folded_back`]) |
    /// | at the two edges of joins that they all leave on the same side | no: they lie on each other there |
    /// | linked by the joins that end at one place, e.g. across a corner where four sheets meet | yes |
    ///
    /// # Cost
    /// O(events + sections · faces at their ends + pairs · ends of joins at a face), each times a logarithm, and per
    /// section a projection onto the curve of its partner.
    fn leave_out_neighbours(&self, world: &World, faces: &mut Vec<(FaceId, FaceId)>) {
        let ordered = |a: FaceId, b: FaceId| (a.min(b), a.max(b));
        let faces_of = |e: EdgeId| world.edge(e).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
        let mut places = self.places();
        let (mut across, mut folded) = (BTreeSet::new(), BTreeSet::new());
        // The faces that one join links at one place, and a number for every face at a place.
        let mut links: Vec<Vec<usize>> = Vec::new();
        let mut seats: BTreeMap<(usize, FaceId), usize> = BTreeMap::new();
        for section in &self.sections {
            let SectionPartner::OnEdge { edge: partner, .. } = &section.partner else {
                continue;
            };
            if [section.edge, *partner]
                .iter()
                .any(|&e| world.edge(e).lanes().count() != 1)
            {
                continue;
            }
            let sides = [faces_of(section.edge), faces_of(*partner)];
            let pairs = sides[0]
                .iter()
                .flat_map(|&a| sides[1].iter().map(move |&b| ordered(a, b)));
            if folded_back(world, section, *partner) {
                folded.extend(pairs);
                continue;
            }
            across.extend(pairs);
            for end in section.ends.iter().flat_map(|&(start, end)| [start, end]) {
                let place = places.find(end);
                let carried = self.events[end].on.iter().flat_map(|carrier| carrier.faces(world));
                let met = sides.iter().flatten().copied().chain(carried);
                links.push(
                    met.map(|face| {
                        let next = seats.len();
                        *seats.entry((place, face)).or_insert(next)
                    })
                    .collect(),
                );
            }
        }
        let mut linked = DisjointSets::new(seats.len());
        for link in &links {
            for pair in link.windows(2) {
                linked.union(pair[0], pair[1]);
            }
        }
        let mut fans: BTreeMap<FaceId, BTreeSet<usize>> = BTreeMap::new();
        for (&(_, face), &seat) in &seats {
            fans.entry(face).or_default().insert(linked.find(seat));
        }
        let in_one_fan = |a: FaceId, b: FaceId| match (fans.get(&a), fans.get(&b)) {
            (Some(at_a), Some(at_b)) => !at_a.is_disjoint(at_b),
            _ => false,
        };
        faces.retain(|&(a, b)| {
            let pair = ordered(a, b);
            !across.contains(&pair) && (folded.contains(&pair) || !in_one_fan(a, b))
        });
    }

    /// The events that lie at one place because the same vertices carry them, directly or through others: member k is
    /// the event at position k.
    ///
    /// # Cost
    /// O(events · log vertices).
    fn places(&self) -> DisjointSets {
        let mut sets = DisjointSets::new(self.events.len());
        let mut first: BTreeMap<VertexId, usize> = BTreeMap::new();
        for (k, event) in self.events.iter().enumerate() {
            for carrier in event.on {
                if let Carrier::OnVertex(vertex) = carrier {
                    sets.union(*first.entry(vertex).or_insert(k), k);
                }
            }
        }
        sets
    }

    /// The group of an event.
    pub(crate) fn group_of_event(&self, event: usize) -> usize {
        self.groups.group_of[event]
    }

    /// Adds an event at `position` with the largest tolerance `tol` of its carriers; its index. The tolerance of the
    /// event is at least the linear resolution and at least the distance of `position` from where the event lies on
    /// each carrier ([`Carrier::point`]): the vertex of its group must lie within its tolerance of both, and the
    /// questions answer with the sum of the tolerances, so a point where an edge touches a face lies up to that sum
    /// off the face. A vertex carrier needs no such distance, because it joins the group as a member of its own. `on`
    /// and `of` as in [`Event`], from [`sided`].
    fn event(
        &mut self,
        world: &World,
        position: Vec3,
        tol: f64,
        (on, of): ([Carrier; 2], [ParticipantId; 2]),
    ) -> usize {
        let off = largest_tolerance(on.iter().map(|c| c.point(world).map_or(0.0, |p| p.dist(position))));
        self.events.push(Event {
            position,
            tol: larger_tolerance(tol, off),
            on,
            of,
        });
        let index = self.events.len() - 1;
        if let Some(by_face) = &mut self.events_by_face {
            for (carrier, participant) in on.iter().zip(of) {
                for face in carrier.faces(world) {
                    by_face[participant.0].entry(face).or_default().push(index);
                }
            }
        }
        index
    }

    /// Indexes the events by the faces their carriers lie on, see `events_by_face`, for `participants` participants.
    ///
    /// # Cost
    /// O(events · faces around a carrier · log faces).
    fn index_events(&mut self, world: &World, participants: usize) {
        let mut by_face: Vec<BTreeMap<FaceId, Vec<usize>>> = vec![BTreeMap::new(); participants];
        for (i, event) in self.events.iter().enumerate() {
            for (carrier, participant) in event.on.iter().zip(event.of) {
                for face in carrier.faces(world) {
                    by_face[participant.0].entry(face).or_default().push(i);
                }
            }
        }
        self.events_by_face = Some(by_face);
    }

    /// Phase 2 for one pair below faces against faces, with what the geometry answered ([`ask`]).
    fn answer(
        &mut self,
        world: &World,
        participants: &Participants,
        pair: CandidatePair,
        asked: Asked,
    ) -> Result<(), IntersectionError> {
        match pair {
            CandidatePair::VertexVertex(a, b) => {
                let (va, vb) = (world.vertex(a), world.vertex(b));
                if va.point().coincides(vb.point(), va.tolerance() + vb.tolerance()) {
                    let tol = larger_tolerance(va.tolerance(), vb.tolerance());
                    let (pa, pb) = (side(participants.of_vertex(a)), side(participants.of_vertex(b)));
                    let on = sided(pa, pb, Carrier::OnVertex(a), Carrier::OnVertex(b));
                    self.event(world, va.point(), tol, on);
                }
            }
            CandidatePair::VertexEdge(v, e) => {
                let (vertex, edge) = (world.vertex(v), world.edge(e));
                if let Some(t) = vertex.on_edge(edge) {
                    let (pv, pe) = (side(participants.of_vertex(v)), side(participants.of_edge(e)));
                    let on = sided(pv, pe, Carrier::OnVertex(v), Carrier::OnEdge(e, t));
                    let tol = larger_tolerance(vertex.tolerance(), edge.tolerance());
                    self.event(world, vertex.point(), tol, on);
                }
            }
            CandidatePair::EdgeEdge(a, b) => {
                let (ea, eb) = (world.edge(a), world.edge(b));
                // `a` is of the participant with the smaller index (see `CandidatePair`), so the carriers keep the
                // order of the edges, and so does a section of `a` on `b`.
                let (pa, pb) = (side(participants.of_edge(a)), side(participants.of_edge(b)));
                // The same edge (a copy) lies on the other over its whole range, running the same way: what curve × curve
                // would find, known without it. Its curves on the faces of the other are the lanes' of the other, exact
                // where a computed one is a fit, and the section deviates from them by the other's tolerance, within
                // which a lane lies on its face.
                let same = ea.is_same_edge_as(eb);
                let x = if same {
                    CurveIntersection {
                        points: Vec::new(),
                        overlaps: vec![CurveOverlap {
                            t0: ea.t0(),
                            t1: ea.t1(),
                            s0: eb.t0(),
                            s1: eb.t1(),
                            same_direction: true,
                            deviation: eb.tolerance(),
                        }],
                    }
                } else {
                    let Asked::Edges(x) = asked else {
                        unreachable!("the question of two edges that are not the same was asked ahead")
                    };
                    x?
                };
                let tol = larger_tolerance(ea.tolerance(), eb.tolerance());
                let common: Vec<VertexId> = ea.vertices().map(|v| v.id()).filter(|&v| bounds_edge(eb, v)).collect();
                for p in x.points.iter().filter(|p| !at_one_of(world, &common, p.position)) {
                    let on = sided(pa, pb, Carrier::OnEdge(a, p.t), Carrier::OnEdge(b, p.s));
                    self.event(world, p.position, tol, on);
                }
                for o in &x.overlaps {
                    let whole = ea.is_ring() && eb.is_ring() && same_parameter(o.t1 - o.t0, ea.t1() - ea.t0());
                    let (t0, t1) = if same || whole {
                        (o.t0, o.t1)
                    } else {
                        up_to_the_partner(ea, eb, o)
                    };
                    let ends = (!whole).then(|| {
                        let at = |t: f64, s: f64| {
                            let p = ea.curve().eval(t);
                            sided(pa, pb, on_edge(ea, t, p), on_edge(eb, s, p))
                        };
                        let start = self.event(world, ea.curve().eval(t0), tol, at(t0, o.s0));
                        let end = self.event(world, ea.curve().eval(t1), tol, at(t1, o.s1));
                        (start, end)
                    });
                    self.sections.push(Section {
                        edge: a,
                        t0,
                        t1,
                        partner: SectionPartner::OnEdge {
                            edge: b,
                            same_direction: o.same_direction,
                            pcurves: if same {
                                eb.lanes().map(|l| (l.face().id(), l.pcurve().clone())).collect()
                            } else {
                                Vec::new()
                            },
                        },
                        ends,
                        deviation: o.tolerance(),
                    });
                }
            }
            CandidatePair::VertexFace(v, f) => {
                let vertex = world.vertex(v);
                if let Some(uv) = vertex.on_face(world.face(f)) {
                    let (pv, pf) = (side(participants.of_vertex(v)), side(participants.of_face(f)));
                    let on = sided(pv, pf, Carrier::OnVertex(v), Carrier::OnFace(f, uv));
                    self.event(world, vertex.point(), vertex.tolerance(), on);
                }
            }
            CandidatePair::EdgeFace(e, f) => {
                let (edge, face) = (world.edge(e), world.face(f));
                // An edge that is the same edge as one of the face's own lies along its rim over its whole range: its
                // pair of edges answers for it (above), with its curve on the face.
                if face.lanes().any(|l| l.edge().is_same_edge_as(edge)) {
                    return Ok(());
                }
                let (pe, pf) = (side(participants.of_edge(e)), side(participants.of_face(f)));
                let Asked::EdgeFace(asked) = asked else {
                    unreachable!("the question of an edge and a face it does not lie on the rim of was asked ahead")
                };
                let x = asked?;
                let common: Vec<VertexId> = edge
                    .vertices()
                    .map(|v| v.id())
                    .filter(|&v| corner_of(face, v))
                    .collect();
                for p in x.points.iter().filter(|p| !at_one_of(world, &common, p.position)) {
                    let on = sided(pe, pf, Carrier::OnEdge(e, p.t), Carrier::OnFace(f, p.uv));
                    self.event(world, p.position, edge.tolerance(), on);
                }
                for s in &x.sections {
                    match s.along {
                        Some(lane) => {
                            // The section of `e` on the edge of the lane is that of the pair of both edges, which
                            // holds the edge of the participant with the smaller index; only its question gives
                            // that edge its curves on the faces of the other.
                            if pe < pf {
                                let partner = face.lane_at(lane).edge().id();
                                self.attach_partner_curve(e, partner, f, s.t0, s.t1, &s.pcurve);
                            }
                        }
                        None => {
                            let whole = edge.is_ring() && same_parameter(s.t1 - s.t0, edge.t1() - edge.t0());
                            let ends = (!whole).then(|| {
                                let at = |t: f64| {
                                    let p = edge.curve().eval(t);
                                    let on_face = beside_rim(face, &x.sections, t, p)
                                        .map_or_else(|| Carrier::OnFace(f, s.pcurve.eval(t)), Carrier::OnVertex);
                                    sided(pe, pf, on_edge(edge, t, p), on_face)
                                };
                                let tol = edge.tolerance();
                                let start = self.event(world, edge.curve().eval(s.t0), tol, at(s.t0));
                                let end = self.event(world, edge.curve().eval(s.t1), tol, at(s.t1));
                                (start, end)
                            });
                            self.sections.push(Section {
                                edge: e,
                                t0: s.t0,
                                t1: s.t1,
                                partner: SectionPartner::OnFace {
                                    face: f,
                                    pcurve: s.pcurve.clone(),
                                },
                                ends,
                                deviation: s.tolerance(),
                            });
                        }
                    }
                }
            }
            CandidatePair::FaceFace(..) | CandidatePair::CutFace(..) => {
                unreachable!("pairs of faces are cut in phase 3, cut pieces asked in phase 3b")
            }
        }
        Ok(())
    }

    /// Gives the section of the edge `edge` on the edge `partner`, of a participant with a greater index, that overlaps
    /// [t0, t1] the curve of `edge` on the surface of `face`, a face of `partner`.
    fn attach_partner_curve(&mut self, edge: EdgeId, partner: EdgeId, face: FaceId, t0: f64, t1: f64, pcurve: &PCurve) {
        for s in &mut self.sections {
            if let SectionPartner::OnEdge { edge: p, pcurves, .. } = &mut s.partner
                && s.edge == edge
                && *p == partner
                && overlaps((s.t0, s.t1), (t0, t1))
                && !pcurves.iter().any(|(f, _)| *f == face)
            {
                pcurves.push((face, pcurve.clone()));
            }
        }
    }

    /// Gives each section on an edge its curve on every face of the partner edge. The edge × face question supplies
    /// it where the whole source edge lies on that surface; a partial overlap needs the same geometric intersection
    /// restricted to the confirmed section. A long arc can leave the surface outside its short overlap, so the
    /// whole-edge question is not required to return a section there.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] if a section cannot be parameterized on a partner face.
    ///
    /// # Cost
    /// One restricted curve × surface intersection per section and partner face not covered by the whole-edge answer, and
    /// the fit of a curve on the surface where the edge only touches it,
    /// all asked at once ([`map_slots_until`], none behind the first that fails) and taken in the order of the sections.
    fn parameterize_sections(&mut self, world: &World) -> Result<(), ArrangementError> {
        // The questions: a section on an edge and a face of its partner that has no curve of it yet, once per face.
        let mut asks: Vec<(usize, FaceId, f64)> = Vec::new();
        for (i, s) in self.sections.iter().enumerate() {
            let SectionPartner::OnEdge { edge, pcurves, .. } = &s.partner else {
                continue;
            };
            let first = asks.len();
            for lane in world.edge(*edge).lanes() {
                let face = lane.face().id();
                if pcurves.iter().any(|(f, _)| *f == face) || asks[first..].iter().any(|&(_, f, _)| f == face) {
                    continue;
                }
                asks.push((i, face, world.edge(s.edge).tolerance() + lane.edge().tolerance()));
            }
        }
        let sections = &self.sections;
        let answers = map_slots_until(
            Module::Operations,
            &asks,
            |&(i, face, tol)| {
                let s = &sections[i];
                let (source, face) = (world.edge(s.edge), world.face(face));
                let fail = |e| ArrangementError::IntersectionFailed(CandidatePair::EdgeFace(s.edge, face.id()), e);
                let x = source
                    .intersect_surface(face.surface(), s.t0, s.t1, face.uv_box(), tol)
                    .map_err(fail)?;
                let section = x
                    .sections
                    .into_iter()
                    .find(|p| same_parameter(p.t0, s.t0) && same_parameter(p.t1, s.t1));
                if let Some(section) = section {
                    return Ok((section.tolerance(), section.pcurve));
                }
                // Where the source touches the surface, the intersection answers with the point of the touch. The section
                // lies on the partner edge and with it on the surface, whose curve follows from that.
                let (pcurve, _) = source
                    .curve()
                    .pcurve_on(face.surface(), s.t0, s.t1, false)
                    .map_err(fail)?;
                let deviation = source.curve().deviation_on_surface(face.surface(), &pcurve, s.t0, s.t1);
                match classify(deviation, tol) {
                    Comparison::Less | Comparison::Within => Ok((deviation, pcurve)),
                    Comparison::Greater => {
                        let middle = source.curve().eval((s.t0 + s.t1) / 2.0);
                        Err(fail(IntersectionError::Unsupported(middle)))
                    }
                }
            },
            |answer: &Result<(f64, PCurve), ArrangementError>| answer.is_err(),
        );
        for (&(i, face, _), answer) in asks.iter().zip(answers) {
            let (tolerance, pcurve): (f64, PCurve) = answer?;
            let s = &mut self.sections[i];
            s.deviation = larger_tolerance(s.deviation, tolerance);
            if let SectionPartner::OnEdge { pcurves, .. } = &mut s.partner {
                pcurves.push((face, pcurve));
            }
        }
        Ok(())
    }

    /// Indexes the sections by pair of faces for [`Table::sections_on`]: a section on a face under that face with
    /// each face at its edge, a section of an edge on an edge under each face at the one with each face at the other.
    ///
    /// # Cost
    /// O(sections · log pairs).
    fn index_sections(&mut self, world: &World) {
        let mut by_pair: BTreeMap<(FaceId, FaceId), Vec<usize>> = BTreeMap::new();
        let faces = |e: EdgeId| world.edge(e).faces().map(|f| f.id());
        for (i, s) in self.sections.iter().enumerate() {
            let mut add = |x: FaceId, y: FaceId| {
                let list = by_pair.entry((x.min(y), x.max(y))).or_default();
                if list.last() != Some(&i) {
                    list.push(i);
                }
            };
            match &s.partner {
                SectionPartner::OnFace { face, .. } => faces(s.edge).for_each(|f| add(*face, f)),
                SectionPartner::OnEdge { edge, .. } => {
                    for f in faces(s.edge) {
                        faces(*edge).for_each(|g| add(f, g));
                    }
                }
            }
        }
        self.sections_by_pair = by_pair;
    }

    /// The sections that lie on the pair of faces a and b of two participants, ascending: edges of one on the other
    /// face, and edges of one on edges of the other. Taken from the sections indexed under the pair, so that phase 3
    /// costs O(log pairs) per pair instead of O(sections).
    fn sections_on(&self, a: FaceId, b: FaceId) -> Vec<usize> {
        self.sections_by_pair
            .get(&(a.min(b), a.max(b)))
            .cloned()
            .unwrap_or_default()
    }

    /// True if the sections form at least one closed ring: a whole ring edge, or a cycle in the graph whose nodes are
    /// the ends of the sections, joined as the groups of phase 4 join them ([`PointGroups::new`]): ends on a common
    /// vertex without distance, and ends within the sum of their tolerances.
    fn has_ring(&self, sections: &[usize]) -> bool {
        let mut ends: Vec<usize> = Vec::new();
        for &i in sections {
            match self.sections[i].ends {
                None => return true,
                Some((s, e)) => {
                    ends.push(s);
                    ends.push(e);
                }
            }
        }
        let n = ends.len();
        let mut nodes = DisjointSets::new(n);
        let mut first_on: BTreeMap<VertexId, usize> = BTreeMap::new();
        for (i, &end) in ends.iter().enumerate() {
            for carrier in self.events[end].on {
                if let Carrier::OnVertex(v) = carrier {
                    match first_on.get(&v) {
                        Some(&j) => nodes.union(j, i),
                        None => {
                            first_on.insert(v, i);
                        }
                    }
                }
            }
        }
        nodes.unite_touching(|i| (self.events[ends[i]].position, self.events[ends[i]].tol));
        let mut cycle = DisjointSets::new(n);
        for k in 0..sections.len() {
            let (s, e) = (nodes.find(2 * k), nodes.find(2 * k + 1));
            if cycle.find(s) == cycle.find(e) {
                return true;
            }
            cycle.union(s, e);
        }
        false
    }

    /// Whether the faces `faces`, which lie on one surface, share the region beside the section `section` of the pair: an
    /// edge of one in the interior of the other bounds such a region on the side of its own face, and an edge of each
    /// on the other bounds one where both faces lie on the same side of it. On opposite sides they only touch there.
    ///
    /// # Cost
    /// O(lanes of both faces); for two edges a projection and the directions into both faces.
    fn bounds_common_region(&self, world: &World, faces: [FaceRef<'_>; 2], section: usize) -> bool {
        let s = &self.sections[section];
        let partner = match &s.partner {
            SectionPartner::OnFace { .. } => return true,
            SectionPartner::OnEdge { edge, .. } => world.edge(*edge),
        };
        let middle = (s.t0 + s.t1) / 2.0;
        let place = world.edge(s.edge).curve().eval(middle);
        let (on_partner, _) = partner.curve().project(place, partner.t0(), partner.t1());
        let into = |face: FaceRef<'_>| -> Vec<Vec3> {
            face.lanes()
                .filter_map(|lane| match lane.edge().id() {
                    e if e == s.edge => lane.inward(middle).normalized(),
                    e if e == partner.id() => lane.inward(on_partner).normalized(),
                    _ => None,
                })
                .collect()
        };
        let [into_a, into_b] = faces.map(into);
        // Both directions are perpendicular to the edges, which lie on each other, in one tangent plane: along each
        // other or against each other.
        into_a.iter().any(|a| {
            into_b.iter().any(|b| match classify(a.dot(*b), ANGULAR_RESOLUTION) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            })
        })
    }

    /// The place of an end of one of the sections `sections` that no other of them shares: where their chain is open. The
    /// first of them; the start of the first section where every end is shared.
    ///
    /// # Preconditions
    /// `sections` is not empty, and has no whole ring edge.
    ///
    /// # Cost
    /// O(sections²), for a failure only.
    fn open_end(&self, sections: &[usize]) -> Vec3 {
        let ends: Vec<usize> = sections
            .iter()
            .filter_map(|&i| self.sections[i].ends)
            .flat_map(|(start, end)| [start, end])
            .collect();
        let is_open = |k: usize| (0..ends.len()).all(|j| j == k || !self.events_coincide(ends[j], ends[k]));
        let open = (0..ends.len()).find(|&k| is_open(k)).unwrap_or(0);
        self.events[ends[open]].position
    }

    /// The events whose carrier on the participant `of[0]` lies on `a` and whose carrier on the participant `of[1]`
    /// lies on `b`, ascending: from the index of the events by face.
    fn events_on(&self, a: FaceId, b: FaceId, of: [ParticipantId; 2]) -> Vec<usize> {
        let by_face = self
            .events_by_face
            .as_ref()
            .expect("the events are indexed after phase 2, before the pairs of faces");
        let (Some(on_a), Some(on_b)) = (by_face[of[0].0].get(&a), by_face[of[1].0].get(&b)) else {
            return Vec::new();
        };
        let mut both = Vec::new();
        let (mut i, mut j) = (0, 0);
        while i < on_a.len() && j < on_b.len() {
            match on_a[i].cmp(&on_b[j]) {
                std::cmp::Ordering::Less => i += 1,
                std::cmp::Ordering::Greater => j += 1,
                std::cmp::Ordering::Equal => {
                    both.push(on_a[i]);
                    i += 1;
                    j += 1;
                }
            }
        }
        both
    }

    /// The question of phase 3 for a pair of faces, from the events the table holds now: lying on each other if the
    /// sections on the pair form a ring and the faces lie on each other inside it, or if both are the whole of their
    /// closed surfaces and those are one ([`whole_surfaces_on_each_other`]); otherwise the cut of the two
    /// surfaces, with the events of the pair as points and the sections as known branches. The sections are the known
    /// branches of both questions, which bound the common region with their curves on both faces. `a` is of the
    /// participant with the smaller index. Changes nothing in the table, so that the questions of all pairs can be
    /// asked at once ([`Table::cut`] takes the answer).
    ///
    /// # Preconditions
    /// The events are indexed ([`Table::index_events`]).
    ///
    /// # Cost
    /// The test of lying on each other, where the sections form a ring, and one intersection of the faces.
    fn ask_cut(&self, world: &World, participants: &Participants, a: FaceId, b: FaceId) -> AskedCut {
        let of = [side(participants.of_face(a)), side(participants.of_face(b))];
        let events = self.events_on(a, b, of);
        let cut = self.cut_through(world, participants, [a, b], &events);
        AskedCut { events, cut }
    }

    /// The answer of [`Table::ask_cut`] for the faces `a` and `b` with `events` the events of the pair.
    ///
    /// # Errors
    /// Those of the intersection; [`IntersectionError::Coincident`] at an open end of the sections where the faces lie on
    /// one surface and share a region that the sections on the pair do not enclose.
    ///
    /// # Cost
    /// The intersection of the faces; [`FaceAlgorithmsFaceRef::coincidence`] where the sections on the pair close a ring,
    /// otherwise [`lie_on_one_surface`], and for faces that do [`Table::bounds_common_region`] per section.
    fn cut_through(
        &self,
        world: &World,
        participants: &Participants,
        [a, b]: [FaceId; 2],
        events: &[usize],
    ) -> Result<Cut, IntersectionError> {
        let (fa, fb) = (world.face(a), world.face(b));
        if let Some(orientation) = whole_surfaces_on_each_other(fa, fb) {
            return Ok(Cut::Coincident(orientation));
        }
        let of = [side(participants.of_face(a)), side(participants.of_face(b))];
        let on_pair = self.sections_on(a, b);
        let mut through: Vec<usize> = events.to_vec();
        let mut known = Vec::with_capacity(on_pair.len());
        for &i in &on_pair {
            let s = &self.sections[i];
            let ends = match s.ends {
                None => BranchEnds::Closed,
                Some((start, end)) => {
                    let index = |e: usize, through: &mut Vec<usize>| {
                        through.iter().position(|&x| x == e).unwrap_or_else(|| {
                            through.push(e);
                            through.len() - 1
                        })
                    };
                    BranchEnds::Open(index(start, &mut through), index(end, &mut through))
                }
            };
            let edge = world.edge(s.edge);
            let (pcurve_a, pcurve_b) = match &s.partner {
                SectionPartner::OnFace { face, pcurve } if *face == b => (lane_pcurve(fa, s.edge), pcurve.clone()),
                SectionPartner::OnFace { pcurve, .. } => (pcurve.clone(), lane_pcurve(fb, s.edge)),
                SectionPartner::OnEdge { pcurves, .. } => {
                    let on = |face: FaceId| pcurves.iter().find(|(f, _)| *f == face).map(|(_, p)| p.clone());
                    let at_edge = |face: FaceRef<'_>| face.lanes().any(|lane| lane.edge().id() == s.edge);
                    // Of two faces of one participant either is the one at the edge of the section.
                    match (on(b), on(a)) {
                        (Some(on_b), _) if at_edge(fa) => (lane_pcurve(fa, s.edge), on_b),
                        (_, Some(on_a)) if at_edge(fb) => (on_a, lane_pcurve(fb, s.edge)),
                        _ => inconsistent(
                            face_names(world, [a, b]),
                            "a section on an edge lacks the curve on its face".to_string(),
                        ),
                    }
                }
            };
            let contact = contact_along(fa, fb, edge.curve(), (&pcurve_a, &pcurve_b), (s.t0, s.t1));
            known.push(IntersectionBranch {
                curve: edge.curve().clone(),
                pcurve_a,
                pcurve_b,
                t0: s.t0,
                t1: s.t1,
                ends,
                contact,
                deviation: s.deviation,
            });
        }
        let closes = !on_pair.is_empty() && self.has_ring(&on_pair);
        if closes {
            let [la, lb] = [a, b].map(|f| {
                let cache = self.lane_indices.get_or_build(f, || Arc::new(Cache::new()));
                (cache, f)
            });
            let indices = [&la, &lb].map(|(cache, f)| cache.get_or_build(|| LaneIndex::new(world.face(*f))));
            if let Some(orientation) = fa.coincidence(fb, &known, indices.map(Some)) {
                return Ok(Cut::Coincident(orientation));
            }
        } else if !on_pair.is_empty()
            && lie_on_one_surface(fa, fb)
            && on_pair.iter().any(|&i| self.bounds_common_region(world, [fa, fb], i))
        {
            // Faces on one surface whose sections close no ring only touch. If they share a region all the same, a part
            // of its boundary is missing among the sections, and taken as a touch the region would be on both solids.
            return Err(IntersectionError::Coincident(self.open_end(&on_pair)));
        }
        // Two faces of one participant meet along their common edges and at their vertices by the topology: the edges
        // are known branches of the pair, their vertices hints after the events, an event of the pair only where a
        // piece ends there.
        let mut vertex_hints: Vec<VertexId> = Vec::new();
        if of[0] == of[1] {
            for lane in fa.lanes() {
                let edge = lane.edge();
                let Some(other) = fb.lanes().find(|l| l.edge().id() == edge.id()) else {
                    continue;
                };
                let mut hint = |v: VertexId| {
                    let at = vertex_hints.iter().position(|&x| x == v).unwrap_or_else(|| {
                        vertex_hints.push(v);
                        vertex_hints.len() - 1
                    });
                    through.len() + at
                };
                let ends = match (edge.start(), edge.end()) {
                    (Some(a), Some(b)) => BranchEnds::Open(hint(a.id()), hint(b.id())),
                    _ => BranchEnds::Closed,
                };
                let pcurves = (lane.pcurve().clone(), other.pcurve().clone());
                let contact = contact_along(fa, fb, edge.curve(), (&pcurves.0, &pcurves.1), (edge.t0(), edge.t1()));
                known.push(IntersectionBranch {
                    curve: edge.curve().clone(),
                    pcurve_a: pcurves.0,
                    pcurve_b: pcurves.1,
                    t0: edge.t0(),
                    t1: edge.t1(),
                    ends,
                    contact,
                    deviation: edge.tolerance(),
                });
            }
        }
        let positions: Vec<Vec3> = through
            .iter()
            .map(|&i| self.events[i].position)
            .chain(vertex_hints.iter().map(|&v| world.vertex(v).point()))
            .collect();
        let carriers: Vec<Vec<Carrier>> = through
            .iter()
            .map(|&i| self.events[i].on.to_vec())
            .chain(vertex_hints.iter().map(|&v| vec![Carrier::OnVertex(v)]))
            .collect();
        let hints = Hints {
            touching: touching_hints([fa, fb], (&positions, &carriers)),
            through: positions,
            known,
            ..Hints::default()
        };
        let x = fa.intersect(fb, &hints)?;
        Ok(Cut::Crossing {
            through,
            vertex_hints,
            x,
        })
    }

    /// Phase 3 for the pairs of faces `faces`: all asked at once from the events of the pairs of lower dimension, their
    /// answers taken in the order of the pairs. A cut can end at a new event, of which a pair taken before knows
    /// nothing: every such pair is taken again ([`Table::is_behind`]), until none has learned of a new place, so that
    /// the cuts of every pair end at the places of all of them, whatever the order of the pairs.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] with the first pair that fails, and with one that still learns of new
    /// places after [`MOST_CUT_ROUNDS`] rounds.
    ///
    /// # Cost
    /// One question per pair; per round a look at the events of every pair and one question per pair taken again.
    fn cut_all(
        &mut self,
        world: &World,
        participants: &Participants,
        faces: &[(FaceId, FaceId)],
    ) -> Result<(), ArrangementError> {
        let now = &*self;
        let asked = map_slots_until(
            Module::Operations,
            faces,
            |&(a, b)| {
                Trace::span(Span::ArrangementCut, Module::Operations, || {
                    now.ask_cut(world, participants, a, b)
                })
            },
            |asked| asked.cut.is_err(),
        );
        // Behind a question that failed none was asked; if an event of an earlier pair made the failure void
        // ([`Table::cut`]), the pairs behind it are asked now.
        let mut asked = asked.into_iter();
        let mut taken = Vec::with_capacity(faces.len());
        for &(a, b) in faces {
            let asked = asked.next().unwrap_or_else(|| self.ask_cut(world, participants, a, b));
            taken.push(self.take(world, participants, [a, b], asked)?);
        }
        for round in 0.. {
            let behind: Vec<usize> = (0..taken.len())
                .filter(|&i| self.is_behind(participants, &taken[i]))
                .collect();
            let Some(&first) = behind.first() else {
                break;
            };
            if round == MOST_CUT_ROUNDS {
                let [a, b] = taken[first].faces;
                let place = self.events.last().expect("a pair learned of an event").position;
                return Err(ArrangementError::IntersectionFailed(
                    CandidatePair::FaceFace(a, b),
                    IntersectionError::NotConverged(place),
                ));
            }
            self.forget_cuts(&behind.iter().map(|&i| taken[i].faces).collect());
            for i in behind {
                let [a, b] = taken[i].faces;
                let asked = self.ask_cut(world, participants, a, b);
                taken[i] = self.take(world, participants, [a, b], asked)?;
            }
        }
        Ok(())
    }

    /// Phase 3 for the pair of faces `faces`, with what the geometry answers ([`Table::cut`]), and what the table then
    /// holds of the pair.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] with the pair.
    ///
    /// # Cost
    /// That of [`Table::cut`].
    fn take(
        &mut self,
        world: &World,
        participants: &Participants,
        faces: [FaceId; 2],
        asked: AskedCut,
    ) -> Result<TakenPair, ArrangementError> {
        let [a, b] = faces;
        self.cut(world, participants, a, b, asked)
            .map_err(|e| ArrangementError::IntersectionFailed(CandidatePair::FaceFace(a, b), e))?;
        Ok(TakenPair {
            faces,
            events: self.events_on(a, b, faces.map(|f| side(participants.of_face(f)))),
        })
    }

    /// True if the table has learned of a place of the pair since it was taken: an event farther than the tolerances
    /// from every event the pair had then.
    ///
    /// # Cost
    /// The events of the pair; a distance per new event and event it had.
    fn is_behind(&self, participants: &Participants, taken: &TakenPair) -> bool {
        let [a, b] = taken.faces;
        let now = self.events_on(a, b, taken.faces.map(|f| side(participants.of_face(f))));
        now.iter()
            .filter(|i| taken.events.binary_search(i).is_err())
            .any(|&i| !taken.events.iter().any(|&known| self.events_coincide(known, i)))
    }

    /// Takes out what phase 3 put into the table for the pairs `pairs`: their cut pieces, their touches and that they
    /// lie on each other. The events stay; the pairs find them when they are asked again.
    ///
    /// # Cost
    /// O((pieces + touches + coincident) · log pairs).
    fn forget_cuts(&mut self, pairs: &BTreeSet<[FaceId; 2]>) {
        self.pieces.retain(|p| !pairs.contains(&p.faces));
        self.touches.retain(|t| !pairs.contains(&t.faces));
        self.coincident.retain(|c| !pairs.contains(&c.faces));
    }

    /// Phase 3 for a pair of faces, with what the geometry answers ([`Table::ask_cut`]): the faces that lie on each
    /// other, or the pieces of their cut and the events at their ends. The answer was asked from the events of the
    /// pair as they were before the pairs before this one were taken; if they brought another event to this pair,
    /// the question is asked again from the events now, so that the result is that of asking the pairs one after the
    /// other.
    fn cut(
        &mut self,
        world: &World,
        participants: &Participants,
        a: FaceId,
        b: FaceId,
        asked: AskedCut,
    ) -> Result<(), IntersectionError> {
        let of = [side(participants.of_face(a)), side(participants.of_face(b))];
        let asked = if self.events_on(a, b, of) == asked.events {
            asked
        } else {
            self.ask_cut(world, participants, a, b)
        };
        let (through, vertex_hints, x) = match asked.cut? {
            Cut::Coincident(orientation) => {
                self.coincident.push(CoincidentFaces {
                    faces: [a, b],
                    orientation,
                });
                return Ok(());
            }
            Cut::Crossing {
                through,
                vertex_hints,
                x,
            } => (through, vertex_hints, x),
        };
        let mut event_of_point: BTreeMap<usize, usize> = BTreeMap::new();
        for (k, p) in x.points.iter().enumerate() {
            match p.hint {
                Some(h) if h < through.len() => {
                    event_of_point.insert(k, through[h]);
                }
                // A common vertex, an event only where a piece ends there (below).
                Some(_) => {}
                None if p.kind == PointKind::Touching => self.touches.push(Touch {
                    faces: [a, b],
                    position: p.position,
                }),
                None => {}
            }
        }
        for piece in x.pieces.iter().filter(|p| p.known.is_none()) {
            let (mut t0, mut t1) = (piece.t0, piece.t1);
            let ends = match piece.ends {
                BranchEnds::Closed => None,
                BranchEnds::Open(s, e) => {
                    let mut end_event = |k: usize, t: &mut f64, outwards: f64| {
                        Ok(match event_of_point.get(&k) {
                            Some(&ev) => ev,
                            None if x.points[k].hint.is_some() => {
                                let h = x.points[k].hint.expect("a hint") - through.len();
                                let v = vertex_hints[h];
                                let vertex = world.vertex(v);
                                let on = ([Carrier::OnVertex(v), Carrier::OnVertex(v)], of);
                                let ev = self.event(world, vertex.point(), vertex.tolerance(), on);
                                event_of_point.insert(k, ev);
                                ev
                            }
                            None => {
                                let p = &x.points[k];
                                let ev = match self.event_in_zone_of_end(world, &through, &piece.curve, *t, outwards) {
                                    Some((ev, foot)) if !on_the_data(piece, foot) => {
                                        return Err(IntersectionError::NotConverged(self.events[ev].position));
                                    }
                                    Some((ev, foot)) => {
                                        *t = foot;
                                        ev
                                    }
                                    None => {
                                        let on = Self::carriers_of_end(world, p, [a, b], piece.tolerance());
                                        self.event(world, p.position, piece.tolerance(), (on, of))
                                    }
                                };
                                event_of_point.insert(k, ev);
                                ev
                            }
                        })
                    };
                    let start = end_event(s, &mut t0, -1.0)?;
                    let end = end_event(e, &mut t1, 1.0)?;
                    let search = || {
                        pm_face_algorithms::pair_tolerance(
                            world.face(a).largest_edge_tolerance(),
                            world.face(b).largest_edge_tolerance(),
                        )
                    };
                    let from = x.points[s]
                        .hint
                        .and_then(|_| self.events[start].trim_parameter(piece, true, search));
                    let to = x.points[e]
                        .hint
                        .and_then(|_| self.events[end].trim_parameter(piece, false, search));
                    if from.is_some() || to.is_some() {
                        t0 = from.unwrap_or(t0);
                        t1 = to.unwrap_or(t1);
                        match compare_parameters(t0, t1) {
                            Comparison::Less => {}
                            Comparison::Within | Comparison::Greater => {
                                return Err(IntersectionError::NotConverged(self.events[start].position));
                            }
                        }
                    }
                    // A trace can stop in the zone of a junction. Its index identifies the crossing, but imprinting
                    // needs an Edge that reaches the Vertex within the sum of their local tolerances.
                    for (point, event, t) in [(s, start, t0), (e, end, t1)] {
                        if x.points[point].kind == PointKind::Junction {
                            let at = &self.events[event];
                            if !piece.curve.eval(t).coincides(at.position, at.tol + piece.tolerance()) {
                                return Err(IntersectionError::NotConverged(at.position));
                            }
                        }
                    }
                    Some((start, end))
                }
            };
            self.pieces.push(CutPiece {
                faces: [a, b],
                of,
                curve: piece.curve.clone(),
                pcurves: [piece.pcurve_a.clone(), piece.pcurve_b.clone()],
                t0,
                t1,
                ends,
                contact: piece.contact,
                deviation: piece.tolerance(),
                imprinted: piece.contact == Contact::Transversal,
            });
        }
        Ok(())
    }

    /// The event among `through` (the events of a pair of faces) that the end at `t` of a piece along `curve` is,
    /// where no point of the hints lies within the tolerance of that end: an event on an edge whose curve crosses the
    /// piece at a flat angle α, lying on the line of the piece beyond its end within the tolerances, no farther from
    /// the end than the zone of that crossing, tol / sin α ([`first_order_reach`]). The piece leaves its face across
    /// that edge, and within the zone the edge and the piece stay within the tolerance of each other: the crossing
    /// lies anywhere in it, and the event the edges found is the place. `outwards`
    /// is the sign of the direction out of the piece at `t` along the curve. Empty if no event is such a place; the
    /// nearest otherwise, with the parameter of its foot on the line of the piece, to which the end moves.
    ///
    /// # Cost
    /// A derivative of the piece and, per event on an edge of the pair, a derivative of that edge.
    fn event_in_zone_of_end(
        &self,
        world: &World,
        through: &[usize],
        curve: &Curve,
        t: f64,
        outwards: f64,
    ) -> Option<(usize, f64)> {
        let end = curve.eval(t);
        let derivative = curve.derivative(t);
        let tangent = (derivative * outwards).normalized()?;
        let mut best: Option<(usize, f64)> = None;
        for &i in through {
            let event = &self.events[i];
            let gap = event.position - end;
            let distance = gap.length();
            let ahead = gap.dot(tangent);
            let tol = event.tol + LINEAR_RESOLUTION;
            // The event lies ahead of the end, on its line within the tolerances.
            let beyond = match classify(ahead, tol) {
                Comparison::Greater => true,
                Comparison::Less | Comparison::Within => false,
            };
            let on_line = beyond
                && match classify(gap.cross(tangent).length(), tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
            if !on_line {
                continue;
            }
            let within_zone = event.on.iter().any(|carrier| {
                let Carrier::OnEdge(e, s) = *carrier else {
                    return false;
                };
                let Some(along) = world.edge(e).curve().derivative(s).normalized() else {
                    return false;
                };
                let reach = first_order_reach(along.cross(tangent).length(), tol);
                classify(distance, reach) != Comparison::Greater
            });
            let nearer = best.is_none_or(|(_, d)| {
                compare_exact(
                    distance,
                    d,
                    "distances of events from one end, the nearest wins, the first on a tie",
                ) == Ordering::Less
            });
            if within_zone && nearer {
                best = Some((i, distance));
            }
        }
        best.map(|(i, _)| {
            let ahead = (self.events[i].position - end).dot(tangent);
            (i, t + outwards * ahead / derivative.length())
        })
    }

    /// The carriers of the point `p` where a piece of the faces `faces`, with the tolerance `tol`, ends without a point
    /// of the hints: per face the edge of its rim on which `p` lies within the tolerances of both, the nearest, or the
    /// vertex at which it lies there, and the face at its parameters where `p` lies inside it. A piece ends inside both
    /// faces only at a crossing; everywhere else it leaves one of them, and the edge it leaves across has to be split
    /// there for the cut to end on it.
    ///
    /// The pairs of lower dimension have every place at which an edge crosses the other face, and that place is a hint.
    /// They have none where the edge stays within the tolerance of the other face about the place and the question of
    /// the edge gives a touch or a section over it. A cylinder and the torus revolved from its end touch along the arc
    /// of the end, and the branch where they part ends at the middle of it; an edge that runs across the top of a round
    /// less than the tolerance deep touches the round for its question, and the round is cut where it comes out.
    ///
    /// # Cost
    /// A box per edge of both faces, a projection per edge whose box comes near `p`.
    fn carriers_of_end(world: &World, p: &IntersectionPoint, faces: [FaceId; 2], tol: f64) -> [Carrier; 2] {
        let at = |face: FaceId, uv: Vec2| {
            let near = |edge: EdgeRef<'_>| {
                let reach = tol + edge.tolerance();
                if !edge.space_box().expanded(reach).contains(p.position) {
                    return None;
                }
                let (t, distance) = edge.curve().project(p.position, edge.t0(), edge.t1());
                (classify(distance, reach) != Comparison::Greater).then(|| (distance, on_edge(edge, t, p.position)))
            };
            world
                .face(face)
                .lanes()
                .filter_map(|lane| near(lane.edge()))
                .min_by(|x, y| {
                    compare_exact(
                        x.0,
                        y.0,
                        "distances of the edges of one face from one point, the nearest of which carries it; on a tie \
                         the first",
                    )
                })
                .map_or(Carrier::OnFace(face, uv), |(_, carrier)| carrier)
        };
        [at(faces[0], p.uv_a), at(faces[1], p.uv_b)]
    }

    /// Phase 2a: the stretches of the edges between two neighbouring events that lie on a face over their whole length
    /// ([`FaceAlgorithmsEdgeRef::section_over`]), as sections on that face, and those that lie on another edge
    /// ([`runs_on`]), as sections on that edge: those with an event of an index from `since`
    /// on at one of their ends. Asked of all events before phase 3, whose questions know the sections, and after it of
    /// those that it added.
    ///
    /// Asked only where the faces are intersected ([`Neighbours::Intersected`]): only their cuts need the edge between
    /// the places.
    ///
    /// Phase 2 asks how a whole edge meets a face. Where it touches the face, or crosses it at a flat angle, the answer
    /// is a point, and the edge stays within the tolerance of the face about it. With a second event in that stretch
    /// the two places are two vertices, and what joins them on the face is the edge: a cut of the face at the edge with
    /// the other would run along the edge within the tolerance, where it is no piece of its own
    /// ([`FaceAlgorithmsFaceRef::intersect`]). Without the section the cuts that end at either place end in the open.
    ///
    /// An edge that touches another edge meets it in a point too, and the same holds for the stretch about it: the arc
    /// that runs out of a wall and the edge of another wall that ends shortly beyond the start of the arc. That stretch
    /// runs along the boundary of the faces at the other edge, not inside them, and is no section on these faces.
    ///
    /// A stretch is no section where phase 2 has one on that face or on an edge of it, and where a cut of one of the
    /// faces at the edge with that face joins the two events beside it already. A cut that joins them along it, within
    /// the tolerances, is the edge itself: the section takes its place, because between the two would remain a piece of
    /// a face without a width.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] with the pair of the edge and the face where the curve on the face
    /// cannot be fitted, or on the faces at the edge a stretch lies on ([`Table::parameterize_sections`]).
    ///
    /// # Cost
    /// O(events · log events) for the events by edge; per stretch and face that both its ends lie on a projection and a
    /// classification, and for one that lies on the face a fit, a pass over the cut pieces and the distance of two
    /// curves per piece that joins its ends. Per stretch and edge that both its ends lie on [`runs_on`].
    fn sections_between_events(&mut self, world: &World, since: usize) -> Result<(), ArrangementError> {
        // Per edge its events by parameter, each with the faces and edges the other side of it lies on.
        let mut on_edge: BTreeMap<EdgeId, Vec<PlaceOnEdge>> = BTreeMap::new();
        for (i, event) in self.events.iter().enumerate() {
            for (own, other) in [(0, 1), (1, 0)] {
                let mut add = |e: EdgeId, t: f64| {
                    let edges = event.on[other].edges(world);
                    on_edge.entry(e).or_default().push(PlaceOnEdge {
                        t,
                        event: i,
                        faces: event.on[other].faces(world).into_iter().collect(),
                        edges: edges.into_iter().filter(|&p| p != e).map(|p| (p, own == 0)).collect(),
                        is_new: i >= since,
                    });
                };
                match event.on[own] {
                    Carrier::OnEdge(e, t) => add(e, t),
                    Carrier::OnVertex(v) => {
                        for edge in world.vertex(v).edges() {
                            let ends = [(edge.start(), edge.t0()), (edge.end(), edge.t1())];
                            for (_, t) in ends.into_iter().filter(|(end, _)| end.is_some_and(|x| x.id() == v)) {
                                add(edge.id(), t);
                            }
                        }
                    }
                    Carrier::OnFace(..) | Carrier::OnCut(..) => {}
                }
            }
        }
        let mut found = Vec::new();
        let mut replaced: BTreeSet<usize> = BTreeSet::new();
        for (e, mut at) in on_edge {
            at.sort_by(|x, y| {
                compare_exact(
                    x.t,
                    y.t,
                    "parameters of events on one edge, sorted exactly: a tolerance would not be transitive",
                )
            });
            let edge = world.edge(e);
            let own: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
            let mut places: Vec<PlaceOnEdge> = Vec::new();
            for place in at {
                match places.last_mut() {
                    Some(last) if same_parameter(last.t, place.t) || self.events_coincide(last.event, place.event) => {
                        last.faces.extend(place.faces);
                        last.edges.extend(place.edges);
                        last.is_new |= place.is_new;
                    }
                    _ => places.push(place),
                }
            }
            // A ring edge goes on across its start.
            if let [first, .., last] = places.as_slice()
                && edge.is_ring()
                && edge.repeats_over_range()
                && !self.events_coincide(last.event, first.event)
            {
                let around = PlaceOnEdge {
                    t: first.t + (edge.t1() - edge.t0()),
                    ..first.clone()
                };
                places.push(around);
            }
            for w in places.windows(2) {
                let (from, to) = (&w[0], &w[1]);
                if !from.is_new && !to.is_new {
                    continue;
                }
                // The faces at the edges the stretch lies on: it runs along their boundary, not inside them.
                let mut at_partner: BTreeSet<FaceId> = BTreeSet::new();
                for (&p, &told) in from.edges.iter().filter(|(p, _)| to.edges.contains_key(p)) {
                    let partner = world.edge(p);
                    let faces: Vec<FaceId> = partner.faces().map(|f| f.id()).collect();
                    let known = own.first().zip(faces.first());
                    if known.is_some_and(|(&g, &f)| self.is_section_over(world, edge, (from.t, to.t), [f, g])) {
                        continue;
                    }
                    let Some((same_direction, deviation)) = runs_on(edge, (from.t, to.t), partner) else {
                        continue;
                    };
                    at_partner.extend(&faces);
                    // The edge of the first participant has the section, or gets it at its own turn.
                    if !told {
                        continue;
                    }
                    let Some(along) = self.replaced_by(&faces, &own, edge, [from, to]) else {
                        continue;
                    };
                    replaced.extend(along);
                    found.push(Section {
                        edge: e,
                        t0: from.t,
                        t1: to.t,
                        partner: SectionPartner::OnEdge {
                            edge: p,
                            same_direction,
                            pcurves: Vec::new(),
                        },
                        ends: Some((from.event, to.event)),
                        deviation,
                    });
                }
                for &f in from
                    .faces
                    .intersection(&to.faces)
                    .filter(|f| !own.contains(f) && !at_partner.contains(f))
                {
                    let known = own
                        .first()
                        .is_some_and(|&g| self.is_section_over(world, edge, (from.t, to.t), [f, g]));
                    if known {
                        continue;
                    }
                    let section = edge
                        .section_over(world.face(f), from.t, to.t)
                        .map_err(|x| ArrangementError::IntersectionFailed(CandidatePair::EdgeFace(e, f), x))?;
                    let Some(s) = section else {
                        continue;
                    };
                    let Some(along) = self.replaced_by(&[f], &own, edge, [from, to]) else {
                        continue;
                    };
                    replaced.extend(along);
                    let deviation = s.tolerance();
                    found.push(Section {
                        edge: e,
                        t0: from.t,
                        t1: to.t,
                        partner: SectionPartner::OnFace {
                            face: f,
                            pcurve: s.pcurve,
                        },
                        ends: Some((from.event, to.event)),
                        deviation,
                    });
                }
            }
        }
        if !found.is_empty() {
            self.sections.extend(found);
            self.parameterize_sections(world)?;
            self.index_sections(world);
        }
        let pieces = std::mem::take(&mut self.pieces).into_iter().enumerate();
        self.pieces = pieces.filter(|(i, _)| !replaced.contains(i)).map(|(_, p)| p).collect();
        Ok(())
    }

    /// True if a section on the pair of faces `[face, own]`, `own` one at `edge`, has the stretch (`t0`, `t1`) of
    /// `edge` on `face`: one of the edge on the face itself, or one of the edge and an edge of the face on each other,
    /// whichever of the two it is told of.
    ///
    /// # Cost
    /// O(sections on the pair); a projection per section told of an edge of the face.
    fn is_section_over(
        &self,
        world: &World,
        edge: EdgeRef<'_>,
        (t0, t1): (f64, f64),
        [face, own]: [FaceId; 2],
    ) -> bool {
        let middle = edge.curve().eval((t0 + t1) / 2.0);
        self.sections_on(face, own)
            .into_iter()
            .map(|i| &self.sections[i])
            .any(|s| {
                let over = || overlaps((s.t0, s.t1), (t0, t1));
                match &s.partner {
                    SectionPartner::OnFace { face: on, .. } => s.edge == edge.id() && *on == face && over(),
                    SectionPartner::OnEdge { .. } if s.edge == edge.id() => over(),
                    SectionPartner::OnEdge { edge: partner, .. } if *partner == edge.id() => {
                        let (_, distance) = world.edge(s.edge).curve().project(middle, s.t0, s.t1);
                        match classify(distance, edge.tolerance() + s.deviation) {
                            Comparison::Less | Comparison::Within => true,
                            Comparison::Greater => false,
                        }
                    }
                    SectionPartner::OnEdge { .. } => false,
                }
            })
    }

    /// The cut pieces that a section of `edge` between the places `ends` takes the place of, of those that join these
    /// places on one of the faces `faces` with one of the faces `own` at the edge: the ones that run along the edge.
    /// Empty where cuts join the places and none of them runs along the edge: they part the face there, and the edge
    /// beside them is no section.
    ///
    /// # Cost
    /// O(pieces) per face, and the distance of two curves per piece that joins the places.
    fn replaced_by(
        &self,
        faces: &[FaceId],
        own: &[FaceId],
        edge: EdgeRef<'_>,
        [from, to]: [&PlaceOnEdge; 2],
    ) -> Option<Vec<usize>> {
        let joining = faces
            .iter()
            .flat_map(|&f| self.cuts_between(f, own, [from.event, to.event]));
        let (along, beside): (Vec<usize>, Vec<usize>) =
            joining.partition(|&p| self.runs_along(&self.pieces[p], edge, (from.t, to.t)));
        (!along.is_empty() || beside.is_empty()).then_some(along)
    }

    /// The cut pieces of the face `face` with one of the faces `others` that join the two events `ends`, ascending.
    ///
    /// # Cost
    /// O(pieces).
    fn cuts_between(&self, face: FaceId, others: &[FaceId], ends: [usize; 2]) -> Vec<usize> {
        let joins = |p: &CutPiece| {
            let of_pair = (0..2).any(|k| p.faces[k] == face && others.contains(&p.faces[1 - k]));
            of_pair
                && p.ends.is_some_and(|(a, b)| {
                    let joins = |x: usize, y: usize| self.events_coincide(a, x) && self.events_coincide(b, y);
                    joins(ends[0], ends[1]) || joins(ends[1], ends[0])
                })
        };
        (0..self.pieces.len()).filter(|&i| joins(&self.pieces[i])).collect()
    }

    /// True if the cut piece `piece` lies on the stretch [t0, t1] of `edge` over its whole length, within the sum of
    /// their tolerances.
    ///
    /// # Cost
    /// The distance of two curves.
    fn runs_along(&self, piece: &CutPiece, edge: EdgeRef<'_>, (t0, t1): (f64, f64)) -> bool {
        let tol = edge.tolerance() + piece.deviation;
        let distance = piece
            .curve
            .max_distance_to_piece(edge.curve(), piece.t0, piece.t1, t0, t1, tol);
        match distance {
            DistanceCheck::Within(_) => true,
            DistanceCheck::Exceeds(..) => false,
        }
    }

    /// True if the events `a` and `b` lie within the sum of their tolerances of each other: one place.
    ///
    /// # Cost
    /// A distance.
    fn events_coincide(&self, a: usize, b: usize) -> bool {
        let (p, q) = (&self.events[a], &self.events[b]);
        p.position.coincides(q.position, p.tol + q.tol)
    }

    /// Phase 3b: every cut piece of phase 3 against the surface of every face whose box meets the box of the piece and
    /// that is neither of its faces, over the range of that face:
    ///
    /// | The piece and the third face | Events |
    /// |---|---|
    /// | they meet in a point, inside the face or on its rim | that point: three faces meet there |
    /// | the piece runs on the face: three faces meet in one curve, e.g. two on one surface with one that crosses both | every place at which it passes the rim of the face, and both ends of a stretch along the rim: between two such places the cuts of each two of the three run together |
    ///
    /// An event has the carriers [`Carrier::OnCut`] and the place on the face (its interior, or the edge or vertex of
    /// its rim there), and phase 4 splits the piece at it. A place within the tolerances of an event at an end of the
    /// piece is that end. Two cut pieces on one face that cross meet there with the face of each other: each is hit by
    /// the face of the other, and the groups join both events. A closed piece on a curve without a period that is hit
    /// gets an event at the start of its range as well, its seam, where its last stretch ends and its first begins.
    ///
    /// The question is the curve of the piece against the surface, knowing the surfaces of the piece with their curves
    /// there ([`GeometricAlgorithmsCurve::intersect_surface_knowing`]), at the sum of the deviation of the piece and
    /// the largest tolerance of the edges of the face, the tolerance of two objects.
    ///
    /// A face of an embedded participant of the piece is not asked: it meets the face of the piece of its participant
    /// only on the rims of both, where the piece ends at an event already. That is the optimisation the flag stands for
    /// ([`crate::arrangement::ParticipantSpec::embedded`]); for two embedded participants nothing is asked.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] with [`CandidatePair::CutFace`] where the question fails, or where the
    /// piece runs on the face and leaves its surface inside it ([`IntersectionError::Coincident`] at that place): there
    /// nothing tells the end of the common stretch to the cuts of the other two pairs.
    ///
    /// # Cost
    /// A box tree over the faces of the participants, a query per piece, a curve × surface per hit of the boxes and a
    /// classification per point.
    fn events_on_cuts(&mut self, world: &World, participants: &Participants) -> Result<(), ArrangementError> {
        if !participants.third_faces_meet() {
            return Ok(());
        }
        let faces: Vec<(FaceId, ParticipantId)> = participants
            .list
            .iter()
            .enumerate()
            .flat_map(|(k, p)| p.faces.iter().map(move |&f| (f, ParticipantId(k))))
            .collect();
        if self.pieces.is_empty() || faces.is_empty() {
            return Ok(());
        }
        let tree = BoxTree::new(
            faces
                .iter()
                .map(|&(f, _)| world.face(f).space_box().expanded(LINEAR_RESOLUTION))
                .collect(),
        );
        for c in 0..self.pieces.len() {
            let piece = self.pieces[c].clone();
            let space = piece.curve.bounding_box(piece.t0, piece.t1).expanded(piece.deviation);
            let mut hit_any = false;
            for i in tree.query(&space) {
                let (z, of_z) = faces[i];
                if piece.faces.contains(&z) || (participants[of_z].embedded && piece.of.contains(&of_z)) {
                    continue;
                }
                let face = world.face(z);
                let tol = floored_tolerance(piece.deviation + face.largest_edge_tolerance());
                let carriers = [0, 1].map(|k| pm_geometry::Carrier {
                    surface: world.face(piece.faces[k]).surface(),
                    pcurve: piece.pcurves[k].clone(),
                });
                let fail = |e| ArrangementError::IntersectionFailed(CandidatePair::CutFace(piece.faces, z), e);
                let x = piece
                    .curve
                    .intersect_surface_knowing(
                        face.surface(),
                        (piece.t0, piece.t1),
                        face.uv_box(),
                        tol,
                        &carriers,
                        &|| None,
                    )
                    .map_err(fail)?;
                let ends = piece.ends.map(|(s, e)| {
                    [s, e].map(|k| {
                        let end = &self.events[k];
                        (end.position, end.tol + tol)
                    })
                });
                let mut met: Vec<(f64, Vec3, Carrier)> = Vec::new();
                let at_an_end = |position: Vec3| {
                    ends.is_some_and(|pair| pair.iter().any(|&(point, reach)| point.coincides(position, reach)))
                };
                for section in &x.sections {
                    let (curve, pcurve, off) = (&piece.curve, &section.pcurve, section.tolerance());
                    let ends = [section.t0, section.t1].map(|t| at_an_end(curve.eval(t)));
                    // The section may miss the trim except for ends already present in the event table.
                    if !face
                        .meets_except_ends(curve, pcurve, section.t0, section.t1, off, ends)
                        .map_err(fail)?
                    {
                        continue;
                    }
                    let is_whole_ring = piece.ends.is_none()
                        && same_parameter(section.t0, piece.t0)
                        && same_parameter(section.t1, piece.t1);
                    for (t, is_end) in [section.t0, section.t1].into_iter().zip(ends) {
                        if !is_end && !is_whole_ring && face.classify(pcurve.eval(t)) == Containment::Inside {
                            return Err(fail(IntersectionError::Coincident(curve.eval(t))));
                        }
                    }
                    let passed = face
                        .crossings(curve, pcurve, section.t0, section.t1, off)
                        .map_err(fail)?;
                    for span in passed.iter().flat_map(|crossing| &crossing.lanes) {
                        let rim = face.lane_at(span.lane).edge();
                        for (t, on_rim) in [(span.t0, span.lane_t0), (span.t1, span.lane_t1)] {
                            let position = curve.eval(t);
                            met.push((t, position, on_edge(rim, on_rim, position)));
                        }
                    }
                }
                for hit in &x.points {
                    let on_face = match face.classify(hit.uv) {
                        Containment::Inside => Carrier::OnFace(z, hit.uv),
                        Containment::Boundary(lane, _) => {
                            let edge = face.lane_at(lane).edge();
                            let (t, _) = edge.curve().project(hit.position, edge.t0(), edge.t1());
                            on_edge(edge, t, hit.position)
                        }
                        Containment::Outside => continue,
                    };
                    met.push((hit.t, hit.position, on_face));
                }
                for (t, position, on_face) in met.into_iter().filter(|&(_, position, _)| !at_an_end(position)) {
                    let on = sided(piece.of[0], of_z, Carrier::OnCut(c, t), on_face);
                    self.event(world, position, tol, on);
                    hit_any = true;
                }
            }
            if hit_any && piece.ends.is_none() && piece.curve.period().is_none() {
                let uv = piece.pcurves[1].eval(piece.t0);
                let on = (
                    [Carrier::OnCut(c, piece.t0), Carrier::OnFace(piece.faces[1], uv)],
                    piece.of,
                );
                self.event(world, piece.curve.eval(piece.t0), piece.deviation, on);
            }
        }
        Ok(())
    }

    /// Phase 4b: every cut piece split at the groups of its events on it ([`Carrier::OnCut`]), each group once, none
    /// at the groups of its ends: an open piece into the stretches between its ends and those places, a closed one
    /// into the stretches between the places around it; on a curve without a period the first place is its seam at
    /// the start of its range ([`Table::events_on_cuts`]), on a periodic one the last stretch runs on across the end
    /// of the range by the period. The stretches keep the curves of the piece, which share its parameter.
    ///
    /// # Preconditions
    /// `groups` holds every event.
    ///
    /// # Cost
    /// O(events) to gather the places, a sort per piece hit; a piece per stretch.
    fn split_at_events_on_cuts(&mut self, groups: &PointGroups) {
        let mut places: BTreeMap<usize, Vec<(f64, usize)>> = BTreeMap::new();
        for (i, event) in self.events.iter().enumerate() {
            for carrier in event.on {
                if let Carrier::OnCut(c, t) = carrier {
                    places.entry(c).or_default().push((t, i));
                }
            }
        }
        if places.is_empty() {
            return;
        }
        let pieces = std::mem::take(&mut self.pieces);
        for (c, piece) in pieces.into_iter().enumerate() {
            let Some(mut at) = places.remove(&c) else {
                self.pieces.push(piece);
                continue;
            };
            at.sort_by(|a, b| {
                compare_exact(
                    a.0,
                    b.0,
                    "parameters on one curve, sorted exactly: a tolerance is not transitive",
                )
            });
            let mut seen: BTreeSet<usize> = piece
                .ends
                .map_or(Vec::new(), |(s, e)| vec![groups.group_of[s], groups.group_of[e]])
                .into_iter()
                .collect();
            at.retain(|&(_, i)| seen.insert(groups.group_of[i]));
            if at.is_empty() {
                self.pieces.push(piece);
                continue;
            }
            let stretch = |t0: f64, t1: f64, ends: (usize, usize)| CutPiece {
                t0,
                t1,
                ends: Some(ends),
                ..piece.clone()
            };
            let mut bounds: Vec<(f64, usize)> = Vec::with_capacity(at.len() + 2);
            match piece.ends {
                Some((s, e)) => {
                    bounds.push((piece.t0, s));
                    bounds.extend(at.iter().copied());
                    bounds.push((piece.t1, e));
                }
                None => {
                    // A single place on a closed piece gives one stretch around, from it to it.
                    let first = at[0];
                    bounds.extend(at.iter().copied());
                    let wrap = piece.curve.period().map_or(piece.t1, |p| first.0 + p);
                    bounds.push((wrap, first.1));
                }
            }
            for w in bounds.windows(2) {
                self.pieces.push(stretch(w[0].0, w[1].0, (w[0].1, w[1].1)));
            }
        }
    }

    /// Phase 4: the events with their positions and tolerances, without a vertex; the vertices of all participants
    /// whose box meets the box of an event, grown by the tolerances, by ID with the participant as owner; every event
    /// linked with
    /// the vertices it lies on. Then which groups are used, and which tangential pieces are imprinted.
    ///
    /// # Errors
    /// [`ArrangementError::ToleranceExceeded`] and [`ArrangementError::BelowMinimumSize`] from the groups.
    fn group(&mut self, world: &World, participants: &Participants) -> Result<(), ArrangementError> {
        self.carry_along_sections(world, participants);
        let all: Vec<(VertexId, usize)> = participants
            .list
            .iter()
            .enumerate()
            .flat_map(|(s, p)| p.vertices.iter().map(move |&v| (v, s)))
            .collect();
        let boxes: Vec<Box3> = all
            .iter()
            .map(|&(v, _)| {
                let vertex = world.vertex(v);
                Box3::from_point(vertex.point()).expanded(vertex.tolerance())
            })
            .collect();
        let tree = BoxTree::new(boxes);
        let mut near: BTreeSet<(VertexId, usize)> = BTreeSet::new();
        for ev in &self.events {
            for i in tree.query(&Box3::from_point(ev.position).expanded(ev.tol)) {
                near.insert(all[i]);
            }
        }
        let mut members: Vec<GroupMember> = self
            .events
            .iter()
            .map(|ev| GroupMember {
                position: ev.position,
                tol: ev.tol,
                vertex: None,
                owner: None,
            })
            .collect();
        let mut member_of: BTreeMap<VertexId, usize> = BTreeMap::new();
        for &(v, side) in &near {
            let vertex = world.vertex(v);
            member_of.insert(v, members.len());
            members.push(GroupMember {
                position: vertex.point(),
                tol: vertex.tolerance(),
                vertex: Some(v),
                owner: Some(side),
            });
        }
        let mut links = Vec::new();
        for (i, ev) in self.events.iter().enumerate() {
            for carrier in ev.on {
                if let Carrier::OnVertex(v) = carrier {
                    let m = match member_of.get(&v) {
                        Some(&m) => m,
                        None => {
                            let vertex = world.vertex(v);
                            member_of.insert(v, members.len());
                            members.push(GroupMember {
                                position: vertex.point(),
                                tol: vertex.tolerance(),
                                vertex: Some(v),
                                owner: participants.of_vertex(v).map(|p| p.0),
                            });
                            members.len() - 1
                        }
                    };
                    links.push((i, m));
                }
            }
        }
        let groups = PointGroups::new(&members, &links).map_err(|e| match e {
            GroupError::ToleranceExceeded(p, tol) => ArrangementError::ToleranceExceeded(p, tol),
            GroupError::BelowMinimumSize(a, b) => ArrangementError::BelowMinimumSize(a, b),
        })?;
        self.split_at_events_on_cuts(&groups);
        let mut used = vec![false; groups.groups.len()];
        let mut transversal_end = vec![false; groups.groups.len()];
        for s in &self.sections {
            if let Some((a, b)) = s.ends {
                used[groups.group_of[a]] = true;
                used[groups.group_of[b]] = true;
            }
        }
        for i in self.rim_touches(world) {
            used[groups.group_of[i]] = true;
        }
        for p in self.pieces.iter().filter(|p| p.imprinted) {
            if let Some((a, b)) = p.ends {
                for g in [groups.group_of[a], groups.group_of[b]] {
                    used[g] = true;
                    transversal_end[g] = true;
                }
            }
        }
        for p in &mut self.pieces {
            if p.imprinted {
                continue;
            }
            let joins = p
                .ends
                .is_some_and(|(a, b)| transversal_end[groups.group_of[a]] || transversal_end[groups.group_of[b]]);
            if joins {
                p.imprinted = true;
                if let Some((a, b)) = p.ends {
                    used[groups.group_of[a]] = true;
                    used[groups.group_of[b]] = true;
                }
            } else {
                self.touches.push(Touch {
                    faces: p.faces,
                    position: p.curve.eval((p.t0 + p.t1) / 2.0),
                });
            }
        }
        self.members = members;
        self.groups = groups;
        self.used = used;
        Ok(())
    }

    /// Carries every event on an edge of a section between two edges over to the other edge, where that has no event at
    /// the place: both edges are one curve there, and an object that meets the one meets the other. A pair of objects
    /// of one participant is not asked, so where an edge of a participant touches another of the same participant
    /// without a common vertex (a round hole that touches the rim of its face), only the partner of that edge knows of
    /// the place. Without the event the two edges would be split at different places and their pieces have no
    /// counterparts.
    ///
    /// Only sections of two imprinted participants are asked: the edges of any other are joined to none.
    ///
    /// # Cost
    /// O(events) for the events by edge and a projection per event on an edge of such a section.
    fn carry_along_sections(&mut self, world: &World, participants: &Participants) {
        let is_imprinted = |e: EdgeId| {
            participants
                .of_edge(e)
                .is_some_and(|p| participants.list[p.0].imprint == Imprint::Faces)
        };
        let pairs: Vec<(EdgeId, EdgeId, (f64, f64))> = self
            .sections
            .iter()
            .filter_map(|s| match s.partner {
                SectionPartner::OnEdge { edge, .. } if is_imprinted(s.edge) && is_imprinted(edge) => {
                    Some((s.edge, edge, (s.t0, s.t1)))
                }
                SectionPartner::OnEdge { .. } | SectionPartner::OnFace { .. } => None,
            })
            .collect();
        if pairs.is_empty() {
            return;
        }
        let mut on_edge: BTreeMap<EdgeId, Vec<Vec3>> = BTreeMap::new();
        for event in &self.events {
            for carrier in event.on {
                if let Carrier::OnEdge(e, _) = carrier {
                    on_edge.entry(e).or_default().push(event.position);
                }
            }
        }
        for (edge, partner, range) in pairs {
            for (from, to) in [(edge, partner), (partner, edge)] {
                let there = on_edge.get(&to).cloned().unwrap_or_default();
                let places = on_edge.get(&from).cloned().unwrap_or_default();
                let mut carried: Vec<Vec3> = Vec::new();
                for position in places {
                    let (own, other) = (world.edge(edge), world.edge(partner));
                    let tol = own.tolerance() + other.tolerance();
                    let known = |at: &Vec3| at.coincides(position, tol);
                    if there.iter().chain(&carried).any(known) {
                        continue;
                    }
                    let (t, off) = own.curve().project(position, range.0, range.1);
                    let (s, beside) = other.curve().project(position, other.t0(), other.t1());
                    let reaches = [off, beside].iter().all(|&d| classify(d, tol) != Comparison::Greater);
                    let inside = own.vertex_at(t).is_none() && other.vertex_at(s).is_none();
                    if reaches && inside {
                        let of = [edge, partner].map(|e| side(participants.of_edge(e)));
                        let on = [Carrier::OnEdge(edge, t), Carrier::OnEdge(partner, s)];
                        self.event(world, position, tol, (on, of));
                        carried.push(position);
                    }
                }
            }
        }
    }

    /// The events at which the edge of a section on a face runs through the boundary of that face within the range of
    /// the section: the other carrier of the event is an edge or a vertex of the face. E.g. a circle of a boolean's
    /// tool lying on a face of the target and touching an edge of that face from inside. Ascending.
    ///
    /// Such a place becomes a vertex of both edges, although no section ends there. The section is imprinted on the
    /// face, and its loop meets the boundary of the face at the place: without a common vertex the two loops only touch
    /// within their tolerances, and a rounding could let them cross, so that the face bounds no region. With the vertex
    /// the loop of the face passes through the place twice, once along the edge and once around the circle.
    ///
    /// # Cost
    /// O(sections · log sections) for the index of the sections by edge, then per event the sections on its edges and
    /// the faces at its carriers.
    fn rim_touches(&self, world: &World) -> Vec<usize> {
        let mut on_face: BTreeMap<EdgeId, Vec<(FaceId, f64, f64)>> = BTreeMap::new();
        for s in &self.sections {
            if let SectionPartner::OnFace { face, .. } = s.partner {
                on_face.entry(s.edge).or_default().push((face, s.t0, s.t1));
            }
        }
        let bounds = |carrier: Carrier, face: FaceId| match carrier {
            Carrier::OnEdge(e, _) => world.edge(e).faces().any(|f| f.id() == face),
            Carrier::OnVertex(v) => world.vertex(v).faces().any(|f| f.id() == face),
            Carrier::OnFace(..) | Carrier::OnCut(..) => false,
        };
        let runs_through = |ev: &Event, k: usize| {
            let Carrier::OnEdge(e, t) = ev.on[k] else {
                return false;
            };
            let period = world.edge(e).curve().period();
            on_face.get(&e).is_some_and(|sections| {
                sections
                    .iter()
                    .any(|&(face, t0, t1)| bounds(ev.on[1 - k], face) && representative_in(t, t0, t1, period).is_some())
            })
        };
        (0..self.events.len())
            .filter(|&i| runs_through(&self.events[i], 0) || runs_through(&self.events[i], 1))
            .collect()
    }
}

/// Whether the curve of `piece` and its curves on both faces are given at `t`: the data of a traced curve end at its
/// piece or a little beyond it, where the search ended.
fn on_the_data(piece: &pm_face_algorithms::FacePiece, t: f64) -> bool {
    piece.curve.evaluated_at(t)
        && [&piece.pcurve_a, &piece.pcurve_b]
            .iter()
            .all(|p| p.held_range().holds(t) == Placement::Within)
}

/// The hints among `positions` (the events of a pair of faces and their common vertices, `carriers` the carriers of
/// each) at which the faces touch: where the normals of their surfaces, of unit length, are parallel within the angular
/// resolution there. The point of a hint on each face is read from its carrier there (the face, an edge or a vertex of
/// its loops), else the nearest point of its surface over its range. At such a point the surfaces meet tangentially,
/// and the intersection takes it as a point that touches ([`Hints::touching`]) instead of tracing a crossing from it.
/// The rule of the table for every pair, the same as for its known branches ([`contact_along`]); the construction of an
/// operation knows no more than it.
///
/// # Cost
/// Per hint two normals and, per face, a lookup of the lane of its carrier, a projection only where none gives it.
fn touching_hints(faces: [FaceRef<'_>; 2], (positions, carriers): (&[Vec3], &[Vec<Carrier>])) -> Vec<usize> {
    let uv_at = |k: usize, h: usize| {
        let face = faces[k];
        let on = carriers[h].iter().find_map(|&c| match c {
            Carrier::OnFace(f, uv) if f == face.id() => Some(uv),
            Carrier::OnEdge(e, t) => face.lanes().find(|l| l.edge().id() == e).map(|l| l.pcurve().eval(t)),
            Carrier::OnVertex(v) => face
                .lanes()
                .find(|l| l.start_vertex().map(|x| x.id()) == Some(v))
                .map(|l| l.start_uv()),
            Carrier::OnFace(..) | Carrier::OnCut(..) => None,
        });
        on.unwrap_or_else(|| face.surface().project(positions[h], face.uv_box()).0)
    };
    (0..positions.len())
        .filter(|&h| {
            let (na, nb) = (faces[0].normal(uv_at(0, h)), faces[1].normal(uv_at(1, h)));
            classify(na.cross(nb).length(), ANGULAR_RESOLUTION) != Comparison::Greater
        })
        .collect()
}

/// Whether the faces `fa` and `fb` touch or cross along `curve` over `range`, with the curves `pcurves` on them:
/// tangential where their normals are parallel within the angular resolution at every place the surfaces are asked
/// at ([`GeometricAlgorithmsSurface::crossing_along`]), transversal where they cut across at one of them.
///
/// # Cost
/// That of [`GeometricAlgorithmsSurface::crossing_along`]: two evaluations of the curves and two normals where the
/// faces cut across at the middle of the range.
fn contact_along(
    fa: FaceRef<'_>,
    fb: FaceRef<'_>,
    curve: &Curve,
    pcurves: (&PCurve, &PCurve),
    (t0, t1): (f64, f64),
) -> Contact {
    match fa
        .surface()
        .crossing_along(fb.surface(), curve, [pcurves.0, pcurves.1], t0, t1)
    {
        None => Contact::Tangential,
        Some(_) => Contact::Transversal,
    }
}

/// True if the ranges `a` and `b` of parameters on one curve overlap: each starts before the other ends, by more than
/// the parameter resolution ([`compare_parameters`]). Ranges that meet only at an end within the resolution touch
/// there and do not overlap.
fn overlaps(a: (f64, f64), b: (f64, f64)) -> bool {
    let before = |x: f64, y: f64| match compare_parameters(x, y) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    before(a.0, b.1) && before(b.0, a.1)
}

/// True if `v` is a vertex of `edge`.
fn bounds_edge(edge: EdgeRef<'_>, v: VertexId) -> bool {
    edge.vertices().any(|x| x.id() == v)
}

/// True if `v` is a vertex of a loop of `face`.
fn corner_of(face: FaceRef<'_>, v: VertexId) -> bool {
    face.lanes().any(|l| l.start_vertex().map(|x| x.id()) == Some(v))
}

/// True if `position` lies within the tolerance of one of `vertices`, at least the linear resolution: the place of a
/// point of two objects of one participant that share that vertex, where they meet by the topology. Empty `vertices`
/// for objects of two participants, which share none.
///
/// # Cost
/// O(vertices).
fn at_one_of(world: &World, vertices: &[VertexId], position: Vec3) -> bool {
    vertices.iter().any(|&v| {
        let vertex = world.vertex(v);
        vertex
            .point()
            .coincides(position, vertex.tolerance() + LINEAR_RESOLUTION)
    })
}

/// The participant of an object of a candidate pair, as found by [`Participants::of_vertex`] and its siblings.
fn side(side: Option<ParticipantId>) -> ParticipantId {
    side.expect("every object of a candidate pair belongs to one of the participants")
}

/// The carriers of an event and their participants, ordered by participant ([`Event`]): `own` on the participant
/// `side`, `other` on the participant `other_side`; for a pair inside one participant in the order of the pair.
fn sided(
    side: ParticipantId,
    other_side: ParticipantId,
    own: Carrier,
    other: Carrier,
) -> ([Carrier; 2], [ParticipantId; 2]) {
    if side <= other_side {
        ([own, other], [side, other_side])
    } else {
        ([other, own], [other_side, side])
    }
}

/// Whether the stretch [t0, t1] of `edge` lies on `partner` over its whole length: every point of it within the sum of
/// their tolerances of the piece of `partner` between the feet of its ends, and every point of that piece as near to
/// the stretch. Then whether both run the same way, and the larger of the two distances. Empty where one leaves the
/// other in between, where the feet of the ends are one place, and where the curves are perpendicular at the middle of
/// the stretch, which only a stretch within the tolerances is.
///
/// # Cost
/// Three projections; for a stretch whose middle lies on `partner` the distance of two curves, twice.
fn runs_on(edge: EdgeRef<'_>, (t0, t1): (f64, f64), partner: EdgeRef<'_>) -> Option<(bool, f64)> {
    let tol = edge.tolerance() + partner.tolerance();
    let (own, other) = (edge.curve(), partner.curve());
    let foot = |t: f64| other.project(own.eval(t), partner.t0(), partner.t1());
    let middle = (t0 + t1) / 2.0;
    let (at_middle, distance) = foot(middle);
    match classify(distance, tol) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    let [along, along_other] = [own.derivative(middle), other.derivative(at_middle)].map(Vec3::normalized);
    let same_direction = match classify(along?.dot(along_other?), ANGULAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less => false,
        Comparison::Within => return None,
    };
    let ends = [t0, t1].map(|t| foot(t).0);
    let [mut s0, mut s1] = if same_direction { ends } else { [ends[1], ends[0]] };
    // A ring edge goes on across its start: the feet of the ends lie on both sides of that of the middle.
    if partner.is_ring() && partner.repeats_over_range() {
        let period = partner.t1() - partner.t0();
        let before = |s: f64, bound: f64| match compare_parameters(s, bound) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        if before(at_middle, s0) {
            s0 -= period;
        }
        if before(s1, at_middle) {
            s1 += period;
        }
    }
    match compare_parameters(s0, s1) {
        Comparison::Less => {}
        Comparison::Within | Comparison::Greater => return None,
    }
    let there = own.max_distance_to_piece(other, t0, t1, s0, s1, tol);
    let back = other.max_distance_to_piece(own, s0, s1, t0, t1, tol);
    match (there, back) {
        (DistanceCheck::Within(there), DistanceCheck::Within(back)) => {
            Some((same_direction, larger_tolerance(there, back)))
        }
        (DistanceCheck::Exceeds(..), _) | (_, DistanceCheck::Exceeds(..)) => None,
    }
}

/// The range of the overlap `overlap` of `edge` with `partner` on `edge`, up to the places of the vertices at which
/// `partner` ends. An overlap runs on beyond the end of the partner for as long as `edge` stays within the sum of their
/// tolerances of it, over a stretch along which the partner and the faces at it have nothing: their surfaces may end
/// with it. So at an end where the partner ends, the section ends at the point of `edge` nearest to its vertex, the
/// place the question of that vertex and `edge` gives ([`FaceAlgorithmsVertexRef::on_edge`]). The end of the overlap
/// stays where `edge` ends there as well, and both do where the vertices leave nothing between them.
///
/// # Cost
/// A projection onto `edge` per end at which the partner ends.
fn up_to_the_partner(edge: EdgeRef<'_>, partner: EdgeRef<'_>, overlap: &CurveOverlap) -> (f64, f64) {
    let period = edge.curve().period();
    let place = |s: f64| {
        [(partner.start(), partner.t0()), (partner.end(), partner.t1())]
            .into_iter()
            .filter(|&(_, end)| same_parameter(s, end))
            .find_map(|(vertex, _)| vertex?.on_edge(edge))
            .and_then(|t| representative_in(t, overlap.t0, overlap.t1, period))
    };
    let t0 = place(overlap.s0).unwrap_or(overlap.t0);
    let t1 = place(overlap.s1).unwrap_or(overlap.t1);
    match compare_parameters(t0, t1) {
        Comparison::Less => (t0, t1),
        Comparison::Within | Comparison::Greater => (overlap.t0, overlap.t1),
    }
}

/// The carrier of a point `p` of another object at t of an edge: its vertex if the point lies within the tolerance of
/// one of its vertices or t is an end of the edge, otherwise the interior of the edge. An overlap of two edges runs on
/// beyond the end of one of them for as long as the other stays within the sum of their tolerances of it, so its end
/// lies that sum off the vertex, and only its parameter tells that it is the vertex: a distance equal to its bound
/// decides nothing.
fn on_edge(edge: EdgeRef<'_>, t: f64, p: Vec3) -> Carrier {
    let at_end = |v: Option<VertexRef<'_>>, end: f64| v.filter(|_| same_parameter(t, end)).map(|v| v.id());
    edge.vertices()
        .find(|v| v.point().coincides(p, v.tolerance() + LINEAR_RESOLUTION))
        .map(|v| v.id())
        .or_else(|| at_end(edge.start(), edge.t0()))
        .or_else(|| at_end(edge.end(), edge.t1()))
        .map_or(Carrier::OnEdge(edge.id(), t), Carrier::OnVertex)
}

/// The vertex of `face` at which a section in its interior ends at t, the point `p` of its edge, where the edge runs
/// on along an edge of the face from there: `sections` are those of the edge on the face. Empty where no section along
/// an edge of the face ends at t, or where the edge parts from that edge in its interior.
///
/// The end of a section along an edge that ends there lies the sum of the tolerances off its vertex ([`on_edge`]), and
/// so does the end of the section in the interior that goes on from it.
///
/// # Cost
/// One projection per section along an edge of the face that ends at t.
fn beside_rim(face: FaceRef<'_>, sections: &[EdgeFaceSection], t: f64, p: Vec3) -> Option<VertexId> {
    sections
        .iter()
        .filter(|s| same_parameter(s.t0, t) || same_parameter(s.t1, t))
        .filter_map(|s| s.along)
        .find_map(|lane| {
            let rim = face.lane_at(lane).edge();
            let (s, _) = rim.curve().project(p, rim.t0(), rim.t1());
            match on_edge(rim, s, p) {
                Carrier::OnVertex(v) => Some(v),
                _ => None,
            }
        })
}

/// The curve in the parameter plane of the lane of `edge` in `face`.
fn lane_pcurve(face: FaceRef<'_>, edge: EdgeId) -> PCurve {
    face.lanes()
        .find(|l| l.edge().id() == edge)
        .map(|l| l.pcurve().clone())
        .unwrap_or_else(|| {
            inconsistent(
                vec![face.name().clone()],
                format!("the edge {edge:?} has no lane in the face {:?}", face.id()),
            )
        })
}

/// Whether the definitions of the surfaces of `a` and `b` show that they are one surface
/// ([`pm_geometry::Surface::coincidence`]), within the tolerance with which the faces are intersected. False where the
/// definitions do not tell, e.g. for two offsets of one map. Surfaces that only touch are two, however long they stay
/// within the tolerance of each other: the wall that a front runs out of, and that front.
///
/// # Cost
/// O(lanes) for the tolerance and that of the comparison of the definitions; the boxes of both faces where a direction
/// decides.
fn lie_on_one_surface(a: FaceRef<'_>, b: FaceRef<'_>) -> bool {
    let tol = pm_face_algorithms::pair_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance());
    let size = || a.space_box().union(&b.space_box()).diagonal();
    match a.surface().coincidence(b.surface(), tol, size) {
        Coincidence::Same => true,
        Coincidence::Apart | Coincidence::Undecided => false,
    }
}

/// How the faces `a` and `b` lie on each other where both are the whole of a closed surface (faces without loops, a
/// ball, a torus): where every sample of the domain of the surface of `a` lies within the linear resolution of the
/// surface of `b`, the two are one, and their normals point the same way or opposite ways at the first sample. Empty
/// where either face has a loop, which bounds the region the two may share (the ring of the sections on the pair),
/// or the surfaces are apart. Two faces without loops have no edge whose sections could form that ring.
///
/// # Cost
/// O(1) where a face has a loop; otherwise the samples of the domain of `a`, a projection onto `b` per sample.
fn whole_surfaces_on_each_other(a: FaceRef<'_>, b: FaceRef<'_>) -> Option<Orientation> {
    if a.loops().next().is_some() || b.loops().next().is_some() {
        return None;
    }
    let (sa, sb) = (a.surface(), b.surface());
    // The box of a face without loops in its parameter plane: one period of each periodic direction, the domain of
    // the others.
    let (ua, ub) = (a.uv_box(), b.uv_box());
    let lying = sa.lying_at(
        (sb, ub),
        sa.sample_points(ua),
        (|_| true, |_| true),
        LINEAR_RESOLUTION,
        Verify::EveryPoint,
    );
    let Lying::On(p, q) = lying else {
        return None;
    };
    // The unit normals of surfaces that lie on each other are parallel: their dot product is ±1.
    match compare_exact(
        a.normal(p).dot(b.normal(q)),
        0.0,
        "unit normals of surfaces lying on each other, whose dot product is ±1",
    ) {
        Ordering::Less => Some(Orientation::Opposite),
        Ordering::Equal | Ordering::Greater => Some(Orientation::Same),
    }
}

/// Phase 1: the candidate pairs. Boxes of every vertex, edge and face of the participants, each grown by its
/// tolerance (a face by the linear resolution); per two participants the boxes of the one with fewer faces (on a tie
/// the later one) in box trees, built once per participant, those of the other queried against them. Sorted by kind
/// in the order of the dimensions and then by IDs. Where the caller knows which faces may meet
/// ([`Participants::meeting_only_in`]), only their objects are boxed, and only pairs of objects of two of them kept.
///
/// # Cost
/// O(N log N) for the N objects of the participants that may meet others and the pairs found; per two participants a
/// query per object of the one not in trees.
fn candidates(world: &World, participants: &Participants) -> Vec<CandidatePair> {
    let list = &participants.list;
    let vertex_box = |v: VertexId| {
        let vertex = world.vertex(v);
        Box3::from_point(vertex.point()).expanded(vertex.tolerance())
    };
    let edge_box = |e: EdgeId| {
        let edge = world.edge(e);
        edge.space_box().expanded(edge.tolerance())
    };
    let face_box = |f: FaceId| {
        let face = world.face(f);
        face.space_box().expanded(LINEAR_RESOLUTION)
    };
    let trees_of = |(faces, edges, vertices): &(Vec<FaceId>, Vec<EdgeId>, Vec<VertexId>)| {
        [
            BoxTree::new(vertices.iter().map(|&v| vertex_box(v)).collect()),
            BoxTree::new(edges.iter().map(|&e| edge_box(e)).collect()),
            BoxTree::new(faces.iter().map(|&f| face_box(f)).collect()),
        ]
    };
    let objects: Vec<_> = (0..list.len()).map(|k| participants.that_may_meet(world, k)).collect();
    let mut trees: Vec<Option<[BoxTree; 3]>> = (0..list.len()).map(|_| None).collect();
    let mut pairs = Vec::new();
    for first in 0..list.len() {
        for second in first + 1..list.len() {
            let (small, large) = if list[second].faces.len() <= list[first].faces.len() {
                (second, first)
            } else {
                (first, second)
            };
            let [vt, et, ft] = &*trees[small].get_or_insert_with(|| trees_of(&objects[small]));
            let small_first = small < large;
            let (small_faces, small_edges, small_vertices) = &objects[small];
            let (large_faces, large_edges, large_vertices) = &objects[large];
            for &v in large_vertices {
                let b = vertex_box(v);
                for i in vt.query(&b) {
                    let (a, c) = ordered(small_first, v, small_vertices[i]);
                    pairs.push(CandidatePair::VertexVertex(a, c));
                }
                pairs.extend(
                    et.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexEdge(v, small_edges[i])),
                );
                pairs.extend(
                    ft.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexFace(v, small_faces[i])),
                );
            }
            for &e in large_edges {
                let b = edge_box(e);
                pairs.extend(
                    vt.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexEdge(small_vertices[i], e)),
                );
                for i in et.query(&b) {
                    let (a, c) = ordered(small_first, e, small_edges[i]);
                    pairs.push(CandidatePair::EdgeEdge(a, c));
                }
                pairs.extend(
                    ft.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::EdgeFace(e, small_faces[i])),
                );
            }
            for &f in large_faces {
                let b = face_box(f);
                pairs.extend(
                    vt.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexFace(small_vertices[i], f)),
                );
                pairs.extend(
                    et.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::EdgeFace(small_edges[i], f)),
                );
                for i in ft.query(&b) {
                    let (a, c) = ordered(small_first, f, small_faces[i]);
                    pairs.push(CandidatePair::FaceFace(a, c));
                }
            }
        }
    }
    // The pairs inside each participant that is not embedded: of objects that do not bound each other (a vertex and
    // an edge or face it does not lie on the rim of, an edge and a face it is no edge of), each pair once.
    for (k, p) in list.iter().enumerate().filter(|(_, p)| !p.embedded) {
        let [vt, et, ft] = &*trees[k].get_or_insert_with(|| trees_of(&objects[k]));
        let ends = |e: EdgeId, v: VertexId| world.edge(e).vertices().any(|x| x.id() == v);
        let corner = |f: FaceId, v: VertexId| {
            world
                .face(f)
                .lanes()
                .any(|l| l.start_vertex().map(|x| x.id()) == Some(v))
        };
        let rim = |f: FaceId, e: EdgeId| world.face(f).lanes().any(|l| l.edge().id() == e);
        for &v in &p.vertices {
            let b = vertex_box(v);
            for i in vt.query(&b) {
                if v < p.vertices[i] {
                    pairs.push(CandidatePair::VertexVertex(v, p.vertices[i]));
                }
            }
            for i in et.query(&b) {
                if !ends(p.edges[i], v) {
                    pairs.push(CandidatePair::VertexEdge(v, p.edges[i]));
                }
            }
            for i in ft.query(&b) {
                if !corner(p.faces[i], v) {
                    pairs.push(CandidatePair::VertexFace(v, p.faces[i]));
                }
            }
        }
        for &e in &p.edges {
            let b = edge_box(e);
            for i in et.query(&b) {
                if e < p.edges[i] {
                    pairs.push(CandidatePair::EdgeEdge(e, p.edges[i]));
                }
            }
            for i in ft.query(&b) {
                if !rim(p.faces[i], e) {
                    pairs.push(CandidatePair::EdgeFace(e, p.faces[i]));
                }
            }
        }
        for &f in &p.faces {
            for i in ft.query(&face_box(f)) {
                if f < p.faces[i] {
                    pairs.push(CandidatePair::FaceFace(f, p.faces[i]));
                }
            }
        }
    }
    pairs.retain(|&pair| participants.may_meet(world, pair));
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}

/// True if the faces of the boundary edges of `section` and of its `partner` leave the section on the same side at its
/// middle: their directions into the faces there are the same within the sum of the edges' tolerances over the
/// larger of the faces (the lever by which they would part). Where a direction is not defined, true: the pair is then
/// intersected as any other.
///
/// # Cost
/// A projection onto the curve of the partner, two normals and tangents.
fn folded_back(world: &World, section: &Section, partner: EdgeId) -> bool {
    let (edge, other) = (world.edge(section.edge), world.edge(partner));
    let (Some(lane), Some(other_lane)) = (edge.lanes().next(), other.lanes().next()) else {
        return true;
    };
    let t = (section.t0 + section.t1) / 2.0;
    let s = other.curve().project(edge.curve().eval(t), other.t0(), other.t1()).0;
    let (Some(into), Some(other_into)) = (lane.inward(t).normalized(), other_lane.inward(s).normalized()) else {
        return true;
    };
    let lever = larger_exact(
        lane.face().space_box().diagonal(),
        other_lane.face().space_box().diagonal(),
        "the sizes of two faces, the larger of which is the lever; a tie changes nothing",
    );
    into.is_same_direction_within(other_into, lever, edge.tolerance() + other.tolerance())
}

/// A pair of objects of the same kind of two participants, `x` of the one queried and `y` of the one in trees, the
/// object of the participant with the smaller index first: `y` first if `trees_first`.
fn ordered<T>(trees_first: bool, x: T, y: T) -> (T, T) {
    if trees_first { (y, x) } else { (x, y) }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Ellipse, Frame, Line, Line2, Surface};
    use pm_naming::{Name, Token};
    use pm_numerics::{cos, sin_cos, sqrt};
    use pm_topology::{BodyId, Direction};

    use super::*;
    use crate::OperationsWorld;
    use crate::arrangement::stamp::Stamping;
    use crate::arrangement::tests::imprinted;
    use crate::arrangement::{NearFaces, ParticipantSpec};
    use crate::boolean::BoolOp;
    use crate::boolean_tests::{block, column, extruded, extruded_along, prism_at};
    use crate::imprint::PointGroup;
    use crate::knit_tests::{p, polygon};
    use crate::tests::segment;
    use crate::{ProfileLoop, ProfileSegment};

    /// A table whose four sections run around the unit square, each of an edge of `body` on another, with an event at
    /// either end of each at the corner there, carried by `carriers(corner)`; the end of the last section lies `gap`
    /// beside its corner, away from the start of the first, which lies on it.
    fn square_of_sections(world: &World, body: BodyId, gap: f64, carriers: impl Fn(usize) -> [Carrier; 2]) -> Table {
        let corners = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
        let mut table = Table::empty();
        for k in 0..4 {
            let mut end = |corner: usize, offset: Vec3| {
                table.events.push(Event {
                    position: corners[corner] + offset,
                    tol: LINEAR_RESOLUTION,
                    on: carriers(corner),
                    of: [ParticipantId(0), ParticipantId(1)],
                });
                table.events.len() - 1
            };
            let start = end(k, Vec3::ZERO);
            let offset = if k == 3 { Vec3::new(0.0, gap, 0.0) } else { Vec3::ZERO };
            let finish = end((k + 1) % 4, offset);
            table.sections.push(Section {
                edge: edges[k],
                t0: 0.0,
                t1: 1.0,
                partner: SectionPartner::OnEdge {
                    edge: edges[k + 4],
                    same_direction: true,
                    pcurves: Vec::new(),
                },
                ends: Some((start, finish)),
                deviation: LINEAR_RESOLUTION,
            });
        }
        table
    }

    #[test]
    fn sections_close_a_ring_where_their_ends_lie_on_one_vertex_beyond_their_tolerances() {
        // Bug report 2026-11-15-231153: the end of a section of an edge on an edge and the end of an edge on a face, on
        // one vertex of the second participant, each within its tolerance of the vertex on opposite sides of it, and
        // as far apart as the sum of their tolerances. The groups of phase 4 join them through the vertex, and so does
        // the ring. Ends on no common vertex join by distance alone.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let vertices: Vec<VertexId> = world.body(body).vertices().map(|v| v.id()).collect();
        let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
        let gap = 2.5 * LINEAR_RESOLUTION;
        let all = [0, 1, 2, 3];
        let on_vertex = |corner: usize| [Carrier::OnEdge(edges[corner], 0.5), Carrier::OnVertex(vertices[corner])];
        let on_edges = |corner: usize| {
            [
                Carrier::OnEdge(edges[corner], 0.5),
                Carrier::OnEdge(edges[corner + 4], 0.5),
            ]
        };
        assert!(square_of_sections(&world, body, gap, on_vertex).has_ring(&all));
        assert!(square_of_sections(&world, body, 0.0, on_vertex).has_ring(&all));
        assert!(!square_of_sections(&world, body, gap, on_edges).has_ring(&all));
        assert!(square_of_sections(&world, body, 0.0, on_edges).has_ring(&all));
    }

    /// The face of `body` whose inner points lie in the plane z = `z`.
    fn face_at_height(world: &World, body: BodyId, z: f64) -> FaceId {
        let mut faces = world.body(body).faces();
        let face = faces.find(|f| (f.point(f.inner_point()).z - z).abs() < LINEAR_RESOLUTION);
        face.expect("a face at the height").id()
    }

    /// The edge of `body` whose middle is `p`.
    fn edge_through(world: &World, body: BodyId, p: Vec3) -> EdgeId {
        let mut edges = world.body(body).edges();
        let edge = edges.find(|e| e.middle().coincides(p, LINEAR_RESOLUTION));
        edge.expect("an edge there").id()
    }

    /// A table of events only, at the places `at` (parameters) of `edge`, each on `face` at the point of the edge.
    fn events_along(world: &World, edge: EdgeId, face: FaceId, at: &[f64]) -> Table {
        let mut table = Table::empty();
        for &t in at {
            let position = world.edge(edge).curve().eval(t);
            let (uv, _) = world.face(face).surface().project(position, world.face(face).uv_box());
            let on = [Carrier::OnEdge(edge, t), Carrier::OnFace(face, uv)];
            let of = [ParticipantId(0), ParticipantId(1)];
            table.event(world, position, LINEAR_RESOLUTION, (on, of));
        }
        table
    }

    /// A section by its edge, its range and the events at its ends.
    type Stretch = (EdgeId, f64, f64, Option<(usize, usize)>);

    /// The sections of `table`.
    fn stretches(table: &Table) -> Vec<Stretch> {
        table.sections.iter().map(|s| (s.edge, s.t0, s.t1, s.ends)).collect()
    }

    #[test]
    fn a_stretch_of_an_edge_between_two_places_on_a_face_is_a_section() {
        // A small block stands on the top of a large one: its lower edges lie in that top.
        let mut world = World::new();
        let large = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let small = block(&mut world, 2, Vec3::new(2.0, 2.0, 1.0), Vec3::new(8.0, 5.0, 3.0));
        let top = face_at_height(&world, large, 1.0);
        let edge = edge_through(&world, small, Vec3::new(5.0, 2.0, 1.0));
        let (t0, t1) = (world.edge(edge).t0(), world.edge(edge).t1());
        let [from, to] = [0.25, 0.75].map(|share| t0 + (t1 - t0) * share);
        let found = |since: usize, change: &dyn Fn(&mut Table)| {
            let mut table = events_along(&world, edge, top, &[to, from]);
            change(&mut table);
            table.sections_between_events(&world, since).expect("a line on a plane");
            table
        };
        // From the place at the lower parameter to the other, whatever the order of the events.
        let table = found(0, &|_| {});
        assert_eq!(stretches(&table), vec![(edge, from, to, Some((1, 0)))]);
        assert!(matches!(table.sections[0].partner, SectionPartner::OnFace { face, .. } if face == top));
        // Asked again it is known.
        let again = found(0, &|table| {
            table.sections_between_events(&world, 0).expect("a line on a plane");
        });
        assert_eq!(again.sections.len(), 1);
        // One new place is enough to ask, without one nothing is.
        assert_eq!(found(1, &|_| {}).sections.len(), 1);
        assert!(found(2, &|_| {}).sections.is_empty());
        // Two events within their tolerances are one place.
        let doubled = found(0, &|table| {
            let event = Event {
                position: table.events[0].position + Vec3::new(LINEAR_RESOLUTION, 0.0, 0.0),
                ..table.events[0]
            };
            table.events.push(event);
        });
        assert_eq!(doubled.sections.len(), 1);
        // A cut of the top with a face at the edge joins the two places already: the edge itself where it runs along it
        // within the tolerances, which is the section then, and a curve of its own where it runs beside it.
        for (beside, sections) in [(0.0, 1), (1.5 * LINEAR_RESOLUTION, 1), (3.0 * LINEAR_RESOLUTION, 0)] {
            let cut = found(0, &|table| {
                let own = world.edge(edge).faces().next().expect("a face at the edge").id();
                let at = |t: f64| world.edge(edge).curve().eval(t) + Vec3::new(0.0, beside, 0.0);
                table.pieces.push(CutPiece {
                    faces: [own, top],
                    of: [ParticipantId(0), ParticipantId(1)],
                    curve: Curve::Line(Line::new(at(0.0), at(1.0) - at(0.0))),
                    pcurves: [0, 1].map(|_| PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X))),
                    t0: from,
                    t1: to,
                    ends: Some((0, 1)),
                    contact: Contact::Transversal,
                    deviation: LINEAR_RESOLUTION,
                    imprinted: true,
                });
            });
            assert_eq!(
                (cut.sections.len(), cut.pieces.len()),
                (sections, 1 - sections),
                "{beside}"
            );
        }
        // The places lie on no face in common.
        let apart = found(0, &|table| {
            let bottom = face_at_height(&world, large, 0.0);
            table.events[0].on[1] = Carrier::OnFace(bottom, Vec2::ZERO);
        });
        assert!(apart.sections.is_empty());
        // An edge of the top itself is no section on it.
        let rim = edge_through(&world, large, Vec3::new(5.0, 0.0, 1.0));
        let (t0, t1) = (world.edge(rim).t0(), world.edge(rim).t1());
        let mut own = events_along(&world, rim, top, &[t0 + 0.25 * (t1 - t0), t0 + 0.75 * (t1 - t0)]);
        own.sections_between_events(&world, 0).expect("nothing to ask");
        assert!(own.sections.is_empty());
    }

    #[test]
    fn a_stretch_of_an_edge_that_lies_on_an_edge_of_the_other_participant_is_a_section_on_that_edge() {
        // The upper edges of a block of 10 by 10 by 1 at y = 0, and those of a second one beside it, which run along the
        // edge of the first one.
        let mut world = World::new();
        let first = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let beside = |offset: f64| (Vec3::new(0.0, offset - 10.0, 0.0), Vec3::new(10.0, offset, 1.0));
        let edge = edge_through(&world, first, Vec3::new(5.0, 0.0, 1.0));
        for (n, offset) in [(2, 0.0), (3, 1.5 * LINEAR_RESOLUTION)] {
            let (low, high) = beside(offset);
            let second = block(&mut world, n, low, high);
            let partner = edge_through(&world, second, Vec3::new(5.0, offset, 1.0));
            let (e, p) = (world.edge(edge), world.edge(partner));
            let mut table = Table::empty();
            for x in [2.0, 6.0] {
                let at = Vec3::new(x, 0.0, 1.0);
                let (t, s) = (
                    e.curve().project(at, e.t0(), e.t1()).0,
                    p.curve().project(at, p.t0(), p.t1()).0,
                );
                let on = [Carrier::OnEdge(edge, t), Carrier::OnEdge(partner, s)];
                table.event(
                    &world,
                    at,
                    LINEAR_RESOLUTION,
                    (on, [ParticipantId(0), ParticipantId(1)]),
                );
            }
            table.sections_between_events(&world, 0).expect("lines on planes");
            assert_eq!(table.sections.len(), 1, "{offset}");
            for s in &table.sections {
                assert_eq!(s.edge, edge, "told of the edge of the first participant");
                let SectionPartner::OnEdge {
                    edge: on,
                    same_direction,
                    pcurves,
                } = &s.partner
                else {
                    panic!("a section on the edge: {s:?}");
                };
                let along = e.curve().derivative(s.t0).dot(p.curve().derivative(p.t0()));
                assert_eq!((*on, *same_direction, pcurves.len()), (partner, along > 0.0, 2));
            }
            // Asked again it is known.
            table.sections_between_events(&world, 0).expect("lines on planes");
            assert_eq!(table.sections.len(), 1, "{offset}");
        }
        // Beside each other by more than their tolerances neither lies on the other.
        let (low, high) = beside(3.0 * LINEAR_RESOLUTION);
        let second = block(&mut world, 4, low, high);
        let partner = edge_through(&world, second, Vec3::new(5.0, 3.0 * LINEAR_RESOLUTION, 1.0));
        assert_eq!(runs_on(world.edge(edge), (2.0, 6.0), world.edge(partner)), None);
    }

    #[test]
    fn a_stretch_lies_on_a_ring_edge_across_its_start_and_not_on_the_other_side_of_it() {
        let mut world = World::new();
        let rim = |world: &World, body: BodyId| {
            let ring = world
                .body(body)
                .edges()
                .find(|e| e.is_ring() && e.curve().eval(e.t0()).z < 2.0);
            ring.expect("the lower rim").id()
        };
        let pin = column(&mut world, 1, 0.0, 0.0, 2.0, 1.0, 3.0);
        let other = column(&mut world, 2, 0.0, 0.0, 2.0, 1.0, 5.0);
        let wide = column(&mut world, 3, 0.0, 0.0, 2.1, 1.0, 3.0);
        let [ring, same, wide] = [pin, other, wide].map(|b| rim(&world, b));
        let (ring, same, wide) = (world.edge(ring), world.edge(same), world.edge(wide));
        for (t0, t1) in [(1.0, 2.0), (6.0, 7.0), (1.0, 5.0)] {
            let (same_direction, deviation) = runs_on(ring, (t0, t1), same).expect("one circle");
            assert!(same_direction && deviation < LINEAR_RESOLUTION, "[{t0}, {t1}]");
            assert_eq!(runs_on(ring, (t0, t1), wide), None, "a tenth beside it");
        }
    }

    #[test]
    fn faces_on_one_plane_that_share_a_region_without_a_closed_boundary_are_no_touch() {
        // A block stands on another one: its foot lies in the top, bounded by the four edges of the foot.
        let mut world = World::new();
        let large = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let small = block(&mut world, 2, Vec3::new(2.0, 2.0, 1.0), Vec3::new(8.0, 5.0, 3.0));
        let (top, foot) = (face_at_height(&world, large, 1.0), face_at_height(&world, small, 1.0));
        let faces = [large, small].map(|b| world.body(b).faces().map(|f| f.id()).collect::<Vec<_>>());
        let participants = Participants::new(&world, specs(faces.to_vec(), &[true, true]));
        let mut table = Table::build(&world, &participants, Neighbours::Intersected).expect("two blocks");
        let answer = |table: &Table| table.ask_cut(&world, &participants, top, foot).cut;
        assert!(matches!(answer(&table), Ok(Cut::Coincident(Orientation::Opposite))));
        let missing = table.sections.pop().expect("the edges of the foot");
        table.index_sections(&world);
        let (start, end) = missing.ends.expect("an edge between two corners");
        let Err(IntersectionError::Coincident(at)) = answer(&table) else {
            panic!("the boundary of the foot is open");
        };
        assert!(
            [start, end]
                .iter()
                .any(|&e| table.events[e].position.coincides(at, LINEAR_RESOLUTION))
        );

        // Side by side their tops lie in one plane and share an edge only.
        let mut world = World::new();
        let left = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let right = block(&mut world, 2, Vec3::new(10.0, 0.0, 0.0), Vec3::new(15.0, 6.0, 1.0));
        let (a, b) = (face_at_height(&world, left, 1.0), face_at_height(&world, right, 1.0));
        let faces = [left, right].map(|b| world.body(b).faces().map(|f| f.id()).collect::<Vec<_>>());
        let participants = Participants::new(&world, specs(faces.to_vec(), &[true, true]));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("two blocks");
        assert!(matches!(
            table.ask_cut(&world, &participants, a, b).cut,
            Ok(Cut::Crossing { .. })
        ));
    }

    #[test]
    fn the_stretches_of_a_ring_edge_go_on_across_its_start() {
        let mut world = World::new();
        let large = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let pin = column(&mut world, 2, 5.0, 5.0, 2.0, 1.0, 3.0);
        let top = face_at_height(&world, large, 1.0);
        let ring = world
            .body(pin)
            .edges()
            .find(|e| e.is_ring() && e.curve().eval(e.t0()).z < 2.0);
        let ring = ring.expect("the lower rim").id();
        let mut table = events_along(&world, ring, top, &[1.0, 5.0]);
        table.sections_between_events(&world, 0).expect("a circle on a plane");
        let around = [(ring, 1.0, 5.0, Some((0, 1))), (ring, 5.0, 1.0 + TAU, Some((1, 0)))];
        assert_eq!(stretches(&table), around);
    }

    #[test]
    fn a_cut_that_ends_on_the_rim_of_a_face_ends_on_its_edge_or_its_vertex() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let other = block(&mut world, 2, Vec3::new(0.0, 0.0, 1.0), Vec3::new(20.0, 20.0, 2.0));
        let (top, floor) = (face_at_height(&world, body, 1.0), face_at_height(&world, other, 1.0));
        let rim = edge_through(&world, body, Vec3::new(10.0, 5.0, 1.0));
        let tol = LINEAR_RESOLUTION;
        let carriers = |position: Vec3| {
            let uv = |f: FaceId| {
                let face = world.face(f);
                face.surface().project(position, face.uv_box()).0
            };
            let point = IntersectionPoint {
                position,
                uv_a: uv(top),
                uv_b: uv(floor),
                kind: PointKind::Junction,
                hint: None,
            };
            Table::carriers_of_end(&world, &point, [top, floor], tol)
        };
        // On the edge of the one face and inside the other, beside the edge within the tolerances too.
        for beside in [0.0, -tol, tol] {
            let [own, across] = carriers(Vec3::new(10.0 + beside, 4.0, 1.0));
            assert!(matches!(own, Carrier::OnEdge(e, _) if e == rim), "{beside}: {own:?}");
            assert!(matches!(across, Carrier::OnFace(f, _) if f == floor));
        }
        // At a corner of the one: its vertex.
        let [own, across] = carriers(Vec3::new(10.0, 10.0, 1.0));
        let corner = world
            .edge(rim)
            .vertices()
            .find(|v| v.point().y > 5.0)
            .expect("a corner");
        assert_eq!(own, Carrier::OnVertex(corner.id()));
        assert!(matches!(across, Carrier::OnFace(f, _) if f == floor));
        // Inside both.
        let [own, across] = carriers(Vec3::new(5.0, 5.0, 1.0));
        assert!(matches!(own, Carrier::OnFace(f, _) if f == top));
        assert!(matches!(across, Carrier::OnFace(f, _) if f == floor));
    }

    #[test]
    fn a_pair_of_faces_is_behind_once_it_has_a_place_it_was_not_taken_with() {
        let mut world = World::new();
        let large = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let small = block(&mut world, 2, Vec3::new(2.0, 2.0, 1.0), Vec3::new(8.0, 5.0, 3.0));
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&[small, large])));
        let top = face_at_height(&world, large, 1.0);
        let edge = edge_through(&world, small, Vec3::new(5.0, 2.0, 1.0));
        let own = world.edge(edge).faces().next().expect("a face at the edge").id();
        let mut table = events_along(&world, edge, top, &[1.0]);
        table.index_events(&world, participants.list.len());
        let known = table.events_on(own, top, [ParticipantId(0), ParticipantId(1)]);
        assert_eq!(known, vec![0]);
        let taken = TakenPair {
            faces: [own, top],
            events: known,
        };
        assert!(!table.is_behind(&participants, &taken));
        // An event within the tolerances of the one it had is the same place, one beside it a new one.
        let again = |table: &mut Table, t: f64| {
            let new = events_along(&world, edge, top, &[t]).events[0];
            table.event(&world, new.position, new.tol, (new.on, new.of));
        };
        again(&mut table, 1.0 + LINEAR_RESOLUTION);
        assert!(!table.is_behind(&participants, &taken));
        again(&mut table, 2.0);
        assert!(table.is_behind(&participants, &taken));
    }

    /// A wall that stands in the top of a disc, its side leaning inward from where it touches the disc's side 0.0003
    /// below the top: in the plane of the top the wall's side leaves the rim inside the tolerance and crosses it at two
    /// places, which only the cut of the disc's side with the wall's brings. Between them the rim itself lies on the
    /// wall's side, and the top has no cut with it beside the rim.
    #[test]
    fn a_cut_between_places_that_other_faces_bring_is_the_edge_where_that_lies_on_the_face() {
        const RADIUS: f64 = 67.0;
        /// How far the wall reaches into the disc.
        const DEPTH: f64 = 3e-4;
        const THICKNESS: f64 = 3.0 + DEPTH;
        const HEIGHT: f64 = 40.0;
        let mut world = World::new();
        let disc = column(&mut world, 1, 0.0, 0.0, RADIUS, 0.0, THICKNESS);
        let (sin, cos) = sin_cos(2.0_f64.to_radians());
        let base = THICKNESS - DEPTH;
        let frame = Frame::new(Vec3::new(0.0, 0.0, base), Vec3::Z, Vec3::X).expect("not parallel");
        let corners = [(8.0, -3.0), (RADIUS, -3.0), (RADIUS, 0.5), (8.0, 0.5)].map(|(x, y)| Vec3::new(x, y, base));
        let outline = ProfileLoop {
            segments: (0..4)
                .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
                .collect(),
            corners: corners.to_vec(),
        };
        let lean = Vec3::new(-HEIGHT * sin / cos, 0.0, HEIGHT);
        let wall = extruded_along(&mut world, 2, frame, &[outline], lean);
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&[disc, wall])));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("a disc and a wall");
        let top = face_at_height(&world, disc, THICKNESS);
        let rim = world.face(top).lanes().next().expect("the rim").edge().id();
        let on_wall: Vec<&Section> = table.sections.iter().filter(|s| s.edge == rim).collect();
        let SectionPartner::OnFace { face: side, .. } = on_wall[0].partner else {
            panic!("the rim lies inside the wall's side");
        };
        assert_eq!(
            on_wall.len(),
            2,
            "from the one crossing to the touch and on to the other"
        );
        assert!(
            table
                .pieces
                .iter()
                .all(|p| !p.faces.contains(&top) || !p.faces.contains(&side))
        );
    }

    #[test]
    fn a_section_on_an_edge_that_ends_first_ends_at_its_vertex() {
        // Two blocks with an edge on one line within the resolution, the one of the second ending inside the other at
        // both ends: where the stretch over which they lie on each other runs on beyond them by up to the sum of
        // the tolerances, the section ends at the places of the vertices.
        let mut world = World::new();
        let coarse = 10.0 * LINEAR_RESOLUTION;
        let large = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
        let small = block(&mut world, 2, Vec3::new(2.0, 0.0, 1.0), Vec3::new(8.0, 5.0, 3.0));
        let [long, short] = [
            edge_through(&world, large, Vec3::new(5.0, 0.0, 1.0)),
            edge_through(&world, small, Vec3::new(5.0, 0.0, 1.0)),
        ];
        world.edge_mut(short).set_tol(coarse);
        let (long, short) = (world.edge(long), world.edge(short));
        let x = long.intersect_edge(short).expect("two lines");
        let [found] = x.overlaps[..] else {
            panic!("one stretch, not {:?}", x.overlaps)
        };
        let places = short.vertices().map(|v| long.project(v.point()).0);
        let (first, last) = places.fold((f64::MAX, f64::MIN), |(lo, hi), t| (lo.min(t), hi.max(t)));
        // As two curves that leave each other slowly are found.
        let overlap = CurveOverlap {
            t0: first - coarse / 2.0,
            t1: last + coarse / 2.0,
            ..found
        };
        assert_eq!(up_to_the_partner(long, short, &overlap), (first, last));
        // From the short edge the other goes on at both ends: nothing changes.
        let x = short.intersect_edge(long).expect("two lines");
        assert_eq!(
            up_to_the_partner(short, long, &x.overlaps[0]),
            (x.overlaps[0].t0, x.overlaps[0].t1)
        );
        // Where only one end is that of the partner, only that one moves.
        let cut = CurveOverlap {
            t0: first + 1.0,
            s0: (overlap.s0 + overlap.s1) / 2.0,
            ..overlap
        };
        assert_eq!(up_to_the_partner(long, short, &cut), (first + 1.0, last));
    }

    #[test]
    fn a_partial_arc_overlap_has_curves_on_both_partner_faces() {
        // Each prism is bounded by a long circular arc and its chord. Only a short stretch between an end of each
        // arc overlaps within the tolerance. The rest of either arc leaves the other cylinder.
        let mut world = World::new();
        let mut prism = |n, centre, angle: f64, end| {
            let (s, c) = sin_cos(angle);
            let frame = Frame::new(centre, Vec3::Z, Vec3::new(c, s, 0.0)).expect("not parallel");
            let curve = Curve::Circle(Circle::new(frame, 2.5));
            let (start, finish) = (curve.eval(0.0), curve.eval(end));
            let profile = ProfileLoop {
                segments: vec![
                    ProfileSegment {
                        curve,
                        t0: 0.0,
                        t1: end,
                        direction: Direction::Along,
                        name: Name::numbered(None, Token::Arc, n),
                    },
                    segment(finish, start, n),
                ],
                corners: vec![start, finish],
            };
            extruded(&mut world, n, 0.0, &[profile], 7.0)
        };
        let target = prism(1, Vec3::ZERO, 0.0, 3.6);
        let tool = prism(2, Vec3::new(0.0, 0.0005, 0.0), -1.7, 1.69996);
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&[target, tool])));
        let table = Table::build(&world, &participants, Neighbours::Intersected)
            .expect("the short overlap can be parameterized");
        let arcs: Vec<_> = table
            .sections
            .iter()
            .filter(|s| {
                matches!(s.partner, SectionPartner::OnEdge { .. })
                    && matches!(world.edge(s.edge).curve(), Curve::Circle(_))
            })
            .collect();
        assert_eq!(arcs.len(), 2, "the top and bottom arcs");
        for section in arcs {
            let SectionPartner::OnEdge { pcurves, .. } = &section.partner else {
                unreachable!()
            };
            assert_eq!(pcurves.len(), 2, "a cap and the cylindrical side");
            for (face, pcurve) in pcurves {
                let deviation = world.edge(section.edge).curve().deviation_on_surface(
                    world.face(*face).surface(),
                    pcurve,
                    section.t0,
                    section.t1,
                );
                assert!(
                    deviation <= section.deviation,
                    "{deviation} beyond {}",
                    section.deviation
                );
            }
        }
    }

    /// A prism over the union of two crossing discs, stretched to ellipses in y as on a wall drafted by a degree,
    /// against a rod of the smaller disc alone: the rod's round Edge lies on the long arc of the prism and runs on
    /// inside its caps. The section on the arc ends at the Vertex of the prism where the arc does, the section on the
    /// cap the sum of the tolerances beside it. Whatever the place of the seam and the order of the Bodies, the caps
    /// lie on each other inside the ring of the two sections.
    #[test]
    fn sections_meet_at_the_vertex_where_the_edge_one_of_them_lies_on_ends() {
        const HEIGHT: f64 = 7.0;
        const DISTANCE: f64 = 26.0;
        const RADII: [f64; 2] = [17.0, 13.0];
        const SEAMS: i32 = 24;
        let stretch = 1.0 / cos(1.0_f64.to_radians());
        let centres = [Vec3::ZERO, Vec3::new(-DISTANCE, 0.0, 0.0)];
        // The crossing of the two circles, x from the centre of the first.
        let x = -(DISTANCE * DISTANCE + RADII[0] * RADII[0] - RADII[1] * RADII[1]) / (2.0 * DISTANCE);
        let y = sqrt(RADII[0] * RADII[0] - x * x) * stretch;
        let (upper, lower) = (Vec3::new(x, y, 0.0), Vec3::new(x, -y, 0.0));
        let ellipse = |k: usize| {
            let frame = Frame::new(centres[k], Vec3::Z, Vec3::Y).expect("not parallel");
            Curve::Ellipse(Ellipse::new(frame, RADII[k] * stretch, RADII[k]))
        };
        let arc = |k: usize, from: Vec3, to: Vec3| {
            let curve = ellipse(k);
            let t0 = curve.project(from, 0.0, TAU).0;
            let end = curve.project(to, 0.0, TAU).0;
            ProfileSegment {
                curve,
                t0,
                t1: if end > t0 { end } else { end + TAU },
                direction: Direction::Along,
                name: Name::numbered(None, Token::Arc, k as u32 + 1),
            }
        };
        for seam in 0..SEAMS {
            for rod_first in [false, true] {
                let mut world = World::new();
                let outline = ProfileLoop {
                    segments: vec![arc(0, lower, upper), arc(1, upper, lower)],
                    corners: vec![lower, upper],
                };
                let t0 = f64::from(seam) * TAU / f64::from(SEAMS);
                let disc = ProfileLoop {
                    segments: vec![ProfileSegment {
                        curve: ellipse(1),
                        t0,
                        t1: t0 + TAU,
                        direction: Direction::Along,
                        name: Name::numbered(None, Token::Circle, 3),
                    }],
                    corners: Vec::new(),
                };
                let prism = extruded(&mut world, 1, 0.0, &[outline], HEIGHT);
                let rod = extruded(&mut world, 2, 0.0, &[disc], HEIGHT);
                let bodies = if rod_first { [rod, prism] } else { [prism, rod] };
                let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&bodies)));
                let table = Table::build(&world, &participants, Neighbours::Intersected).expect("ellipses and planes");
                let caps = table.coincident.iter().filter(|pair| {
                    pair.orientation == Orientation::Same
                        && pair
                            .faces
                            .iter()
                            .all(|&f| matches!(world.face(f).surface(), Surface::Plane(_)))
                });
                assert_eq!(
                    caps.count(),
                    2,
                    "the seam at {seam}/{SEAMS} of a turn, the rod first: {rod_first}"
                );
            }
        }
    }

    /// What a table found between the participants `of`: its events, then its cut pieces with the positions of the
    /// events at their ends instead of their indices, each in the order of the table.
    #[allow(clippy::type_complexity, reason = "a tuple per answer, compared as a whole")]
    fn between(
        table: &Table,
        of: [ParticipantId; 2],
    ) -> (
        Vec<(Vec3, f64, [Carrier; 2])>,
        Vec<([FaceId; 2], Curve, f64, f64, Option<(Vec3, Vec3)>, bool)>,
    ) {
        let events = table
            .events
            .iter()
            .filter(|e| e.of == of)
            .map(|e| (e.position, e.tol, e.on))
            .collect();
        let at = |i: usize| table.events[i].position;
        let pieces = table
            .pieces
            .iter()
            .filter(|p| p.of == of)
            .map(|p| {
                (
                    p.faces,
                    p.curve.clone(),
                    p.t0,
                    p.t1,
                    p.ends.map(|(a, b)| (at(a), at(b))),
                    p.imprinted,
                )
            })
            .collect();
        (events, pieces)
    }

    #[test]
    fn three_participants_find_what_the_arrangements_of_each_two_find() {
        // Three blocks in a row: B pokes into A and into C, A and C lie apart. No three faces meet at a point, so
        // phase 3b finds nothing, and the table must hold exactly the answers of the two arrangements of two, as the
        // boolean builds them: A with B, B with C.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let b = block(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
        let c = block(&mut world, 3, Vec3::new(2.5, 0.25, 0.25), Vec3::new(4.0, 1.75, 1.75));
        let table = |bodies: &[BodyId]| {
            let participants = Participants::new(&world, imprinted(world.faces_of_bodies(bodies)));
            Table::build(&world, &participants, Neighbours::Intersected).expect("blocks in general position")
        };
        let (all, ab, bc) = (table(&[a, b, c]), table(&[a, b]), table(&[b, c]));
        let p = ParticipantId;
        let first = between(&ab, [p(0), p(1)]);
        let second = between(&bc, [p(0), p(1)]);
        // The four sides of B cross a face of A and one of C: a ring of four cut pieces each, ending at the four
        // points where the long edges of B pass through that face.
        assert_eq!(
            (first.1.len(), second.1.len()),
            (4, 4),
            "a ring of four cut pieces per two blocks"
        );
        assert_eq!(
            (first.0.len(), second.0.len()),
            (4, 4),
            "an edge of B through a face of the other, four times"
        );
        assert_eq!(between(&all, [p(0), p(1)]), first);
        assert_eq!(between(&all, [p(1), p(2)]), second);
        assert!(all.events.iter().all(|e| e.of != [p(0), p(2)]), "A and C lie apart");
        assert_eq!(all.events.len(), ab.events.len() + bc.events.len());
        assert_eq!(all.pieces.len(), ab.pieces.len() + bc.pieces.len());
        assert_eq!(all.groups.groups.len(), ab.groups.groups.len() + bc.groups.groups.len());
        let used = |t: &Table| t.used.iter().filter(|&&u| u).count();
        assert_eq!(used(&all), used(&ab) + used(&bc));
        // Every group holds at most one vertex per participant.
        for group in &all.groups.groups {
            let owners: Vec<usize> = group.members.iter().filter_map(|&m| all.members[m].owner).collect();
            let mut distinct = owners.clone();
            distinct.sort_unstable();
            distinct.dedup();
            assert_eq!(owners.len(), distinct.len());
        }
    }

    /// Three blocks, each crossing the other two, such that two of their faces each meet a face of the third at a
    /// point inside all three faces: (2, 1, 1.5) on x = 2 of A, y = 1 of B, z = 1.5 of C, and (1, 2, 1.5) on y = 2 of
    /// A, x = 1 of B, z = 1.5 of C.
    fn three_crossing_blocks(world: &mut World) -> [BodyId; 3] {
        [
            block(world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0)),
            block(world, 2, Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 3.0, 3.0)),
            block(world, 3, Vec3::new(0.5, 0.5, -1.0), Vec3::new(2.5, 2.5, 1.5)),
        ]
    }

    /// The area of the faces of `bodies` in `world` that lie outside every other of them: the boundary of their union.
    fn outside_area(world: &World, bodies: &[BodyId]) -> f64 {
        use pm_analysis::prelude::*;
        use pm_face_algorithms::Containment3;
        let mut area = 0.0;
        for &b in bodies {
            for (f, a) in world.body(b).face_areas(1e-9).expect("the faces integrate") {
                let face = world.face(f);
                let x = face.point(face.inner_point());
                let outside = bodies
                    .iter()
                    .filter(|&&o| o != b)
                    .all(|&o| world.body(o).classify(x, None) == Containment3::Outside);
                if outside {
                    area += a;
                }
            }
        }
        area
    }

    /// Asserts that the three bodies, stamped by `table`, are split along nets that close: their pieces outside the
    /// other two bodies bound the union, as two booleans one after the other give it. The edges planned for the faces,
    /// before they are inserted, with their world.
    fn assert_bounds_the_union(world: &World, bodies: &[BodyId; 3], table: &Table) -> (World, Stamping) {
        let participants = Participants::new(world, imprinted(world.faces_of_bodies(bodies)));
        let mut stamped = world.clone();
        let stamping = Stamping::plan(&mut stamped, &participants, table).expect("every edge has its curves");
        let planned = (stamped.clone(), stamping.clone());
        stamping
            .imprint(&mut stamped)
            .expect("the nets are planar and close their rings");
        let mut united = world.clone();
        let [a, b, c] = *bodies;
        let first = united.boolean(a, &[b], BoolOp::Unite).expect("the first two");
        let second = united
            .boolean(first.bodies[0], &[c], BoolOp::Unite)
            .expect("and with the third");
        let union: f64 = {
            use pm_analysis::prelude::*;
            second
                .bodies
                .iter()
                .map(|&b| united.body(b).area(1e-9).expect("the area integrates"))
                .sum()
        };
        let area = outside_area(&stamped, bodies);
        assert!((area - union).abs() < 1e-6 * union, "{area} against {union}");
        planned
    }

    /// The stretches of z between the ends `ends` of pieces that lie on the upright line through (2, 1), ascending, to
    /// a millionth.
    fn along_the_line(ends: impl Iterator<Item = [Vec3; 2]>) -> Vec<(f64, f64)> {
        let on_line = |p: &Vec3| (p.x - 2.0).abs() < 1e-9 && (p.y - 1.0).abs() < 1e-9;
        let mut found: Vec<(f64, f64)> = ends
            .filter(|ends| ends.iter().all(on_line))
            .map(|ends| ends.map(|p| (p.z * 1e6).round() / 1e6))
            .map(|[a, b]| (a.min(b), a.max(b)))
            .collect();
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        found
    }

    /// The stretches of that line that the edges planned for the faces of the participant `of` cover.
    fn planned_along_the_line((world, stamping): &(World, Stamping), of: usize) -> Vec<(f64, f64)> {
        let imprints = stamping.imprints_of(ParticipantId(of)).values().flatten();
        along_the_line(imprints.filter_map(|imprint| {
            let edge = world.edge(imprint.edge);
            Some([edge.start()?.point(), edge.end()?.point()])
        }))
    }

    #[test]
    fn three_faces_that_meet_along_a_line_are_cut_along_it_once() {
        // The face x = 2 of A up to z = 2, the face y = 1 of B from z = 1 on, and a side of C askew to both from z =
        // 0.5 to 1.5 pass through the upright line at (2, 1). The cut of A and B ends at z = 1 and 2 and is parted at
        // 1.5, where C ends; that of A and C at 0.5 and 1.5, parted at 1; that of B and C runs from 1 to 1.5. Between 1
        // and 1.5 each face gets one edge for its two cuts.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 3.0, 2.0));
        let b = block(&mut world, 2, Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 4.0, 3.0));
        let askew = [(2.5, -0.5), (4.0, 1.0), (3.0, 2.0), (1.5, 0.5)];
        let c = prism_at(&mut world, 3, &askew, 0.5, 1.0);
        let bodies = [a, b, c];
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&bodies)));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("the lines are parted");
        let stretches = |of: [usize; 2]| {
            let pieces = table.pieces.iter().filter(|piece| piece.of == of.map(ParticipantId));
            along_the_line(pieces.map(|piece| [piece.t0, piece.t1].map(|t| piece.curve.eval(t))))
        };
        assert_eq!(stretches([0, 1]), vec![(1.0, 1.5), (1.5, 2.0)]);
        assert_eq!(stretches([0, 2]), vec![(0.5, 1.0), (1.0, 1.5)]);
        assert_eq!(stretches([1, 2]), vec![(1.0, 1.5)]);
        let planned = assert_bounds_the_union(&world, &bodies, &table);
        assert_eq!(
            planned_along_the_line(&planned, 0),
            vec![(0.5, 1.0), (1.0, 1.5), (1.5, 2.0)]
        );
        assert_eq!(planned_along_the_line(&planned, 1), vec![(1.0, 1.5), (1.5, 2.0)]);
        assert_eq!(planned_along_the_line(&planned, 2), vec![(0.5, 1.0), (1.0, 1.5)]);
    }

    #[test]
    fn a_face_that_crosses_two_on_one_plane_is_cut_once_where_they_lie_on_each_other() {
        // A up to z = 2 and D from z = 1.5 to 3 touch in the plane x = 2, over 1.5 ≤ z ≤ 2. The face y = 1 of B, from
        // z = 1 on, crosses both: the cuts run along each other there, and B gets one edge for them.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 3.0, 2.0));
        let d = block(&mut world, 2, Vec3::new(2.0, 0.5, 1.5), Vec3::new(4.0, 2.5, 3.0));
        let b = block(&mut world, 3, Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 4.0, 3.5));
        let bodies = [a, d, b];
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&bodies)));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("the lines are parted");
        assert_eq!(table.coincident.len(), 1);
        let planned = assert_bounds_the_union(&world, &bodies, &table);
        assert_eq!(planned_along_the_line(&planned, 0), vec![(1.0, 1.5), (1.5, 2.0)]);
        assert_eq!(planned_along_the_line(&planned, 1), vec![(1.5, 2.0), (2.0, 3.0)]);
        assert_eq!(
            planned_along_the_line(&planned, 2),
            vec![(1.0, 1.5), (1.5, 2.0), (2.0, 3.0)]
        );
    }

    #[test]
    fn three_faces_meeting_in_a_point_split_the_cuts_there() {
        // The precondition the table had: no three faces meet at a point inside them. Phase 3b makes the point an
        // event on each cut through it, and phase 4 splits the cuts there, so every face is cut along a planar net.
        let mut world = World::new();
        let bodies = three_crossing_blocks(&mut world);
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&bodies)));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("blocks in general position");
        for corner in [Vec3::new(2.0, 1.0, 1.5), Vec3::new(1.0, 2.0, 1.5)] {
            let on_cuts: Vec<&Event> = table
                .events
                .iter()
                .filter(|e| e.position.coincides(corner, e.tol) && e.on.iter().any(|c| matches!(c, Carrier::OnCut(..))))
                .collect();
            assert_eq!(
                on_cuts.len(),
                3,
                "each of the three cuts through {corner:?} meets the third face there"
            );
            let groups: BTreeSet<usize> = table
                .events
                .iter()
                .enumerate()
                .filter(|(_, e)| e.position.coincides(corner, e.tol))
                .map(|(i, _)| table.group_of_event(i))
                .collect();
            assert_eq!(groups.len(), 1, "one place");
            let ends = table
                .pieces
                .iter()
                .filter_map(|p| p.ends)
                .flat_map(|(a, b)| [a, b])
                .filter(|&k| groups.contains(&table.group_of_event(k)))
                .count();
            assert_eq!(
                ends, 6,
                "three cuts, each split there into two pieces ending at the place"
            );
        }
        assert_bounds_the_union(&world, &bodies, &table);
    }

    #[test]
    fn a_cut_of_two_others_found_beside_their_cuts_with_a_face_leaves_no_vertex_without_edges_in_it() {
        // The blocks B and C as one participant whose faces may cross and are not imprinted, as the zone of a pipe cut.
        // The cut between them passes through the face x = 2 of A where their cuts with that face meet. Its event is
        // put a tenth of a thousandth beside theirs into a group of its own, as a cut is found that meets the face at a
        // shallow angle.
        let mut world = World::new();
        let [a, b, c] = three_crossing_blocks(&mut world);
        let [target, first, second] = world.faces_of_bodies(&[a, b, c])[..]
            .to_vec()
            .try_into()
            .expect("three bodies");
        let participants = Participants::new(
            &world,
            vec![
                ParticipantSpec {
                    faces: target,
                    imprint: Imprint::Faces,
                    embedded: true,
                },
                ParticipantSpec {
                    faces: [first, second].concat(),
                    imprint: Imprint::EdgesOnly,
                    embedded: false,
                },
            ],
        );
        let mut table = Table::build(&world, &participants, Neighbours::Intersected).expect("in general position");
        let corner = Vec3::new(2.0, 1.0, 1.5);
        let through_the_face = |e: &Event| {
            e.position.coincides(corner, e.tol) && matches!(e.on, [Carrier::OnFace(..), Carrier::OnCut(..)])
        };
        let event = table.events.iter().position(through_the_face).expect("an event");
        let place = table.group_of_event(event);
        let position = corner + Vec3::Z * 1e-4;
        table.events[event].position = position;
        table.groups.groups[place].members.retain(|&member| member != event);
        table.groups.group_of[event] = table.groups.groups.len();
        table.groups.groups.push(PointGroup {
            members: vec![event],
            position,
            tol: LINEAR_RESOLUTION,
            vertex: None,
        });
        table.used.push(true);
        let stamped = Stamping::plan(&mut world, &participants, &table)
            .expect("every edge has its curves")
            .imprint(&mut world)
            .expect("the cuts of the face close its net");
        assert!(stamped.group_vertex[0].contains_key(&place));
        assert!(!stamped.group_vertex[0].contains_key(&table.group_of_event(event)));
        for (v, _) in world.vertices().iter() {
            let vertex = world.vertex(v);
            assert!(vertex.edges().next().is_some(), "nothing around {:?}", vertex.point());
        }
    }

    #[test]
    fn a_closed_cut_met_by_a_third_face_is_split_at_both_places() {
        // A column through the top of a slab cuts it in a circle; the wall x = 0 of a third block crosses that circle
        // at (0, ±1, 0.5), inside all three faces. The ring becomes two pieces between those places, the last one
        // running on across the start of the circle by its period.
        let mut world = World::new();
        let slab = block(&mut world, 1, Vec3::new(-2.0, -2.0, -1.0), Vec3::new(2.0, 2.0, 0.5));
        let column = crate::boolean_tests::column(&mut world, 2, 0.0, 0.0, 1.0, -1.5, 3.0);
        let wall = block(&mut world, 3, Vec3::new(0.0, -3.0, 0.0), Vec3::new(3.0, 3.0, 2.0));
        let bodies = [slab, column, wall];
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&bodies)));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("in general position");
        let ring: Vec<&CutPiece> = table
            .pieces
            .iter()
            .filter(|p| p.of == [ParticipantId(0), ParticipantId(1)] && matches!(p.curve, Curve::Circle(_)))
            .filter(|p| p.curve.eval(p.t0).z > 0.0)
            .collect();
        assert_eq!(ring.len(), 2, "the circle on the top of the slab, split twice");
        let mut length = 0.0;
        for piece in &ring {
            let (a, b) = piece.ends.expect("a stretch between two places");
            let at = [a, b].map(|k| table.events[k].position);
            assert!(
                at.iter().all(|p| p.x.abs() < 1e-6 && (p.y.abs() - 1.0).abs() < 1e-6),
                "{at:?}"
            );
            assert!(piece.t1 > piece.t0);
            length += piece.t1 - piece.t0;
        }
        assert!(
            (length - std::f64::consts::TAU).abs() < 1e-9,
            "the stretches cover the circle once: {length}"
        );
        assert_bounds_the_union(&world, &bodies, &table);
    }

    #[test]
    fn a_hint_touches_where_the_normals_of_both_faces_are_parallel() {
        // A column of radius 0.5 lying on a block along y = 2 touches its top along a line: a hint there, carried on
        // nothing (projected) or on the top face, touches. Where a wall of a second block stands on the top, the faces
        // meet at a right angle: no touch.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 1.0));
        let frame = pm_geometry::Frame::new(Vec3::new(0.5, 2.0, 1.5), Vec3::X, Vec3::Z).expect("not parallel");
        let lying = crate::boolean_tests::column_on(&mut world, 2, frame, 0.5, 3.0);
        let wall = block(&mut world, 3, Vec3::new(3.0, 0.5, 1.0), Vec3::new(3.5, 1.5, 2.0));
        let face = |body: BodyId, keep: &dyn Fn(Box3) -> bool| {
            world
                .body(body)
                .faces()
                .find(|f| keep(f.space_box()))
                .expect("the face")
                .id()
        };
        let top = face(a, &|b| b.min.z > 0.5);
        let side = face(lying, &|b| b.max.x - b.min.x > 2.0);
        let wall_side = face(wall, &|b| b.max.x - b.min.x < 1e-9 && b.min.x > 3.25);
        let on = Vec3::new(1.0, 2.0, 1.0);
        let uv = world.face(top).surface().project(on, world.face(top).uv_box()).0;
        let positions = [on, on];
        let carriers = [vec![], vec![Carrier::OnFace(top, uv)]];
        let faces = [world.face(top), world.face(side)];
        assert_eq!(touching_hints(faces, (&positions, &carriers)), vec![0, 1]);
        let at_wall = Vec3::new(3.5, 1.0, 1.0);
        let faces = [world.face(top), world.face(wall_side)];
        assert!(touching_hints(faces, (&[at_wall], &[vec![]])).is_empty());
    }

    #[test]
    fn the_carriers_of_an_event_go_in_the_order_of_their_participants() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[a]).remove(0);
        let (_, vertices) = world.edges_and_vertices(&faces);
        let (own, other) = (
            Carrier::OnVertex(vertices[0]),
            Carrier::OnFace(faces[0], Vec2::new(0.25, 0.5)),
        );
        let (p, q) = (ParticipantId(0), ParticipantId(2));
        assert_eq!(sided(p, q, own, other), ([own, other], [p, q]));
        assert_eq!(sided(q, p, own, other), ([other, own], [p, q]));
    }

    #[test]
    fn an_event_within_one_participant_keeps_the_order_of_its_pair() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[a]).remove(0);
        let (f, g) = (
            Carrier::OnFace(faces[0], Vec2::new(0.25, 0.5)),
            Carrier::OnFace(faces[1], Vec2::new(0.5, 0.25)),
        );
        let p = ParticipantId(1);
        assert_eq!(sided(p, p, f, g), ([f, g], [p, p]));
        assert_eq!(sided(p, p, g, f), ([g, f], [p, p]));
    }

    /// The specs of participants of the faces `faces`, all imprinted, embedded as `embedded` says.
    fn specs(faces: Vec<Vec<FaceId>>, embedded: &[bool]) -> Vec<crate::arrangement::ParticipantSpec> {
        faces
            .into_iter()
            .zip(embedded)
            .map(|(faces, &embedded)| crate::arrangement::ParticipantSpec {
                faces,
                imprint: crate::arrangement::Imprint::Faces,
                embedded,
            })
            .collect()
    }

    /// The events of `table` between `of` with their carriers in a fixed order (by their text): the pair of a
    /// participant with itself and of two participants order their carriers differently.
    fn events_as_sets(table: &Table, of: [ParticipantId; 2]) -> Vec<(String, String)> {
        let mut out: Vec<(String, String)> = table
            .events
            .iter()
            .filter(|e| e.of == of)
            .map(|e| {
                let mut on = [format!("{:?}", e.on[0]), format!("{:?}", e.on[1])];
                on.sort();
                (format!("{:?} {}", e.position, e.tol), on.join(" "))
            })
            .collect();
        out.sort();
        out
    }

    #[test]
    fn the_pairs_inside_a_participant_find_what_its_faces_find_as_two_participants() {
        // Two blocks crossing each other as one participant that is not embedded, a third far apart: its own pairs
        // must give exactly the events and cut pieces of the two blocks as two participants, and the pairs of
        // faces of one block that share an edge or a vertex nothing.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let b = block(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
        let c = block(&mut world, 3, Vec3::new(10.0, 0.0, 0.0), Vec3::new(11.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[a, b, c]);
        let two = Table::build(
            &world,
            &Participants::new(&world, specs(vec![faces[0].clone(), faces[1].clone()], &[true, true])),
            Neighbours::Intersected,
        )
        .expect("blocks in general position");
        let mut both = faces[0].clone();
        both.extend(&faces[1]);
        let participants = Participants::new(&world, specs(vec![both, faces[2].clone()], &[false, true]));
        let own = Table::build(&world, &participants, Neighbours::Intersected).expect("blocks in general position");
        let p = ParticipantId;
        assert_eq!(events_as_sets(&own, [p(0), p(0)]), events_as_sets(&two, [p(0), p(1)]));
        assert_eq!(own.events.len(), two.events.len(), "nothing with the far block");
        assert_eq!(between(&own, [p(0), p(0)]).1, between(&two, [p(0), p(1)]).1);
        assert_eq!(own.groups.groups.len(), two.groups.groups.len());
        // Stamped, each cut piece is an edge on either face, both of the one participant, paired; each splits its face,
        // so both its lanes lie in pieces of that one face.
        let mut stamped_world = world.clone();
        let stamped = Stamping::plan(&mut stamped_world, &participants, &own)
            .and_then(|s| s.imprint(&mut stamped_world))
            .expect("the cuts close rings on the faces");
        assert_eq!(stamped.pairs.len(), own.pieces.iter().filter(|x| x.imprinted).count());
        for pair in &stamped.pairs {
            for e in pair.edges {
                assert_eq!(participants.of_edge(e), None, "a new edge, of no participant before");
                let roots: Vec<FaceId> = stamped_world.edge(e).faces().map(|f| stamped.root[&f.id()]).collect();
                assert_eq!(roots.len(), 2);
                assert_eq!(roots[0], roots[1], "both lanes in pieces of one face");
            }
        }
    }

    #[test]
    fn an_embedded_participant_asked_for_its_own_pairs_finds_nothing_more() {
        // The optimisation `embedded` against the general path: two blocks crossing, once embedded, once not.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let b = block(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
        assert_embedded_answers(&world, world.faces_of_bodies(&[a, b]));
    }

    #[test]
    fn embedded_faces_give_the_same_cuts_with_full_and_partial_overlap() {
        // With the same frame at the bottom of both blocks, one bottom lies in the other until the
        // narrow block grows beyond the wide one. Their sides share parts of two Edges in both cases.
        for length in [1.0, 3.0] {
            let mut world = World::new();
            let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
            let b = block(&mut world, 2, Vec3::ZERO, Vec3::new(length, 1.0, 1.0));
            let faces = world.faces_of_bodies(&[a, b]);
            assert_embedded_answers(&world, faces.clone());
            assert_embedded_answers(&world, faces.into_iter().rev().collect());
        }
    }

    fn assert_embedded_answers(world: &World, faces: Vec<Vec<FaceId>>) {
        let table = |embedded: &[bool]| {
            let participants = Participants::new(world, specs(faces.clone(), embedded));
            Table::build(world, &participants, Neighbours::Intersected).expect("the blocks have regular intersections")
        };
        let (skipped, asked) = (table(&[true, true]), table(&[false, false]));
        assert_eq!(asked.events, skipped.events);
        assert_eq!(asked.sections, skipped.sections);
        assert_eq!(asked.pieces, skipped.pieces);
        assert_eq!(asked.coincident, skipped.coincident);
        assert_eq!(asked.touches, skipped.touches);
        assert_eq!(asked.groups.groups.len(), skipped.groups.groups.len());
        assert_eq!(asked.used, skipped.used);
    }

    #[test]
    fn only_objects_at_faces_that_may_meet_are_candidates() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let b = block(&mut world, 2, Vec3::new(8.0, 7.0, 6.0), Vec3::new(20.0, 20.0, 20.0));
        let faces = world.faces_of_bodies(&[a, b]);
        let participants = Participants::new(&world, specs(faces, &[true, true]));
        let all = candidates(&world, &participants);
        let knowing = |near: NearFaces| candidates(&world, &participants.clone().meeting_only_in(Some(near)));
        let faces: Vec<(FaceId, FaceId)> = all
            .iter()
            .filter_map(|pair| match *pair {
                CandidatePair::FaceFace(f, g) => Some((f, g)),
                _ => None,
            })
            .collect();
        // Every pair of faces whose boxes meet may: nothing is left out. None may: nothing is asked.
        assert_eq!(knowing(NearFaces::new(faces.iter().copied())), all);
        assert_eq!(knowing(NearFaces::default()), vec![]);
        // One pair, named in the other order: the candidates between the objects of these two faces.
        for &(f, g) in &faces {
            let at = |face: FaceId| {
                let face = world.face(face);
                let edges: BTreeSet<EdgeId> = face.edges().map(|e| e.id()).collect();
                let vertices: BTreeSet<VertexId> = face.edges().flat_map(|e| e.vertices().map(|v| v.id())).collect();
                (edges, vertices)
            };
            let ((ef, vf), (eg, vg)) = (at(f), at(g));
            let expected: Vec<CandidatePair> = all
                .iter()
                .copied()
                .filter(|pair| match pair {
                    CandidatePair::VertexVertex(v, w) => vf.contains(v) && vg.contains(w),
                    CandidatePair::VertexEdge(v, e) => {
                        (vf.contains(v) && eg.contains(e)) || (vg.contains(v) && ef.contains(e))
                    }
                    CandidatePair::EdgeEdge(d, e) => ef.contains(d) && eg.contains(e),
                    CandidatePair::VertexFace(v, h) => (vf.contains(v) && *h == g) || (vg.contains(v) && *h == f),
                    CandidatePair::EdgeFace(e, h) => (ef.contains(e) && *h == g) || (eg.contains(e) && *h == f),
                    CandidatePair::FaceFace(x, y) => (*x, *y) == (f, g),
                    CandidatePair::CutFace(..) => false,
                })
                .collect();
            assert_eq!(knowing(NearFaces::new([(g, f)])), expected, "{f:?} and {g:?}");
        }
    }

    #[test]
    #[should_panic(expected = "embedded participants")]
    fn what_faces_may_meet_is_not_known_of_a_participant_that_may_cut_itself() {
        let mut world = World::new();
        let a = cube_at(&mut world, 1, 0.0);
        let b = cube_at(&mut world, 2, 5.0);
        let faces = world.faces_of_bodies(&[a, b]);
        let participants = Participants::new(&world, specs(faces, &[true, false]));
        let _ = participants.meeting_only_in(Some(NearFaces::default()));
    }

    /// The cube of side 10 with its lowest corner at (`x`, `x`, `x`).
    fn cube_at(world: &mut World, n: u32, x: f64) -> BodyId {
        let corner = Vec3::new(x, x, x);
        block(world, n, corner, corner + Vec3::new(10.0, 10.0, 10.0))
    }

    #[test]
    fn a_pair_of_objects_of_one_kind_puts_the_one_of_the_smaller_participant_first() {
        assert_eq!(ordered(false, 1, 2), (1, 2));
        assert_eq!(ordered(true, 1, 2), (2, 1));
    }

    /// The pairs of the planar sheets with these corners, by their positions, that are intersected when they are knit:
    /// those that no join makes neighbours.
    fn intersected_pairs(corners: &[&[Vec3]]) -> Vec<(usize, usize)> {
        let mut world = World::new();
        let sheets: Vec<BodyId> = corners
            .iter()
            .zip(1..)
            .map(|(c, n)| polygon(&mut world, c, n))
            .collect();
        let faces: Vec<FaceId> = sheets
            .iter()
            .map(|&sheet| world.body(sheet).faces().next().expect("a sheet has a face").id())
            .collect();
        let specs = faces.iter().map(|&face| crate::arrangement::ParticipantSpec {
            faces: vec![face],
            imprint: Imprint::Faces,
            embedded: true,
        });
        let participants = Participants::new(&world, specs.collect());
        let table = Table::build(&world, &participants, Neighbours::ByBoundaries).expect("planes");
        let place = |face: FaceId| faces.iter().position(|&f| f == face).expect("a face of the sheets");
        let mut pairs: Vec<(FaceId, FaceId)> = faces
            .iter()
            .enumerate()
            .flat_map(|(k, &a)| faces[k + 1..].iter().map(move |&b| (a, b)))
            .collect();
        table.leave_out_neighbours(&world, &mut pairs);
        pairs.iter().map(|&(a, b)| (place(a), place(b))).collect()
    }

    #[test]
    fn faces_that_joins_link_around_a_corner_are_neighbours_and_faces_that_only_touch_or_fold_back_are_not() {
        // The squares of side 10 in z = 0 around the origin, counterclockwise from x, y > 0.
        let o = p(0.0, 0.0, 0.0);
        let [e, n, w, s] = [
            p(10.0, 0.0, 0.0),
            p(0.0, 10.0, 0.0),
            p(-10.0, 0.0, 0.0),
            p(0.0, -10.0, 0.0),
        ];
        let squares = [[o, e, e + n, n], [o, n, n + w, w], [o, w, w + s, s], [o, s, s + e, e]];
        // All four, or three: the ones across the corner are linked through the one between them.
        assert_eq!(intersected_pairs(&squares.each_ref().map(|q| &q[..])), vec![]);
        assert_eq!(intersected_pairs(&[&squares[0], &squares[1], &squares[2]]), vec![]);
        // Two that touch in the origin, where no join ends, the second one joined to a third elsewhere.
        let beyond = [w, w + w, w + w + s, w + s];
        assert_eq!(
            intersected_pairs(&[&squares[0], &squares[2], &beyond]),
            vec![(0, 1), (0, 2)]
        );
        // A wall on the edge along x and a triangle on the first square, on that edge as well: they lie on each other,
        // though the wall links them at both ends of the edge.
        let up = p(0.0, 0.0, 10.0);
        let wall = [o, e, e + up, up];
        let on_the_first = [o, e, p(5.0, 5.0, 0.0)];
        assert_eq!(intersected_pairs(&[&squares[0], &wall, &on_the_first]), vec![(0, 2)]);
    }
}
