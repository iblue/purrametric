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
use pm_face_algorithms::{Containment, EdgeFaceIntersection, FaceIntersection, LaneIndex};
use pm_geometric_algorithms::IntersectionError;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Contact, CurveIntersection, CurveOverlap, CurveSurfacePoint, Hints, IntersectionBranch,
    IntersectionPoint, Lying, Orientation, PointKind, Verify,
};
use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, SurfaceEval, representative_in};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, BoxTree, Comparison, DisjointSets, LINEAR_RESOLUTION, Vec2, Vec3, classify,
    compare_exact, compare_parameters, first_order_reach, floored_tolerance, larger_exact, larger_tolerance,
    largest_tolerance, same_parameter,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, EdgeRef, FaceId, FaceRef, VertexId, World};
use pm_trace::{Counter, Module, Span, Trace, map_slots_until};

use crate::arrangement::{
    ArrangementError, CandidatePair, Participant, ParticipantId, Participants, face_names, inconsistent,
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
    /// On the continuation of the surface of a continued face outside its loops, at (u, v) of its range
    /// ([`crate::arrangement::ParticipantSpec::continued`]).
    Beyond(FaceId, Vec2),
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
            Carrier::OnFace(f, _) | Carrier::Beyond(f, _) => vec![f],
            Carrier::OnEdge(e, _) => world.edge(e).faces().map(|f| f.id()).collect(),
            Carrier::OnVertex(v) => return world.vertex(v).faces().map(|f| f.id()).collect(),
        };
        faces.sort_unstable();
        faces.dedup();
        faces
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
            Carrier::OnFace(f, uv) | Carrier::Beyond(f, uv) => Some(world.face(f).surface().eval(uv.x, uv.y)),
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
    /// An edge of a participant with a greater index than that of the section's edge. `pcurves`: the curve of the
    /// section's edge on the surfaces of the faces of `edge`, by face, from the sections of edge against face along a
    /// lane; joining needs them to move the lanes of `edge` onto the section's edge.
    OnEdge {
        edge: EdgeId,
        same_direction: bool,
        pcurves: Vec<(FaceId, PCurve)>,
    },
    /// The interior of a face of the other participant, with the curve of the section's edge on its surface.
    OnFace { face: FaceId, pcurve: PCurve },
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
    /// Where the piece lies relative to the loops of each face: inside, or beyond a continued face.
    pub(crate) placement: [Placement; 2],
}

/// Where a cut piece lies relative to the loops of one of its faces. A piece never runs across the loops of a face: it
/// leaves a face only at an event of an edge of that face, where it is split; so it lies inside or beyond.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Placement {
    /// Inside the loops of the face.
    Inside,
    /// On the continuation of the surface of a continued face outside its loops: stamped as an edge the face is
    /// rerouted along where the operation lets it grow, never imprinted into it.
    Beyond,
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
        /// The sections on the pair.
        on_pair: Vec<usize>,
        /// The intersection.
        x: FaceIntersection,
    },
}

/// The question of phase 3 for a pair of faces and its answer. The question depends on the world, the participants, the
/// sections (complete after phase 2) and the events of the pair. All pairs ask at once, from the events phase 2 found;
/// a pair taken earlier can bring events to a pair taken later (a vertex where a piece of the earlier one ends),
/// which [`Table::cut`] finds by the events of the pair and asks again for.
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
    /// The edge of a [`CandidatePair::EdgeFace`] against the face, and beyond the face where it is continued
    /// ([`beyond_points`]).
    EdgeFace(Result<(EdgeFaceIntersection, Vec<CurveSurfacePoint>), IntersectionError>),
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
/// edge against the face and, where the face is continued, against its continuation.
///
/// # Cost
/// One curve × curve, or one curve × surface over the face and one over its continuation.
fn ask(world: &World, participants: &Participants, pair: CandidatePair) -> Asked {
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
            Asked::EdgeFace(edge.intersect_face(face).and_then(|x| {
                let beyond = match participants.extent(f) {
                    Some(range) => beyond_points(world, (e, f, range))?,
                    None => Vec::new(),
                };
                Ok((x, beyond))
            }))
        }
        _ => Asked::Nothing,
    }
}

/// The tolerance of the events beyond a continued face: the sum of the tolerance of the edge and of the edges of the
/// face.
fn beyond_tolerance(edge: EdgeRef<'_>, face: FaceRef<'_>) -> f64 {
    floored_tolerance(edge.tolerance() + face.largest_edge_tolerance())
}

/// Phase 2 beyond a continued face: the points where the edge `e` meets the continuation of the surface of `f` outside
/// its loops, over its range `range`, which become events with the carrier [`Carrier::Beyond`]. Inside the face the
/// edge × face question has them already; on its rim the pairs of the edge with the edges of the face. With the
/// tolerance [`beyond_tolerance`].
///
/// # Errors
/// The errors of the intersection; [`IntersectionError::Unsupported`] at the middle of a stretch of the edge that
/// lies on the continuation (an edge lying on a continued face beyond its loops, not represented yet).
///
/// # Cost
/// One curve × surface over the range, a classification per point.
fn beyond_points(
    world: &World,
    (e, f, range): (EdgeId, FaceId, Box2),
) -> Result<Vec<CurveSurfacePoint>, IntersectionError> {
    let (edge, face) = (world.edge(e), world.face(f));
    let x = edge.intersect_surface(
        face.surface(),
        edge.t0(),
        edge.t1(),
        range,
        beyond_tolerance(edge, face),
    )?;
    for s in &x.sections {
        if face.classify(s.pcurve.eval((s.t0 + s.t1) / 2.0)) == Containment::Outside {
            return Err(IntersectionError::Unsupported(edge.curve().eval((s.t0 + s.t1) / 2.0)));
        }
    }
    Ok(x.points
        .into_iter()
        .filter(|p| face.classify(p.uv) == Containment::Outside)
        .collect())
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
    /// Phase 3b asks every cut piece against every third face whose box meets it ([`Table::events_on_cuts`]), and
    /// phase 4 splits the pieces at the groups of those events: afterwards two pieces on one face meet only at the
    /// groups at their ends, so the net of the pieces on every face is a planar graph.
    ///
    /// # Errors
    /// [`ArrangementError::IntersectionFailed`] for a pair whose intersection fails, and for a cut piece against a
    /// third face ([`CandidatePair::CutFace`]); the errors of the groups.
    ///
    /// Pairs of faces joined along sections of boundary edges are intersected or not as `neighbours` says.
    ///
    /// # Cost
    /// Phase 1 O(N log N) for N objects; per pair one question; phase 3b one curve × surface per cut piece and third
    /// face whose boxes meet, none for two embedded participants; phase 4 O(events · log vertices).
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
                |&pair| {
                    Trace::span(Span::ArrangementEvents, Module::Operations, || {
                        ask(world, participants, pair)
                    })
                },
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
            table.index_events(world, participants.list.len());
            if neighbours == Neighbours::ByBoundaries {
                let joined = table.joined_faces(world);
                faces.retain(|&(a, b)| !joined.contains(&(a.min(b), a.max(b))));
            }
            table.retain_possible_cuts(world, participants, &mut faces);
            let table_now = &table;
            let asked = map_slots_until(
                Module::Operations,
                &faces,
                |&(a, b)| {
                    Trace::span(Span::ArrangementCut, Module::Operations, || {
                        table_now.ask_cut(world, participants, a, b)
                    })
                },
                |asked| asked.cut.is_err(),
            );
            // Behind a question that failed none was asked; if an event of an earlier pair made the failure void
            // ([`Table::cut`]), the pairs behind it are asked now.
            let mut asked = asked.into_iter();
            for (a, b) in faces {
                let asked = asked.next().unwrap_or_else(|| table.ask_cut(world, participants, a, b));
                table
                    .cut(world, participants, a, b, asked)
                    .map_err(|e| ArrangementError::IntersectionFailed(CandidatePair::FaceFace(a, b), e))?;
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
    /// The proof applies only within the loops and says nothing about continued Faces.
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
            if pa == pb
                || participants.list[pa.0].continued.contains_key(&a)
                || participants.list[pb.0].continued.contains_key(&b)
            {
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
                within
                    .get(&(a, p))
                    .is_none_or(|&f| f == b || participants.list[p.0].continued.contains_key(&b))
            };
            faces.retain(|&(a, b)| possible(a, b) && possible(b, a));
        }
    }

    /// The pairs of faces, the smaller first, that a section of two boundary edges (each with one lane) joins: the
    /// faces of the two edges, and at each end of the section the faces at its carriers there (a vertex: every face at
    /// it). None of a section whose two faces leave it on the same side (their directions into the faces at its middle
    /// the same, within the sum of the edges' tolerances over the larger face): they lie on each other there, folded
    /// back, and are no neighbours that continue each other across the join.
    ///
    /// # Cost
    /// O(sections · faces at their ends² · log pairs), and per section a projection onto the curve of its partner.
    fn joined_faces(&self, world: &World) -> BTreeSet<(FaceId, FaceId)> {
        let mut joined = BTreeSet::new();
        let boundary = |e: EdgeId| world.edge(e).lanes().count() == 1;
        for section in &self.sections {
            let SectionPartner::OnEdge { edge: partner, .. } = &section.partner else {
                continue;
            };
            if !boundary(section.edge) || !boundary(*partner) || folded_back(world, section, *partner) {
                continue;
            }
            let faces_of = |e: EdgeId| world.edge(e).faces().map(|f| f.id()).collect::<Vec<FaceId>>();
            let mut sides = [faces_of(section.edge), faces_of(*partner)];
            for end in section.ends.iter().flat_map(|&(start, end)| [start, end]) {
                for (k, carrier) in self.events[end].on.iter().enumerate() {
                    sides[k].extend(carrier.faces(world));
                }
            }
            for &a in &sides[0] {
                for &b in &sides[1] {
                    joined.insert((a.min(b), a.max(b)));
                }
            }
        }
        joined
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
                    let ends = (!whole).then(|| {
                        let at = |t: f64, s: f64| {
                            let p = ea.curve().eval(t);
                            sided(pa, pb, on_edge(ea, t, p), on_edge(eb, s, p))
                        };
                        let start = self.event(world, ea.curve().eval(o.t0), tol, at(o.t0, o.s0));
                        let end = self.event(world, ea.curve().eval(o.t1), tol, at(o.t1, o.s1));
                        (start, end)
                    });
                    self.sections.push(Section {
                        edge: a,
                        t0: o.t0,
                        t1: o.t1,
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
                let (x, beyond) = asked?;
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
                                    sided(pe, pf, on_edge(edge, t, p), Carrier::OnFace(f, s.pcurve.eval(t)))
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
                let tol = beyond_tolerance(edge, face);
                for p in &beyond {
                    let on = sided(pe, pf, Carrier::OnEdge(e, p.t), Carrier::Beyond(f, p.uv));
                    self.event(world, p.position, tol, on);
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
    /// One restricted curve × surface intersection per section and partner face not covered by the whole-edge answer,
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
                    .find(|p| same_parameter(p.t0, s.t0) && same_parameter(p.t1, s.t1))
                    .ok_or_else(|| fail(IntersectionError::Unsupported(source.curve().eval((s.t0 + s.t1) / 2.0))))?;
                Ok((section.tolerance(), section.pcurve))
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
                    let on_b = pcurves
                        .iter()
                        .find(|(f, _)| *f == b)
                        .map(|(_, p)| p.clone())
                        .unwrap_or_else(|| {
                            inconsistent(
                                face_names(world, [a, b]),
                                "a section on an edge lacks the curve on its face".to_string(),
                            )
                        });
                    (lane_pcurve(fa, s.edge), on_b)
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
        if !on_pair.is_empty() && self.has_ring(&on_pair) {
            let [la, lb] = [a, b].map(|f| {
                let cache = self.lane_indices.get_or_build(f, || Arc::new(Cache::new()));
                (cache, f)
            });
            let indices = [&la, &lb].map(|(cache, f)| cache.get_or_build(|| LaneIndex::new(world.face(*f))));
            if let Some(orientation) = fa.coincidence(fb, &known, indices.map(Some)) {
                return Ok(Cut::Coincident(orientation));
            }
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
        let ranges = [participants.extent(a), participants.extent(b)];
        let hints = Hints {
            touching: touching_hints([fa, fb], ranges, (&positions, &carriers)),
            through: positions,
            known,
            ..Hints::default()
        };
        let x = fa.intersect_over(fb, [participants.extent(a), participants.extent(b)], &hints)?;
        Ok(Cut::Crossing {
            through,
            vertex_hints,
            on_pair,
            x,
        })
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
        let (through, vertex_hints, on_pair, x) = match asked.cut? {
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
                on_pair,
                x,
            } => (through, vertex_hints, on_pair, x),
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
                    let mut end_event = |k: usize, t: &mut f64, outwards: f64| match event_of_point.get(&k) {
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
                                Some((ev, foot)) => {
                                    *t = foot;
                                    ev
                                }
                                None => {
                                    let on = self.carriers_of_end(world, &on_pair, p, [a, b], piece.tolerance());
                                    self.event(world, p.position, piece.tolerance(), (on, of))
                                }
                            };
                            event_of_point.insert(k, ev);
                            ev
                        }
                    };
                    let start = end_event(s, &mut t0, -1.0);
                    let end = end_event(e, &mut t1, 1.0);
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
                placement: piece
                    .beyond
                    .map(|b| if b { Placement::Beyond } else { Placement::Inside }),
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

    /// The carriers of the point `p` where a piece of the faces `faces` ends without a point of the hints: the faces at
    /// its parameters, but an edge of a section of the pair that it lies on inside the edge. There a cut leaves a touch
    /// along an edge, and no pair of lower dimension has the place: the edge lies on the other face over all of it, so
    /// its question gives no point. The edge has to be split there for the cut to end on it. A cylinder and the torus
    /// revolved from its end touch along the arc of the end, and the branch where they part ends at the middle of it.
    ///
    /// # Cost
    /// A projection per section of the pair.
    fn carriers_of_end(
        &self,
        world: &World,
        sections: &[usize],
        p: &IntersectionPoint,
        faces: [FaceId; 2],
        tol: f64,
    ) -> [Carrier; 2] {
        let mut on = [Carrier::OnFace(faces[0], p.uv_a), Carrier::OnFace(faces[1], p.uv_b)];
        let lies_on = |e: EdgeId, range: (f64, f64)| {
            let edge = world.edge(e);
            let (t, distance) = edge.curve().project(p.position, range.0, range.1);
            let inside = !same_parameter(t, edge.t0()) && !same_parameter(t, edge.t1());
            (classify(distance, tol + edge.tolerance()) != Comparison::Greater && inside).then_some((e, t))
        };
        for &i in sections {
            let s = &self.sections[i];
            let Some((e, t)) = lies_on(s.edge, (s.t0, s.t1)) else {
                continue;
            };
            let carrier = Carrier::OnEdge(e, t);
            match &s.partner {
                SectionPartner::OnFace { face, .. } if *face == faces[1] => on[0] = carrier,
                SectionPartner::OnFace { .. } => on[1] = carrier,
                SectionPartner::OnEdge { edge, .. } => {
                    on[0] = carrier;
                    let other = world.edge(*edge);
                    if let Some((e, t)) = lies_on(*edge, (other.t0(), other.t1())) {
                        on[1] = Carrier::OnEdge(e, t);
                    }
                }
            }
        }
        on
    }

    /// Phase 3b: every cut piece of phase 3 against the surface of every face whose box meets the box of the piece and
    /// that is neither of its faces, over the range of that face. A hit inside the face, or on its rim, is a place
    /// where three faces meet: an event with the carriers [`Carrier::OnCut`] and the place on the face (its interior,
    /// or the edge or vertex of its rim there), at which phase 4 splits the piece. A hit within the tolerances of an
    /// event at an end of the piece is that end. Two cut pieces on one face that cross meet there with the face of
    /// each other: each is hit by the face of the other, and the groups join both events. A closed piece on a curve
    /// without a period that is hit gets an event at the start of its range as well, its seam, where its last stretch
    /// ends and its first begins.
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
    /// [`ArrangementError::IntersectionFailed`] with [`CandidatePair::CutFace`] where the question fails or the piece
    /// lies on the face over a stretch ([`IntersectionError::Coincident`] at the middle of that stretch).
    ///
    /// # Cost
    /// A box tree over the faces of the participants, a query per piece, a curve × surface per hit of the boxes and a
    /// classification per point.
    fn events_on_cuts(&mut self, world: &World, participants: &Participants) -> Result<(), ArrangementError> {
        // Two embedded participants: every face is one of the participant of a face of each piece.
        if participants.list.len() == 2 && participants.list.iter().all(|p| p.embedded) {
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
        let range_of = |f: FaceId| participants.extent(f).unwrap_or_else(|| world.face(f).uv_box());
        let tree = BoxTree::new(
            faces
                .iter()
                .map(|&(f, _)| match participants.extent(f) {
                    Some(range) => world.face(f).surface().bounding_box(range).expanded(LINEAR_RESOLUTION),
                    None => world.face(f).space_box().expanded(LINEAR_RESOLUTION),
                })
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
                        range_of(z),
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
                let at_an_end = |position: Vec3| {
                    ends.is_some_and(|pair| pair.iter().any(|&(point, reach)| point.coincides(position, reach)))
                };
                // A continued Face also owns the part beyond the rim. On a trimmed Face the
                // section may miss the trim except for ends already present in the event table.
                for section in &x.sections {
                    let ends = [section.t0, section.t1].map(|t| at_an_end(piece.curve.eval(t)));
                    if participants.extent(z).is_some()
                        || face
                            .meets_except_ends(
                                &piece.curve,
                                &section.pcurve,
                                section.t0,
                                section.t1,
                                section.tolerance(),
                                ends,
                            )
                            .map_err(fail)?
                    {
                        let mid = (section.t0 + section.t1) / 2.0;
                        return Err(fail(IntersectionError::Coincident(piece.curve.eval(mid))));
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
                        Containment::Outside if participants.extent(z).is_some() => Carrier::Beyond(z, hit.uv),
                        Containment::Outside => continue,
                    };
                    if at_an_end(hit.position) {
                        continue;
                    }
                    let on = sided(piece.of[0], of_z, Carrier::OnCut(c, hit.t), on_face);
                    self.event(world, hit.position, tol, on);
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
            Carrier::OnFace(..) | Carrier::Beyond(..) | Carrier::OnCut(..) => false,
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

/// The hints among `positions` (the events of a pair of faces and their common vertices, `carriers` the carriers of
/// each) at which the faces touch: where the normals of their surfaces, of unit length, are parallel within the
/// angular resolution there. The point of a hint on each face is read from its carrier there (the face, an edge or a
/// vertex of its loops, or its continuation), else the nearest point of its surface over the range it takes part with
/// (`ranges`, or its own). At such a point the surfaces meet tangentially, and the intersection takes it as a point
/// that touches ([`Hints::touching`]) instead of tracing a crossing from it. The rule of the table for every pair, the
/// same as for its known branches ([`contact_along`]); the construction of an operation knows no more than it.
///
/// # Cost
/// Per hint two normals and, per face, a lookup of the lane of its carrier, a projection only where none gives it.
fn touching_hints(
    faces: [FaceRef<'_>; 2],
    ranges: [Option<Box2>; 2],
    (positions, carriers): (&[Vec3], &[Vec<Carrier>]),
) -> Vec<usize> {
    let uv_at = |k: usize, h: usize| {
        let face = faces[k];
        let on = carriers[h].iter().find_map(|&c| match c {
            Carrier::OnFace(f, uv) | Carrier::Beyond(f, uv) if f == face.id() => Some(uv),
            Carrier::OnEdge(e, t) => face.lanes().find(|l| l.edge().id() == e).map(|l| l.pcurve().eval(t)),
            Carrier::OnVertex(v) => face
                .lanes()
                .find(|l| l.start_vertex().map(|x| x.id()) == Some(v))
                .map(|l| l.start_uv()),
            Carrier::OnFace(..) | Carrier::Beyond(..) | Carrier::OnCut(..) => None,
        });
        on.unwrap_or_else(|| {
            let range = ranges[k].unwrap_or_else(|| face.uv_box());
            face.surface().project(positions[h], range).0
        })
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

/// The carrier of a point at t of an edge: its vertex if the point lies within the tolerance of one of its vertices,
/// otherwise the interior of the edge.
fn on_edge(edge: EdgeRef<'_>, t: f64, p: Vec3) -> Carrier {
    edge.vertices()
        .find(|v| v.point().coincides(p, v.tolerance() + LINEAR_RESOLUTION))
        .map_or(Carrier::OnEdge(edge.id(), t), |v| Carrier::OnVertex(v.id()))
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
/// in the order of the dimensions and then by IDs.
///
/// # Cost
/// O(N log N) for the N objects of the participants and the pairs found; per two participants a query per object of
/// the one not in trees.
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
        match participants.extent(f) {
            Some(range) => face.surface().bounding_box(range),
            None => face.space_box(),
        }
        .expanded(LINEAR_RESOLUTION)
    };
    let trees_of = |p: &Participant| {
        [
            BoxTree::new(p.vertices.iter().map(|&v| vertex_box(v)).collect()),
            BoxTree::new(p.edges.iter().map(|&e| edge_box(e)).collect()),
            BoxTree::new(p.faces.iter().map(|&f| face_box(f)).collect()),
        ]
    };
    let mut trees: Vec<Option<[BoxTree; 3]>> = (0..list.len()).map(|_| None).collect();
    let mut pairs = Vec::new();
    for first in 0..list.len() {
        for second in first + 1..list.len() {
            let (small, large) = if list[second].faces.len() <= list[first].faces.len() {
                (second, first)
            } else {
                (first, second)
            };
            let [vt, et, ft] = &*trees[small].get_or_insert_with(|| trees_of(&list[small]));
            let (small_first, s) = (small < large, &list[small]);
            for &v in &list[large].vertices {
                let b = vertex_box(v);
                for i in vt.query(&b) {
                    let (a, c) = ordered(small_first, v, s.vertices[i]);
                    pairs.push(CandidatePair::VertexVertex(a, c));
                }
                pairs.extend(
                    et.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexEdge(v, s.edges[i])),
                );
                pairs.extend(
                    ft.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexFace(v, s.faces[i])),
                );
            }
            for &e in &list[large].edges {
                let b = edge_box(e);
                pairs.extend(
                    vt.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexEdge(s.vertices[i], e)),
                );
                for i in et.query(&b) {
                    let (a, c) = ordered(small_first, e, s.edges[i]);
                    pairs.push(CandidatePair::EdgeEdge(a, c));
                }
                pairs.extend(ft.query(&b).into_iter().map(|i| CandidatePair::EdgeFace(e, s.faces[i])));
            }
            for &f in &list[large].faces {
                let b = face_box(f);
                pairs.extend(
                    vt.query(&b)
                        .into_iter()
                        .map(|i| CandidatePair::VertexFace(s.vertices[i], f)),
                );
                pairs.extend(et.query(&b).into_iter().map(|i| CandidatePair::EdgeFace(s.edges[i], f)));
                for i in ft.query(&b) {
                    let (a, c) = ordered(small_first, f, s.faces[i]);
                    pairs.push(CandidatePair::FaceFace(a, c));
                }
            }
        }
    }
    // The pairs inside each participant that is not embedded: of objects that do not bound each other (a vertex and
    // an edge or face it does not lie on the rim of, an edge and a face it is no edge of), each pair once.
    for (k, p) in list.iter().enumerate().filter(|(_, p)| !p.embedded) {
        let [vt, et, ft] = &*trees[k].get_or_insert_with(|| trees_of(p));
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
    use pm_geometry::{Circle, Frame};
    use pm_naming::{Name, Token};
    use pm_numerics::sin_cos;
    use pm_topology::{BodyId, Direction};

    use super::*;
    use crate::OperationsWorld;
    use crate::arrangement::stamp::Stamping;
    use crate::arrangement::tests::imprinted;
    use crate::boolean::BoolOp;
    use crate::boolean_tests::{block, extruded};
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
        // Stamped, every face is split along its net; the faces outside the other two blocks bound the union, as two
        // booleans one after the other give it.
        let mut stamped = world.clone();
        Stamping::plan(&mut stamped, &participants, &table)
            .and_then(|s| s.imprint(&mut stamped))
            .expect("the nets are planar and close their rings");
        let mut united = world.clone();
        let first = united
            .boolean(bodies[0], &[bodies[1]], BoolOp::Unite)
            .expect("A with B");
        let second = united
            .boolean(first.bodies[0], &[bodies[2]], BoolOp::Unite)
            .expect("and with C");
        let union: f64 = {
            use pm_analysis::prelude::*;
            second
                .bodies
                .iter()
                .map(|&b| united.body(b).area(1e-9).expect("the area integrates"))
                .sum()
        };
        let area = outside_area(&stamped, &bodies);
        assert!((area - union).abs() < 1e-6 * union, "{area} against {union}");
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
        let mut stamped = world.clone();
        Stamping::plan(&mut stamped, &participants, &table)
            .and_then(|s| s.imprint(&mut stamped))
            .expect("the nets are planar and close their rings");
        let mut united = world.clone();
        let first = united
            .boolean(slab, &[column], BoolOp::Unite)
            .expect("the slab with the column");
        let second = united
            .boolean(first.bodies[0], &[wall], BoolOp::Unite)
            .expect("and with the wall");
        let union: f64 = {
            use pm_analysis::prelude::*;
            second
                .bodies
                .iter()
                .map(|&b| united.body(b).area(1e-9).expect("the area integrates"))
                .sum()
        };
        let area = outside_area(&stamped, &bodies);
        assert!((area - union).abs() < 1e-6 * union, "{area} against {union}");
    }

    /// A block of 2 × 2 × 1 and a column of radius 0.5 about (2, 1) from z = 0.5 to 1.5, half inside the block: its
    /// side crosses the top of the block in a half circle inside the top face and a half circle beyond its rim x = 2.
    /// The faces of both bodies and the top face of the block.
    fn top_and_column(world: &mut World) -> (Vec<Vec<FaceId>>, FaceId) {
        let a = block(world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 1.0));
        let b = crate::boolean_tests::column(world, 2, 2.0, 1.0, 0.5, 0.5, 1.0);
        let faces = world.faces_of_bodies(&[a, b]);
        let top = faces[0]
            .iter()
            .copied()
            .find(|&f| world.face(f).space_box().min.z > 0.5)
            .expect("the top of the block");
        (faces, top)
    }

    /// The specs of the participants of `faces`, embedded, with `continued` continued in the first.
    fn continuing(faces: Vec<Vec<FaceId>>, continued: &[FaceId]) -> Vec<crate::arrangement::ParticipantSpec> {
        let mut specs = specs(faces, &[true, true]);
        specs[0].continued = continued.to_vec();
        specs
    }

    #[test]
    fn a_continued_face_keeps_its_pieces_inside_and_adds_those_beyond_it() {
        // The special case against the general one: taking part with its loops, the top of the block has exactly the
        // pieces inside it that it has continued; continued, it has the half circle beyond its rim as well, split at
        // the seam of the column, whose edge meets the continuation of the top beyond the rim.
        let mut world = World::new();
        let (faces, top) = top_and_column(&mut world);
        let loops = Participants::new(&world, continuing(faces.clone(), &[]));
        let with_loops = Table::build(&world, &loops, Neighbours::Intersected).expect("in general position");
        let participants = Participants::new(&world, continuing(faces, &[top]));
        let range = participants.extent(top).expect("the top is continued");
        assert!(range.max.x > 2.5, "the range reaches beyond the column: {range:?}");
        let continued = Table::build(&world, &participants, Neighbours::Intersected).expect("in general position");
        let on_top = |t: &Table, placement: Placement| -> Vec<CutPiece> {
            t.pieces
                .iter()
                .filter(|p| p.faces[0] == top && p.placement[0] == placement)
                .cloned()
                .collect()
        };
        // The same pieces inside, their ends within the linear resolution: over the larger range the circle is traced whole
        // and split at the events, within the face it is found between them.
        let (inside, within) = (
            on_top(&continued, Placement::Inside),
            on_top(&with_loops, Placement::Inside),
        );
        assert_eq!(inside.len(), within.len());
        for (p, q) in inside.iter().zip(&within) {
            assert_eq!(
                (p.faces, &p.curve, p.ends, p.placement),
                (q.faces, &q.curve, q.ends, q.placement)
            );
            let at = |x: &CutPiece, t: f64| x.curve.eval(t);
            let ends_meet = at(p, p.t0).coincides(at(q, q.t0), LINEAR_RESOLUTION)
                && at(p, p.t1).coincides(at(q, q.t1), LINEAR_RESOLUTION);
            assert!(ends_meet, "{p:?} against {q:?}");
        }
        assert!(on_top(&with_loops, Placement::Beyond).is_empty());
        let beyond = on_top(&continued, Placement::Beyond);
        assert_eq!(
            beyond.len(),
            1,
            "the half circle beyond the rim, between the events of the rim"
        );
        assert_eq!(
            beyond[0].placement[1],
            Placement::Inside,
            "inside the side of the column"
        );
        let middle = beyond[0].curve.eval((beyond[0].t0 + beyond[0].t1) / 2.0);
        assert!(middle.x > 2.0 && (middle.z - 1.0).abs() < 1e-9, "{middle:?}");
    }

    #[test]
    fn the_edges_of_another_participant_meet_a_continued_face_beyond_its_loops_in_events() {
        // A post beside the block, apart from it: its four upright edges pierce the continuation of the top of the
        // block beyond its rim, events beyond the face, at which the four cuts of its sides with that continuation end.
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 1.0));
        let post = block(&mut world, 2, Vec3::new(2.3, 0.2, 0.5), Vec3::new(2.6, 0.4, 1.5));
        let faces = world.faces_of_bodies(&[a, post]);
        let top = faces[0]
            .iter()
            .copied()
            .find(|&f| world.face(f).space_box().min.z > 0.5)
            .expect("the top of the block");
        let with_loops = Table::build(
            &world,
            &Participants::new(&world, continuing(faces.clone(), &[])),
            Neighbours::Intersected,
        )
        .expect("apart");
        assert!(
            with_loops.events.is_empty() && with_loops.pieces.is_empty(),
            "apart, within the loops"
        );
        let table = Table::build(
            &world,
            &Participants::new(&world, continuing(faces, &[top])),
            Neighbours::Intersected,
        )
        .expect("apart");
        let beyond: Vec<usize> = (0..table.events.len())
            .filter(|&i| {
                table.events[i]
                    .on
                    .iter()
                    .any(|c| matches!(c, Carrier::Beyond(f, _) if *f == top))
            })
            .collect();
        assert_eq!(beyond.len(), 4, "an upright edge of the post each");
        assert_eq!(table.pieces.len(), 4, "a side of the post each");
        for piece in &table.pieces {
            assert_eq!(piece.placement, [Placement::Beyond, Placement::Inside]);
            let (s, e) = piece.ends.expect("between two edges of the post");
            assert!(beyond.contains(&s) && beyond.contains(&e));
        }
    }

    #[test]
    fn a_face_rerouted_along_the_edges_beyond_it_grows_over_the_cell_between() {
        // The half disc the column cuts out of the top of the block, rerouted along the half circle beyond the rim
        // instead of the piece of the rim between, becomes the whole disc of radius 0.5.
        use pm_analysis::prelude::*;
        let mut world = World::new();
        let (faces, top) = top_and_column(&mut world);
        let participants = Participants::new(&world, continuing(faces, &[top]));
        let table = Table::build(&world, &participants, Neighbours::Intersected).expect("in general position");
        let stamped = Stamping::plan(&mut world, &participants, &table)
            .and_then(|s| s.imprint(&mut world))
            .expect("the nets close");
        assert_eq!(stamped.beyond.len(), 1, "the half circle beyond the rim");
        let pieces: Vec<FaceId> = stamped
            .root
            .iter()
            .filter(|&(_, &r)| r == top)
            .map(|(&f, _)| f)
            .collect();
        let disc_area = std::f64::consts::PI * 0.25;
        let area = |w: &World, f: FaceId| {
            let body = w.face(f).body().id();
            w.body(body)
                .face_areas(1e-9)
                .expect("the faces integrate")
                .into_iter()
                .find(|&(g, _)| g == f)
                .map(|(_, a)| a)
                .expect("the face of the body")
        };
        let half = pieces
            .iter()
            .copied()
            .find(|&f| (area(&world, f) - disc_area / 2.0).abs() < 1e-6)
            .expect("the half disc");
        // Its lane on the rim x = 2, and the path beyond from the start of that lane to its end.
        let run = world
            .face(half)
            .lanes()
            .find(|l| matches!(l.edge().curve(), Curve::Line(_)))
            .expect("the piece of the rim");
        let (from, to) = (
            run.start_vertex().expect("open").id(),
            run.end_vertex().expect("open").id(),
        );
        let mut path = Vec::new();
        let mut at = from;
        while at != to {
            let next = stamped
                .beyond
                .iter()
                .map(|b| world.edge(b.edge))
                .find_map(|e| {
                    let (s, t) = (e.start()?.id(), e.end()?.id());
                    if path.iter().any(|&(x, _)| x == e.id()) {
                        None
                    } else if s == at {
                        Some((e.id(), Direction::Along, t))
                    } else if t == at {
                        Some((e.id(), Direction::Against, s))
                    } else {
                        None
                    }
                })
                .expect("the path beyond runs on");
            path.push((next.0, next.1));
            at = next.2;
        }
        let run = run.id();
        stamped.reroute(&mut world, half, [run, run], &path).expect("one loop");
        assert!((area(&world, half) - disc_area).abs() < 1e-6, "the whole disc");
        assert_eq!(world.face(half).loops().count(), 1);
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
        assert_eq!(touching_hints(faces, [None, None], (&positions, &carriers)), vec![0, 1]);
        let at_wall = Vec3::new(3.5, 1.0, 1.0);
        let faces = [world.face(top), world.face(wall_side)];
        assert!(touching_hints(faces, [None, None], (&[at_wall], &[vec![]])).is_empty());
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
                continued: Vec::new(),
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
    fn a_pair_of_objects_of_one_kind_puts_the_one_of_the_smaller_participant_first() {
        assert_eq!(ordered(false, 1, 2), (1, 2));
        assert_eq!(ordered(true, 1, 2), (2, 1));
    }
}
