//! The arrangement: participants, selections of faces of one world, meet each other. It finds all their incidences
//! once, imprints them, every participant on its own, and joins the participants along the pieces that survive. What
//! survives, it does not decide: that is the selection of the operation on top of it, which runs between stamping and
//! joining (the boolean's classes and its table of operations).
//!
//! | Phase | What | Module |
//! |---|---|---|
//! | 1 Candidates | pairs of vertices, edges and faces of two participants whose boxes meet | `table` |
//! | 2 Events | vertex–vertex to edge–face: points and sections of edges lying on another participant | `table` |
//! | 3 Cut curves | face–face: pieces that end at events; faces lying on each other | `table` |
//! | 4 Groups | all points once into groups, with position and tolerance | `table` |
//! | 5 Stamping | each participant on its own: vertices, split edges, cut edges, split faces | `stamp` |
//! | 6 Joining | after the selection: counterparts joined, fans at vertices separated, slits removed | `join` |
//!
//! Every answer belongs to exactly one pair of objects of two participants, or of one participant that is not embedded
//! (its faces may cut each other, [`ParticipantSpec::embedded`]), so the participants enter the phases only through the
//! question to which participant an object belongs ([`Participants::of_face`] and its siblings). The
//! boolean has two; with more, or with one that is not embedded, every cut piece is asked against the third faces it
//! may meet, so that three faces meeting at a point make an event there ([`table::Table::build`]).
//!
//! The building blocks below it (groups of points, splitting edges, imprinting a face) are in `imprint`, which knows
//! no operation.

pub(crate) mod join;
pub(crate) mod stamp;
pub(crate) mod table;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::IntersectionError;
use pm_naming::Name;
use std::collections::BTreeMap;

use pm_numerics::{Box2, Box3, Vec3, largest_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, FaceRef, VertexId, World};
use pm_trace::Module;

/// The index of a participant in its [`Participants`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct ParticipantId(pub(crate) usize);

/// What stamping (phase 5) does to a participant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Imprint {
    /// Its edges are split and its faces imprinted with the cut curves and with the edges of others lying on them.
    Faces,
    /// Only its edges are split, where events lie on them; its faces stay as they are, and no edge is stamped into
    /// them. For a participant whose faces the operation drops whatever they are: the solid tool of a sheet target in
    /// a boolean.
    EdgesOnly,
}

/// What the caller says of a participant; [`Participants::new`] adds its edges and vertices.
#[derive(Clone, Debug)]
pub(crate) struct ParticipantSpec {
    /// Its faces, in any order.
    pub(crate) faces: Vec<FaceId>,
    pub(crate) imprint: Imprint,
    /// Its faces meet each other only along their common edges and at their common vertices: the faces of a valid
    /// solid, or of a sheet that does not cut itself. Where false (the sheet of a blend, whose pieces cut each other),
    /// the pairs of its own faces, edges and vertices are asked too ([`table::Table::build`]). An embedded participant
    /// asks them as well and finds nothing more; the flag is the optimisation that skips them.
    pub(crate) embedded: bool,
    /// The faces of it that may be continued beyond their loops (an operation that lets a face grow up to what it
    /// meets, or cuts it back): each takes part with its surface over the range of [`Participants::new`], and a cut
    /// piece beyond it is kept as lying there ([`table::Placement::Beyond`]). Empty for the boolean.
    pub(crate) continued: Vec<FaceId>,
}

/// A selection of faces of the world that takes part in an arrangement, with the edges and vertices of those faces.
///
/// Invariant: `faces`, `edges` and `vertices` ascend without repetition, and `edges` and `vertices` are exactly those
/// of the faces. Established by [`Participants::new`].
#[derive(Clone, Debug)]
pub(crate) struct Participant {
    pub(crate) faces: Vec<FaceId>,
    pub(crate) edges: Vec<EdgeId>,
    pub(crate) vertices: Vec<VertexId>,
    pub(crate) imprint: Imprint,
    /// See [`ParticipantSpec::embedded`].
    pub(crate) embedded: bool,
    /// Per continued face ([`ParticipantSpec::continued`]) the range of its surface it takes part with.
    pub(crate) continued: BTreeMap<FaceId, Box2>,
}

/// The participants of one arrangement, indexed by [`ParticipantId`].
///
/// Invariant: there are at least two; no face, edge or vertex belongs to two of them. Established by
/// [`Participants::new`], which asserts it.
#[derive(Clone, Debug)]
pub(crate) struct Participants {
    pub(crate) list: Vec<Participant>,
}

impl Participants {
    /// The participants of `specs`, in that order, each with the edges and vertices of its faces.
    ///
    /// # Preconditions
    /// At least two specs; every face is live; faces of different specs share no edge and no vertex (e.g. they belong
    /// to different bodies). Asserted but for liveness.
    ///
    /// # Cost
    /// O(F log F) to sort the faces, edges and vertices of each participant, one pass over the edges and vertices of
    /// the faces, and one merge per two participants to assert that they are disjoint.
    pub(crate) fn new(world: &World, specs: Vec<ParticipantSpec>) -> Participants {
        assert!(
            specs.len() >= 2,
            "an arrangement has at least two participants, got {}",
            specs.len()
        );
        let mut continued_faces: Vec<Vec<FaceId>> = Vec::with_capacity(specs.len());
        let mut list: Vec<Participant> = specs
            .into_iter()
            .map(
                |ParticipantSpec {
                     mut faces,
                     imprint,
                     embedded,
                     continued,
                 }| {
                    faces.sort_unstable();
                    faces.dedup();
                    let (mut edges, mut vertices) = world.edges_and_vertices(&faces);
                    edges.sort_unstable();
                    vertices.sort_unstable();
                    assert!(
                        continued.iter().all(|f| faces.binary_search(f).is_ok()),
                        "a continued face is a face of its participant"
                    );
                    continued_faces.push(continued);
                    Participant {
                        faces,
                        edges,
                        vertices,
                        imprint,
                        embedded,
                        continued: BTreeMap::new(),
                    }
                },
            )
            .collect();
        // The boxes of the participants, only where a face is continued: a box of a face costs its evaluation.
        let any_continued = continued_faces.iter().any(|c| !c.is_empty());
        let boxes: Vec<Box3> = list
            .iter()
            .map(|p| {
                p.faces
                    .iter()
                    .filter(|_| any_continued)
                    .fold(Box3::empty(), |b, &f| b.union(&world.face(f).space_box()))
            })
            .collect();
        for k in (0..list.len()).filter(|&k| !continued_faces[k].is_empty()) {
            let others = boxes
                .iter()
                .enumerate()
                .filter(|&(j, _)| j != k)
                .fold(Box3::empty(), |b, (_, o)| b.union(o));
            list[k].continued = continued_faces[k]
                .iter()
                .map(|&f| (f, continued_range(world.face(f), &others)))
                .collect();
        }
        for (i, a) in list.iter().enumerate() {
            for b in &list[i + 1..] {
                assert!(
                    disjoint(&a.faces, &b.faces) && disjoint(&a.edges, &b.edges) && disjoint(&a.vertices, &b.vertices),
                    "the participants of an arrangement share no face, edge or vertex"
                );
            }
        }
        Participants { list }
    }

    /// The range a face takes part with: its range grown beyond its loops if it is continued, else empty (it takes part
    /// with its loops).
    ///
    /// # Cost
    /// A binary search and a lookup per participant.
    pub(crate) fn extent(&self, face: FaceId) -> Option<Box2> {
        let p = self.of_face(face)?;
        self.list[p.0].continued.get(&face).copied()
    }

    /// The participant of a face, empty for a face of none.
    ///
    /// # Cost
    /// A binary search per participant.
    pub(crate) fn of_face(&self, face: FaceId) -> Option<ParticipantId> {
        self.find(|p| p.faces.binary_search(&face).is_ok())
    }

    /// The participant of an edge, empty for an edge of none.
    ///
    /// # Cost
    /// A binary search per participant.
    pub(crate) fn of_edge(&self, edge: EdgeId) -> Option<ParticipantId> {
        self.find(|p| p.edges.binary_search(&edge).is_ok())
    }

    /// The participant of a vertex, empty for a vertex of none.
    ///
    /// # Cost
    /// A binary search per participant.
    pub(crate) fn of_vertex(&self, vertex: VertexId) -> Option<ParticipantId> {
        self.find(|p| p.vertices.binary_search(&vertex).is_ok())
    }

    /// The first participant for which `holds` is true.
    fn find(&self, holds: impl Fn(&Participant) -> bool) -> Option<ParticipantId> {
        self.list.iter().position(holds).map(ParticipantId)
    }
}

impl std::ops::Index<ParticipantId> for Participants {
    type Output = Participant;

    fn index(&self, id: ParticipantId) -> &Participant {
        &self.list[id.0]
    }
}

/// The range of the surface of a continued face (the rule for every caller): its range in the parameter plane grown
/// on every side by the parameter length that covers, in space, the farthest corner of `others` (the box of the faces
/// of the other participants) from the box of the face ([`Surface::grown_range`]): so far that the surface over it
/// reaches whatever of the other participants it can meet. Nothing is grown for an empty `others`. One range per face,
/// from the other participants as a whole, so that every partner sees the surface over the same range.
///
/// # Cost
/// Eight distances of a point from a box, and [`Surface::grown_range`].
pub(crate) fn continued_range(face: FaceRef<'_>, others: &Box3) -> Box2 {
    if others.is_empty() {
        return face.uv_box();
    }
    let own = face.space_box();
    let reach = largest_exact(
        others.corners().iter().map(|&c| own.distance_to(c)),
        0.0,
        "distances of the corners of a box, the farthest of which the range has to reach; a tie changes nothing",
    );
    face.surface().grown_range(face.uv_box(), reach)
}

/// True if the ascending lists `a` and `b` have no element in common.
///
/// # Cost
/// O(|a| + |b|), no allocation.
fn disjoint<T: Ord>(a: &[T], b: &[T]) -> bool {
    let (mut i, mut j) = (0, 0);
    while i < a.len() && j < b.len() {
        match a[i].cmp(&b[j]) {
            std::cmp::Ordering::Less => i += 1,
            std::cmp::Ordering::Greater => j += 1,
            std::cmp::Ordering::Equal => return false,
        }
    }
    true
}

/// A pair of objects of two participants of an arrangement whose boxes, each grown by its tolerance, meet, or of one
/// participant that is not embedded and that do not bound each other. Ordered by kind in the order of the dimensions
/// and then by IDs. Of two objects of the same kind the one of the participant with the smaller index comes first (in
/// a boolean, the target's), of one participant the smaller ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum CandidatePair {
    /// A vertex of one participant and one of another, the smaller participant's first (in a boolean, the target's).
    VertexVertex(VertexId, VertexId),
    /// A vertex of one participant and an edge of another.
    VertexEdge(VertexId, EdgeId),
    /// An edge of one participant and one of another, the smaller participant's first (in a boolean, the target's).
    EdgeEdge(EdgeId, EdgeId),
    /// A vertex of one participant and a face of another.
    VertexFace(VertexId, FaceId),
    /// An edge of one participant and a face of another.
    EdgeFace(EdgeId, FaceId),
    /// A face of one participant and one of another, the smaller participant's first (in a boolean, the target's).
    FaceFace(FaceId, FaceId),
    /// A cut piece of the two faces against a third face (phase 3b of the table).
    CutFace([FaceId; 2], FaceId),
}

impl CandidatePair {
    /// The names of the two or three objects of the pair in `world`, in the order of the pair: what a failure of the
    /// question of the pair names. Empty for an object that has no name yet or does not live in `world`.
    ///
    /// # Parameters
    /// - `world`: the world the pair was asked in.
    ///
    /// # Returns
    /// One entry per object of the pair: two, or three for [`CandidatePair::CutFace`].
    ///
    /// # Cost
    /// A lookup per object.
    ///
    /// # Examples
    /// ```
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::CandidatePair;
    /// use pm_topology::World;
    ///
    /// // A named vertex and one without a name, e.g. one a running operation made.
    /// let mut world = World::new();
    /// let name = Name::numbered(None, Token::Point, 1);
    /// let named = world.add_vertex(Vec3::ZERO, None, Some(name.clone()));
    /// let new = world.add_vertex(Vec3::X, None, None);
    /// assert_eq!(CandidatePair::VertexVertex(named, new).names(&world), vec![Some(name), None]);
    /// ```
    pub fn names(&self, world: &World) -> Vec<Option<Name>> {
        match *self {
            CandidatePair::VertexVertex(a, b) => vec![world.vertex_name(a), world.vertex_name(b)],
            CandidatePair::VertexEdge(v, e) => vec![world.vertex_name(v), world.edge_name(e)],
            CandidatePair::EdgeEdge(a, b) => vec![world.edge_name(a), world.edge_name(b)],
            CandidatePair::VertexFace(v, f) => vec![world.vertex_name(v), world.face_name(f)],
            CandidatePair::EdgeFace(e, f) => vec![world.edge_name(e), world.face_name(f)],
            CandidatePair::FaceFace(a, b) => vec![world.face_name(a), world.face_name(b)],
            CandidatePair::CutFace([a, b], c) => vec![world.face_name(a), world.face_name(b), world.face_name(c)],
        }
    }
}

/// Why an arrangement failed. All are failures, not bugs: they depend on the model. The operation on top of it maps
/// them onto its own errors.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum ArrangementError {
    /// The question of a pair failed: it does not converge, two surfaces lie on each other without edges at the rim,
    /// they touch along an unknown curve, or the pair needs a curve the geometry does not have yet.
    IntersectionFailed(CandidatePair, IntersectionError),
    /// A group of points at this position would need this tolerance, above `MAX_LOCAL_TOL`.
    ToleranceExceeded(Vec3, f64),
    /// Two vertices of the same participant fall into one group: a detail below the minimum size.
    BelowMinimumSize(VertexId, VertexId),
    /// A ring edge that another participant cuts has a curve that does not repeat over its range
    /// ([`pm_topology::EdgeRef::repeats_over_range`]): a seam at the start of its range, across which its pieces
    /// cannot run.
    SeamedRing(EdgeId),
    /// The edges stamped into the piece of this face bound nothing that can be inserted
    /// ([`crate::imprint::NoRing`]): the piece has no area, so that nothing is inside or outside it. Edges that end
    /// inside a piece apart from each other and from its loops are no such failure, they are slits.
    NoRing(FaceId),
    /// A face rerouted along a path passes a vertex twice in a loop ([`stamp::Stamped::reroute`]).
    #[cfg_attr(
        not(test),
        expect(
            dead_code,
            reason = "made by the rerouting, whose first caller is the sewing of a blend, stage 3"
        )
    )]
    PinchedLoop(FaceId),
    /// After joining, a vertex still has more than one fan of faces once separated: fans joined by a closed edge, one
    /// shell pinched there. The edges at the vertices it was separated into.
    NotManifold(Vec<EdgeId>),
}

/// Raises [`BugKind::Inconsistent`] from the arrangement or an operation on it: two of its answers about the `objects`
/// contradict each other.
#[cold]
#[track_caller]
pub(crate) fn inconsistent(objects: Vec<Name>, detail: String) -> ! {
    Bug::raise(BugKind::Inconsistent, Module::Operations, objects, detail)
}

/// The names of `faces`, e.g. the objects of a bug; faces always have one.
pub(crate) fn face_names(world: &World, faces: impl IntoIterator<Item = FaceId>) -> Vec<Name> {
    faces.into_iter().map(|f| world.face(f).name().clone()).collect()
}

/// The names of the faces at `edge`, e.g. the objects of a bug about an edge, which may have no name yet.
pub(crate) fn names_at(world: &World, edge: EdgeId) -> Vec<Name> {
    face_names(world, world.edge(edge).faces().map(|f| f.id()))
}

#[cfg(test)]
mod tests {
    use pm_topology::BodyId;

    use super::*;
    use crate::boolean_tests::block;

    /// The specs of participants of the faces `faces`, one list per participant, all imprinted.
    pub(super) fn imprinted(faces: Vec<Vec<FaceId>>) -> Vec<ParticipantSpec> {
        faces
            .into_iter()
            .map(|faces| ParticipantSpec {
                faces,
                imprint: Imprint::Faces,
                embedded: true,
                continued: Vec::new(),
            })
            .collect()
    }

    /// Two blocks apart and the participants made of their faces.
    fn two_blocks() -> (World, [BodyId; 2], Participants) {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let b = block(&mut world, 2, Vec3::new(3.0, 0.0, 0.0), Vec3::new(4.0, 1.0, 1.0));
        let participants = Participants::new(&world, imprinted(world.faces_of_bodies(&[a, b])));
        (world, [a, b], participants)
    }

    #[test]
    fn a_participant_holds_the_faces_edges_and_vertices_of_its_body() {
        let (world, bodies, participants) = two_blocks();
        assert_eq!(participants.list.len(), 2);
        for (k, &body) in bodies.iter().enumerate() {
            let mut faces: Vec<FaceId> = world.faces_of_bodies(&[body]).remove(0);
            faces.sort_unstable();
            let (mut edges, mut vertices) = world.edges_and_vertices(&faces);
            edges.sort_unstable();
            vertices.sort_unstable();
            let p = &participants[ParticipantId(k)];
            assert_eq!((p.faces.len(), p.edges.len(), p.vertices.len()), (6, 12, 8), "a block");
            assert_eq!((&p.faces, &p.edges, &p.vertices), (&faces, &edges, &vertices));
            let id = Some(ParticipantId(k));
            assert!(faces.iter().all(|&f| participants.of_face(f) == id));
            assert!(edges.iter().all(|&e| participants.of_edge(e) == id));
            assert!(vertices.iter().all(|&v| participants.of_vertex(v) == id));
        }
    }

    #[test]
    fn an_object_of_no_participant_has_none() {
        let (mut world, _, participants) = two_blocks();
        let c = block(&mut world, 3, Vec3::new(6.0, 0.0, 0.0), Vec3::new(7.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[c]).remove(0);
        let (edges, vertices) = world.edges_and_vertices(&faces);
        assert!(faces.iter().all(|&f| participants.of_face(f).is_none()));
        assert!(edges.iter().all(|&e| participants.of_edge(e).is_none()));
        assert!(vertices.iter().all(|&v| participants.of_vertex(v).is_none()));
    }

    #[test]
    #[should_panic(expected = "share no face, edge or vertex")]
    fn participants_that_share_a_face_are_a_bug() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[a]).remove(0);
        Participants::new(&world, imprinted(vec![faces.clone(), faces[..1].to_vec()]));
    }

    #[test]
    #[should_panic(expected = "share no face, edge or vertex")]
    fn participants_whose_faces_share_an_edge_are_a_bug() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        let faces = world.faces_of_bodies(&[a]).remove(0);
        Participants::new(&world, imprinted(vec![faces[..1].to_vec(), faces[1..].to_vec()]));
    }

    #[test]
    #[should_panic(expected = "at least two participants")]
    fn a_single_participant_is_a_bug() {
        let mut world = World::new();
        let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        Participants::new(&world, imprinted(world.faces_of_bodies(&[a])));
    }

    #[test]
    fn ascending_lists_are_disjoint_without_a_common_element() {
        assert!(disjoint(&[1, 3, 5], &[2, 4, 6]));
        assert!(disjoint::<u32>(&[], &[1]));
        assert!(!disjoint(&[1, 3, 5], &[0, 5]));
        assert!(!disjoint(&[2], &[2]));
    }
}
