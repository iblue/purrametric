//! Where a body touches or passes through itself without being joined there ([`SelfContact`]).
//!
//! The topology of a body says where its objects meet: a vertex bounds its edges, an edge its faces. Everywhere else
//! they are apart. A construction that overlooks a place where its result reaches another part of the body leaves a
//! body whose topology is whole and whose shape is wrong, which neither a check of the topology nor a check of one
//! object sees.
//!
//! The questions go up the dimensions, as between two bodies: vertex and vertex, vertex and edge, vertex and face,
//! edge and edge, edge and face, face and face. A meeting belongs to the lowest dimension that has it, so a place where
//! two objects are joined, at a vertex or along an edge they share, answers none of them. Which pairs are asked follows
//! from the faces: what two faces bound can meet only where the faces are not proven apart
//! ([`EnclosedFace::is_apart_from`]).
//!
//! What two loops of one face do to each other in it is asked elsewhere, lane against lane. Here two objects on the
//! boundary of a common face meet only where the loops cross at a vertex, which that question leaves to the vertex.

use std::collections::BTreeSet;

use pm_geometric_algorithms::{CurveOverlap, GeometricAlgorithmsSurface, Hints, IntersectionError};
use pm_geometry::{CurveEval, Surface};
use pm_numerics::{Box3, BoxTree, Comparison, LINEAR_RESOLUTION, Vec3};
use pm_oriented_geometry::{OrientedEdgeRef, OrientedFaceRef};
use pm_topology::{BodyRef, EdgeId, EdgeRef, FaceId, FaceRef, VertexId, VertexRef, World};
use pm_trace::{Module, map_slots};

use crate::enclosed_face::EnclosedFace;
use crate::lower::departs_from_shared_vertex;
use crate::swept_face;
use crate::{FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef, FaceAlgorithmsVertexRef};

/// A place where a body meets itself although its topology does not join it there.
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SelfContact {
    /// Two vertices without a common face lie at one place, within the sum of their tolerances.
    Vertices([VertexId; 2]),
    /// A vertex lies in the interior of an edge it does not bound: one without a common face, or one of a common face
    /// whose loops cross there.
    VertexOnEdge(VertexId, EdgeId),
    /// A vertex lies inside a face.
    VertexInFace(VertexId, FaceId),
    /// Two edges without a common face cross, touch or run along each other in the interior of both, at the point.
    Edges([EdgeId; 2], Vec3),
    /// An edge pierces, touches or runs inside a face it does not bound, at the point.
    EdgeInFace(EdgeId, FaceId, Vec3),
    /// Two faces without a common edge or vertex meet along a curve.
    Faces([FaceId; 2]),
    /// An edge touches, crosses or runs along itself, at the point.
    EdgeWithItself(EdgeId, Vec3),
    /// A face on a sweep surface, or on an offset surface on a sweep by a screw, touches or runs through itself.
    FaceWithItself(FaceId),
    /// Whether two edges meet is not decided.
    EdgesUndecided([EdgeId; 2], IntersectionError),
    /// Whether an edge meets a face is not decided.
    EdgeInFaceUndecided(EdgeId, FaceId, IntersectionError),
    /// Whether two faces meet is not decided.
    FacesUndecided([FaceId; 2], IntersectionError),
    /// Whether an edge meets itself is not decided.
    EdgeWithItselfUndecided(EdgeId, IntersectionError),
    /// Whether a face meets itself is not decided.
    FaceWithItselfUndecided(FaceId, IntersectionError),
}

impl SelfContact {
    /// Whether it is not decided that the two objects meet.
    ///
    /// # Returns
    /// True for the failure of an intersection, false for a place where the two were found to meet.
    ///
    /// # Cost
    /// O(1).
    pub fn is_undecided(&self) -> bool {
        match self {
            SelfContact::Vertices(_)
            | SelfContact::VertexOnEdge(..)
            | SelfContact::VertexInFace(..)
            | SelfContact::Edges(..)
            | SelfContact::EdgeInFace(..)
            | SelfContact::Faces(_)
            | SelfContact::EdgeWithItself(..)
            | SelfContact::FaceWithItself(..) => false,
            SelfContact::EdgesUndecided(..)
            | SelfContact::EdgeInFaceUndecided(..)
            | SelfContact::FacesUndecided(..)
            | SelfContact::EdgeWithItselfUndecided(..)
            | SelfContact::FaceWithItselfUndecided(..) => true,
        }
    }
}

/// A pair of objects of the body whose boxes meet and that the topology does not join, or one object against itself.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Question {
    /// Two vertices, the first with the smaller ID.
    Vertices(VertexId, VertexId),
    /// A vertex and an edge it does not bound.
    VertexOnEdge(VertexId, EdgeId),
    /// A vertex and a face it is no corner of.
    VertexInFace(VertexId, FaceId),
    /// Two edges without a common face, the first with the smaller ID.
    Edges(EdgeId, EdgeId),
    /// A face and an edge that does not bound it, the face first: the questions of one face follow each other.
    EdgeInFace(FaceId, EdgeId),
    /// Two faces without a common edge or vertex, the first with the smaller ID.
    Faces(FaceId, FaceId),
    /// An edge against itself: one without a closed form, which could not meet itself.
    EdgeWithItself(EdgeId),
    /// A face against itself: one on a sweep surface or an offset surface.
    FaceWithItself(FaceId),
}

/// See [`crate::FaceAlgorithmsBodyRef::self_contacts_of`].
pub(crate) fn self_contacts(body: BodyRef<'_>, asked: &BTreeSet<FaceId>) -> Vec<SelfContact> {
    let world = body.world();
    let questions = questions(body, asked);
    // The edges asked against one face are asked together, on one enclosure of it.
    let one_face = |a: &Question, b: &Question| match (a, b) {
        (Question::EdgeInFace(f, _), Question::EdgeInFace(g, _)) => f == g,
        _ => false,
    };
    let groups: Vec<&[Question]> = questions.chunk_by(one_face).collect();
    let mut found: Vec<SelfContact> = map_slots(Module::FaceAlgorithms, &groups, |&group| {
        let mut enclosed = None;
        let found = group.iter().filter_map(|&question| ask(world, question, &mut enclosed));
        found.collect::<Vec<SelfContact>>()
    })
    .into_iter()
    .flatten()
    .collect();
    // The intersection of two faces that meet along their edges fails, since it is told of no place on them: the
    // contact of the edges says more, and the failure nothing besides.
    if !found.iter().all(SelfContact::is_undecided) {
        found.retain(|contact| !contact.is_undecided());
    }
    found
}

/// The boundary of a face with the boxes that say what of it can meet another face.
///
/// Invariant: every list ascends by ID and holds each object once; a tree holds the boxes of the list of its name in
/// the order of that list. Established by [`Boundary::of`].
struct Boundary<'w> {
    /// The box of the face, grown by the tolerance of its edges and the linear resolution.
    space: Box3,
    /// Its edges.
    edges: Vec<EdgeRef<'w>>,
    /// The boxes of the curves of its edges, grown by their tolerance and the linear resolution.
    edge_boxes: BoxTree,
    /// Its vertices.
    vertices: Vec<VertexRef<'w>>,
    /// The boxes of its vertices, grown alike.
    vertex_boxes: BoxTree,
}

impl<'w> Boundary<'w> {
    /// The boundary of `face`.
    ///
    /// # Cost
    /// A box per edge, O(lanes · log lanes) for the order and the trees.
    fn of(face: FaceRef<'w>) -> Boundary<'w> {
        let mut edges: Vec<EdgeRef<'w>> = face.lanes().map(|l| l.edge()).collect();
        edges.sort_by_key(|e| e.id());
        edges.dedup_by_key(|e| e.id());
        let mut vertices: Vec<VertexRef<'w>> = edges.iter().flat_map(|e| e.vertices()).collect();
        vertices.sort_by_key(|v| v.id());
        vertices.dedup_by_key(|v| v.id());
        let along = |e: &EdgeRef<'_>| {
            let space = e.curve().bounding_box(e.t0(), e.t1());
            space.expanded(e.tolerance() + LINEAR_RESOLUTION)
        };
        let around = |v: &VertexRef<'_>| Box3::new(v.point(), v.point()).expanded(v.tolerance() + LINEAR_RESOLUTION);
        Boundary {
            space: face
                .space_box()
                .expanded(face.largest_edge_tolerance() + LINEAR_RESOLUTION),
            edge_boxes: BoxTree::new(edges.iter().map(along).collect()),
            edges,
            vertex_boxes: BoxTree::new(vertices.iter().map(around).collect()),
            vertices,
        }
    }

    /// The edges whose boxes meet `region`, each with its box, ascending by ID.
    ///
    /// # Cost
    /// O(log edges + k log k) for the k edges found.
    fn edges_in(&self, region: &Box3) -> impl Iterator<Item = (EdgeRef<'w>, &Box3)> {
        let found = self.edge_boxes.query(region).into_iter();
        found.map(|i| (self.edges[i], self.edge_boxes.bounds_of(i)))
    }

    /// The vertices whose boxes meet `region`, each with its box, ascending by ID.
    ///
    /// # Cost
    /// O(log vertices + k log k) for the k vertices found.
    fn vertices_in(&self, region: &Box3) -> impl Iterator<Item = (VertexRef<'w>, &Box3)> {
        let found = self.vertex_boxes.query(region).into_iter();
        found.map(|i| (self.vertices[i], self.vertex_boxes.bounds_of(i)))
    }

    /// Whether the boundary has the edge `edge`.
    fn has_edge(&self, edge: EdgeId) -> bool {
        self.edges.binary_search_by_key(&edge, |e| e.id()).is_ok()
    }

    /// Whether the boundary has the vertex `vertex`.
    fn has_vertex(&self, vertex: VertexId) -> bool {
        self.vertices.binary_search_by_key(&vertex, |v| v.id()).is_ok()
    }

    /// Whether the two boundaries share a vertex or an edge.
    ///
    /// # Cost
    /// O(k log n) for the k objects of the smaller boundary and the n of the larger.
    fn is_joined_to(&self, other: &Boundary<'_>) -> bool {
        let (few, many) = if self.edges.len() <= other.edges.len() {
            (self, other)
        } else {
            (other, self)
        };
        few.edges.iter().any(|e| many.has_edge(e.id())) || few.vertices.iter().any(|v| many.has_vertex(v.id()))
    }
}

/// The questions of the pairs of faces of `body` of which at least one is in `asked`, each once and in the order of
/// [`Question`]. A pair of objects is asked only if no face of the one is proven apart from a face of the other, since
/// each lies on all of its faces.
///
/// # Cost
/// A box per face, edge and vertex, the trees over them and [`EnclosedFace::is_apart_from`] per pair
/// of faces whose boxes meet, in parallel over the faces. A pair of a free-form face and an analytic one is asked at
/// the free-form one, whose enclosure costs the most and is kept for all of its pairs. Then the pairs of the boundaries
/// of the faces that are not apart, by their boxes.
fn questions(body: BodyRef<'_>, asked: &BTreeSet<FaceId>) -> Vec<Question> {
    let faces: Vec<FaceRef<'_>> = body.faces().collect();
    let boundaries: Vec<Boundary<'_>> = faces.iter().map(|&f| Boundary::of(f)).collect();
    let tree = BoxTree::new(boundaries.iter().map(|b| b.space).collect());
    // The pairs whose boxes meet, each with whether the two are joined, at the face whose enclosure serves the whole
    // list.
    let mut near: Vec<Vec<(usize, bool)>> = vec![Vec::new(); faces.len()];
    for (i, boundary) in boundaries.iter().enumerate() {
        for k in tree.query(&boundary.space) {
            if k > i && (asked.contains(&faces[i].id()) || asked.contains(&faces[k].id())) {
                let keeps = !faces[i].surface().is_analytic() || faces[k].surface().is_analytic();
                let (kept, other) = if keeps { (i, k) } else { (k, i) };
                near[kept].push((other, boundary.is_joined_to(&boundaries[k])));
            }
        }
    }
    let lists: Vec<usize> = (0..faces.len()).filter(|&i| !near[i].is_empty()).collect();
    let proven = map_slots(Module::FaceAlgorithms, &lists, |&i| {
        let mut kept = EnclosedFace::new(faces[i]);
        near[i]
            .iter()
            .map(|&(k, joined)| !joined && kept.is_apart_from(&mut EnclosedFace::new(faces[k])))
            .collect::<Vec<bool>>()
    });
    // Pairs of faces whose boxes meet and that are proven apart; every other pair of `near` is open.
    let mut apart: BTreeSet<[FaceId; 2]> = BTreeSet::new();
    let mut open: Vec<[usize; 2]> = Vec::new();
    let mut questions = BTreeSet::new();
    for (&i, proven) in lists.iter().zip(proven) {
        for (&(k, joined), is_apart) in near[i].iter().zip(proven) {
            let [a, b] = ordered(faces[i].id(), faces[k].id());
            if is_apart {
                apart.insert([a, b]);
                continue;
            }
            if !joined {
                questions.insert(Question::Faces(a, b));
            }
            open.push([i, k]);
        }
    }
    // The loops of one face: a vertex of one on an edge of another. In a solid the pairs of the faces beside have it as
    // well, in a sheet of one face nothing else does.
    for (boundary, face) in boundaries
        .iter()
        .zip(&faces)
        .filter(|(_, face)| asked.contains(&face.id()))
    {
        if matches!(face.surface(), Surface::Sweep(_) | Surface::Offset(_)) {
            questions.insert(Question::FaceWithItself(face.id()));
        }
        let curved = boundary.edges.iter().filter(|e| !e.curve().is_analytic());
        questions.extend(curved.map(|e| Question::EdgeWithItself(e.id())));
        for (i, v) in boundary.vertices.iter().enumerate() {
            for (e, _) in boundary.edges_in(boundary.vertex_boxes.bounds_of(i)) {
                if e.vertices().all(|end| end.id() != v.id()) {
                    questions.insert(Question::VertexOnEdge(v.id(), e.id()));
                }
            }
        }
    }
    let faces_of = |e: EdgeRef<'_>| e.lanes().map(|l| l.face().id()).collect::<Vec<_>>();
    let may_meet = |of: &[FaceId], other: &[FaceId]| {
        of.iter()
            .all(|&f| other.iter().all(|&g| f == g || !apart.contains(&ordered(f, g))))
    };
    for [i, k] in open {
        for (one, other) in [(i, k), (k, i)] {
            let (a, b) = (&boundaries[one], &boundaries[other]);
            let face = faces[other].id();
            for (v, at) in a.vertices_in(&b.space) {
                if b.has_vertex(v.id()) {
                    continue;
                }
                questions.insert(Question::VertexInFace(v.id(), face));
                for (e, _) in b.edges_in(at) {
                    questions.insert(Question::VertexOnEdge(v.id(), e.id()));
                }
                for (w, _) in b.vertices_in(at) {
                    if !a.has_vertex(w.id()) {
                        let (v, w) = if v.id() < w.id() { (v, w) } else { (w, v) };
                        questions.insert(Question::Vertices(v.id(), w.id()));
                    }
                }
            }
            for (e, along) in a.edges_in(&b.space) {
                if b.has_edge(e.id()) {
                    continue;
                }
                let of = faces_of(e);
                if may_meet(&of, &[face]) {
                    questions.insert(Question::EdgeInFace(face, e.id()));
                }
                for (g, _) in b.edges_in(along) {
                    if e.id() >= g.id() {
                        continue;
                    }
                    let beside = faces_of(g);
                    if !of.iter().any(|f| beside.contains(f)) && may_meet(&of, &beside) {
                        questions.insert(Question::Edges(e.id(), g.id()));
                    }
                }
            }
        }
    }
    questions.into_iter().collect()
}

/// `a` and `b`, ascending.
fn ordered(a: FaceId, b: FaceId) -> [FaceId; 2] {
    if a < b { [a, b] } else { [b, a] }
}

/// The answer to one question: the contact, or none where the two do not meet. `enclosed` keeps the face of a question
/// of an edge and a face for the next one.
///
/// # Preconditions
/// Where `enclosed` holds a face it is that of the question.
///
/// # Cost
/// A projection for a vertex, an intersection for the others.
fn ask<'w>(world: &'w World, question: Question, enclosed: &mut Option<EnclosedFace<'w>>) -> Option<SelfContact> {
    match question {
        Question::Vertices(v, w) => {
            let (a, b) = (world.vertex(v), world.vertex(w));
            (a.point().coincides(b.point(), a.tolerance() + b.tolerance()) && common_faces(a, faces_at(b)).is_empty())
                .then_some(SelfContact::Vertices([v, w]))
        }
        Question::VertexOnEdge(v, e) => {
            let (vertex, edge) = (world.vertex(v), world.edge(e));
            let t = vertex.on_edge(edge)?;
            let common = common_faces(vertex, edge.lanes().map(|l| l.face()).collect());
            (common.is_empty() || common.into_iter().any(|face| loops_cross_at(vertex, edge, t, face)))
                .then_some(SelfContact::VertexOnEdge(v, e))
        }
        Question::VertexInFace(v, f) => world
            .vertex(v)
            .on_face(world.face(f))
            .map(|_| SelfContact::VertexInFace(v, f)),
        Question::Edges(a, b) => {
            let (one, other) = (world.edge(a), world.edge(b));
            if one.crosses_only_at_shared_vertex(other) {
                return None;
            }
            match one.intersect_edge(other) {
                Ok(met) => {
                    let along = met.overlaps.iter().find(|o| !one.leaves_shared_vertex_along(other, o));
                    let at = met.points.first().map(|p| p.position);
                    at.or_else(|| along.map(|o| one.curve().eval((o.t0 + o.t1) / 2.0)))
                        .map(|at| SelfContact::Edges([a, b], at))
                }
                Err(why) => Some(SelfContact::EdgesUndecided([a, b], why)),
            }
        }
        Question::EdgeInFace(f, e) => {
            let edge = world.edge(e);
            let face = enclosed.get_or_insert_with(|| EnclosedFace::new(world.face(f)));
            match edge.intersect_face_beyond_shared_vertices(face) {
                Ok(met) => {
                    // A piece along a lane of the face belongs to the question of the two edges.
                    let inside = met.sections.iter().find(|s| s.along.is_none());
                    let at = met.points.first().map(|p| p.position);
                    at.or_else(|| inside.map(|s| edge.curve().eval((s.t0 + s.t1) / 2.0)))
                        .map(|at| SelfContact::EdgeInFace(e, f, at))
                }
                Err(why) => Some(SelfContact::EdgeInFaceUndecided(e, f, why)),
            }
        }
        Question::Faces(a, b) => match world.face(a).intersect(world.face(b), &Hints::default()) {
            Ok(met) => (!met.pieces.is_empty()).then_some(SelfContact::Faces([a, b])),
            Err(why) => Some(SelfContact::FacesUndecided([a, b], why)),
        },
        Question::EdgeWithItself(e) => {
            let edge = world.edge(e);
            match edge.self_crossings() {
                Ok(met) => {
                    let along = met.overlaps.first().map(|o| edge.curve().eval((o.t0 + o.t1) / 2.0));
                    let at = met.points.first().map(|p| p.position).or(along);
                    at.map(|at| SelfContact::EdgeWithItself(e, at))
                }
                Err(why) => Some(SelfContact::EdgeWithItselfUndecided(e, why)),
            }
        }
        Question::FaceWithItself(f) => match swept_face::meets_itself(world.face(f)) {
            Ok(meets) => meets.then_some(SelfContact::FaceWithItself(f)),
            Err(why) => Some(SelfContact::FaceWithItselfUndecided(f, why)),
        },
    }
}

/// The faces at `vertex`, some more than once.
fn faces_at<'w>(vertex: VertexRef<'w>) -> Vec<FaceRef<'w>> {
    vertex.edges().flat_map(|e| e.lanes()).map(|l| l.face()).collect()
}

/// The faces of `others` that `vertex` is a corner of.
fn common_faces<'w>(vertex: VertexRef<'w>, others: Vec<FaceRef<'w>>) -> Vec<FaceRef<'w>> {
    let own: BTreeSet<FaceId> = faces_at(vertex).iter().map(|f| f.id()).collect();
    others.into_iter().filter(|f| own.contains(&f.id())).collect()
}

/// Whether the loops of `face` cross at `vertex`, which lies on `edge` at the parameter `t`, both of its boundary: of
/// the edges of the face at the vertex one leaves it to the left of `edge` and one to the right. An edge that departs
/// from `edge` over its length by no more than the tolerance within which the vertex lies on it, that of the vertex and
/// of `edge` together, takes no side, so a loop that only touches the other, lies on it up to the vertex or runs back
/// to its end within that tolerance does not cross it.
///
/// # Cost
/// A tangent of `edge`, a normal of the face and a tangent per edge at the vertex.
fn loops_cross_at(vertex: VertexRef<'_>, edge: EdgeRef<'_>, t: f64, face: FaceRef<'_>) -> bool {
    let Some(along) = edge.curve().derivative(t).normalized() else {
        return false;
    };
    let (uv, _) = face.surface().project(vertex.point(), face.uv_box());
    let Some(left) = face.normal(uv).cross(along).normalized() else {
        return false;
    };
    let tol = vertex.tolerance() + edge.tolerance();
    let mut sides = [false; 2];
    for lane in face.lanes().filter(|l| l.edge().id() != edge.id()) {
        let e = lane.edge();
        // At each of its ends that is the vertex.
        let leaving = [(e.start(), false), (e.end(), true)]
            .into_iter()
            .filter(|(end, _)| end.is_some_and(|w| w.id() == vertex.id()))
            .filter_map(|(_, at_end)| e.direction_at_end(at_end).1);
        for direction in leaving {
            match direction.side_within(left, e.length(), tol) {
                Comparison::Greater => sides[0] = true,
                Comparison::Less => sides[1] = true,
                Comparison::Within => {}
            }
        }
    }
    sides == [true, true]
}

/// See [`crate::FaceAlgorithmsEdgeRef::leaves_shared_vertex_along`].
pub(crate) fn leaves_shared_vertex_along(edge: EdgeRef<'_>, other: EdgeRef<'_>, section: &CurveOverlap) -> bool {
    let is_shared = |vertex: VertexRef<'_>| other.vertices().any(|w| w.id() == vertex.id());
    let sine_at = |at_end: bool| {
        let (t, s) = if at_end {
            (section.t1, section.s1)
        } else {
            (section.t0, section.s0)
        };
        let one = edge.curve().derivative(t).normalized()?;
        let two = other.curve().derivative(s).normalized()?;
        Some(one.cross(two).length())
    };
    let tol = edge.tolerance() + other.tolerance();
    departs_from_shared_vertex(edge, (section.t0, section.t1), is_shared, sine_at, tol)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::cuboid;

    #[test]
    fn a_boundary_finds_its_edges_and_vertices_in_a_region_as_the_comparison_of_every_box_does() {
        let mut world = World::new();
        let body = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
        let boundaries: Vec<Boundary<'_>> = world.body(body).faces().map(Boundary::of).collect();
        // The first corner, an edge along x, nothing beside the body, and all of it.
        let regions = [
            (Vec3::ZERO, Vec3::ZERO),
            (Vec3::new(1.0, 3.0, 2.0), Vec3::new(2.0, 3.0, 2.0)),
            (Vec3::new(5.0, 0.0, 0.0), Vec3::new(6.0, 3.0, 2.0)),
            (Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0)),
        ];
        let mut found = 0;
        for (low, high) in regions {
            let region = Box3::new(low, high);
            for boundary in &boundaries {
                let meets = |tree: &BoxTree, i: usize| tree.bounds_of(i).intersects(&region);
                let edges: Vec<EdgeId> = boundary.edges_in(&region).map(|(e, _)| e.id()).collect();
                let expected = (0..boundary.edges.len()).filter(|&i| meets(&boundary.edge_boxes, i));
                assert_eq!(edges, expected.map(|i| boundary.edges[i].id()).collect::<Vec<_>>());
                let vertices: Vec<VertexId> = boundary.vertices_in(&region).map(|(v, _)| v.id()).collect();
                let expected = (0..boundary.vertices.len()).filter(|&i| meets(&boundary.vertex_boxes, i));
                assert_eq!(
                    vertices,
                    expected.map(|i| boundary.vertices[i].id()).collect::<Vec<_>>()
                );
                found += edges.len() + vertices.len();
            }
        }
        // At the corner 3 faces with 2 edges and 1 vertex each, along the edge 2 faces with that edge, in all of the
        // body 6 faces with 4 edges and 4 vertices.
        assert_eq!(found, 9 + 2 + 48);
    }

    #[test]
    fn two_boundaries_are_joined_by_a_common_object_whichever_of_them_is_asked() {
        let mut world = World::new();
        let body = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
        let boundaries: Vec<Boundary<'_>> = world.body(body).faces().map(Boundary::of).collect();
        // Every face of a box shares an edge with all the others but the one opposite.
        for a in &boundaries {
            let joined = boundaries.iter().filter(|b| a.is_joined_to(b)).count();
            assert_eq!(joined, boundaries.len() - 1);
            assert!(boundaries.iter().all(|b| a.is_joined_to(b) == b.is_joined_to(a)));
        }
    }
}
