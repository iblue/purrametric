//! The world: the arenas of all objects of a state, and the methods that create objects, from the bottom up.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_arena::{Arena, ArenaChange, SmallList};
use pm_cache::Scope;
use pm_errors::{Bug, BugKind};
use pm_geometry::{Curve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, MAX_LOCAL_TOL, Vec3, compare_exact};
use pm_trace::Module;

use crate::handles::{
    BodyMut, BodyRef, EdgeMut, EdgeRef, FaceMut, FaceRef, LaneMut, LaneRef, LoopRef, ShellRef, VertexMut, VertexRef,
};
use crate::ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, ShellId, VertexId};
use crate::objects::{BlendKind, Body, BodyKind, Edge, Face, Facing, Lane, Loop, Shell, Vertex};
use crate::spec::{LaneSpec, LoopSpec};

/// All topology of a state: the arenas of all objects, one family of IDs. The value operations work on and every
/// feature leaves a version of.
///
/// All arenas lie here, not at the parents: edges and vertices have no unique parent, an ID stays one number when its
/// object changes the parent, and cloning a world clones seven arenas in O(1).
///
/// Invariants: the local invariants of every object (both directions of every relation stored, no reference to a
/// removed object, at most two lanes per edge, every loop chained). Established by [`World::new`] and kept by every
/// method; a method that meets a violation raises [`BugKind::LocalInvariant`]. The global invariants (every edge has
/// lanes, every shell of a solid is closed, Euler–Poincaré, names) hold only at the end of an operation and are checked
/// by [`World::check_topology`].
///
/// # Cost
/// Seven arenas of 40 bytes inline; clone O(1).
#[derive(Clone, Debug, Default)]
pub struct World {
    pub(crate) bodies: Arena<BodyId, Body>,
    pub(crate) shells: Arena<ShellId, Shell>,
    pub(crate) faces: Arena<FaceId, Face>,
    pub(crate) loops: Arena<LoopId, Loop>,
    pub(crate) lanes: Arena<LaneId, Lane>,
    pub(crate) edges: Arena<EdgeId, Edge>,
    pub(crate) vertices: Arena<VertexId, Vertex>,
    /// The upper bound of the local tolerances; empty: [`MAX_LOCAL_TOL`]. See [`World::tolerance_bound`].
    pub(crate) tolerance_bound: Option<f64>,
    /// What the running operation keeps for its own time ([`World::begin_scope`]); none outside one. Not part of the
    /// model: no object reads it, and every clone of the world shares it.
    pub(crate) scope: Option<Arc<Scope>>,
}

/// Raises [`BugKind::LocalInvariant`] from the topology, naming the objects concerned (an edge or a vertex may have
/// none yet).
#[cold]
#[track_caller]
pub(crate) fn local_invariant<'a>(objects: impl IntoIterator<Item = &'a Name>, detail: String) -> ! {
    Bug::raise(
        BugKind::LocalInvariant,
        Module::Topology,
        objects.into_iter().cloned().collect(),
        detail,
    )
}

/// The stored form of a local tolerance: empty at or below the linear resolution, which an empty tolerance means.
///
/// # Preconditions
/// `tol` is at most `bound`, the bound of the world (operations check beforehand and fail); otherwise a bug.
#[track_caller]
pub(crate) fn local_tol(tol: Option<f64>, name: Option<&Name>, bound: f64) -> Option<f64> {
    let tol = tol?;
    if tol.is_nan()
        || compare_exact(
            tol,
            bound,
            "a tolerance as given against the bound of the model: the bound is the contract, a tolerance at it is kept",
        ) == Ordering::Greater
    {
        local_invariant(name, format!("a local tolerance is at most {bound}, got {tol}"));
    }
    let finer = compare_exact(
        tol,
        LINEAR_RESOLUTION,
        "a tolerance as given against the resolution an empty one means: one at the resolution means the same as none",
    ) == Ordering::Greater;
    finer.then_some(tol)
}

/// Whether `tol` is coarser than the tolerance that applies to an object that stores `stored`: the linear resolution
/// where that is empty.
pub(crate) fn raises(tol: f64, stored: Option<f64>) -> bool {
    compare_exact(
        tol,
        stored.unwrap_or(LINEAR_RESOLUTION),
        "stored tolerances, the larger of which the object takes; a tie changes nothing",
    ) == Ordering::Greater
}

impl World {
    /// An empty world without objects; founds a new family of IDs.
    pub fn new() -> World {
        World::default()
    }

    /// An empty world whose local tolerances may reach `bound` instead of [`MAX_LOCAL_TOL`] from the start, e.g. for
    /// the solids of a file that are only measured: a file can hold edges that lie farther off their faces than any
    /// edge within [`MAX_LOCAL_TOL`] describes. A world that takes a body of a file gets the bound that body needs by
    /// itself ([`World::raise_tolerance_bound`]). The bound says what the world stores; the operations keep what they
    /// create within [`MAX_LOCAL_TOL`] in every world.
    ///
    /// # Preconditions
    /// `bound` is at least [`MAX_LOCAL_TOL`].
    pub fn with_tolerance_bound(bound: f64) -> World {
        assert!(
            compare_exact(
                bound,
                MAX_LOCAL_TOL,
                "a bound as given, whose order against the bound of the model is the precondition"
            ) != Ordering::Less,
            "the local tolerances of a world reach at least the bound of the model, got {bound}"
        );
        World {
            tolerance_bound: Some(bound),
            ..World::default()
        }
    }

    /// Lets the local tolerances of this world reach `bound` from now on, if they did not: a body read from a file
    /// may carry more than [`MAX_LOCAL_TOL`] ([`pm_numerics::MAX_IMPORT_TOL`]), and the world that holds it admits
    /// what it carries. The bound never falls: the objects made under it stay valid.
    ///
    /// # Parameters
    /// - `bound`: the tolerance the world admits from now on; below the bound it has, nothing changes.
    ///
    /// # Preconditions
    /// `bound` is not NaN.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{MAX_IMPORT_TOL, MAX_LOCAL_TOL, Vec3};
    /// use pm_topology::World;
    ///
    /// let mut world = World::new();
    /// assert_eq!(world.tolerance_bound(), MAX_LOCAL_TOL);
    /// world.raise_tolerance_bound(MAX_IMPORT_TOL);
    /// // A vertex may now carry what a file states for it; the bound does not fall again.
    /// let vertex = world.add_vertex(Vec3::ZERO, Some(MAX_IMPORT_TOL), None);
    /// assert_eq!(world.vertex(vertex).tolerance(), MAX_IMPORT_TOL);
    /// world.raise_tolerance_bound(MAX_LOCAL_TOL);
    /// assert_eq!(world.tolerance_bound(), MAX_IMPORT_TOL);
    /// ```
    pub fn raise_tolerance_bound(&mut self, bound: f64) {
        if compare_exact(
            bound,
            self.tolerance_bound(),
            "a bound as given against the bound the world has: the larger one stays",
        ) == Ordering::Greater
        {
            self.tolerance_bound = Some(bound);
        }
    }

    /// Starts the scope of an operation on this world: from now on the layers above find in [`World::scope`] what the
    /// operation keeps while it runs, e.g. the answers of the intersections it asks, until [`World::end_scope`]. Every
    /// clone of the world made meanwhile shares the scope, so that an operation that works on copies of the world
    /// keeps one set of answers. A scope that is still running is replaced.
    ///
    /// # Parameters
    /// - `before`: the scope of the operation before this one, which hands on what it kept ([`Scope::after`]); none for
    ///   an operation that starts with nothing.
    ///
    /// The scope changes no result, only the speed ([`Scope`]); it is not part of the model.
    ///
    /// # Cost
    /// One allocation.
    pub fn begin_scope(&mut self, before: Option<&Scope>) {
        self.scope = Some(Arc::new(before.map_or_else(Scope::new, Scope::after)));
    }

    /// Ends the scope of the operation ([`World::begin_scope`]): what it kept is dropped with the last world that
    /// shares it. Nothing happens outside a scope.
    ///
    /// # Returns
    /// The scope, to be handed to the operation after this one ([`World::begin_scope`]).
    ///
    /// # Cost
    /// O(1).
    pub fn end_scope(&mut self) -> Option<Arc<Scope>> {
        self.scope.take()
    }

    /// What the running operation keeps for its own time, none outside one ([`World::begin_scope`]).
    ///
    /// # Cost
    /// O(1).
    pub fn scope(&self) -> Option<&Scope> {
        self.scope.as_deref()
    }

    /// The upper bound of the local tolerances of this world, which every edge and vertex of it keeps:
    /// [`MAX_LOCAL_TOL`] unless it was made with another ([`World::with_tolerance_bound`]) or took a body that carries
    /// more ([`World::raise_tolerance_bound`]).
    pub fn tolerance_bound(&self) -> f64 {
        self.tolerance_bound.unwrap_or(MAX_LOCAL_TOL)
    }

    /// All bodies.
    pub fn bodies(&self) -> &Arena<BodyId, Body> {
        &self.bodies
    }

    /// All shells.
    pub fn shells(&self) -> &Arena<ShellId, Shell> {
        &self.shells
    }

    /// All faces.
    pub fn faces(&self) -> &Arena<FaceId, Face> {
        &self.faces
    }

    /// All loops.
    pub fn loops(&self) -> &Arena<LoopId, Loop> {
        &self.loops
    }

    /// All lanes.
    pub fn lanes(&self) -> &Arena<LaneId, Lane> {
        &self.lanes
    }

    /// All edges.
    pub fn edges(&self) -> &Arena<EdgeId, Edge> {
        &self.edges
    }

    /// All vertices.
    pub fn vertices(&self) -> &Arena<VertexId, Vertex> {
        &self.vertices
    }

    /// The name of the body, empty if it does not live in this world, e.g. after an operation that failed removed it.
    ///
    /// # Cost
    /// O(1), a clone of a shared name.
    pub fn body_name(&self, id: BodyId) -> Option<Name> {
        self.bodies.try_get(id).map(|b| b.name().clone())
    }

    /// The name of the face, empty if it does not live in this world.
    ///
    /// # Cost
    /// As [`World::body_name`].
    pub fn face_name(&self, id: FaceId) -> Option<Name> {
        self.faces.try_get(id).map(|f| f.name().clone())
    }

    /// The name of the edge, empty if it does not live in this world or has no name yet (an edge that a running
    /// feature creates).
    ///
    /// # Cost
    /// As [`World::body_name`].
    pub fn edge_name(&self, id: EdgeId) -> Option<Name> {
        self.edges.try_get(id).and_then(|e| e.name().cloned())
    }

    /// The name of the vertex, empty if it does not live in this world or has no name yet.
    ///
    /// # Cost
    /// As [`World::body_name`].
    pub fn vertex_name(&self, id: VertexId) -> Option<Name> {
        self.vertices.try_get(id).and_then(|v| v.name().cloned())
    }

    /// True if `other` is an unchanged clone of this world: every arena is the same version of the same family
    /// ([`Arena::same_version`]). A world changed and changed back is another version, so false answers "maybe
    /// equal", true "certainly equal".
    ///
    /// # Cost
    /// O(1): a comparison of pointers per arena.
    pub fn same_version(&self, other: &World) -> bool {
        self.bodies.same_version(&other.bodies)
            && self.shells.same_version(&other.shells)
            && self.faces.same_version(&other.faces)
            && self.loops.same_version(&other.loops)
            && self.lanes.same_version(&other.lanes)
            && self.edges.same_version(&other.edges)
            && self.vertices.same_version(&other.vertices)
    }

    /// The surviving faces whose surface, boundary or boundary names may differ from `previous`, including new
    /// faces. Follows changes of loops, lanes, edges and vertices to their incident faces; removed faces are absent.
    /// A face can be reported even when a mutation restored its former value.
    ///
    /// # Preconditions
    /// Both worlds belong to the same family and satisfy their local topology invariants.
    ///
    /// # Cost
    /// O(changes · incident faces · log affected faces), one ordered set entry per affected face.
    pub fn changed_faces(&self, previous: &World) -> BTreeSet<FaceId> {
        assert!(
            self.faces.same_family(&previous.faces),
            "face changes compare worlds of the same family"
        );
        let mut touched = BTreeSet::new();
        for change in self.faces.diff(&previous.faces) {
            if let ArenaChange::Added(face) | ArenaChange::Changed(face) = change {
                touched.insert(face);
            }
        }
        for change in self.loops.diff(&previous.loops) {
            if let ArenaChange::Added(lane_loop) | ArenaChange::Changed(lane_loop) = change {
                touched.insert(self.r#loop(lane_loop).face().id());
            }
        }
        for change in self.lanes.diff(&previous.lanes) {
            if let ArenaChange::Added(lane) | ArenaChange::Changed(lane) = change {
                touched.insert(self.lane(lane).face().id());
            }
        }
        for change in self.edges.diff(&previous.edges) {
            if let ArenaChange::Added(edge) | ArenaChange::Changed(edge) = change {
                touched.extend(self.edge(edge).faces().map(|face| face.id()));
            }
        }
        for change in self.vertices.diff(&previous.vertices) {
            if let ArenaChange::Added(vertex) | ArenaChange::Changed(vertex) = change {
                touched.extend(self.vertex(vertex).faces().map(|face| face.id()));
            }
        }
        touched
    }

    /// The surviving bodies that may differ from `previous`, including new bodies: a body that is new or changed
    /// itself, one whose shell is, and one with a face among [`World::changed_faces`], which follows the loops, lanes,
    /// edges and vertices to their faces. Removed bodies are absent. For what is due per body after a change, e.g.
    /// its check at the end of a feature.
    ///
    /// # Preconditions
    /// Both worlds belong to the same family and satisfy their local topology invariants.
    ///
    /// # Cost
    /// That of [`World::changed_faces`] and the differences of the shells and of the bodies; one ordered set entry
    /// per body.
    pub fn changed_bodies(&self, previous: &World) -> BTreeSet<BodyId> {
        let mut touched: BTreeSet<BodyId> = self
            .changed_faces(previous)
            .into_iter()
            .map(|face| self.face(face).body().id())
            .collect();
        for change in self.shells.diff(&previous.shells) {
            if let ArenaChange::Added(shell) | ArenaChange::Changed(shell) = change {
                touched.insert(self.shell(shell).body().id());
            }
        }
        for change in self.bodies.diff(&previous.bodies) {
            if let ArenaChange::Added(body) | ArenaChange::Changed(body) = change {
                touched.insert(body);
            }
        }
        touched
    }

    /// The surviving faces that carry geometry `previous` does not have: new faces and faces whose surface or facing
    /// differs. A face that was only trimmed is absent, and so is a face split off an existing face, which lies on a
    /// surface its body already has. A face of a body new to the world is always present, even if it coincides with a
    /// face of another body. So this is a subset of [`World::changed_faces`], without the faces that merely adapted
    /// their boundary to their new neighbours.
    ///
    /// # Preconditions
    /// Both worlds belong to the same family and satisfy their local topology invariants.
    ///
    /// # Cost
    /// O(changed faces + new faces · faces of their body), no allocation per comparison.
    pub fn faces_on_new_surfaces(&self, previous: &World) -> BTreeSet<FaceId> {
        assert!(
            self.faces.same_family(&previous.faces),
            "face changes compare worlds of the same family"
        );
        let same = |a: FaceRef<'_>, b: FaceRef<'_>| a.facing() == b.facing() && a.surface() == b.surface();
        let mut new = BTreeSet::new();
        for change in self.faces.diff(&previous.faces) {
            match change {
                ArenaChange::Added(id) => {
                    let face = self.face(id);
                    let body = face.body().id();
                    let inherited = previous.bodies.try_get(body).is_some()
                        && previous.body(body).faces().any(|old| same(old, face));
                    if !inherited {
                        new.insert(id);
                    }
                }
                ArenaChange::Changed(id) => {
                    if !same(previous.face(id), self.face(id)) {
                        new.insert(id);
                    }
                }
                ArenaChange::Removed(_) => {}
            }
        }
        new
    }

    /// The reading handle of a body. Every access looks the body up; one of a removed body raises
    /// [`BugKind::InvalidId`].
    pub fn body(&self, id: BodyId) -> BodyRef<'_> {
        BodyRef::new(self, id)
    }

    /// The reading handle of a shell.
    pub fn shell(&self, id: ShellId) -> ShellRef<'_> {
        ShellRef::new(self, id)
    }

    /// The reading handle of a face.
    pub fn face(&self, id: FaceId) -> FaceRef<'_> {
        FaceRef::new(self, id)
    }

    /// The reading handle of a loop.
    pub fn r#loop(&self, id: LoopId) -> LoopRef<'_> {
        LoopRef::new(self, id)
    }

    /// The reading handle of a lane.
    pub fn lane(&self, id: LaneId) -> LaneRef<'_> {
        LaneRef::new(self, id)
    }

    /// The reading handle of an edge.
    pub fn edge(&self, id: EdgeId) -> EdgeRef<'_> {
        EdgeRef::new(self, id)
    }

    /// The reading handle of a vertex.
    pub fn vertex(&self, id: VertexId) -> VertexRef<'_> {
        VertexRef::new(self, id)
    }

    /// The faces of each body of `bodies`, each list in the order of their IDs: one pass over all faces of the world
    /// for all of them, where [`BodyRef::faces`] makes one per body. For the operands of an operation with many
    /// bodies, e.g. a thousand tools of a boolean.
    ///
    /// # Preconditions
    /// The bodies exist and are distinct.
    ///
    /// # Cost
    /// O(faces of the world · log shells of `bodies`); a list per body.
    pub fn faces_of_bodies(&self, bodies: &[BodyId]) -> Vec<Vec<FaceId>> {
        let mut index_of_shell: BTreeMap<ShellId, usize> = BTreeMap::new();
        for (i, &b) in bodies.iter().enumerate() {
            for s in self.body(b).shells() {
                let previous = index_of_shell.insert(s.id(), i);
                assert!(previous.is_none(), "the bodies are distinct, got {bodies:?}");
            }
        }
        let mut faces = vec![Vec::new(); bodies.len()];
        for (id, face) in self.faces.iter() {
            if let Some(&i) = index_of_shell.get(&face.shell) {
                faces[i].push(id);
            }
        }
        faces
    }

    /// The edges and the vertices of `faces`, each once, in the order the loops of the faces reach them first: per face
    /// its loops, per loop its lanes, per edge its start and end vertex.
    ///
    /// # Cost
    /// O(lanes of the faces · log); two sets of the IDs seen, freed afterwards.
    pub fn edges_and_vertices(&self, faces: &[FaceId]) -> (Vec<EdgeId>, Vec<VertexId>) {
        let (mut edges, mut vertices) = (Vec::new(), Vec::new());
        let (mut seen_edges, mut seen_vertices) = (BTreeSet::new(), BTreeSet::new());
        for &face in faces {
            for lane in self.face(face).lanes() {
                let edge = lane.edge();
                if seen_edges.insert(edge.id()) {
                    edges.push(edge.id());
                    for v in edge.data().vertices() {
                        if seen_vertices.insert(v) {
                            vertices.push(v);
                        }
                    }
                }
            }
        }
        (edges, vertices)
    }

    /// The writing handle of a body. Exclusive: while it lives there is no other handle on the world.
    pub fn body_mut(&mut self, id: BodyId) -> BodyMut<'_> {
        BodyMut::new(self, id)
    }

    /// The writing handle of a face.
    pub fn face_mut(&mut self, id: FaceId) -> FaceMut<'_> {
        FaceMut::new(self, id)
    }

    /// The writing handle of a lane.
    pub fn lane_mut(&mut self, id: LaneId) -> LaneMut<'_> {
        LaneMut::new(self, id)
    }

    /// The writing handle of an edge.
    pub fn edge_mut(&mut self, id: EdgeId) -> EdgeMut<'_> {
        EdgeMut::new(self, id)
    }

    /// The writing handle of a vertex.
    pub fn vertex_mut(&mut self, id: VertexId) -> VertexMut<'_> {
        VertexMut::new(self, id)
    }

    /// A new body without shells.
    ///
    /// # Cost
    /// One insertion into the arena.
    pub fn add_body(&mut self, kind: BodyKind, name: Name) -> BodyId {
        self.bodies.insert(Body {
            kind,
            name,
            shells: SmallList::new(),
        })
    }

    /// A new shell without faces, appended to the shells of `body`. The first shell of a body is the outer one, every
    /// further one a cavity.
    ///
    /// # Preconditions
    /// `body` is alive; a sheet gets no second shell ([`BugKind::LocalInvariant`]).
    pub fn add_shell(&mut self, body: BodyId) -> ShellId {
        self.check_room_for_shell(body);
        let shell = self.shells.insert(Shell { body });
        self.bodies.get_mut(body).shells.push(shell);
        shell
    }

    /// A new vertex without edges. An empty `name` is given by the feature layer at the end of the feature; an
    /// empty or small `tol` means the linear resolution.
    ///
    /// # Preconditions
    /// `tol` is at most the bound of the world ([`World::tolerance_bound`]).
    pub fn add_vertex(&mut self, point: Vec3, tol: Option<f64>, name: Option<Name>) -> VertexId {
        let tol = local_tol(tol, name.as_ref(), self.tolerance_bound());
        self.vertices.insert(Vertex {
            edges: SmallList::new(),
            point,
            tol,
            name,
        })
    }

    /// A new edge without lanes over [t0, t1] of `curve`, entered into the edges of `start` and `end` (once if both
    /// are the same vertex: a closed edge). Both empty make a ring edge. `smooth` is false; the operation that built
    /// a tangential join sets it.
    ///
    /// # Preconditions
    /// t0 < t1; `start` and `end` both set and alive, or both empty; `tol` at most the bound of the world
    /// ([`World::tolerance_bound`]). Otherwise [`BugKind::LocalInvariant`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the attributes of an edge, as the topology names them"
    )]
    pub fn add_edge(
        &mut self,
        curve: Curve,
        t0: f64,
        t1: f64,
        start: Option<VertexId>,
        end: Option<VertexId>,
        tol: Option<f64>,
        name: Option<Name>,
    ) -> EdgeId {
        if t0.is_nan()
            || t1.is_nan()
            || compare_exact(
                t0,
                t1,
                "the ends of the range of an edge as given: their order is the precondition, checked as given",
            ) != Ordering::Less
        {
            local_invariant(&name, format!("an edge runs over t0 < t1, got [{t0}, {t1}]"));
        }
        if start.is_some() != end.is_some() {
            local_invariant(&name, "an edge has two vertices or none".to_string());
        }
        let tol = local_tol(tol, name.as_ref(), self.tolerance_bound());
        let edge = self.edges.insert(Edge {
            lanes: [None, None],
            start,
            end,
            curve,
            t0,
            t1,
            tol,
            smooth: false,
            name,
        });
        if let (Some(s), Some(e)) = (start, end) {
            self.vertices.get_mut(s).edges.push(edge);
            if e != s {
                self.vertices.get_mut(e).edges.push(edge);
            }
        }
        edge
    }

    /// Renames the faces each blend face among `faces` records as the faces of its edge ([`BlendEdge::renamed`]) by
    /// `rename`, the new name of the face of each old name: what an operation that gives the faces of a body new names
    /// does with the records of its blends. A record whose faces `rename` has no one new name for is dropped, and its
    /// band is read from its lanes alone.
    ///
    /// # Preconditions
    /// Every face of `faces` is in the world.
    ///
    /// # Cost
    /// Per blend face with a record two calls of `rename`.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Frame, Law, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_topology::{BlendCall, BlendEdge, BlendKind, BlendSide, BodyKind, Facing, World};
    /// use pm_numerics::Vec3;
    ///
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    /// let shell = world.add_shell(body);
    /// let named = |n| Name::numbered(None, Token::Side, n);
    /// let section = Arc::new(BlendSection::circular(Law::Constant(1.0)));
    /// let record = Arc::new(BlendEdge::new(named(1), named(2), BlendCall::UNKNOWN));
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    /// let blend = Some(BlendKind::Section(section, Some(record)));
    /// let face = world.add_face(shell, plane, Facing::Outward, named(3), blend, vec![]);
    /// // The faces 1 and 2 become 11 and 12.
    /// let rename = |old: &Name| [(1, 11), (2, 12)].into_iter().find(|&(o, _)| old == &named(o)).map(|(_, n)| named(n));
    /// world.rename_blend_edges(&[face], rename);
    /// let Some(BlendKind::Section(_, Some(edge))) = world.face(face).blend() else { panic!("a record") };
    /// assert_eq!(edge.face(BlendSide::Right), &named(12));
    /// // A face without one new name drops the record.
    /// world.rename_blend_edges(&[face], |_| None);
    /// assert!(matches!(world.face(face).blend(), Some(BlendKind::Section(_, None))));
    /// ```
    pub fn rename_blend_edges(&mut self, faces: &[FaceId], rename: impl Fn(&Name) -> Option<Name>) {
        for &face in faces {
            let f = self.faces.get_mut(face);
            if let Some(BlendKind::Section(section, Some(edge))) = &f.blend {
                let renamed = edge.renamed(&rename).map(Arc::new);
                f.blend = Some(BlendKind::Section(section.clone(), renamed));
            }
        }
    }

    /// A new face in `shell` with its loops and lanes; every lane is entered into the lanes of its edge. A face is
    /// created with its loops in one step, because a face without loops means another region (the whole surface) and
    /// a lane cannot exist without a loop. `blend` is empty unless the operation creates a blend face.
    ///
    /// The curves in the parameter plane of the lanes are aligned by the caller (on periodic surfaces they form a
    /// chain); this method does not check that, the geometric check does.
    ///
    /// # Preconditions
    /// The local invariants, otherwise [`BugKind::LocalInvariant`]: no edge gets a third lane; no loop is empty; in
    /// every loop each lane ends at the vertex at which the next begins (by its direction the start or the end of
    /// its edge); a loop of one lane has a ring edge or a closed edge, and a ring edge forms a loop alone.
    ///
    /// # Cost
    /// O(lanes): one insertion per face, loop and lane, one write per edge.
    pub fn add_face(
        &mut self,
        shell: ShellId,
        surface: Surface,
        facing: Facing,
        name: Name,
        blend: Option<BlendKind>,
        loops: Vec<LoopSpec>,
    ) -> FaceId {
        self.shells.get(shell);
        for spec in &loops {
            self.check_loop_spec(spec, &name);
        }
        let face = self.faces.insert(Face {
            shell,
            loops: SmallList::new(),
            surface,
            facing,
            name,
            blend,
        });
        let mut loop_ids = Vec::with_capacity(loops.len());
        for spec in loops {
            let r#loop = self.loops.insert(Loop {
                face,
                lanes: SmallList::new(),
            });
            let lanes: Vec<LaneId> = spec
                .lanes
                .into_iter()
                .map(|lane| self.create_lane(r#loop, lane))
                .collect();
            self.loops.get_mut(r#loop).lanes = SmallList::from_slice(&lanes);
            loop_ids.push(r#loop);
        }
        self.faces.get_mut(face).loops = SmallList::from_slice(&loop_ids);
        face
    }

    /// Raises [`BugKind::LocalInvariant`] if `body` is a sheet that has its shell already: a sheet has exactly one.
    pub(crate) fn check_room_for_shell(&self, body: BodyId) {
        let b = self.bodies.get(body);
        if b.kind == BodyKind::Sheet && !b.shells.is_empty() {
            local_invariant([&b.name], "a sheet has exactly one shell".to_string());
        }
    }

    /// Raises [`BugKind::LocalInvariant`] if a loop of `face` is not aligned ([`crate::LoopRef::is_aligned`]): the
    /// methods that split and join faces take the curves of their lanes as given, so a caller that splits a face on a
    /// periodic surface step by step checks after each step that it aligned the loops it changed, before a decision
    /// reads their windings.
    ///
    /// # Preconditions
    /// `face` exists.
    ///
    /// # Cost
    /// O(1) on a surface without periods, else two evaluations of curves in the parameter plane per lane of the face.
    pub fn check_aligned(&self, face: FaceId) {
        let f = self.face(face);
        if !f.surface().is_periodic() {
            return;
        }
        if let Some(l) = f.loops().find(|l| !l.is_aligned()) {
            local_invariant(
                [&f.data().name],
                format!(
                    "the curves of the lanes of a loop form a chain in (u, v), not so loop {:?}",
                    l.id()
                ),
            );
        }
    }

    /// Checks the local invariants of a loop before it is created: not empty, chained, a ring edge alone, a single
    /// lane only on a ring or closed edge, no edge with a third lane.
    fn check_loop_spec(&self, spec: &LoopSpec, face: &Name) {
        let fail = |detail: &str| -> ! { local_invariant([face], detail.to_string()) };
        if spec.lanes.is_empty() {
            fail("a loop has at least one lane");
        }
        for (i, lane) in spec.lanes.iter().enumerate() {
            let edge = self.edges.get(lane.edge);
            let extra = spec.lanes.iter().filter(|l| l.edge == lane.edge).count();
            if edge.lane_count() + extra > 2 {
                fail("an edge gets a third lane");
            }
            if edge.is_ring() {
                if spec.lanes.len() != 1 {
                    fail("a ring edge forms a loop alone");
                }
                continue;
            }
            let next = &spec.lanes[(i + 1) % spec.lanes.len()];
            if lane.end_vertex(self) != next.start_vertex(self) {
                fail("in a loop each lane ends at the vertex at which the next begins");
            }
        }
    }

    /// Creates a lane in `loop` at position `at` and enters it into the lanes of its edge.
    ///
    /// # Preconditions
    /// The edge has fewer than two lanes, otherwise [`BugKind::LocalInvariant`]; `at` ≤ the length of the loop.
    ///
    /// # Cost
    /// O(length of the loop) for the insertion; beyond the inline room of the loop one allocation.
    pub(crate) fn new_lane(&mut self, r#loop: LoopId, at: usize, spec: LaneSpec) -> LaneId {
        let lane = self.create_lane(r#loop, spec);
        self.loops.get_mut(r#loop).lanes.insert(at, lane);
        lane
    }

    /// Creates a lane of `loop` and enters it into the lanes of its edge, but not into the list of the loop: the
    /// caller enters the lanes it creates at once, so that a long loop is listed with one allocation, not one per
    /// lane.
    ///
    /// # Preconditions
    /// The edge has fewer than two lanes, otherwise [`BugKind::LocalInvariant`].
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn create_lane(&mut self, r#loop: LoopId, spec: LaneSpec) -> LaneId {
        let edge = spec.edge;
        let lane = self.lanes.insert(Lane {
            r#loop,
            edge,
            direction: spec.direction,
            pcurve: spec.pcurve,
            blend_side: None,
        });
        let e = self.edges.get_mut(edge);
        match e.lanes {
            [None, _] => e.lanes[0] = Some(lane),
            [Some(_), None] => e.lanes[1] = Some(lane),
            [Some(_), Some(_)] => {
                local_invariant(&e.name, "an edge gets a third lane".to_string());
            }
        }
        lane
    }
}
