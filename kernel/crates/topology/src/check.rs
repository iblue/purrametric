//! The check of the combinatorial invariants: reachability of every object, both directions of every relation, the
//! lanes per edge, the chains of the loops, closed shells of solids, Euler–Poincaré per shell and the names. Purely
//! combinatorial, without evaluating geometry (only the periods of surfaces, a property of the stored data).

use std::collections::{BTreeMap, BTreeSet};

use pm_arena::Id;
use pm_geometry::SurfaceEval;
use pm_numerics::DisjointSets;
use pm_trace::TopologyKind;

use crate::handles::ShellRef;
use crate::ids::{BodyId, EdgeId, FaceId, LaneId, LoopId, ShellId, VertexId};
use crate::objects::BodyKind;
use crate::world::World;

/// A violated invariant of the topology. Every one is a bug of the operation that left it.
///
/// Deviation: the variants carry IDs instead of names. The check runs inside the kernel on the world whose IDs are
/// valid, and an object may lack a name exactly when the check reports that; the feature layer translates the IDs
/// into names when it reports the bug. Besides the violations of a valid boundary representation (an edge without two
/// lanes in opposite directions, a vertex without edges, an open shell of a solid, a shell against the formula of
/// Euler and Poincaré, an unreachable or unnamed object) there are variants for the invariants of the stored
/// relations: a relation stored in one direction only, a loop that is not chained, a shell without faces, a body with
/// a wrong number of shells and an edge between two shells.
#[derive(Clone, Debug, PartialEq)]
pub enum CheckError {
    /// An edge has no lane (the check finds edges with more than two only through the arena, which cannot hold
    /// them).
    EdgeLanes {
        /// The edge.
        edge: EdgeId,
        /// The number of its lanes.
        count: usize,
    },
    /// Both lanes of an edge are `Along` or both `Against`.
    SameDirection {
        /// The edge.
        edge: EdgeId,
    },
    /// A vertex without edges.
    VertexWithoutEdges {
        /// The vertex.
        vertex: VertexId,
    },
    /// A shell of a solid is open.
    OpenShell {
        /// The shell.
        shell: ShellId,
        /// The faces with boundary edges, ascending.
        faces: Vec<FaceId>,
    },
    /// For a shell the reduced characteristic χ′ = V − E + Σ_f (2 − L_f) + B is odd or above 2 + 2 T; or, from the
    /// full check, the formula with the genus of every face yields no genus ≥ 0.
    EulerPoincare {
        /// The shell.
        shell: ShellId,
        /// χ′, or the left side of the full formula.
        characteristic: i64,
        /// T: the faces of the shell on surfaces periodic in both directions.
        doubly_periodic: usize,
    },
    /// An object of an arena that no body reaches (an error in a cascade of removals).
    Unreachable {
        /// The kind of object.
        kind: TopologyKind,
        /// Its index.
        index: u32,
    },
    /// An edge or a vertex without a name at the end of a feature.
    Unnamed {
        /// The kind of object.
        kind: TopologyKind,
        /// Its index.
        index: u32,
    },
    /// A relation stored in one direction only, or pointing at a removed object, seen from this object.
    OneWay {
        /// The kind of object.
        kind: TopologyKind,
        /// Its index.
        index: u32,
    },
    /// A loop that is empty, not chained (a lane does not end where the next begins), or with a ring edge among other
    /// lanes.
    LoopGap {
        /// The loop.
        r#loop: LoopId,
    },
    /// A shell without faces.
    EmptyShell {
        /// The shell.
        shell: ShellId,
    },
    /// A body without shells, or a sheet with more than one.
    ShellCount {
        /// The body.
        body: BodyId,
        /// The number of its shells.
        count: usize,
    },
    /// An edge whose two lanes lie in faces of different shells.
    CrossShell {
        /// The edge.
        edge: EdgeId,
    },
    /// A ring edge whose curve does not repeat over its range ([`crate::EdgeRef::repeats_over_range`]): it has a
    /// seam at t0, beyond which it does not run on, and cannot be cut at any parameter as a ring edge must.
    SeamedRing {
        /// The edge.
        edge: EdgeId,
    },
}

/// When the check runs, which decides whether edges and vertices must have names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CheckScope {
    /// At the end of an operation, inside a feature: new edges and vertices are still unnamed.
    Operation,
    /// At the end of a feature: every edge and every vertex has a name.
    Feature,
}

/// The counts of the Euler–Poincaré formula of a shell.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct EulerTerms {
    /// V: the vertices.
    pub(crate) vertices: i64,
    /// E: the edges with vertices; ring edges do not count.
    pub(crate) edges: i64,
    /// Σ_f (2 − L_f).
    pub(crate) face_term: i64,
    /// B: the closed chains of edges with one lane.
    pub(crate) boundaries: i64,
    /// T: the faces on surfaces periodic in both directions.
    pub(crate) doubly_periodic: usize,
}

/// The counts of the formula for the shell.
pub(crate) fn euler_terms(shell: ShellRef<'_>) -> EulerTerms {
    let faces: Vec<FaceId> = shell.faces().map(|f| f.id()).collect();
    terms_of(shell.world(), &faces)
}

/// The counts of the formula over the faces of one shell.
///
/// # Cost
/// O(lanes · log) with ordered sets; allocations for the sets.
fn terms_of(world: &World, faces: &[FaceId]) -> EulerTerms {
    let mut vertices = BTreeSet::new();
    let mut edges = BTreeSet::new();
    let mut boundary: Vec<EdgeId> = Vec::new();
    let mut face_term = 0;
    let mut doubly_periodic = 0;
    for &f in faces {
        let face = world.face(f);
        face_term += 2 - face.data().loops.len() as i64;
        if face.surface().is_doubly_periodic() {
            doubly_periodic += 1;
        }
        for lane in face.lanes() {
            let edge = lane.edge();
            let data = edge.data();
            if let (Some(s), Some(e)) = (data.start, data.end) {
                vertices.insert(s);
                vertices.insert(e);
                edges.insert(edge.id());
            }
            if data.lane_count() == 1 {
                boundary.push(edge.id());
            }
        }
    }
    EulerTerms {
        vertices: vertices.len() as i64,
        edges: edges.len() as i64,
        face_term,
        boundaries: boundary_chains(world, &boundary),
        doubly_periodic,
    }
}

/// The number of closed chains of boundary edges: components of the edges joined at shared vertices; a ring edge is
/// a chain of its own.
fn boundary_chains(world: &World, boundary: &[EdgeId]) -> i64 {
    let mut sets = DisjointSets::new(boundary.len());
    let mut at_vertex: BTreeMap<VertexId, usize> = BTreeMap::new();
    for (i, &e) in boundary.iter().enumerate() {
        let data = world.edges.get(e);
        for v in data.vertices() {
            match at_vertex.get(&v) {
                Some(&j) => sets.union(i, j),
                None => {
                    at_vertex.insert(v, i);
                }
            }
        }
    }
    (0..boundary.len()).filter(|&i| sets.find(i) == i).count() as i64
}

impl World {
    /// Checks the combinatorial invariants of the whole world and returns every violation, not only the first:
    ///
    /// - every object is reachable from the bodies, and every relation is stored in both directions;
    /// - a body has shells, a sheet exactly one; every shell has faces;
    /// - every loop is chained; every edge has one or two lanes, two of them one `Along` and one `Against`, both in the
    ///   same shell; the curve of every ring edge repeats over its range; every vertex has edges;
    /// - the shells of a solid are closed;
    /// - per shell χ′ = V − E + Σ_f (2 − L_f) + B is even and at most 2 + 2 T (independent of the genus of the faces,
    ///   which needs the windings and is checked by the full check);
    /// - with [`CheckScope::Feature`], every edge and every vertex has a name (bodies and faces always have one).
    ///
    /// The checks of shells and the formula run only when every relation holds, because they follow the relations.
    ///
    /// # Cost
    /// O(objects of the world · log), with ordered sets; about 5 to 20 ms at 20,000 faces.
    pub fn check_topology(&self, scope: CheckScope) -> Vec<CheckError> {
        let mut errors = Vec::new();
        let one_way = |kind, index: u32| CheckError::OneWay { kind, index };
        let mut shells = BTreeSet::new();
        for (b, body) in self.bodies.iter() {
            let count = body.shells.len();
            if count == 0 || (body.kind == BodyKind::Sheet && count != 1) {
                errors.push(CheckError::ShellCount { body: b, count });
            }
            for s in body.shells.iter() {
                match self.shells.try_get(s) {
                    Some(shell) if shell.body == b => {
                        shells.insert(s);
                    }
                    _ => errors.push(one_way(TopologyKind::Body, b.index())),
                }
            }
        }
        for (s, _) in self.shells.iter() {
            if !shells.contains(&s) {
                errors.push(CheckError::Unreachable {
                    kind: TopologyKind::Shell,
                    index: s.index(),
                });
            }
        }
        let mut faces_of: BTreeMap<ShellId, Vec<FaceId>> = BTreeMap::new();
        let mut loops = BTreeSet::new();
        for (f, face) in self.faces.iter() {
            if !shells.contains(&face.shell) {
                errors.push(CheckError::Unreachable {
                    kind: TopologyKind::Face,
                    index: f.index(),
                });
                continue;
            }
            faces_of.entry(face.shell).or_default().push(f);
            for l in face.loops.iter() {
                match self.loops.try_get(l) {
                    Some(r#loop) if r#loop.face == f => {
                        loops.insert(l);
                    }
                    _ => errors.push(one_way(TopologyKind::Face, f.index())),
                }
            }
        }
        for &s in &shells {
            if !faces_of.contains_key(&s) {
                errors.push(CheckError::EmptyShell { shell: s });
            }
        }
        let mut lanes: BTreeSet<LaneId> = BTreeSet::new();
        for (l, r#loop) in self.loops.iter() {
            if !loops.contains(&l) {
                errors.push(CheckError::Unreachable {
                    kind: TopologyKind::Loop,
                    index: l.index(),
                });
                continue;
            }
            let mut related = true;
            for lane in r#loop.lanes.iter() {
                match self.lanes.try_get(lane) {
                    Some(data) if data.r#loop == l => {
                        lanes.insert(lane);
                        if !self
                            .edges
                            .try_get(data.edge)
                            .is_some_and(|e| e.lanes().any(|x| x == lane))
                        {
                            errors.push(one_way(TopologyKind::Lane, lane.index()));
                            related = false;
                        }
                    }
                    _ => {
                        errors.push(one_way(TopologyKind::Loop, l.index()));
                        related = false;
                    }
                }
            }
            if related && !self.is_chained(l) {
                errors.push(CheckError::LoopGap { r#loop: l });
            }
        }
        for (lane, _) in self.lanes.iter() {
            if !lanes.contains(&lane) {
                errors.push(CheckError::Unreachable {
                    kind: TopologyKind::Lane,
                    index: lane.index(),
                });
            }
        }
        let mut vertices = BTreeSet::new();
        for (e, edge) in self.edges.iter() {
            let count = edge.lane_count();
            if count == 0 {
                errors.push(CheckError::EdgeLanes { edge: e, count });
                continue;
            }
            if edge.lanes().any(|l| !lanes.contains(&l)) {
                errors.push(one_way(TopologyKind::Edge, e.index()));
                continue;
            }
            for v in edge.vertices() {
                if self.vertices.try_get(v).is_some_and(|x| x.edges.contains(e)) {
                    vertices.insert(v);
                } else {
                    errors.push(one_way(TopologyKind::Edge, e.index()));
                }
            }
            if edge.is_ring() && !self.edge(e).repeats_over_range() {
                errors.push(CheckError::SeamedRing { edge: e });
            }
            if count == 2 {
                let mut it = edge.lanes().map(|l| self.lanes.get(l));
                let (a, b) = (it.next().expect("two lanes"), it.next().expect("two lanes"));
                if a.direction == b.direction {
                    errors.push(CheckError::SameDirection { edge: e });
                }
                let shell_of = |lane: &crate::Lane| self.faces.get(self.loops.get(lane.r#loop).face).shell;
                if shell_of(a) != shell_of(b) {
                    errors.push(CheckError::CrossShell { edge: e });
                }
            }
            if scope == CheckScope::Feature && edge.name.is_none() {
                errors.push(CheckError::Unnamed {
                    kind: TopologyKind::Edge,
                    index: e.index(),
                });
            }
        }
        for (v, vertex) in self.vertices.iter() {
            if vertex.edges.is_empty() {
                errors.push(CheckError::VertexWithoutEdges { vertex: v });
                continue;
            }
            let ends_here = |e: EdgeId| {
                self.edges
                    .try_get(e)
                    .is_some_and(|x| x.start == Some(v) || x.end == Some(v))
            };
            if !vertex.edges.iter().all(ends_here) {
                errors.push(one_way(TopologyKind::Vertex, v.index()));
            } else if !vertices.contains(&v) {
                errors.push(CheckError::Unreachable {
                    kind: TopologyKind::Vertex,
                    index: v.index(),
                });
            }
            if scope == CheckScope::Feature && vertex.name.is_none() {
                errors.push(CheckError::Unnamed {
                    kind: TopologyKind::Vertex,
                    index: v.index(),
                });
            }
        }
        if !errors.is_empty() {
            return errors;
        }
        for (&s, faces) in &faces_of {
            self.check_shell(s, faces, &mut errors);
        }
        errors
    }

    /// True if the loop is not empty and each lane ends at the vertex at which the next begins; a ring edge forms a
    /// loop alone.
    fn is_chained(&self, r#loop: LoopId) -> bool {
        let lanes = &self.loops.get(r#loop).lanes;
        if lanes.is_empty() {
            return false;
        }
        let ends = |lane: LaneId| {
            let l = self.lanes.get(lane);
            self.edges.get(l.edge).vertices_along(l.direction)
        };
        (0..lanes.len()).all(|i| {
            let (start, end) = ends(lanes.get(i));
            if start.is_none() {
                return lanes.len() == 1;
            }
            end == ends(lanes.get((i + 1) % lanes.len())).0
        })
    }

    /// The closedness of a shell of a solid and the reduced Euler–Poincaré formula.
    fn check_shell(&self, shell: ShellId, faces: &[FaceId], errors: &mut Vec<CheckError>) {
        let solid = self.bodies.get(self.shells.get(shell).body).kind == BodyKind::Solid;
        if solid {
            let open: Vec<FaceId> = faces
                .iter()
                .copied()
                .filter(|&f| self.face(f).lanes().any(|l| l.edge().data().lane_count() != 2))
                .collect();
            if !open.is_empty() {
                errors.push(CheckError::OpenShell { shell, faces: open });
            }
        }
        let t = terms_of(self, faces);
        let characteristic = t.vertices - t.edges + t.face_term + t.boundaries;
        let bound = 2 + 2 * t.doubly_periodic as i64;
        if characteristic % 2 != 0 || characteristic > bound {
            errors.push(CheckError::EulerPoincare {
                shell,
                characteristic,
                doubly_periodic: t.doubly_periodic,
            });
        }
    }
}
