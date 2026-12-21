//! Copying a Body or a Face, transferring a Body between Worlds, and compacting the World.

use std::collections::BTreeMap;

use pm_arena::{Arena, Id};

use pm_geometry::PCurve;
use pm_naming::Name;
use pm_numerics::largest_tolerance;

use crate::ids::{BodyId, EdgeId, FaceId, ShellId, VertexId};
use crate::objects::{BlendSide, BodyKind, Direction, Edge, Face, Vertex};
use crate::spec::{LaneSpec, LoopSpec};
use crate::world::World;

/// A copy of a body ([`World::copy_body_mapped`]).
///
/// Invariant: `faces` pairs every face of the original, in the order of their IDs, with its copy in `body`; `edges`
/// pairs every edge of the original, in the order it first occurs in the loops of those faces, with its copy.
/// Established by [`World::copy_body_mapped`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyCopy {
    /// The copy.
    pub body: BodyId,
    /// Per face of the original its copy.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Per edge of the original its copy.
    pub edges: Vec<(EdgeId, EdgeId)>,
}

/// What a copy of a body takes from its world ([`World::copied`]): the kind and the name of the body, its shells, and
/// the objects of its faces with the IDs they have there, each face with its loops as the edge, the direction and the
/// curve of every lane.
struct CopiedBody {
    kind: BodyKind,
    name: Name,
    shells: Vec<ShellId>,
    vertices: Vec<(VertexId, Vertex)>,
    edges: Vec<(EdgeId, Edge)>,
    faces: Vec<CopiedFace>,
}

/// A face as a copy takes it: its ID, its data and per loop per lane the edge, the direction, the curve and the side
/// of a blend it records.
type CopiedFace = (FaceId, Face, Vec<Vec<(EdgeId, Direction, PCurve, Option<BlendSide>)>>);

impl World {
    /// A new body of the same kind with a copy of every shell, face, loop, lane, edge and vertex of `body`, in the same
    /// order and with the same connections. The copy shares all geometry (geometry is immutable and shared, and a
    /// shared surface is what lets exact cases recognize two faces on the same surface) and takes over names,
    /// facing, direction, blend, the sides of blends the lanes record, smoothness and tolerances. `body` stays unchanged. The only method that multiplies
    /// topology; the copy carries the same names, which the feature layer tells apart at the end of the feature.
    ///
    /// Order: the faces in the order of their IDs, the edges and vertices in the order they first occur in the loops;
    /// then the body, its shells, the vertices, the edges and the faces with `add_face`.
    ///
    /// # Cost
    /// O(objects of the body), about 11 objects per face, no geometry; plus O(faces of the world) for finding the
    /// faces and the maps of the IDs, O(objects) large, freed afterwards.
    pub fn copy_body(&mut self, body: BodyId) -> BodyId {
        self.copy_body_mapped(body).body
    }

    /// The copy of [`World::copy_body`], with the copy of every face of `body`: what a caller needs that changes
    /// some faces of the copy.
    ///
    /// # Cost
    /// That of [`World::copy_body`], and a pair of IDs per face and per edge.
    pub fn copy_body_mapped(&mut self, body: BodyId) -> BodyCopy {
        let copied = self.copied(body);
        self.add_copied(copied)
    }

    /// A copy in this world of the body `body` of the world `source`, as [`World::copy_body`] makes it within one
    /// world: the same objects in the same order with the same connections, sharing all geometry, with names, facing,
    /// direction, blend, smoothness and tolerances. E.g. a body built in a copy of the world, which the world takes
    /// over without anything else of the copy.
    ///
    /// This world admits the tolerances the copy carries ([`World::raise_tolerance_bound`] to the largest of them): a
    /// body read from a file may carry more than [`pm_numerics::MAX_LOCAL_TOL`], which its own world admitted.
    ///
    /// # Returns
    /// The copy, with the copy of every face of `body`.
    ///
    /// # Preconditions
    /// `body` is a body of `source`.
    ///
    /// # Cost
    /// That of [`World::copy_body`].
    pub fn copy_body_from(&mut self, source: &World, body: BodyId) -> BodyCopy {
        let copied = source.copied(body);
        self.add_copied(copied)
    }

    /// Everything a copy of `body` takes from this world, read before anything is written: the copy writes into the
    /// shared arenas only once no other version holds what it reads, so that it copies no nodes for the reading.
    ///
    /// # Cost
    /// That of [`World::copy_body`] without the writing.
    fn copied(&self, body: BodyId) -> CopiedBody {
        let original = self.bodies.get(body).clone();
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        self.copied_faces(faces, original.kind, original.name, original.shells.iter().collect())
    }

    /// Copies one Face with all its Loops into a separate sheet named `name`. The order of the Loops and
    /// Lanes, the names of all cells, their geometry and tolerances are preserved. The sheet carries no
    /// blend or smoothness information about the neighbours of the Face.
    ///
    /// # Preconditions
    /// `face` belongs to this World and its boundary consists of disjoint simple Loops.
    ///
    /// # Cost
    /// O(n log n) time and O(n) storage for n boundary cells. One copy per cell.
    pub fn copy_face_sheet(&mut self, face: FaceId, name: Name) -> BodyId {
        assert!(
            self.face(face).has_simple_boundary(),
            "a sheet copy needs a simple Face boundary"
        );
        let shell = self.faces.get(face).shell;
        let mut copied = self.copied_faces(vec![face], BodyKind::Sheet, name, vec![shell]);
        for (_, edge) in &mut copied.edges {
            edge.smooth = false;
        }
        let (_, data, loops) = &mut copied.faces[0];
        data.blend = None;
        for (_, _, _, side) in loops.iter_mut().flatten() {
            *side = None;
        }
        self.add_copied(copied).body
    }

    /// Gathers the cells of `faces` with the Shells and Body data for the copy, before writing to any arena.
    fn copied_faces(&self, faces: Vec<FaceId>, kind: BodyKind, name: Name, shells: Vec<ShellId>) -> CopiedBody {
        let (edges, vertices) = self.edges_and_vertices(&faces);
        CopiedBody {
            kind,
            name,
            shells,
            vertices: vertices
                .into_iter()
                .map(|v| (v, self.vertices.get(v).clone()))
                .collect(),
            edges: edges.into_iter().map(|e| (e, self.edges.get(e).clone())).collect(),
            faces: faces
                .into_iter()
                .map(|face| {
                    let data = self.faces.get(face).clone();
                    let loops = data
                        .loops
                        .iter()
                        .map(|l| {
                            self.loops
                                .get(l)
                                .lanes
                                .iter()
                                .map(|lane| {
                                    let lane = self.lanes.get(lane);
                                    (lane.edge, lane.direction, lane.pcurve.clone(), lane.blend_side)
                                })
                                .collect()
                        })
                        .collect();
                    (face, data, loops)
                })
                .collect(),
        }
    }

    /// Adds the copy `copied` read by [`World::copied`] to this world, in the order of [`World::copy_body`]; the world
    /// admits the tolerances of the copy ([`World::raise_tolerance_bound`]).
    ///
    /// # Cost
    /// That of [`World::copy_body`] without the reading.
    fn add_copied(&mut self, copied: CopiedBody) -> BodyCopy {
        // What the copy carries, this world admits: within one world nothing rises.
        let vertices = copied.vertices.iter().filter_map(|(_, vertex)| vertex.tol);
        let edges = copied.edges.iter().filter_map(|(_, edge)| edge.tol);
        self.raise_tolerance_bound(largest_tolerance(vertices.chain(edges)));
        let copy = self.add_body(copied.kind, copied.name);
        let mut shell_map = BTreeMap::new();
        for shell in copied.shells {
            shell_map.insert(shell, self.add_shell(copy));
        }
        let mut vertex_map = BTreeMap::new();
        for (v, data) in copied.vertices {
            vertex_map.insert(v, self.add_vertex(data.point, data.tol, data.name));
        }
        let mut edge_map = BTreeMap::new();
        let mut edge_pairs = Vec::with_capacity(copied.edges.len());
        for (e, data) in copied.edges {
            let start = data.start.map(|v| vertex_map[&v]);
            let end = data.end.map(|v| vertex_map[&v]);
            let new = self.add_edge(data.curve, data.t0, data.t1, start, end, data.tol, data.name);
            self.edges.get_mut(new).smooth = data.smooth;
            edge_map.insert(e, new);
            edge_pairs.push((e, new));
        }
        let mut face_map = Vec::with_capacity(copied.faces.len());
        for (face, data, loops) in copied.faces {
            let sides: Vec<Option<BlendSide>> = loops.iter().flatten().map(|lane| lane.3).collect();
            let loops = loops
                .into_iter()
                .map(|lanes| LoopSpec {
                    lanes: lanes
                        .into_iter()
                        .map(|(edge, direction, pcurve, _)| LaneSpec {
                            edge: edge_map[&edge],
                            direction,
                            pcurve,
                        })
                        .collect(),
                })
                .collect();
            let new = self.add_face(
                shell_map[&data.shell],
                data.surface,
                data.facing,
                data.name,
                data.blend,
                loops,
            );
            self.face_mut(new).set_blend_sides(&sides);
            face_map.push((face, new));
        }
        BodyCopy {
            body: copy,
            faces: face_map,
            edges: edge_pairs,
        }
    }

    /// Compacts every arena and rewrites every reference to the new IDs. All IDs change, and the new world shares
    /// nothing with other versions; useful only when no old versions are needed any more, e.g. when saving. Consumes
    /// the world, so that objects in nodes no other version shares are moved instead of copied.
    ///
    /// # Cost
    /// O(objects of the world), a full copy of the live objects, and one map of the IDs per kind.
    pub fn compact(self) -> World {
        let (mut bodies, body_map) = self.bodies.compact();
        let (mut shells, shell_map) = self.shells.compact();
        let (mut faces, face_map) = self.faces.compact();
        let (mut loops, loop_map) = self.loops.compact();
        let (mut lanes, lane_map) = self.lanes.compact();
        let (mut edges, edge_map) = self.edges.compact();
        let (mut vertices, vertex_map) = self.vertices.compact();
        fn to<I: Id>(map: &[Option<I>], id: I) -> I {
            map[id.index() as usize].expect("every reference points at a live object, kept by every method")
        }
        rewrite(&mut bodies, |b| b.shells.map_in_place(|s| to(&shell_map, s)));
        rewrite(&mut shells, |s| s.body = to(&body_map, s.body));
        rewrite(&mut faces, |f| {
            f.shell = to(&shell_map, f.shell);
            f.loops.map_in_place(|l| to(&loop_map, l));
        });
        rewrite(&mut loops, |l| {
            l.face = to(&face_map, l.face);
            l.lanes.map_in_place(|x| to(&lane_map, x));
        });
        rewrite(&mut lanes, |l| {
            l.r#loop = to(&loop_map, l.r#loop);
            l.edge = to(&edge_map, l.edge);
        });
        rewrite(&mut edges, |e| {
            e.lanes = e.lanes.map(|l| l.map(|l| to(&lane_map, l)));
            e.start = e.start.map(|v| to(&vertex_map, v));
            e.end = e.end.map(|v| to(&vertex_map, v));
        });
        rewrite(&mut vertices, |v| v.edges.map_in_place(|e| to(&edge_map, e)));
        World {
            tolerance_bound: self.tolerance_bound,
            scope: self.scope.clone(),
            bodies,
            shells,
            faces,
            loops,
            lanes,
            edges,
            vertices,
        }
    }
}

/// Applies `f` to every object of a freshly compacted arena.
fn rewrite<I: Id, T: Clone>(arena: &mut Arena<I, T>, mut f: impl FnMut(&mut T)) {
    let ids: Vec<I> = arena.iter().map(|(id, _)| id).collect();
    for id in ids {
        f(arena.get_mut(id));
    }
}
