//! Copying a body within the world and compacting the world.

use std::collections::BTreeMap;

use pm_arena::{Arena, Id};

use crate::ids::{BodyId, FaceId};
use crate::spec::{LaneSpec, LoopSpec};
use crate::world::World;

/// A copy of a body ([`World::copy_body_mapped`]).
///
/// Invariant: `faces` pairs every face of the original, in the order of their IDs, with its copy in `body`.
/// Established by [`World::copy_body_mapped`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyCopy {
    /// The copy.
    pub body: BodyId,
    /// Per face of the original its copy.
    pub faces: Vec<(FaceId, FaceId)>,
}

impl World {
    /// A new body of the same kind with a copy of every shell, face, loop, lane, edge and vertex of `body`, in the same
    /// order and with the same connections. The copy shares all geometry (geometry is immutable and shared, and a
    /// shared surface is what lets exact cases recognize two faces on the same surface) and takes over names,
    /// facing, direction, blend, smoothness and tolerances. `body` stays unchanged. The only method that multiplies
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
    /// That of [`World::copy_body`], and a pair of IDs per face.
    pub fn copy_body_mapped(&mut self, body: BodyId) -> BodyCopy {
        let original = self.bodies.get(body).clone();
        let faces: Vec<FaceId> = self.body(body).faces().map(|f| f.id()).collect();
        let (edges, vertices) = self.edges_and_vertices(&faces);
        let copy = self.add_body(original.kind, original.name.clone());
        let mut shell_map = BTreeMap::new();
        for shell in original.shells.iter() {
            shell_map.insert(shell, self.add_shell(copy));
        }
        let mut vertex_map = BTreeMap::new();
        for v in vertices {
            let data = self.vertices.get(v).clone();
            vertex_map.insert(v, self.insert_vertex(data.point, (data.tol, data.stepped), data.name));
        }
        let mut edge_map = BTreeMap::new();
        for e in edges {
            let data = self.edges.get(e).clone();
            let start = data.start.map(|v| vertex_map[&v]);
            let end = data.end.map(|v| vertex_map[&v]);
            let new = self.insert_edge(
                data.curve,
                (data.t0, data.t1),
                (start, end),
                (data.tol, data.stepped),
                data.name,
            );
            self.edges.get_mut(new).smooth = data.smooth;
            edge_map.insert(e, new);
        }
        let mut face_map = Vec::with_capacity(faces.len());
        for face in faces {
            let data = self.faces.get(face).clone();
            let loops = data
                .loops
                .iter()
                .map(|l| LoopSpec {
                    lanes: self
                        .loops
                        .get(l)
                        .lanes
                        .iter()
                        .map(|lane| {
                            let lane = self.lanes.get(lane);
                            LaneSpec {
                                edge: edge_map[&lane.edge],
                                direction: lane.direction,
                                pcurve: lane.pcurve.clone(),
                            }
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
            face_map.push((face, new));
        }
        BodyCopy {
            body: copy,
            faces: face_map,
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
