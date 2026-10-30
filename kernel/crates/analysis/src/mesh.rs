//! The meshes of the faces of a world, incremental from version to version.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_arena::{ArenaChange, PersistentMap};
use pm_numerics::{Vec2, Vec3, compare_exact};
use pm_topology::{EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::boundary::Boundaries;
use crate::parallel::map_slots;
use crate::tessellate::PlaneRegion;

/// The quality of a tessellation: a parameter of the application (display, export), not a constant of the kernel.
/// The application derives `chord` from the view, e.g. half a pixel in model units.
///
/// Invariant: both positive. Established by [`MeshQuality::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshQuality {
    chord: f64,
    angle: f64,
}

impl MeshQuality {
    /// The quality with the largest deviation `chord` of the mesh from the surface and of the polylines from the
    /// curves, in mm, and the largest angle `angle` between the normals of neighbouring points, in rad.
    ///
    /// # Preconditions
    /// Both positive and finite.
    pub fn new(chord: f64, angle: f64) -> MeshQuality {
        MeshQuality::checked(chord, angle)
            .unwrap_or_else(|| panic!("a mesh quality is positive and finite, got chord {chord} and angle {angle}"))
    }

    /// The quality of [`MeshQuality::new`] for numbers from outside the kernel, e.g. a request of the UI; none if
    /// either is not positive and finite.
    pub fn checked(chord: f64, angle: f64) -> Option<MeshQuality> {
        // Finite first: a number from outside may be NaN, which the exact comparison does not take.
        let valid = |x: f64| {
            x.is_finite()
                && compare_exact(x, 0.0, "a quality as given, checked as the precondition") == Ordering::Greater
        };
        (valid(chord) && valid(angle)).then_some(MeshQuality { chord, angle })
    }

    /// The largest deviation of the mesh from the surface and of the polylines from the curves, in mm.
    pub fn chord(&self) -> f64 {
        self.chord
    }

    /// The largest angle between the normals of neighbouring points, in rad.
    pub fn angle(&self) -> f64 {
        self.angle
    }
}

/// The mesh of one face: triangles for shading and picking, the boundary as polylines on the points of the mesh.
///
/// The indices are local to the face. Two faces at an edge both have a [`MeshEdge`] for it, with points of their own
/// at the same parameters of the edge ([`Tessellation::samples`]), so at the same places in space (within the
/// tolerance of the edge), and in opposite directions. On a periodic surface
/// the points on the line where the mesh closes in the parameter plane occur twice, once on each side, at the same
/// place in space; the topology is spared the seam.
///
/// Deviation: the mesh names its face, edges and vertices by ID in the world it was made for, not by name. So it can
/// be drawn for a world in the middle of a feature, whose new edges and vertices have no names yet (the trace, a
/// debugger); whoever holds the world resolves the names (the session, for what it sends to the UI).
///
/// Invariants: `points`, `normals` and `uvs` have one entry per point; `side_normals` three per triangle; every index
/// is below the number of points. Established by the tessellation.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceMesh {
    /// The face.
    pub face: FaceId,
    /// The corners of all triangles, each once.
    pub points: Vec<Vec3>,
    /// The normal of the face at each point, out of the material.
    pub normals: Vec<Vec3>,
    /// (u, v) at each point, unrolled, for picking and questions back to the kernel.
    pub uvs: Vec<Vec2>,
    /// Indices into `points`, three per triangle, counterclockwise seen from outside.
    pub triangles: Vec<u32>,
    /// Addition: the normal of the face at the middle (in (u, v)) of each side of each triangle, three per triangle in
    /// the order of its sides (corner 0 to 1, 1 to 2, 2 to 0). The renderer interpolates the normal quadratically with
    /// them, so that large triangles over curved faces shade without visible facets.
    pub side_normals: Vec<Vec3>,
    /// The boundary of the face, one polyline per lane.
    pub edges: Vec<MeshEdge>,
    /// The corners of the face, one per vertex.
    pub vertices: Vec<MeshVertex>,
    /// Addition: false if the refinement stopped at the most points a mesh may have before every triangle met the
    /// quality, so that whoever shows the mesh can tell that it is coarser than asked for.
    pub complete: bool,
}

/// The boundary of a face along one lane.
///
/// Where a lane crosses the line on which the mesh of a periodic surface closes, its polyline passes both copies of
/// the point there, one after the other: two consecutive indices at the same place in space, which are no side of a
/// triangle.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshEdge {
    /// The edge.
    pub edge: EdgeId,
    /// Points of the mesh on the lane, in the direction of travel of the lane; consecutive ones form the segments.
    pub indices: Vec<u32>,
    /// The unit tangent of the curve at each point, in the direction of travel of the lane.
    pub tangents: Vec<Vec3>,
    /// The curvature vector at each point: towards the centre of curvature, of length 1/r; zero on a line.
    pub curvatures: Vec<Vec3>,
}

/// A corner of a face.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshVertex {
    /// The vertex.
    pub vertex: VertexId,
    /// The point of the mesh at its place.
    pub index: u32,
}

/// The meshes of the faces of one version of a world, at one quality. Lies next to the state, not in it: the state
/// belongs to the feature layer above. The samples of every edge are decided for all faces at it before any face is
/// meshed, so that the meshes of two faces meet at their edge in the same points.
///
/// Invariant: one mesh per live face of the world it was made for, at `quality`, each from the shared samples of
/// `boundaries`. Established by [`Tessellation::new`] and [`Tessellation::updated`].
///
/// # Cost
/// The meshes, plus per face what it asks of its edges and per edge its samples; a mesh unchanged from the previous
/// version is shared, not copied.
#[derive(Clone, Debug)]
pub struct Tessellation {
    faces: PersistentMap<FaceId, Arc<FaceMesh>>,
    boundaries: Boundaries,
    quality: MeshQuality,
}

impl Tessellation {
    /// The meshes of all faces of the world: first the samples of the edges, then the faces computed in parallel per
    /// face and entered in the order of the face IDs.
    ///
    /// # Cost
    /// The tessellation of every face, spread over the threads, plus a triangulation of the boundary of every face
    /// alone (and a second one where the samples its edges share differ from its own).
    pub fn new(world: &World, quality: MeshQuality) -> Tessellation {
        let faces: Vec<FaceId> = world.faces().iter().map(|(f, _)| f).collect();
        Trace::span(Span::Tessellation, Module::Analysis, || {
            let (boundaries, regions) = Boundaries::new(world, &faces, quality);
            Tessellation {
                faces: mesh(&regions, quality, PersistentMap::new()),
                boundaries,
                quality,
            }
        })
    }

    /// The tessellation of `new` from this one, which belongs to `old`: only faces whose mesh can have changed are
    /// tessellated, removed faces drop out, every other face shares its mesh with this one. At another quality every
    /// face is tessellated anew. The result is the one of [`Tessellation::new`] for `new`.
    ///
    /// Deviation: not only the faces the comparison of the face arenas reports. A mesh depends on the loops, lanes,
    /// edges and vertices of its face as well (a split edge changes a loop, a moved vertex its edges), so the changes
    /// of those arenas are followed up to their faces in `new`; and on the samples its edges share with their other
    /// faces, so a face whose neighbour asks for other samples at their edge is tessellated too. A renamed edge or
    /// vertex gives its faces new meshes as well, although their numbers are the same: whoever sends meshes with
    /// names sees the change by the new mesh.
    ///
    /// # Preconditions
    /// `old` and `new` belong to the same family; this tessellation was made for `old`.
    ///
    /// # Cost
    /// O(changes · neighbours) for finding the faces, plus their tessellation and that of their neighbours whose
    /// shared samples change.
    pub fn updated(&self, old: &World, new: &World, quality: MeshQuality) -> Tessellation {
        if quality != self.quality {
            return Tessellation::new(new, quality);
        }
        let mut touched = BTreeSet::new();
        let mut removed_faces = Vec::new();
        let mut removed_edges = Vec::new();
        let mut map = self.faces.clone();
        for change in new.faces().diff(old.faces()) {
            match change {
                ArenaChange::Added(f) | ArenaChange::Changed(f) => {
                    touched.insert(f);
                }
                ArenaChange::Removed(f) => {
                    map.remove(&f);
                    removed_faces.push(f);
                }
            }
        }
        for change in new.loops().diff(old.loops()) {
            if let ArenaChange::Added(l) | ArenaChange::Changed(l) = change {
                touched.insert(new.r#loop(l).face().id());
            }
        }
        for change in new.lanes().diff(old.lanes()) {
            if let ArenaChange::Added(l) | ArenaChange::Changed(l) = change {
                touched.insert(new.lane(l).face().id());
            }
        }
        for change in new.edges().diff(old.edges()) {
            match change {
                ArenaChange::Added(e) | ArenaChange::Changed(e) => {
                    touched.extend(new.edge(e).lanes().map(|l| l.face().id()));
                }
                ArenaChange::Removed(e) => removed_edges.push(e),
            }
        }
        for change in new.vertices().diff(old.vertices()) {
            if let ArenaChange::Added(v) | ArenaChange::Changed(v) = change {
                for e in new.vertex(v).edges() {
                    touched.extend(e.lanes().map(|l| l.face().id()));
                }
            }
        }
        Trace::span(Span::Tessellation, Module::Analysis, || {
            let (boundaries, regions) = self
                .boundaries
                .updated(new, quality, &touched, &removed_faces, &removed_edges);
            Tessellation {
                faces: mesh(&regions, quality, map),
                boundaries,
                quality,
            }
        })
    }

    /// The parameters, ascending from t0 to t1, at which the meshes of all faces at `edge` sample it; none if the
    /// edge does not exist in the world of the tessellation or no face lies at it.
    pub fn samples(&self, edge: EdgeId) -> Option<&[f64]> {
        self.boundaries.samples(edge)
    }

    /// The mesh of a face, empty if the face does not exist in the world of the tessellation.
    pub fn face(&self, face: FaceId) -> Option<&Arc<FaceMesh>> {
        self.faces.get(&face)
    }

    /// The number of meshes.
    pub fn len(&self) -> usize {
        self.faces.len()
    }

    /// True if there is no mesh.
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
    }

    /// The quality.
    pub fn quality(&self) -> MeshQuality {
        self.quality
    }
}

/// Meshes the `regions` of their faces in parallel and enters them into `map` in their order.
fn mesh(
    regions: &[(FaceId, PlaneRegion<'_>)],
    quality: MeshQuality,
    mut map: PersistentMap<FaceId, Arc<FaceMesh>>,
) -> PersistentMap<FaceId, Arc<FaceMesh>> {
    let meshes = map_slots(Module::Analysis, regions, |(_, region)| region.mesh(quality));
    for ((f, _), mesh) in regions.iter().zip(meshes) {
        map.set(*f, Arc::new(mesh));
    }
    map
}
