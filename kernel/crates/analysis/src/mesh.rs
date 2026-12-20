//! The meshes of the faces of a world, incremental from version to version.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_arena::{ArenaChange, PersistentMap};
use pm_numerics::{Vec2, Vec3, compare_exact};
use pm_topology::{BodyId, EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::boundary::Boundaries;
use crate::tessellate::PlaneRegion;
use pm_trace::map_slots;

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
/// The mesh names its face, edges and vertices by ID in the world it was made for, not by name, so it can be drawn
/// for a world in the middle of a feature; whoever holds the world resolves the names.
///
/// The mesh records what its points sample, so that the meshes of the faces of a body can be joined into one mesh by
/// the topology ([`crate::BodyMesh`]): per point of a lane the sample of its edge ([`MeshEdge::samples`]), and the
/// points that are further copies of another point of the face ([`FaceMesh::copies`]). Neither changes a triangle.
///
/// Invariants: `points`, `normals` and `uvs` have one entry per point; `side_normals` three per triangle; every index
/// is below the number of points; `copies` holds every point that lies at one place of the face with a point of a
/// smaller index, with the smallest of them, in ascending order of the points. Established by the tessellation.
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
    /// The normal of the face at the middle (in (u, v)) of each side of each triangle, three per triangle in
    /// the order of its sides (corner 0 to 1, 1 to 2, 2 to 0). The renderer interpolates the normal quadratically with
    /// them, so that large triangles over curved faces shade without visible facets.
    pub side_normals: Vec<Vec3>,
    /// The boundary of the face, one polyline per lane.
    pub edges: Vec<MeshEdge>,
    /// The corners of the face, one per vertex.
    pub vertices: Vec<MeshVertex>,
    /// False if the refinement stopped at the most points a mesh may have before every triangle met the
    /// quality, so that whoever shows the mesh can tell that it is coarser than asked for.
    pub complete: bool,
    /// For every point that is a further copy of a point of the face, the point and its first copy (the smallest
    /// index of the points at that place of the face), in ascending order of the points: the two copies of a point on
    /// the line where the mesh of a periodic surface closes (the seam of a strip, the opposite sides and the four
    /// corners of the rectangle of a face around a torus), and the points on one pole of the surface (the apex of a
    /// cone, a pole of a sphere), which are one point at every value of the coordinate along the pole. Copies lie at
    /// one place of the surface up to its rounding, at different (u, v); a plane has none.
    pub copies: Vec<(u32, u32)>,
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
    /// Per entry of `indices` the position of the parameter of the point among the samples the faces of the edge
    /// share ([`Tessellation::samples`], ascending from t0 to t1): 0 at t0, the last at t1. A point the lane passes
    /// twice where it crosses the seam (both copies) has the same sample twice; every sample of the edge occurs at
    /// least once.
    pub samples: Vec<u32>,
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

/// The triangulation of the boundary of one face alone ([`crate::AnalysisWorld::boundary_meshes`]): the region it covers
/// in the parameters of its surface.
///
/// Invariant: every index of `triangles` is below the number of corners. Established by the tessellation.
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryMesh {
    /// (u, v) at each corner, unrolled as in [`FaceMesh::uvs`]: the samples of the lanes, and points along the line
    /// where the mesh of a periodic surface closes, there once on each side.
    pub uvs: Vec<Vec2>,
    /// Indices into `uvs`, three per triangle, counterclockwise seen from outside.
    pub triangles: Vec<u32>,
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
    /// A face counts as changed if its own arena entry changed, if a loop, lane, edge or vertex of it changed (also
    /// only by its name), or if a neighbour asks for other samples at an edge they share.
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
        let touched = new.changed_faces(old);
        let mut removed_faces = Vec::new();
        let mut removed_edges = Vec::new();
        let mut map = self.faces.clone();
        for change in new.faces().diff(old.faces()) {
            if let ArenaChange::Removed(face) = change {
                map.remove(&face);
                removed_faces.push(face);
            }
        }
        for change in new.edges().diff(old.edges()) {
            if let ArenaChange::Removed(edge) = change {
                removed_edges.push(edge);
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

/// See [`crate::AnalysisWorld::meshes`].
pub(crate) fn meshes_of(world: &World, faces: &[FaceId], quality: MeshQuality) -> Vec<FaceMesh> {
    let bodies: BTreeSet<BodyId> = faces.iter().map(|&f| world.face(f).body().id()).collect();
    let around: Vec<FaceId> = bodies
        .iter()
        .flat_map(|&b| world.body(b).faces().map(|f| f.id()))
        .collect();
    let (_, regions) = Boundaries::new(world, &around, quality);
    map_slots(Module::Analysis, &regions_of(&regions, faces), |region| {
        region.mesh(quality)
    })
}

/// See [`crate::AnalysisWorld::boundary_meshes`].
pub(crate) fn boundary_meshes_of(world: &World, faces: &[(FaceId, f64)], quality: MeshQuality) -> Vec<BoundaryMesh> {
    let (_, regions) = Boundaries::asked(world, faces, quality);
    let ids: Vec<FaceId> = faces.iter().map(|&(f, _)| f).collect();
    regions_of(&regions, &ids)
        .into_iter()
        .map(PlaneRegion::boundary_mesh)
        .collect()
}

/// The regions of the faces `faces` among `regions`, which come in the order of the face IDs.
///
/// # Preconditions
/// `regions` holds every face of `faces`.
fn regions_of<'a, 'w>(regions: &'a [(FaceId, PlaneRegion<'w>)], faces: &[FaceId]) -> Vec<&'a PlaneRegion<'w>> {
    faces
        .iter()
        .map(|f| {
            let at = regions
                .binary_search_by_key(f, |&(face, _)| face)
                .expect("a face asked is one of those whose boundaries were decided");
            &regions[at].1
        })
        .collect()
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
