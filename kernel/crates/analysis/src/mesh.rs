//! The meshes of the faces of a world, incremental from version to version.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_arena::ArenaChange;
use pm_numerics::{Vec2, Vec3, compare_exact};
use pm_topology::{EdgeId, FaceId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::tessellate::{self, Groups};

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
/// tolerance of the edge), and in opposite directions. A surface that closes around a period is triangulated as it
/// closes, without a seam; the mesh has one (u, v) per point, so a triangle that reaches across the line where the
/// period of the face ends takes copies of its corners beyond that line, one period on, at the same place in space.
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
    /// (u, v) at each point, unrolled, for picking and questions back to the kernel. Every triangle is a triangle in
    /// (u, v); on a face that closes around a period the points lie in one period or beside it by a triangle.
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
    /// index of the points at that place of the face), in ascending order of the points: the copies of a point one
    /// period on (in each direction around which the face closes), and the points on one pole of the surface (the apex
    /// of a cone, a pole of a sphere), which are one point at every value of the coordinate along the pole. Copies lie
    /// at one place of the surface up to its rounding, at different (u, v); a face that closes around no period and
    /// has no pole has none.
    pub copies: Vec<(u32, u32)>,
}

/// The boundary of a face along one lane.
///
/// Where the triangles on two neighbouring sides of a lane take the sample between them from different sheets of a
/// periodic surface (the lane crosses the line where the period of the face ends), the polyline passes both copies of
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
    /// twice (both copies, a period apart) has the same sample twice; every sample of the edge occurs at least once.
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
    /// (u, v) at each corner, unrolled as in [`FaceMesh::uvs`]: the samples of the lanes, and on a face that closes
    /// around a period a sample once on every sheet a triangle takes it from.
    pub uvs: Vec<Vec2>,
    /// Indices into `uvs`, three per triangle, counterclockwise seen from outside.
    pub triangles: Vec<u32>,
}

/// The meshes of the faces of one version of a world, at one quality. Lies next to the state, not in it: the state
/// belongs to the feature layer above. The faces are tessellated together, in rounds in which every edge takes the
/// samples its faces ask for, so that the meshes of two faces meet at their edge in the same points.
///
/// Invariant: one mesh per live face of the world it was made for, at `quality`, the meshes of the faces at an edge on
/// the samples of that edge. Established by [`Tessellation::new`] and [`Tessellation::updated`].
///
/// # Cost
/// The meshes, plus per edge its samples and per group of faces that depend on each other a list of them; a mesh
/// unchanged from the previous version is shared, not copied.
#[derive(Clone, Debug)]
pub struct Tessellation {
    groups: Groups,
    quality: MeshQuality,
}

impl Tessellation {
    /// The meshes of all faces of the world: the faces computed in parallel, round by round, and entered in the order
    /// of the face IDs.
    ///
    /// # Cost
    /// The tessellation of every face, spread over the threads.
    pub fn new(world: &World, quality: MeshQuality) -> Tessellation {
        Trace::span(Span::Tessellation, Module::Analysis, || Tessellation {
            groups: tessellate::tessellate(world, quality),
            quality,
        })
    }

    /// The tessellation of `new` from this one, which belongs to `old`: only faces whose mesh can have changed are
    /// tessellated, removed faces drop out, every other face shares its mesh with this one. At another quality every
    /// face is tessellated anew. The result is the one of [`Tessellation::new`] for `new`.
    ///
    /// A face counts as changed if its own arena entry changed, or if a loop, lane, edge or vertex of it changed (also
    /// only by its name). With it every face is tessellated anew that depends on it: the faces joined to it by edges
    /// whose samples their faces asked for, and those that come to be joined to them.
    ///
    /// # Preconditions
    /// `old` and `new` belong to the same family; this tessellation was made for `old`.
    ///
    /// # Cost
    /// O(changes · neighbours) for finding the faces, plus the tessellation of their groups.
    pub fn updated(&self, old: &World, new: &World, quality: MeshQuality) -> Tessellation {
        if quality != self.quality {
            return Tessellation::new(new, quality);
        }
        let touched = new.changed_faces(old);
        let mut removed_faces = Vec::new();
        let mut removed_edges = Vec::new();
        for change in new.faces().diff(old.faces()) {
            if let ArenaChange::Removed(face) = change {
                removed_faces.push(face);
            }
        }
        for change in new.edges().diff(old.edges()) {
            if let ArenaChange::Removed(edge) = change {
                removed_edges.push(edge);
            }
        }
        Trace::span(Span::Tessellation, Module::Analysis, || Tessellation {
            groups: tessellate::update(&self.groups, new, quality, &touched, &removed_faces, &removed_edges),
            quality,
        })
    }

    /// The parameters, ascending from t0 to t1, at which the meshes of all faces at `edge` sample it; none if the
    /// edge does not exist in the world of the tessellation or no face lies at it.
    pub fn samples(&self, edge: EdgeId) -> Option<&[f64]> {
        self.groups.samples.get(&edge).map(|samples| &samples[..])
    }

    /// The mesh of a face, empty if the face does not exist in the world of the tessellation.
    pub fn face(&self, face: FaceId) -> Option<&Arc<FaceMesh>> {
        self.groups.meshes.get(&face)
    }

    /// The faces that were tessellated together with `face`, itself among them, ascending: those joined to it by
    /// edges whose samples their faces asked for. An update tessellates them together again when one of them
    /// changes. None if the face does not exist in the world of the tessellation.
    pub fn group(&self, face: FaceId) -> Option<&[FaceId]> {
        self.groups.group_of(face)
    }

    /// The number of meshes.
    pub fn len(&self) -> usize {
        self.groups.meshes.len()
    }

    /// True if there is no mesh.
    pub fn is_empty(&self) -> bool {
        self.groups.meshes.is_empty()
    }

    /// The quality.
    pub fn quality(&self) -> MeshQuality {
        self.quality
    }
}

/// See [`crate::AnalysisWorld::boundary_meshes`].
pub(crate) fn boundary_meshes_of(world: &World, faces: &[(FaceId, f64)], quality: MeshQuality) -> Vec<BoundaryMesh> {
    tessellate::regions_among(world, faces, quality)
        .iter()
        .map(tessellate::PlaneRegion::boundary_mesh)
        .collect()
}

/// See [`crate::AnalysisWorld::meshes`].
pub(crate) fn meshes_of(world: &World, faces: &[FaceId], quality: MeshQuality) -> Vec<FaceMesh> {
    let groups = tessellate::tessellate_some(world, faces, quality);
    faces
        .iter()
        .map(|f| {
            let mesh = groups.meshes.get(f).expect("a face asked for is tessellated");
            FaceMesh::clone(mesh)
        })
        .collect()
}

/// See [`crate::AnalysisEdgeRef::samples`] for an edge with a face.
pub(crate) fn samples_of(world: &World, edge: EdgeId, quality: MeshQuality) -> Vec<f64> {
    let faces: Vec<FaceId> = world.edge(edge).faces().map(|f| f.id()).collect();
    let groups = tessellate::tessellate_some(world, &faces, quality);
    groups
        .samples
        .get(&edge)
        .expect("the faces of an edge sample it")
        .to_vec()
}
