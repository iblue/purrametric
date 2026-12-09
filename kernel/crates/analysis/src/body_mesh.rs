//! The boundary of a solid as one closed mesh of triangles: the meshes of its faces at one quality, as the
//! tessellation of the view makes them, joined into one mesh whose points are the points of the body they sample.
//!
//! Which points of the meshes are one is decided by the topology, never by a distance. A point of a mesh on a lane is
//! the sample of its edge the faces of the edge share ([`MeshEdge::samples`]): the first and the last sample are the
//! vertices of the edge (on a ring both are its first sample), every other sample is a point of the edge of its own.
//! A point and its further copies in the mesh of a face ([`FaceMesh::copies`]: the two copies of a point on the seam
//! of a strip, the opposite sides of the rectangle around a torus, the points on one pole) are one point, which is the
//! point of the vertex or the sample among them if there is one. Every point lies on the object of lowest dimension it
//! samples: the point of the vertex, else the point of the curve of the edge at the sample, else the point of the
//! surface of the face at its first copy. A triangle with two corners at one point (the triangles along a pole)
//! bounds nothing and is left out.
//!
//! Why the result is closed: in a solid every edge has two lanes, the meshes of both faces sample it at the same
//! samples and never split a side on a lane, so every side on a lane runs between two consecutive samples and the
//! other face has the same side running the other way; inside a face the mesh is one triangulation in which the plane
//! holds some points more than once, and taking those as one point closes it across the seam and at the poles.

use std::collections::BTreeMap;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::TriangleMesh;
use pm_geometry::CurveEval;
use pm_numerics::Vec3;
use pm_topology::{BodyKind, BodyRef, EdgeId, FaceId, FaceRef, VertexId};
use pm_trace::{Module, map_slots};

use crate::boundary::Boundaries;
use crate::mesh::{FaceMesh, MeshEdge, MeshQuality};

/// The faces meshed together before their meshes are joined into the mesh of the body and dropped: enough to keep
/// the threads of a large machine busy (a few per thread at 16 to 32 threads), few enough that a group of faces at
/// the most points a mesh may have (about 10 MB each) stays below 1 GB. Depends on nothing else.
pub const BODY_MESH_GROUP: usize = 64;

/// Why the mesh of a body is not made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyMeshError {
    /// The refinement of the face stopped at the most points a mesh may have before every triangle met the quality:
    /// the mesh would deviate from the face by more than the quality says.
    Incomplete(FaceId),
    /// The mesh has more triangles than the budget allows.
    TooLarge,
}

/// The boundary of a solid as one mesh of triangles ([`TriangleMesh`]), at one quality, with the faces its triangles
/// come from.
///
/// Invariant: every index of a triangle is below the number of points and its three corners differ (those of
/// [`TriangleMesh`]); `faces` holds the faces in the order of their triangles, each with the index of its first
/// triangle, the first at 0, and every triangle belongs to the last face whose first triangle is not after it; a face
/// without a triangle is not listed. Established by [`BodyMesh::new`] and [`BodyMesh::joined`].
///
/// # Cost
/// 12 bytes per triangle and 24 per point, about 36 bytes per triangle; 8 bytes per face.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyMesh {
    mesh: TriangleMesh,
    faces: Vec<(FaceId, u32)>,
    quality: MeshQuality,
}

/// What a point of the mesh of a face samples, by the topology: a vertex, or a sample of an edge (its position among
/// the samples the faces of the edge share; the first of a ring).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Sampled {
    Vertex(VertexId),
    Sample(EdgeId, u32),
}

/// A point of the mesh of a face as the mesh of the body joins it: what it samples, or else its first copy in the
/// mesh of the face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Joined {
    Sampled(Sampled),
    Inner(u32),
}

impl BodyMesh {
    /// The mesh of the solid `body` at `quality`, of at most `budget` triangles: the meshes of its faces as the
    /// tessellation makes them ([`crate::Tessellation`]: the samples of every edge decided once for all faces at it,
    /// every face meshed in the parameter plane of its surface) joined into one mesh by the topology (see the module).
    ///
    /// Steps: the boundaries of the faces of the body at `quality`; the faces in the order of their names (which do
    /// not depend on IDs) meshed in groups of [`BODY_MESH_GROUP`], each group in parallel; every mesh joined into the
    /// mesh of the body and dropped: a sample met first in the body gets a new point (the point of the vertex, or the
    /// point of the curve of the edge at the sample), a point of the face that samples nothing a new point at its first
    /// copy, and every triangle takes the points of its corners and is left out if two of them are one point. After
    /// every group the triangles so far are held against `budget`; at the end the mesh is checked to be closed.
    ///
    /// # Postconditions
    /// No side is unpaired ([`TriangleMesh::unpaired_sides`]); no triangle has two corners at one point; every point
    /// of a vertex is the point of the vertex and every point of a sample the point of the curve of its edge at the
    /// sample, to the bit; the triangles of a face in the order of its mesh, counterclockwise seen from outside the
    /// material; the same body at the same quality gives the same mesh in every family of IDs and with any number of
    /// threads.
    ///
    /// # Preconditions
    /// The body is a valid solid (its full check is empty).
    ///
    /// # Errors
    /// [`BodyMeshError::Incomplete`] with the first face, in the order of the names, whose mesh is not complete;
    /// [`BodyMeshError::TooLarge`] if the triangles of the faces meshed so far exceed `budget` after a group. A face
    /// that cannot be meshed (its loops bound no region) and a side left unpaired raise [`BugKind::Inconsistent`] with
    /// the face.
    ///
    /// # Cost
    /// The tessellation of every face at `quality`, as for the view (per face O(points · log points), the faces of a
    /// group in parallel), one group of meshes at a time; O(boundary points · log boundary points) for the samples and
    /// one evaluation of a curve per sample of an edge; O(triangles · log triangles) for the check. The mesh about 36
    /// bytes per triangle.
    pub fn new(body: BodyRef<'_>, quality: MeshQuality, budget: usize) -> Result<BodyMesh, BodyMeshError> {
        assert!(
            body.kind() == BodyKind::Solid,
            "the mesh of a body is the boundary of a solid, {:?} is a sheet",
            body.id()
        );
        let world = body.world();
        let mut faces: Vec<FaceRef<'_>> = body.faces().collect();
        faces.sort_by(|a, b| a.name().cmp(b.name()));
        let ids: Vec<FaceId> = faces.iter().map(|f| f.id()).collect();
        let (boundaries, regions) = Boundaries::new(world, &ids, quality);
        // The regions come in the order of the face IDs.
        let in_order: Vec<_> = ids
            .iter()
            .map(|f| {
                let at = regions
                    .binary_search_by_key(f, |&(face, _)| face)
                    .expect("a face of the body has a region");
                &regions[at].1
            })
            .collect();
        let mut joining = Joining {
            body,
            boundaries: &boundaries,
            points: Vec::new(),
            triangles: Vec::new(),
            faces: Vec::new(),
            sampled: BTreeMap::new(),
        };
        for group in in_order.chunks(BODY_MESH_GROUP) {
            let meshes = map_slots(Module::Analysis, group, |region| region.mesh(quality));
            for mesh in meshes {
                if !mesh.complete {
                    return Err(BodyMeshError::Incomplete(mesh.face));
                }
                joining.join(&mesh);
            }
            if joining.triangles.len() > budget {
                return Err(BodyMeshError::TooLarge);
            }
        }
        let body_mesh = BodyMesh {
            mesh: TriangleMesh::new(joining.points, joining.triangles),
            faces: joining.faces,
            quality,
        };
        if let Some(&side) = body_mesh.mesh.unpaired_sides().first() {
            let face = world.face(body_mesh.face_at_side(side));
            Bug::raise(
                BugKind::Inconsistent,
                Module::Analysis,
                vec![face.name().clone()],
                format!(
                    "the meshes of the faces of {:?} do not meet at their edges: the side {side:?} of a triangle of \
                     {:?} is unpaired",
                    body.id(),
                    face.id()
                ),
            );
        }
        Ok(body_mesh)
    }

    /// The mesh.
    pub fn mesh(&self) -> &TriangleMesh {
        &self.mesh
    }

    /// The faces in the order of their triangles, each with the index of its first triangle; a face without a
    /// triangle is not listed.
    pub fn faces(&self) -> &[(FaceId, u32)] {
        &self.faces
    }

    /// The quality at which the faces were meshed.
    pub fn quality(&self) -> MeshQuality {
        self.quality
    }

    /// The face of triangle `t`.
    ///
    /// # Preconditions
    /// `t` is below the number of triangles.
    ///
    /// # Cost
    /// O(log faces).
    pub fn face_of(&self, t: u32) -> FaceId {
        assert!(
            (t as usize) < self.mesh.triangles().len(),
            "triangle {t} of a mesh of {} triangles",
            self.mesh.triangles().len()
        );
        self.faces[self.faces.partition_point(|&(_, first)| first <= t) - 1].0
    }

    /// The face of a triangle that runs along the side (from, to), e.g. a side [`TriangleMesh::unpaired_sides`]
    /// reports.
    ///
    /// # Preconditions
    /// A triangle of the mesh runs along the side.
    ///
    /// # Cost
    /// O(triangles).
    pub fn face_at_side(&self, (from, to): (u32, u32)) -> FaceId {
        let t = self
            .mesh
            .triangles()
            .iter()
            .position(|c| (0..3).any(|i| (c[i], c[(i + 1) % 3]) == (from, to)))
            .unwrap_or_else(|| panic!("the side ({from}, {to}) is a side of a triangle of the mesh"));
        self.face_of(t as u32)
    }

    /// The mesh with the points of the same `key` joined into one point, as [`TriangleMesh::joined`] joins them, every
    /// face with its first triangle among those kept; e.g. with the numbers of a file as the key, the mesh as a reader
    /// of the file sees it.
    ///
    /// # Cost
    /// As [`TriangleMesh::joined`], and O(triangles kept · log faces) for the faces.
    pub fn joined<K: Ord>(&self, key: impl Fn(Vec3) -> K) -> BodyMesh {
        let (mesh, kept) = self.mesh.joined(key);
        let mut faces: Vec<(FaceId, u32)> = Vec::new();
        for (t, &old) in kept.iter().enumerate() {
            let face = self.face_of(old);
            if faces.last().is_none_or(|&(last, _)| last != face) {
                faces.push((face, t as u32));
            }
        }
        BodyMesh {
            mesh,
            faces,
            quality: self.quality,
        }
    }
}

/// The mesh of a body while its faces are joined into it: the points and triangles so far, the faces with their first
/// triangles, and the point of every vertex and sample met so far.
struct Joining<'w, 'b> {
    body: BodyRef<'w>,
    boundaries: &'b Boundaries,
    points: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    faces: Vec<(FaceId, u32)>,
    sampled: BTreeMap<Sampled, u32>,
}

impl Joining<'_, '_> {
    /// Joins the mesh of a face of the body: every point takes what it samples or its first copy, a class of copies
    /// what one of its points samples; every triangle with three different points is added.
    ///
    /// # Cost
    /// O(points of the mesh) and O(boundary points · log samples of the body).
    fn join(&mut self, mesh: &FaceMesh) {
        let world = self.body.world();
        let mut first: Vec<u32> = (0..mesh.points.len() as u32).collect();
        for &(point, copy) in &mesh.copies {
            first[point as usize] = copy;
        }
        let mut sampled: Vec<Option<Sampled>> = vec![None; mesh.points.len()];
        for lane in &mesh.edges {
            for (&point, &k) in lane.indices.iter().zip(&lane.samples) {
                let what = self.sample(lane, k);
                let class = first[point as usize] as usize;
                match sampled[class] {
                    None => sampled[class] = Some(what),
                    Some(other) if other == what => {}
                    Some(other) => {
                        let face = world.face(mesh.face);
                        Bug::raise(
                            BugKind::Inconsistent,
                            Module::Analysis,
                            vec![face.name().clone()],
                            format!(
                                "two objects of the body lie at one point of the mesh of {:?}: {other:?} and {what:?}",
                                face.id()
                            ),
                        );
                    }
                }
            }
        }
        let joined = |point: u32| {
            let class = first[point as usize];
            match sampled[class as usize] {
                Some(what) => Joined::Sampled(what),
                None => Joined::Inner(class),
            }
        };
        let mut inner: Vec<Option<u32>> = vec![None; mesh.points.len()];
        let start = self.triangles.len() as u32;
        for corners in mesh.triangles.as_chunks::<3>().0 {
            let [a, b, c] = corners.map(joined);
            if a == b || b == c || c == a {
                continue;
            }
            let triangle = [a, b, c].map(|j| match j {
                Joined::Sampled(what) => self.point_of(what),
                Joined::Inner(class) => *inner[class as usize].get_or_insert_with(|| {
                    self.points.push(mesh.points[class as usize]);
                    (self.points.len() - 1) as u32
                }),
            });
            self.triangles.push(triangle);
        }
        if self.triangles.len() as u32 > start {
            self.faces.push((mesh.face, start));
        }
    }

    /// What the point at the sample `k` of the lane samples: the start vertex of the edge at the first sample and the
    /// end vertex at the last, the first sample of a ring at both, otherwise the sample itself.
    fn sample(&self, lane: &MeshEdge, k: u32) -> Sampled {
        let edge = self.body.world().edge(lane.edge);
        let last = self
            .boundaries
            .samples(lane.edge)
            .expect("the faces of the body sample its edges")
            .len() as u32
            - 1;
        let vertex = match k {
            0 => Some(edge.start()),
            k if k == last => Some(edge.end()),
            _ => None,
        };
        match vertex {
            Some(Some(v)) => Sampled::Vertex(v.id()),
            Some(None) => Sampled::Sample(lane.edge, 0),
            None => Sampled::Sample(lane.edge, k),
        }
    }

    /// The point of the mesh of the body for what a point samples: the one made when it was met first, else a new one
    /// at the point of the vertex or of the curve of the edge at the sample.
    fn point_of(&mut self, what: Sampled) -> u32 {
        if let Some(&point) = self.sampled.get(&what) {
            return point;
        }
        let world = self.body.world();
        let position = match what {
            Sampled::Vertex(v) => world.vertex(v).point(),
            Sampled::Sample(e, k) => {
                let ts = self
                    .boundaries
                    .samples(e)
                    .expect("the faces of the body sample its edges");
                world.edge(e).curve().eval(ts[k as usize])
            }
        };
        self.points.push(position);
        let point = (self.points.len() - 1) as u32;
        self.sampled.insert(what, point);
        point
    }
}
