//! The values of trace events that need the tessellation: a rectangle of a surface, a world, and the tessellation of
//! a face itself. A debugger draws them the same way, e.g. the world a feature is working on, halfway through an
//! operation.
//!
//! Deviation: [`TracedSurface`] lives here, not in the geometry. Drawing a surface meshes it with the refinement of
//! the tessellation, which lies in this layer; a second meshing in the geometry would be a second implementation of
//! the same algorithm.

use std::collections::BTreeSet;

use pm_arena::Id;
use pm_geometric_algorithms::TracedCurve;
use pm_geometry::Surface;
use pm_numerics::{Box2, Vec3};
use pm_topology::{EdgeId, FaceId, VertexId, World};
use pm_trace::{TopologyKind, TraceCanvas, TraceObject, TraceValue};

use crate::mesh::MeshQuality;
use crate::tessellate::{mesh_patch, tessellate};

/// A rectangle of a surface in its parameter plane, drawn as a triangle mesh with the normals of the surface.
/// Unbounded surfaces (a plane, a cylinder along its axis) need the rectangle from the caller, e.g. the box of a face
/// in (u, v).
///
/// Invariant: `uv` is finite and not empty. Established by [`TracedSurface::new`].
///
/// # Cost
/// The surface (cheap to clone, see [`Surface`]) and the rectangle.
#[derive(Clone, Debug)]
pub struct TracedSurface {
    surface: Surface,
    uv: Box2,
}

impl TracedSurface {
    /// The value for the rectangle `uv` of `surface`.
    ///
    /// # Preconditions
    /// `uv` is finite, has an extent in both directions and lies in the domain of the surface.
    pub fn new(surface: Surface, uv: Box2) -> TracedSurface {
        assert!(
            uv.min.x < uv.max.x
                && uv.min.y < uv.max.y
                && [uv.min.x, uv.min.y, uv.max.x, uv.max.y].iter().all(|c| c.is_finite()),
            "a surface is drawn over a finite rectangle with area, got {uv:?}"
        );
        TracedSurface { surface, uv }
    }
}

impl TraceValue for TracedSurface {
    fn describe(&self) -> String {
        format!(
            "{} over [{}, {}] x [{}, {}]",
            self.surface, self.uv.min.x, self.uv.max.x, self.uv.min.y, self.uv.max.y
        )
    }

    /// The mesh of the refinement of the tessellation with the chord and the angle of the canvas.
    fn render(&self, canvas: &mut TraceCanvas) {
        let patch = mesh_patch(&self.surface, self.uv, MeshQuality::new(canvas.chord(), canvas.angle()));
        canvas.triangles(
            &Vec3::flatten(patch.points.iter().copied()),
            &Vec3::flatten(patch.normals.iter().copied()),
            &patch.triangles,
        );
    }
}

/// The tessellation of a face, drawn as its triangles and their sides, so that the triangles themselves are seen, e.g.
/// by an inspector of the face. The face is tessellated as the model view tessellates it with the same quality.
///
/// Invariant: `face` is a face of `world`. Established by [`TracedTessellation::new`].
#[derive(Clone, Debug)]
pub struct TracedTessellation {
    world: World,
    face: FaceId,
}

impl TracedTessellation {
    /// The value for the face `face` of `world`.
    ///
    /// # Preconditions
    /// `face` is a face of `world`, which satisfies what the tessellation needs (closed loops).
    pub fn new(world: World, face: FaceId) -> TracedTessellation {
        assert!(
            world.faces().try_get(face).is_some(),
            "the face of a tessellation is a face of the world"
        );
        TracedTessellation { world, face }
    }
}

impl TraceValue for TracedTessellation {
    fn describe(&self) -> String {
        "the tessellation of a face".to_string()
    }

    /// The triangles with the normals of the face, then every side of a triangle once, as segments.
    ///
    /// # Cost
    /// The tessellation of the face, and O(t log t) for the t triangles to give a side shared by two triangles once.
    fn render(&self, canvas: &mut TraceCanvas) {
        let mesh = tessellate(
            self.world.face(self.face),
            MeshQuality::new(canvas.chord(), canvas.angle()),
        );
        canvas.set_object(Some(TraceObject::new(TopologyKind::Face, self.face.index())));
        canvas.triangles(
            &Vec3::flatten(mesh.points.iter().copied()),
            &Vec3::flatten(mesh.normals.iter().copied()),
            &mesh.triangles,
        );
        let sides: BTreeSet<(u32, u32)> = mesh
            .triangles
            .as_chunks::<3>()
            .0
            .iter()
            .flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)])
            .map(|(a, b)| (a.min(b), a.max(b)))
            .collect();
        let xyz: Vec<f64> = sides
            .iter()
            .flat_map(|&(a, b)| {
                let (p, q) = (mesh.points[a as usize], mesh.points[b as usize]);
                [p.x, p.y, p.z, q.x, q.y, q.z]
            })
            .collect();
        canvas.segments(&xyz);
        canvas.set_object(None);
    }
}

/// A world, or some of its faces, drawn as the meshes of the faces, the curves of the edges and the points of the
/// vertices, each shape with its object, so that a visualizer can select it. A whole world draws every edge and vertex
/// it has, also those no face bounds yet (e.g. the edges an operation has made before the faces between them); some
/// faces draw their own edges and vertices.
///
/// The world is a clone, which costs O(1) when the value is made; it costs memory only for what the feature changes
/// afterwards, because the arenas share their unchanged parts.
///
/// Invariant: every face of `faces` is a face of `world`. Established by [`TracedWorld::faces`].
#[derive(Clone, Debug)]
pub struct TracedWorld {
    world: World,
    faces: Option<Vec<FaceId>>,
}

impl TracedWorld {
    /// The value for every face, edge and vertex of `world`.
    pub fn new(world: World) -> TracedWorld {
        TracedWorld { world, faces: None }
    }

    /// The value for `faces` of `world` with their edges and vertices.
    ///
    /// # Preconditions
    /// Every face of `faces` is a face of `world`.
    pub fn faces(world: World, faces: Vec<FaceId>) -> TracedWorld {
        assert!(
            faces.iter().all(|&f| world.faces().try_get(f).is_some()),
            "every face drawn is a face of the world"
        );
        TracedWorld {
            world,
            faces: Some(faces),
        }
    }

    /// The faces, edges and vertices drawn, each in the order of their IDs: all of a whole world, or the faces chosen
    /// with their edges and the vertices of those.
    fn drawn(&self) -> (BTreeSet<FaceId>, BTreeSet<EdgeId>, BTreeSet<VertexId>) {
        let Some(faces) = &self.faces else {
            return (
                self.world.faces().iter().map(|(f, _)| f).collect(),
                self.world.edges().iter().map(|(e, _)| e).collect(),
                self.world.vertices().iter().map(|(v, _)| v).collect(),
            );
        };
        let faces: BTreeSet<FaceId> = faces.iter().copied().collect();
        let edges: BTreeSet<EdgeId> = faces
            .iter()
            .flat_map(|&f| self.world.face(f).lanes().map(|l| l.edge().id()))
            .collect();
        let vertices: BTreeSet<VertexId> = edges
            .iter()
            .flat_map(|&e| {
                let edge = self.world.edge(e);
                [edge.start(), edge.end()]
            })
            .flatten()
            .map(|v| v.id())
            .collect();
        (faces, edges, vertices)
    }
}

impl TraceValue for TracedWorld {
    fn describe(&self) -> String {
        let (faces, edges, vertices) = self.drawn();
        let scope = if self.faces.is_some() { "of a world" } else { "a world" };
        format!(
            "{scope}: {} faces, {} edges, {} vertices",
            faces.len(),
            edges.len(),
            vertices.len()
        )
    }

    /// The faces with the tessellation, the edges as [`TracedCurve`]s, the vertices as points; with the chord and the
    /// angle of the canvas. Every object drawn that has a name gets it on the canvas (see
    /// [`TraceCanvas::name_object`]), so that a visualizer shows what an object is.
    ///
    /// # Preconditions
    /// The faces drawn satisfy what the tessellation needs (closed loops), as at the end of every phase of an
    /// operation; names of edges and vertices are not needed.
    fn render(&self, canvas: &mut TraceCanvas) {
        let quality = MeshQuality::new(canvas.chord(), canvas.angle());
        let (faces, edges, vertices) = self.drawn();
        for f in faces {
            let face = self.world.face(f);
            let mesh = tessellate(face, quality);
            let object = TraceObject::new(TopologyKind::Face, f.index());
            canvas.name_object(object, face.name().to_text());
            canvas.set_object(Some(object));
            canvas.triangles(
                &Vec3::flatten(mesh.points.iter().copied()),
                &Vec3::flatten(mesh.normals.iter().copied()),
                &mesh.triangles,
            );
        }
        for e in edges {
            let edge = self.world.edge(e);
            let object = TraceObject::new(TopologyKind::Edge, e.index());
            if let Some(name) = edge.name() {
                canvas.name_object(object, name.to_text());
            }
            canvas.set_object(Some(object));
            TracedCurve::new(edge.curve().clone(), edge.t0(), edge.t1()).render(canvas);
        }
        for v in vertices {
            let vertex = self.world.vertex(v);
            let p = vertex.point();
            let object = TraceObject::new(TopologyKind::Vertex, v.index());
            if let Some(name) = vertex.name() {
                canvas.name_object(object, name.to_text());
            }
            canvas.set_object(Some(object));
            canvas.points(&<[f64; 3]>::from(p));
        }
        canvas.set_object(None);
    }
}
