//! The values of trace events that need the tessellation: a rectangle of a surface, and a world. A debugger draws them
//! the same way, e.g. the world a feature is working on, halfway through an operation.
//!
//! Deviation: [`TracedSurface`] lives here, not in the geometry. Drawing a surface meshes it with the refinement of
//! the tessellation, which lies in this layer; a second meshing in the geometry would be a second implementation of
//! the same algorithm.

use std::collections::BTreeSet;

use pm_arena::Id;
use pm_geometric_algorithms::TracedCurve;
use pm_geometry::Surface;
use pm_numerics::Box2;
use pm_topology::{EdgeId, FaceId, VertexId, World};
use pm_trace::{TopologyKind, TraceCanvas, TraceObject, TraceValue};

use crate::mesh::MeshQuality;
use crate::tessellate::{mesh_patch, tessellate};

/// Points as `x, y, z` per point, as the canvas takes them.
fn flat(points: &[pm_numerics::Vec3]) -> Vec<f64> {
    points.iter().flat_map(|p| [p.x, p.y, p.z]).collect()
}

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
        canvas.triangles(&flat(&patch.points), &flat(&patch.normals), &patch.triangles);
    }
}

/// A world, or some of its faces, drawn as the meshes of the faces, the curves of their edges and the points of their
/// vertices, each shape with its object, so that a visualizer can select it.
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

    /// The faces drawn and their edges and vertices, each in the order of their IDs.
    fn drawn(&self) -> (BTreeSet<FaceId>, BTreeSet<EdgeId>, BTreeSet<VertexId>) {
        let faces: BTreeSet<FaceId> = match &self.faces {
            Some(faces) => faces.iter().copied().collect(),
            None => self.world.faces().iter().map(|(f, _)| f).collect(),
        };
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
    /// angle of the canvas.
    ///
    /// # Preconditions
    /// The faces drawn satisfy what the tessellation needs (closed loops), as at the end of every phase of an
    /// operation; names of edges and vertices are not needed.
    fn render(&self, canvas: &mut TraceCanvas) {
        let quality = MeshQuality::new(canvas.chord(), canvas.angle());
        let (faces, edges, vertices) = self.drawn();
        for f in faces {
            let mesh = tessellate(self.world.face(f), quality);
            canvas.set_object(Some(TraceObject::new(TopologyKind::Face, f.index())));
            canvas.triangles(&flat(&mesh.points), &flat(&mesh.normals), &mesh.triangles);
        }
        for e in edges {
            let edge = self.world.edge(e);
            canvas.set_object(Some(TraceObject::new(TopologyKind::Edge, e.index())));
            TracedCurve::new(edge.curve().clone(), edge.t0(), edge.t1()).render(canvas);
        }
        for v in vertices {
            let p = self.world.vertex(v).point();
            canvas.set_object(Some(TraceObject::new(TopologyKind::Vertex, v.index())));
            canvas.points(&[p.x, p.y, p.z]);
        }
        canvas.set_object(None);
    }
}
