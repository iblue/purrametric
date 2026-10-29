//! The model views: what the UI shows of a state, sent per [`ViewKind`] as a change against the view sent last for
//! the same kind. The one place where meshes and states become [`ModelView`]s.
//!
//! Per kind the session keeps the world of the last state it sent, its tessellation and the meshes the UI holds by
//! the names of their faces. The next state of the same family is tessellated incrementally from it
//! ([`Tessellation::updated`]), so only faces whose meshes can have changed are tessellated; a face is sent when its
//! mesh or its body differs from what the UI holds, and the faces the UI holds that the state lacks are removed.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_analysis::{FaceMesh as KernelMesh, MeshQuality, Tessellation};
use pm_features::State;
use pm_geometry::Surface;
use pm_naming::Name;
use pm_protocol::model::{
    BodyView, FaceMesh, MeshEdge, MeshQualityView, MeshVertex, ModelView, PlaneDisplay, ViewKind,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_topology::{BodyKind, World};

use crate::errors::Refusal;
use crate::names::NameTable;
use crate::sketch::{curve_kind, flat, frame_view, sketch_display};
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// What the UI holds of a view: the world of the state sent last, its tessellation, and per face the mesh and the
/// body it was sent with.
///
/// Invariant: `tessellation` was made for `world`; `faces` holds exactly the faces of `world`, by name. Established
/// by [`ViewCache::update`].
#[derive(Clone, Debug)]
struct Sent {
    world: World,
    tessellation: Tessellation,
    faces: BTreeMap<NameId, (Arc<KernelMesh>, NameId)>,
}

/// The views of one kind as the UI last received them.
///
/// # Cost
/// A pointer; the sent view is shared between clones of the session until one of them sends the next view. A view
/// holds the meshes of its state (shared with the tessellation) and an entry of 40 bytes per face.
#[derive(Clone, Debug)]
pub struct ViewCache {
    kind: ViewKind,
    sent: Option<Arc<Sent>>,
}

impl ViewCache {
    /// The cache of a kind before anything was sent.
    pub fn new(kind: ViewKind) -> ViewCache {
        ViewCache { kind, sent: None }
    }

    /// The change that brings the UI's view of this kind to `state` at `quality`, and the state taken as sent. The
    /// first change resets the view. The sketches and construction planes of the features named in `hidden` are left
    /// out.
    ///
    /// # Preconditions
    /// `state` is the state after a feature: every edge and vertex has a name.
    ///
    /// # Cost
    /// The tessellation of the faces whose meshes can have changed (all of them in a new family or at another
    /// quality than the view sent last), O(faces · log
    /// faces) for the comparison, the sampling of every shown sketch of the state, O((sketches + planes) · hidden) to
    /// leave out the hidden ones, and the copy of the changed meshes into the envelope.
    pub fn update(
        &mut self,
        state: &State,
        hidden: &[&Name],
        quality: MeshQuality,
        names: &mut NameTable,
        writer: &mut EnvelopeWriter,
    ) -> ModelView {
        let world = state.world();
        let tessellation = match &self.sent {
            Some(sent) if sent.world.faces().same_family(world.faces()) => {
                sent.tessellation.updated(&sent.world, world, quality)
            }
            _ => Tessellation::new(world, quality),
        };
        let mut bodies = Vec::with_capacity(state.bodies().len());
        let mut faces = BTreeMap::new();
        let mut changed = Vec::new();
        for &b in state.bodies() {
            let body = world.body(b);
            let body_id = names.id(body.name());
            let mut face_ids = Vec::new();
            for face in body.faces() {
                let mesh = tessellation
                    .face(face.id())
                    .expect("the tessellation has a mesh of every face of its world");
                let face_id = names.id(face.name());
                face_ids.push(face_id);
                let held = self.sent.as_ref().and_then(|s| s.faces.get(&face_id));
                if !held.is_some_and(|(m, held_body)| Arc::ptr_eq(m, mesh) && *held_body == body_id) {
                    changed.push(face_mesh(mesh, world, body_id, names, writer));
                }
                faces.insert(face_id, (mesh.clone(), body_id));
            }
            bodies.push(BodyView {
                name: body_id,
                solid: body.kind() == BodyKind::Solid,
                faces: face_ids,
            });
        }
        let removed_faces = self.sent.as_ref().map_or_else(Vec::new, |s| {
            s.faces.keys().filter(|f| !faces.contains_key(f)).copied().collect()
        });
        let sketches = state
            .sketches()
            .filter(|s| !hidden.contains(&&s.name))
            .map(|s| sketch_display(s, quality, names, writer))
            .collect();
        let planes = state
            .planes()
            .filter(|p| !hidden.contains(&&p.name))
            .map(|p| PlaneDisplay {
                name: names.id(&p.name),
                frame: frame_view(&p.frame),
            })
            .collect();
        let reset = self.sent.is_none();
        self.sent = Some(Arc::new(Sent {
            world: world.clone(),
            tessellation,
            faces,
        }));
        ModelView {
            kind: self.kind,
            reset,
            bodies,
            faces: changed,
            removed_faces,
            sketches,
            planes,
        }
    }
}

/// The quality of a request that asks for none: [`DISPLAY_CHORD`] and [`DISPLAY_ANGLE`].
pub fn default_quality() -> MeshQuality {
    MeshQuality::new(DISPLAY_CHORD, DISPLAY_ANGLE)
}

/// The quality a request asks for, or the default ([`default_quality`]) if it asks for none.
///
/// # Errors
/// [`Refusal::BadRequest`] if the chord or the angle is not positive and finite.
pub fn mesh_quality(quality: Option<MeshQualityView>) -> Result<MeshQuality, Refusal> {
    let Some(MeshQualityView { chord, angle }) = quality else {
        return Ok(default_quality());
    };
    MeshQuality::checked(chord, angle).ok_or_else(|| {
        Refusal::BadRequest(format!(
            "a mesh quality is positive and finite, got chord {chord} and angle {angle}"
        ))
    })
}

/// The wire form of the mesh of a face of the body `body`, with the names of its face, edges and vertices in `world`,
/// the world the mesh was made for, and whether the face's surface is a plane.
///
/// # Preconditions
/// Every edge and vertex of the mesh has a name in `world` (a state after a feature).
///
/// # Cost
/// The copy of the mesh into the envelope, one conversion to `f32` per coordinate.
fn face_mesh(
    mesh: &KernelMesh,
    world: &World,
    body: NameId,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> FaceMesh {
    let face = world.face(mesh.face);
    FaceMesh {
        face: names.id(face.name()),
        body,
        planar: matches!(face.surface(), Surface::Plane(_)),
        positions: writer.push_f32(&flat(&mesh.points, None)),
        normals: writer.push_f32(&flat(&mesh.normals, None)),
        side_normals: writer.push_f32(&flat(&mesh.side_normals, None)),
        triangles: writer.push_u32(&mesh.triangles),
        edges: mesh
            .edges
            .iter()
            .map(|e| MeshEdge {
                edge: names.id(world
                    .edge(e.edge)
                    .name()
                    .expect("the edges of a state after a feature are named")),
                curve: curve_kind(world.edge(e.edge).curve()),
                indices: writer.push_u32(&e.indices),
                tangents: writer.push_f32(&flat(&e.tangents, None)),
                curvatures: writer.push_f32(&flat(&e.curvatures, None)),
            })
            .collect(),
        vertices: mesh
            .vertices
            .iter()
            .map(|v| MeshVertex {
                vertex: names.id(world
                    .vertex(v.vertex)
                    .name()
                    .expect("the vertices of a state after a feature are named")),
                index: v.index,
            })
            .collect(),
    }
}
