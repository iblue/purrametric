//! The model views: what the UI shows of a state, sent per [`ViewKind`] as a change against the view sent last for
//! the same kind. The one place where meshes and states become [`ModelView`]s.
//!
//! Per kind the session keeps the meshes the UI holds by the names of their faces, and per quality the UI asked for
//! recently the world of the last state it sent at that quality with its tessellation. The next state of the same
//! family at a quality kept is tessellated incrementally from it ([`Tessellation::updated`]), so only faces whose
//! meshes can have changed are tessellated; a face is sent when its mesh or its body differs from what the UI holds,
//! and the faces the UI holds that the state lacks are removed. So the UI can switch between a coarse quality (while
//! the user drags a value) and a fine one (when the pointer rests), or zoom in and back out, without a tessellation
//! of every face at each switch.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{FaceMesh as KernelMesh, MeshQuality, Tessellation};
use pm_features::{Appearance, CurveEntry, PlaneEntry, PointEntry, State};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, Surface};
use pm_naming::Name;
use pm_numerics::{Box3, Transform, Vec3};
use pm_protocol::model::{
    BodyView, BoundsView, CurveDisplay, EdgePieceView, FaceMesh, MeshEdge, MeshQualityView, MeshVertex, ModelView,
    PlaneDisplay, PlanePlaceView, PointDisplay, ThreadHoleView, ThreadView, ViewKind,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_topology::{BodyKind, FaceId, World};

use crate::errors::Refusal;
use crate::form::wire_thread;
use crate::names::NameTable;
use crate::sketch::{curve_kind, flat, frame_view, sketch_display};
use crate::{DISPLAY_ANGLE, DISPLAY_CHORD};

/// How many qualities a view keeps a tessellation of: the two used last. Two is what the UI switches between, a coarse
/// quality while a value is dragged and a fine one when it rests, or the steps of its ladder of qualities before and
/// after a zoom across one, and each kept quality costs the meshes of every face of the state. More would let the
/// memory grow with every step of a zoom for switches that are rare; one would tessellate every face at each switch.
pub const MESH_LEVELS_PER_VIEW: usize = 2;

/// A quality a view keeps: the world of the state sent last at it, and the tessellation of that world.
///
/// Invariant: `tessellation` was made for `world`. Established by [`ViewCache::update`].
#[derive(Debug)]
struct Level {
    world: World,
    tessellation: Tessellation,
}

/// The meshes the UI holds of a view, per face by name: the mesh and the body it was sent with.
type Held = BTreeMap<NameId, (Vec<Arc<KernelMesh>>, NameId)>;

/// The views of one kind as the UI last received them, and the tessellations of the qualities used last.
///
/// Invariants: `levels` holds at most [`MESH_LEVELS_PER_VIEW`] levels of different qualities, the one used last first,
/// then the others in the order of their last use, the empty slots last; `held` holds exactly the faces of the world
/// of the first level, by name, each with the mesh of the first level's tessellation and the body it was sent with: the
/// UI holds one version of a view, the one sent last, whatever its quality. `held` is none exactly when nothing was
/// sent. Established by [`ViewCache::update`].
///
/// # Cost
/// A pointer per level and one for what the UI holds, cloned without allocation; the levels are shared between clones
/// of the session until one of them sends the next view. A level holds the meshes of its state (shared with the next
/// tessellation at its quality where unchanged), what the UI holds an entry of 40 bytes per face.
#[derive(Clone, Debug)]
pub struct ViewCache {
    kind: ViewKind,
    held: Option<Arc<Held>>,
    levels: [Option<Arc<Level>>; MESH_LEVELS_PER_VIEW],
}

impl ViewCache {
    /// The cache of a kind before anything was sent.
    pub fn new(kind: ViewKind) -> ViewCache {
        ViewCache {
            kind,
            held: None,
            levels: Default::default(),
        }
    }

    /// Index of the retained tessellation at this exact requested display quality, if any.
    fn level(&self, quality: MeshQuality) -> Option<usize> {
        self.levels
            .iter()
            .position(|level| level.as_ref().is_some_and(|l| l.tessellation.quality() == quality))
    }

    /// The change that brings the UI's view of this kind to `state` at `quality`, and the state taken as sent. The
    /// first change resets the view. The sketches and construction planes and points of the features named in `hidden`
    /// are left out. The threads are those of `state` ([`thread_views`]), the looks of its faces those `appearance` gives them
    /// ([`crate::appearance::face_looks`]).
    ///
    /// The state is tessellated incrementally from the state sent last at the same quality, if the view keeps that
    /// quality and the state is of the same family; else anew. The quality becomes the one used last; a quality not
    /// kept takes the place of the one used longest ago. After a switch of the quality every face is sent: the UI
    /// holds the meshes of the other quality.
    ///
    /// # Preconditions
    /// `state` is the state after a feature: every edge and vertex has a name.
    ///
    /// # Cost
    /// The tessellation of the faces whose meshes can have changed (all of them in a new family or at a quality the
    /// view does not keep), O(faces · log faces) for the comparison, the sampling of every shown sketch of the state,
    /// O((sketches + planes + points) · hidden) to leave out the hidden ones, the threads ([`thread_views`]), and the copy of the
    /// changed meshes into the envelope; O([`MESH_LEVELS_PER_VIEW`]) to find the quality; the looks of the faces.
    pub fn update(
        &mut self,
        state: &State,
        hidden: &[&Name],
        appearance: &Appearance,
        quality: MeshQuality,
        names: &mut NameTable,
        writer: &mut EnvelopeWriter,
    ) -> ModelView {
        self.update_using(state, hidden, appearance, quality, None, (names, writer))
    }

    /// As [`Self::update`], sharing meshes with another view. Prefer an exact World version, then an
    /// incremental update within the family. The changes sent to the UI are relative to this view's own
    /// last reply. The secondary lookup costs at most one more scan of the retained levels.
    pub(crate) fn update_using(
        &mut self,
        state: &State,
        hidden: &[&Name],
        appearance: &Appearance,
        quality: MeshQuality,
        fallback: Option<&Self>,
        (names, writer): (&mut NameTable, &mut EnvelopeWriter),
    ) -> ModelView {
        let world = state.world();
        let kept = self.level(quality);
        let compatible = |level: &&Level| level.world.faces().same_family(world.faces());
        let local = kept.and_then(|i| self.levels[i].as_deref()).filter(compatible);
        let shared = fallback
            .and_then(|other| other.levels[other.level(quality)?].as_deref())
            .filter(compatible);
        let source = [local, shared]
            .into_iter()
            .flatten()
            .find(|level| level.world.same_version(world))
            .or(local)
            .or(shared);
        let tessellation = match source {
            Some(level) => level.tessellation.updated(&level.world, world, quality),
            None => Tessellation::new(world, quality),
        };
        let mut bodies = Vec::with_capacity(state.bodies().len());
        let mut faces = Held::new();
        let mut changed = Vec::new();
        for &b in state.bodies() {
            let body = world.body(b);
            let body_id = names.id(body.name());
            let mut face_ids = Vec::new();
            for face in body.model_faces() {
                let meshes: Vec<_> = face
                    .charts()
                    .map(|chart| {
                        Arc::clone(
                            tessellation
                                .face(chart.id())
                                .expect("the tessellation covers every chart"),
                        )
                    })
                    .collect();
                let name = face.name();
                let face_id = names.id(&name);
                face_ids.push(face_id);
                let held = self.held.as_ref().and_then(|h| h.get(&face_id));
                if !held.is_some_and(|(previous, held_body)| {
                    *held_body == body_id
                        && previous.len() == meshes.len()
                        && previous.iter().zip(&meshes).all(|(a, b)| Arc::ptr_eq(a, b))
                }) {
                    changed.push(face_mesh(&name, &meshes, world, body_id, names, writer));
                }
                faces.insert(face_id, (meshes, body_id));
            }
            bodies.push(BodyView {
                name: body_id,
                solid: body.kind() == BodyKind::Solid,
                faces: face_ids,
            });
        }
        let removed_faces = self.held.as_ref().map_or_else(Vec::new, |h| {
            h.keys().filter(|f| !faces.contains_key(f)).copied().collect()
        });
        let sketches = (0..)
            .zip(state.sketches())
            .filter(|(_, s)| !hidden.contains(&&s.name))
            .map(|(sketch, _)| sketch_display(state, sketch, quality, names, writer))
            .collect();
        let planes = state
            .planes()
            .filter(|p| !hidden.contains(&&p.name))
            .map(|p| plane_display(p, names))
            .collect();
        let points = state
            .points()
            .filter(|p| !hidden.contains(&&p.name))
            .map(|p| point_display(p, names))
            .collect();
        let curves = state
            .curves()
            .filter(|c| !hidden.contains(&c.name()))
            .map(|c| curve_display(c, quality, names, writer))
            .collect();
        let edge_pieces = edge_piece_views(state, quality, names, writer);
        let threads = thread_views(state, names);
        let (looks, face_looks) = crate::appearance::face_looks(appearance, state, names);
        let bounds = bounds_view(state);
        let reset = self.held.is_none();
        // The level used moves to the front; a new one takes the place of the last.
        let used = kept.unwrap_or(MESH_LEVELS_PER_VIEW - 1);
        self.levels[..=used].rotate_right(1);
        self.levels[0] = Some(Arc::new(Level {
            world: world.clone(),
            tessellation,
        }));
        self.held = Some(Arc::new(faces));
        ModelView {
            kind: self.kind,
            reset,
            bodies,
            faces: changed,
            removed_faces,
            sketches,
            planes,
            points,
            curves,
            edge_pieces,
            threads,
            looks,
            face_looks,
            bounds,
        }
    }

    /// The tessellation whose meshes the UI holds of this view, if it was made for `world`: that of the view sent
    /// last. None if nothing was sent or the view sent last showed another version of the world (a world changed and
    /// changed back counts as another, see [`World::same_version`]).
    ///
    /// # Cost
    /// O(1).
    pub fn held(&self, world: &World) -> Option<&Tessellation> {
        self.held.as_ref()?;
        let level = self.levels[0].as_deref()?;
        level.world.same_version(world).then_some(&level.tessellation)
    }
}

/// The cosmetic threads of `state` ([`State::threads`]) on its faces ([`pm_features::ThreadEntry::faces`]), with the
/// feature that made each, in the order of the features, and per hole its axis and its faces
/// ([`pm_features::ThreadEntry::holes`]). A thread whose faces are all gone is left out. The faces are found from
/// their names on every view, not kept with the entry, so a later feature that splits or merges them is followed.
///
/// # Cost
/// Per thread O(faces of the state × roots of their names) per hole.
pub fn thread_views(state: &State, names: &mut NameTable) -> Vec<ThreadView> {
    let world = state.world();
    let mut threads = Vec::new();
    for entry in state.threads() {
        let faces = entry.faces(state);
        if faces.is_empty() {
            continue;
        }
        let mut name = |f: &FaceId| names.id(world.face(*f).name());
        let faces = faces.iter().map(&mut name).collect();
        let holes = entry
            .holes(state)
            .into_iter()
            .map(|(placement, faces)| ThreadHoleView {
                start: placement.axis.origin().into(),
                direction: placement.axis.direction().into(),
                radial: placement.radial.into(),
                faces: faces.iter().map(&mut name).collect(),
            })
            .collect();
        threads.push(ThreadView {
            feature: names.id(entry.creator.owner()),
            thread: wire_thread(&entry.thread),
            faces,
            holes,
        });
    }
    threads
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

/// Packs one shaded triangle set into the reply, with the supplied positions and normals in World coordinates.
pub(crate) fn region_mesh(
    points: &[Vec3],
    normals: &[Vec3],
    triangles: &[u32],
    writer: &mut EnvelopeWriter,
) -> pm_protocol::interference::RegionMeshView {
    pm_protocol::interference::RegionMeshView {
        positions: writer.push_f32(&flat(points, None)),
        normals: writer.push_f32(&flat(normals, None)),
        triangles: writer.push_u32(triangles),
    }
}

/// The wire form of the mesh of a face of the body `body`, with the names of its face, edges and vertices in `world`,
/// the world the mesh was made for, and whether the face's surface is a plane.
///
/// # Preconditions
/// Every edge and vertex of the mesh has a name in `world` (a state after a feature).
///
/// # Cost
/// The copy of the mesh into the envelope, one conversion to `f32` per coordinate, one evaluation of the curve of each
/// edge for its middle.
fn face_mesh(
    name: &Name,
    meshes: &[Arc<KernelMesh>],
    world: &World,
    body: NameId,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> FaceMesh {
    let points = |get: fn(&KernelMesh) -> &[Vec3]| {
        let values = meshes.iter().flat_map(|mesh| get(mesh).iter().copied());
        crate::sketch::single(&Vec3::flatten(values))
    };
    let mut triangles = Vec::new();
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    let mut seen = BTreeSet::new();
    let mut base = 0;
    for mesh in meshes {
        let next = base + u32::try_from(mesh.points.len()).expect("a chart fits the mesh index range");
        triangles.extend(mesh.triangles.iter().map(|i| base + i));
        for e in &mesh.edges {
            let edge = world.edge(e.edge);
            if edge.is_chart_joint() {
                continue;
            }
            let indices: Vec<_> = e.indices.iter().map(|i| base + i).collect();
            edges.push(MeshEdge {
                edge: names.id(edge.name().expect("an Edge in a feature state has a name")),
                curve: curve_kind(edge.curve()),
                indices: writer.push_u32(&indices),
                tangents: writer.push_f32(&flat(&e.tangents, None)),
                curvatures: writer.push_f32(&flat(&e.curvatures, None)),
                middle: edge.middle().into(),
            });
        }
        for v in &mesh.vertices {
            let vertex = world.vertex(v.vertex);
            if seen.insert(v.vertex) && vertex.edges().any(|e| !e.is_chart_joint()) {
                vertices.push(MeshVertex {
                    vertex: names.id(vertex.name().expect("a Vertex in a feature state has a name")),
                    index: base + v.index,
                });
            }
        }
        base = next;
    }
    FaceMesh {
        face: names.id(name),
        body,
        feature: name.owning_feature().map(|feature| names.id(&feature)),
        planar: matches!(world.face(meshes[0].face).surface(), Surface::Plane(_)),
        positions: writer.push_f32(&points(|m| &m.points)),
        normals: writer.push_f32(&points(|m| &m.normals)),
        side_normals: writer.push_f32(&points(|m| &m.side_normals)),
        triangles: writer.push_u32(&triangles),
        edges,
        vertices,
    }
}

/// The preview objects that show what a feature adds to its input: the Faces on new Surfaces, the new construction
/// planes, points and Curves, and the sketches that are new or lie elsewhere, by the names of their features. A fillet
/// thus reports its blends, not the Faces it trims, and a sketch moved by a Transform Sketch is reported as itself.
/// A feature that adds no surface, e.g. the union of two
/// existing bodies, only changes boundaries, so that it reports the faces whose boundary changed: they are then all
/// there is to see. Removed faces have no surviving representation. Worlds of separate families share no identities,
/// so that all preview faces are new to the input then.
///
/// # Cost
/// One topology comparison ([`World::faces_on_new_surfaces`], at most also [`World::changed_faces`]), and O(sketches² +
/// planes² + points² + Curves²) name or value comparisons.
pub(crate) fn changed_preview_objects(previous: &State, current: &State, names: &mut NameTable) -> Vec<NameId> {
    let world = current.world();
    let faces = if world.faces().same_family(previous.world().faces()) {
        let new = world.faces_on_new_surfaces(previous.world());
        if new.is_empty() {
            world.changed_faces(previous.world())
        } else {
            new
        }
    } else {
        world.faces().iter().map(|(face, _)| face).collect()
    };
    let mut changed: BTreeSet<_> = world.model_faces_of(faces).map(|face| names.id(&face.name())).collect();
    // A feature after a sketch leaves its geometry as it is and changes at most its frame.
    for sketch in current.sketches() {
        let before = previous.sketch(&sketch.name);
        if before.is_none_or(|before| before.sketch.frame() != sketch.sketch.frame()) {
            changed.insert(names.id(&sketch.name));
        }
    }
    for plane in current.planes() {
        if !previous.planes().any(|candidate| candidate == plane) {
            changed.insert(names.id(&plane.name));
        }
    }
    for point in current.points() {
        if !previous.points().any(|candidate| candidate == point) {
            changed.insert(names.id(&point.name));
        }
    }
    // A construction Curve is named by its feature. Its input state precedes that feature, also on replacement.
    for curve in current.curves() {
        if !previous.curves().any(|candidate| candidate.name() == curve.name()) {
            changed.insert(names.id(curve.name()));
        }
    }
    changed.into_iter().collect()
}

/// Input sketches, planes, points and curves, including hidden ones, for explicit reference hover. No faces (nor threads on them) are
/// copied: visible topology is already available in Base. The separate view must never be shaded or picked as the
/// original model.
///
/// # Cost
/// Sampling the input sketches at the requested quality; no regeneration or face tessellation.
pub(crate) fn reference_view(
    state: &State,
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> ModelView {
    ModelView {
        kind: ViewKind::Reference,
        reset: true,
        bodies: Vec::new(),
        faces: Vec::new(),
        removed_faces: Vec::new(),
        sketches: (0..)
            .zip(state.sketches())
            .map(|(sketch, _)| sketch_display(state, sketch, quality, names, writer))
            .collect(),
        planes: state.planes().map(|plane| plane_display(plane, names)).collect(),
        points: state.points().map(|point| point_display(point, names)).collect(),
        curves: state
            .curves()
            .map(|curve| curve_display(curve, quality, names, writer))
            .collect(),
        edge_pieces: Vec::new(),
        threads: Vec::new(),
        looks: Vec::new(),
        face_looks: Vec::new(),
        bounds: None,
    }
}

/// A construction plane as the model view shows it.
fn plane_display(plane: &PlaneEntry, names: &mut NameTable) -> PlaneDisplay {
    PlaneDisplay {
        name: names.id(&plane.name),
        frame: frame_view(&plane.frame),
        place: plane.place.map(|place| PlanePlaceView {
            centre: place.centre.into(),
            reach: place.reach,
        }),
    }
}

/// A construction point as the model view shows it.
fn point_display(point: &PointEntry, names: &mut NameTable) -> PointDisplay {
    let p = point.position;
    PointDisplay {
        name: names.id(&point.name),
        position: [p.x, p.y, p.z],
    }
}

/// A construction curve as the model view shows it: every piece sampled over its range at `quality` in the direction
/// of the chain, joined into one polyline whose joints are points of it, with the middle of the chain by its parameter
/// and its named points.
///
/// # Cost
/// The samples of every piece, one buffer of them.
fn curve_display(
    curve: &CurveEntry,
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> CurveDisplay {
    let chain = curve.chain();
    let mut polyline: Vec<Vec3> = Vec::new();
    for piece in chain.pieces() {
        let mut points = piece
            .curve
            .polyline(piece.t0, piece.t1, quality.chord(), Some(quality.angle()));
        if piece.reversed {
            points.reverse();
        }
        // A piece starts where the one before it ends.
        let from = usize::from(!polyline.is_empty());
        polyline.extend_from_slice(&points[from..]);
    }
    let (s0, s1) = chain.range();
    let middle = chain.eval((s0 + s1) / 2.0);
    let points = curve
        .point_names()
        .iter()
        .enumerate()
        .map(|(k, name)| {
            let p = curve.point(k);
            PointDisplay {
                name: names.id(name),
                position: [p.x, p.y, p.z],
            }
        })
        .collect();
    CurveDisplay {
        name: names.id(curve.name()),
        polyline: writer.push_f32(&flat(&polyline, None)),
        middle: middle.into(),
        points,
    }
}

/// The pieces of the edges of `state` ([`State::cut_edges`], [`State::edge_pieces`]) as the model view shows them: each
/// sampled over its range at `quality`, with the middle of its range, by edge and along it.
///
/// # Cost
/// The forming of the pieces on first use and the samples of every piece, one buffer per piece.
pub fn edge_piece_views(
    state: &State,
    quality: MeshQuality,
    names: &mut NameTable,
    writer: &mut EnvelopeWriter,
) -> Vec<EdgePieceView> {
    let world = state.world();
    let mut views = Vec::new();
    for edge in state.cut_edges() {
        let curve = world.edge(edge).curve();
        let edge_name = names.id(world
            .edge(edge)
            .name()
            .expect("every edge of a finished state has a name"));
        for piece in state.edge_pieces(edge) {
            let polyline = curve.polyline(piece.t0, piece.t1, quality.chord(), Some(quality.angle()));
            views.push(EdgePieceView {
                name: names.id(&piece.name),
                edge: edge_name,
                polyline: writer.push_f32(&flat(&polyline, None)),
                middle: curve.eval((piece.t0 + piece.t1) / 2.0).into(),
            });
        }
    }
    views
}

/// The box of the bodies of `state` ([`AnalysisBodyRef::bounding_box`], joined); none without a body.
///
/// # Cost
/// A box per face of the bodies.
fn bounds_view(state: &State) -> Option<BoundsView> {
    let world = state.world();
    let joined = state.bodies().iter().fold(Box3::empty(), |b, &body| {
        b.union(&world.body(body).bounding_box(&Transform::IDENTITY))
    });
    (!joined.is_empty()).then(|| BoundsView {
        min: joined.min.into(),
        max: joined.max.into(),
    })
}
