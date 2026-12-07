//! The view of an open cage: the cage in typed buffers and the meshes of the faces of its surface, each answer a
//! difference against what the UI holds ([`ShownSubd`]).
//!
//! **The cage.** The UI holds the elements of the cage as the last view listed them. What the view lists is the
//! expanded cage: every symmetric component with its images. An element is identified by its kind, the number of its
//! source and its image ([`SubdElement`]), which is stable across edits, so a difference is computed on these keys:
//!
//! 1. A cage without symmetry, a version of the cage the UI holds ([`Cage::changes_since`]): the elements the arenas
//!    report as added, changed and removed, and the elements whose derived flags can have changed with them (the kind of
//!    a vertex follows from the tags and the faces around it, the boundary flag of an edge from the faces beside it:
//!    the ends of a changed edge, the corners and the sides of a changed face, in the versions before and after).
//! 2. Otherwise (the first view, a symmetric cage, a cage of another family): every element, with `reset`, because the
//!    UI drops what it holds first.
//!
//! The two give the same cage when applied; the first is the optimization of the second and costs O(changed leaves).
//!
//! **The surface.** The surface of the expanded cage is the complex of its layout; the layout is kept while the
//! topology and the tags stay and the complex is updated from the one the UI holds for the vertices that moved
//! ([`pm_subd::Layout::update`]), the meshes likewise ([`pm_subd::Layout::update_mesh`]), so the faces whose mesh is the
//! same node as before are not sent. The density is chosen when the cage opens and after every change that is kept, not
//! while a change is only previewed.

use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;

use pm_arena::ArenaChange;
use pm_errors::{Bug, BugKind};
use pm_numerics::{Vec3, equal_exact};
use pm_protocol::subd::{
    SubdCageFaces, SubdCornerFrame, SubdCounts, SubdEdges, SubdElement, SubdErrorView, SubdFaceKind, SubdFindingsView,
    SubdIrregularVertex, SubdMatchView, SubdSurfaceMesh, SubdVertices, SubdView, edge_flags, vertex_flags,
};
use pm_protocol::{EnvelopeWriter, NameId};
use pm_subd::{
    Cage, CageChanges, CageEdgeId, CageFaceId, CageVertexId, CapVertex, CellKey, Complex, ComplexFace, Element,
    Expansion, FaceKind, FindingCounts, Findings, Layout, SubdError, SubdFaces, SurfaceMesh, VertexKind,
};
use pm_trace::Module;

use crate::subd_errors::{Numbering, surface_error_view};

/// The surface the UI holds: the layout and the complex it was made from, the positions the complex was made for, and
/// the meshes of its faces at a density.
///
/// Invariant: `complex` was made by `layout` for `positions`, `meshes` for `complex` at `density`; the UI holds the
/// mesh of face k of `meshes` under the id `ids[k]`, and every id is below `next_id`, which no face has held yet.
#[derive(Clone)]
struct ShownSurface {
    layout: Arc<Layout>,
    complex: Arc<Complex>,
    positions: Arc<Vec<Vec3>>,
    meshes: Arc<SurfaceMesh>,
    ids: Vec<u32>,
    next_id: u32,
}

/// What the UI holds of an open cage, from which every answer is a difference.
///
/// Invariant: `cage` is the cage whose elements (expanded, if it has symmetries) the UI holds, none before the first
/// view; `surface` holds the faces the UI holds, none before the first surface and while the cage has no face;
/// `counts` are the numbers of the findings of `cage`. A request that fails leaves it as it was (the session works on
/// a clone).
///
/// # Cost
/// O(1) to clone: the cage, the layout, the complex and the meshes are shared.
#[derive(Clone, Default)]
pub struct ShownSubd {
    cage: Option<Cage>,
    surface: Option<ShownSurface>,
    counts: Option<FindingCounts>,
}

impl ShownSubd {
    /// The faces of the surface the UI holds: the meshes as the last view sent them, for the export of the shown
    /// surface, with the number of the cage face of every triangle.
    pub fn meshes(&self) -> Option<&SurfaceMesh> {
        self.surface.as_ref().map(|surface| &*surface.meshes)
    }

    /// The density the UI holds the meshes at; none while it holds no surface.
    pub fn density(&self) -> Option<u32> {
        self.surface.as_ref().map(|surface| surface.meshes.density)
    }
}

/// What a view is made for.
///
/// Invariant: `cage` is valid ([`Cage::check`]).
pub struct ViewParts<'a> {
    /// The feature whose cage is open.
    pub feature: NameId,
    /// The cage to show: the previewed one, or the current state of the history.
    pub cage: &'a Cage,
    /// Whether the faces of the surface may reach across the edges of the cage.
    pub option: SubdFaces,
    /// The chord the density is chosen for, in mm.
    pub chord: f64,
    /// True for a cage that is kept (opened, edited, undone, redone): the density is chosen anew. False for a
    /// preview, which keeps the density it has.
    pub commit: bool,
    /// Whether the history has a step to go back to.
    pub can_undo: bool,
    /// Whether the history has a step to go forward to.
    pub can_redo: bool,
    /// Whether the cage is a preview.
    pub previewing: bool,
    /// The associative matches of the cage, as the UI lists them.
    pub matches: Vec<SubdMatchView>,
}

/// The elements of the shown cage, listed.
#[derive(Default)]
struct Listed {
    vertices: Vec<CageVertexId>,
    edges: Vec<CageEdgeId>,
    faces: Vec<CageFaceId>,
}

/// The view of an open cage as a difference against `shown`, which then holds what the view lists.
///
/// # Parameters
/// - `shown`: what the UI holds; updated to what the answer makes it hold.
/// - `parts`: the cage to show and the state of the history.
/// - `writer`: where the buffers of the view go.
///
/// # Returns
/// The view; its `error` names why the cage cannot be converted, then the surface is not changed.
///
/// # Cost
/// O(changed elements · log) for the cage and, for a change of positions only, the faces of the surface the moved
/// vertices reach; O(elements) for the first view, a symmetric cage and a change of topology that the arenas cannot
/// report; the layout for a change of topology or tags.
pub fn subd_view(shown: &mut ShownSubd, parts: ViewParts<'_>, writer: &mut EnvelopeWriter) -> SubdView {
    let ViewParts {
        feature,
        cage,
        option,
        chord,
        commit,
        can_undo,
        can_redo,
        previewing,
        matches,
    } = parts;
    // A cage without symmetry is its own expansion, and keeps the layout it is given.
    let symmetric = !cage.symmetries().is_empty();
    let expansion = symmetric.then(|| expanded(cage));
    let (view_cage, numbering) = match &expansion {
        Some(expansion) => (expansion.cage(), Numbering::of_expansion(cage, expansion)),
        None => (cage, Numbering::of_domain(cage)),
    };

    let held = shown.cage.clone();
    let difference = match (&held, symmetric) {
        (Some(old), false) if old.symmetries().is_empty() => cage.changes_since(old).map(|changes| (old, changes)),
        _ => None,
    };
    let (reset, listed, removed) = match &difference {
        Some((old, changes)) => {
            let (listed, removed) = listed_from(old, cage, changes);
            (false, listed, removed)
        }
        None => (true, everything(view_cage), Vec::new()),
    };
    let (vertices, edges, faces) = tables(view_cage, expansion.as_ref(), numbering, &listed, writer);

    let request = SurfaceRequest { option, chord, commit };
    let (surface, removed_surface, density, error) = surface_part(shown, view_cage, numbering, &request, writer);

    let counts = match (&shown.counts, &difference) {
        (Some(counts), Some((old, changes))) if only_moves(old, cage, changes) => *counts,
        _ => view_cage.structure_findings().counts(),
    };
    let counts = FindingCounts {
        refused: error.is_some(),
        ..counts
    };
    shown.counts = Some(counts);
    shown.cage = Some(cage.clone());

    SubdView {
        feature,
        reset,
        vertices,
        edges,
        faces,
        removed,
        surface,
        removed_surface,
        density,
        can_undo,
        can_redo,
        previewing,
        findings: wire_counts(counts),
        error,
        matches,
    }
}

/// What the surface part of a view needs to know of the request.
struct SurfaceRequest {
    option: SubdFaces,
    chord: f64,
    commit: bool,
}

/// The expansion of a cage that passed its checks: a failure of it is a bug of whoever built the cage.
fn expanded(cage: &Cage) -> Expansion {
    match cage.expansion() {
        Ok(expansion) => expansion,
        Err(error) => Bug::raise(
            BugKind::Check,
            Module::Subd,
            Vec::new(),
            format!("the expansion of a cage that passed its checks failed: {error:?}"),
        ),
    }
}

/// Every element of a cage.
fn everything(cage: &Cage) -> Listed {
    Listed {
        vertices: cage.vertices().map(|(id, _)| id).collect(),
        edges: cage.edges().map(|(id, _)| id).collect(),
        faces: cage.faces().map(|(id, _)| id).collect(),
    }
}

/// The elements the difference from `old` to `new` lists, and the elements that are gone, as wire elements numbered in
/// `old`.
///
/// Listed are the elements that are added or changed, and those whose derived flags can have changed with them (see the
/// module): the ends of a changed edge, the corners and the sides of a changed face, before and after.
fn listed_from(old: &Cage, new: &Cage, changes: &CageChanges) -> (Listed, Vec<SubdElement>) {
    let mut vertices: Vec<CageVertexId> = Vec::new();
    let mut edges: Vec<CageEdgeId> = Vec::new();
    let mut faces: Vec<CageFaceId> = Vec::new();
    let mut removed: Vec<SubdElement> = Vec::new();
    let numbering = Numbering::of_domain(old);
    for change in &changes.vertices {
        match *change {
            ArenaChange::Added(id) | ArenaChange::Changed(id) => vertices.push(id),
            ArenaChange::Removed(id) => removed.extend(numbering.element(Element::Vertex(id))),
        }
    }
    for change in &changes.edges {
        match *change {
            ArenaChange::Added(id) | ArenaChange::Changed(id) => {
                edges.push(id);
                vertices.extend(new.edge(id).vertices());
                // The old ends of a changed edge may have lost it.
                if let Some(before) = old.try_edge(id) {
                    vertices.extend(before.vertices());
                }
            }
            ArenaChange::Removed(id) => {
                removed.extend(numbering.element(Element::Edge(id)));
                vertices.extend(old.edge(id).vertices());
            }
        }
    }
    for change in &changes.faces {
        match *change {
            ArenaChange::Added(id) | ArenaChange::Changed(id) => {
                faces.push(id);
                sides_and_corners(new, id, &mut edges, &mut vertices);
                if old.try_face(id).is_some() {
                    sides_and_corners(old, id, &mut edges, &mut vertices);
                }
            }
            ArenaChange::Removed(id) => {
                removed.extend(numbering.element(Element::Face(id)));
                sides_and_corners(old, id, &mut edges, &mut vertices);
            }
        }
    }
    // What the new cage no longer holds is in `removed` already; what both hold is listed once.
    vertices.retain(|&id| new.try_vertex(id).is_some());
    edges.retain(|&id| new.try_edge(id).is_some());
    vertices.sort();
    vertices.dedup();
    edges.sort();
    edges.dedup();
    faces.sort();
    faces.dedup();
    (Listed { vertices, edges, faces }, removed)
}

/// The edges along the sides of a face of `cage` and its corners, appended.
fn sides_and_corners(cage: &Cage, face: CageFaceId, edges: &mut Vec<CageEdgeId>, vertices: &mut Vec<CageVertexId>) {
    let topology = cage.topology();
    vertices.extend(cage.face(face).corners());
    let index = topology.face_index(face).expect("a face of the cage is in its index");
    edges.extend(
        topology
            .face_half_edges(index)
            .map(|half_edge| topology.edge_id(topology.edge(half_edge))),
    );
}

/// True if the difference moves vertices and nothing else: no tag, no corner flag and no topology changes, so that the
/// findings of the old cage are those of the new.
fn only_moves(old: &Cage, new: &Cage, changes: &CageChanges) -> bool {
    changes.edges.is_empty()
        && changes.faces.is_empty()
        && changes.vertices.iter().all(|change| match *change {
            ArenaChange::Changed(id) => old.vertex(id).is_corner() == new.vertex(id).is_corner(),
            ArenaChange::Added(_) | ArenaChange::Removed(_) => false,
        })
}

/// The tables of the elements listed, in the typed buffers of the envelope.
fn tables(
    view_cage: &Cage,
    expansion: Option<&Expansion>,
    numbering: Numbering<'_>,
    listed: &Listed,
    writer: &mut EnvelopeWriter,
) -> (SubdVertices, SubdEdges, SubdCageFaces) {
    let topology = view_cage.topology();
    let wire = |element: Element| {
        numbering
            .element(element)
            .expect("an element of the shown cage has a source in the cage it was expanded from")
    };

    let (mut numbers, mut images, mut positions, mut flags) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for &id in &listed.vertices {
        let element = wire(Element::Vertex(id));
        let vertex = view_cage.vertex(id);
        numbers.push(element.number);
        images.push(u32::from(element.image));
        let position = vertex.position();
        positions.extend([position.x as f32, position.y as f32, position.z as f32]);
        flags.push(vertex_bits(view_cage, expansion, id));
    }
    let vertices = SubdVertices {
        numbers: writer.push_u32(&numbers),
        images: writer.push_u32(&images),
        positions: writer.push_f32(&positions),
        flags: writer.push_u32(&flags),
    };

    let (mut numbers, mut images, mut ends, mut end_images) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let (mut sharpness, mut flags) = (Vec::new(), Vec::new());
    for &id in &listed.edges {
        let element = wire(Element::Edge(id));
        let edge = view_cage.edge(id);
        numbers.push(element.number);
        images.push(u32::from(element.image));
        for end in edge.vertices() {
            let end = wire(Element::Vertex(end));
            ends.push(end.number);
            end_images.push(u32::from(end.image));
        }
        let (steps, crease) = match edge.sharpness() {
            pm_subd::Sharpness::Smooth => (0.0, false),
            pm_subd::Sharpness::Semi(steps) => (steps, false),
            pm_subd::Sharpness::Crease => (0.0, true),
        };
        sharpness.push(steps);
        let index = topology.edge_index(id).expect("an edge of the cage is in its index");
        let mut bits = 0;
        if crease {
            bits |= edge_flags::CREASE;
        }
        if topology.is_boundary_edge(index) {
            bits |= edge_flags::BOUNDARY;
        }
        flags.push(bits);
    }
    let edges = SubdEdges {
        numbers: writer.push_u32(&numbers),
        images: writer.push_u32(&images),
        vertices: writer.push_u32(&ends),
        vertex_images: writer.push_u32(&end_images),
        sharpness: writer.push_f32(&sharpness),
        flags: writer.push_u32(&flags),
    };

    let (mut numbers, mut images, mut offsets) = (Vec::new(), Vec::new(), vec![0u32]);
    let (mut corners, mut corner_images) = (Vec::new(), Vec::new());
    for &id in &listed.faces {
        let element = wire(Element::Face(id));
        numbers.push(element.number);
        images.push(u32::from(element.image));
        for &corner in view_cage.face(id).corners() {
            let corner = wire(Element::Vertex(corner));
            corners.push(corner.number);
            corner_images.push(u32::from(corner.image));
        }
        offsets.push(u32::try_from(corners.len()).expect("the corners of a view are fewer than 2³²"));
    }
    let faces = SubdCageFaces {
        numbers: writer.push_u32(&numbers),
        images: writer.push_u32(&images),
        offsets: writer.push_u32(&offsets),
        corners: writer.push_u32(&corners),
        corner_images: writer.push_u32(&corner_images),
    };
    (vertices, edges, faces)
}

/// The flags of a vertex of the shown cage: its tags, whether it lies on a plane or the axis of the symmetry of its
/// component, and its kind.
fn vertex_bits(view_cage: &Cage, expansion: Option<&Expansion>, id: CageVertexId) -> u32 {
    let vertex = view_cage.vertex(id);
    let mut bits = 0;
    if vertex.is_corner() {
        bits |= vertex_flags::CORNER;
    }
    if vertex.is_frozen() {
        bits |= vertex_flags::FROZEN;
    }
    if let Some(expansion) = expansion
        && let (source, _) = expansion.source(Element::Vertex(id))
        && let Some(group) = expansion.group_of(source)
    {
        // The position of the source lies in the fundamental domain; the images lie where the group puts them, on
        // a plane exactly where their source does.
        if group.site(view_cage.vertex(source_id(source)).position()) != pm_subd::Site::Interior {
            bits |= vertex_flags::ON_SYMMETRY;
        }
    }
    let kind = view_cage.vertex_kind(
        view_cage
            .topology()
            .vertex_index(id)
            .expect("a vertex of the cage is in its index"),
    );
    bits | (kind_code(kind) << vertex_flags::KIND_SHIFT)
}

/// The id of a source vertex.
fn source_id(source: Element) -> CageVertexId {
    match source {
        Element::Vertex(id) => id,
        Element::Edge(_) | Element::Face(_) => unreachable!("the source of a vertex is a vertex"),
    }
}

fn kind_code(kind: VertexKind) -> u32 {
    match kind {
        VertexKind::Smooth => vertex_flags::KIND_SMOOTH,
        VertexKind::Dart => vertex_flags::KIND_DART,
        VertexKind::Crease => vertex_flags::KIND_CREASE,
        VertexKind::Corner => vertex_flags::KIND_CORNER,
        VertexKind::AutomaticCorner => vertex_flags::KIND_AUTOMATIC_CORNER,
    }
}

/// The surface of the shown cage as a difference against what the UI holds: the meshes of the faces that are new or
/// changed, the ids of those that are gone, the density and, if the cage cannot be converted, why.
fn surface_part(
    shown: &mut ShownSubd,
    view_cage: &Cage,
    numbering: Numbering<'_>,
    request: &SurfaceRequest,
    writer: &mut EnvelopeWriter,
) -> (Vec<SubdSurfaceMesh>, Vec<u32>, u32, Option<SubdErrorView>) {
    let held_density = shown.density().unwrap_or(1);
    let layout = match view_cage.layout(request.option) {
        Ok(layout) => layout,
        Err(SubdError::Empty) => {
            // No face, no surface: every face the UI holds is gone.
            let gone = shown.surface.take().map_or_else(Vec::new, |held| held.ids);
            return (Vec::new(), gone, 1, None);
        }
        Err(error) => {
            return (
                Vec::new(),
                Vec::new(),
                held_density,
                Some(surface_error_view(&error, numbering)),
            );
        }
    };
    let positions = view_cage.positions();
    let held = shown.surface.as_ref();
    let same_layout = held.filter(|held| Arc::ptr_eq(&held.layout, &layout));
    let made = match same_layout {
        Some(held) => {
            let moved: Vec<usize> = (0..positions.len())
                .filter(|&k| {
                    !equal_exact(
                        &positions[k],
                        &held.positions[k],
                        "a stored position that did not move has the same bits",
                    )
                })
                .collect();
            if moved.is_empty() {
                Ok(Arc::clone(&held.complex))
            } else {
                layout.update(&held.complex, &positions, &moved).map(Arc::new)
            }
        }
        None => layout.surface(&positions).map(Arc::new),
    };
    let complex = match made {
        Ok(complex) => complex,
        Err(error) => {
            return (
                Vec::new(),
                Vec::new(),
                held_density,
                Some(surface_error_view(&error, numbering)),
            );
        }
    };
    let density = if request.commit || held.is_none() {
        layout.mesh_density(&complex, request.chord)
    } else {
        held_density.max(layout.least_density())
    };
    let meshes = match same_layout {
        Some(held) if held.meshes.density == density => {
            Arc::new(layout.update_mesh(&held.meshes, &held.complex, &complex))
        }
        _ => Arc::new(layout.mesh(&complex, density)),
    };
    // The id of every face and whether the UI must be sent its mesh. With the layout of the UI's surface the faces keep
    // their places, and a mesh is sent if it is not the node held. With another layout (a change of the topology or of
    // the tags) a face keeps the id of the face of the same cell and kind, in order, and is sent if its mesh differs
    // from the one held; the others get new ids, and the faces of the old surface that no face took are gone.
    let comparable = same_layout.filter(|held| held.meshes.density == density);
    let count_faces = meshes.faces.len();
    let (mut ids, mut next_id, mut gone) = match held {
        Some(held) => (Vec::with_capacity(count_faces), held.next_id, Vec::new()),
        None => (Vec::with_capacity(count_faces), 0, Vec::new()),
    };
    let mut changed: Vec<bool> = Vec::with_capacity(count_faces);
    match (held, same_layout) {
        (Some(held), Some(_)) => {
            ids = held.ids.clone();
            for (k, mesh) in meshes.faces.iter().enumerate() {
                let unchanged = comparable.is_some_and(|held| Arc::ptr_eq(&held.meshes.faces[k], mesh));
                changed.push(!unchanged);
            }
        }
        (Some(held), None) => {
            let mut by_cell: BTreeMap<CellId, VecDeque<usize>> = BTreeMap::new();
            for (k, face) in held.complex.faces().iter().enumerate() {
                by_cell.entry(cell_id(face)).or_default().push_back(k);
            }
            let mut taken = vec![false; held.ids.len()];
            for (k, mesh) in meshes.faces.iter().enumerate() {
                let face = &complex.faces()[k];
                let before = by_cell.get_mut(&cell_id(face)).and_then(VecDeque::pop_front);
                match before {
                    Some(j) => {
                        taken[j] = true;
                        ids.push(held.ids[j]);
                        changed.push(held.meshes.faces[j].as_ref() != mesh.as_ref());
                    }
                    None => {
                        ids.push(next_id);
                        next_id += 1;
                        changed.push(true);
                    }
                }
            }
            gone = held
                .ids
                .iter()
                .zip(&taken)
                .filter(|(_, taken)| !**taken)
                .map(|(&id, _)| id)
                .collect();
        }
        (None, _) => {
            for (k, _) in meshes.faces.iter().enumerate() {
                ids.push(count(k));
                changed.push(true);
            }
            next_id = count(count_faces);
        }
    }
    let mut surface = Vec::new();
    for (k, mesh) in meshes.faces.iter().enumerate() {
        if changed[k] {
            surface.push(surface_mesh(ids[k], k, &complex, mesh, view_cage, numbering, writer));
        }
    }
    shown.surface = Some(ShownSurface {
        layout,
        complex,
        positions: Arc::new(positions),
        meshes,
        ids,
        next_id,
    });
    (surface, gone, density, None)
}

/// What names a face of the surface across layouts: its cell, the kind of its patch and the vertex of a cap.
type CellId = (CellKey, u8, Option<CapVertex>);

/// The identity of a face of the complex across layouts: faces of the same cell and kind are the same face.
fn cell_id(face: &ComplexFace) -> CellId {
    match face.kind {
        FaceKind::Rectangle => (face.key, 0, None),
        FaceKind::Cap { vertex } => (face.key, 1, Some(vertex)),
        FaceKind::CornerFrame { vertex } => (face.key, 2, Some(vertex)),
    }
}

/// A count of faces as an id.
fn count(length: usize) -> u32 {
    u32::try_from(length).expect("a surface has fewer than 2³² faces")
}

/// The wire form of the mesh of the face `id` of the complex.
fn surface_mesh(
    id: u32,
    place: usize,
    complex: &Complex,
    mesh: &pm_subd::FaceMesh,
    view_cage: &Cage,
    numbering: Numbering<'_>,
    writer: &mut EnvelopeWriter,
) -> SubdSurfaceMesh {
    let face = &complex.faces()[place];
    let floats = |points: &[Vec3]| -> Vec<f32> {
        points
            .iter()
            .flat_map(|p| [p.x as f32, p.y as f32, p.z as f32])
            .collect()
    };
    let triangles: Vec<u32> = mesh.triangles.iter().flatten().copied().collect();
    // The numbers of the cage faces the face lies on, as source and image: a lookup per distinct number.
    let mut sources: BTreeMap<u32, (u32, u32)> = BTreeMap::new();
    let mut source_of = |number: u32| -> (u32, u32) {
        *sources.entry(number).or_insert_with(|| {
            let element = view_cage
                .face_by_number(number)
                .and_then(|face| numbering.element(Element::Face(face)))
                .expect("a triangle of the surface lies in a face of the shown cage");
            (element.number, u32::from(element.image))
        })
    };
    let (cage_faces, cage_face_images): (Vec<u32>, Vec<u32>) = mesh.cage_faces.iter().map(|&n| source_of(n)).unzip();
    let key = [
        source_of(face.key.face).0,
        vertex_source(view_cage, numbering, face.key.corner),
    ];
    let kind = match face.kind {
        FaceKind::Rectangle => SubdFaceKind::Rectangle,
        FaceKind::Cap {
            vertex: CapVertex::Vertex(_),
        } => SubdFaceKind::VertexCap,
        FaceKind::Cap {
            vertex: CapVertex::FacePoint(_),
        } => SubdFaceKind::FaceCap,
        FaceKind::CornerFrame {
            vertex: CapVertex::Vertex(_),
        } => SubdFaceKind::VertexFrame,
        FaceKind::CornerFrame {
            vertex: CapVertex::FacePoint(_),
        } => SubdFaceKind::FaceFrame,
    };
    SubdSurfaceMesh {
        id,
        key,
        kind,
        positions: writer.push_f32(&floats(&mesh.positions)),
        normals: writer.push_f32(&floats(&mesh.normals)),
        triangles: writer.push_u32(&triangles),
        cage_faces: writer.push_u32(&cage_faces),
        cage_face_images: writer.push_u32(&cage_face_images),
    }
}

/// The number of the source of the vertex of the shown cage with this number.
fn vertex_source(view_cage: &Cage, numbering: Numbering<'_>, number: u32) -> u32 {
    view_cage
        .vertex_by_number(number)
        .and_then(|vertex| numbering.element(Element::Vertex(vertex)))
        .map_or(number, |element| element.number)
}

/// The numbers of the findings on the wire.
pub fn wire_counts(counts: FindingCounts) -> SubdCounts {
    SubdCounts {
        irregular_vertices: counts.irregular_vertices,
        highest_valence: counts.highest_valence,
        non_quad_faces: counts.non_quad_faces,
        boundary_loops: counts.boundary_loops,
        automatic_corners: counts.automatic_corners,
        corner_frames: counts.corner_frames,
        refused: counts.refused,
    }
}

/// What Check finds in the shown cage, with its elements.
///
/// # Parameters
/// - `cage`: the cage as shown (previewed or current).
/// - `option`: whether the faces of the surface may reach across the edges of the cage.
///
/// # Cost
/// The findings of the expanded cage ([`Cage::findings`]): its structure and its conversion.
pub fn findings_view(cage: &Cage, option: SubdFaces) -> SubdFindingsView {
    let expansion = (!cage.symmetries().is_empty()).then(|| expanded(cage));
    let (view_cage, numbering) = match &expansion {
        Some(expansion) => (expansion.cage(), Numbering::of_expansion(cage, expansion)),
        None => (cage, Numbering::of_domain(cage)),
    };
    let findings: Findings = view_cage.findings(option);
    let wire = |element: Element| numbering.element(element);
    SubdFindingsView {
        counts: wire_counts(findings.counts()),
        irregular_vertices: findings
            .irregular_vertices
            .iter()
            .filter_map(|v| {
                wire(Element::Vertex(v.vertex)).map(|vertex| SubdIrregularVertex {
                    vertex,
                    valence: v.valence,
                })
            })
            .collect(),
        non_quad_faces: findings
            .non_quad_faces
            .iter()
            .filter_map(|&f| wire(Element::Face(f)))
            .collect(),
        boundary_loops: findings
            .boundary_loops
            .iter()
            .map(|loop_edges| loop_edges.iter().filter_map(|&e| wire(Element::Edge(e))).collect())
            .collect(),
        automatic_corners: findings
            .automatic_corners
            .iter()
            .filter_map(|&v| wire(Element::Vertex(v)))
            .collect(),
        corner_frames: findings
            .corner_frames
            .iter()
            .filter_map(|f| wire(Element::Vertex(f.vertex)).map(|vertex| SubdCornerFrame { vertex, faces: f.faces }))
            .collect(),
        error: findings.conversion.as_ref().map(|e| surface_error_view(e, numbering)),
    }
}
