//! Regions of faces that a tool moves away from the rest of the cage, with a wall of quads around them: what Extrude and
//! Inset share.
//!
//! A [`Shell`] is one region: a set of faces, its boundary (the half-edges of its faces whose other side is not in it)
//! and the vertices on and inside it. [`raise`] gives the vertices on the boundary a copy each, moves the faces of the
//! region onto the copies, and joins old and new by a quad per boundary edge.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{DisjointSets, Vec3};

use crate::builder::{Built, CageBuilder};
use crate::cage::{Cage, Element, Elements};
use crate::error::CageError;
use crate::ids::{CageFaceId, CageVertexId, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::sharpness::Sharpness;
use crate::topology::CageTopology;

/// How the faces a tool is given are divided into the regions it works on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Grouping {
    /// Faces that share an edge are one region; the regions are the connected parts of the selection. Two parts that
    /// touch at a vertex only are two regions.
    Region,
    /// Every face is a region of its own.
    PerFace,
}

/// A region of faces and its boundary.
///
/// Invariant: `faces` is ascending and has no repeat; `boundary` lists in ascending order the half-edges of the faces whose
/// twin is missing or not in the region; at every vertex at most one boundary half-edge leaves and one arrives (the
/// region does not touch itself at a vertex); `interior` is every vertex of a face of the region that is not on the
/// boundary. Established by [`Shell::new`].
#[derive(Clone, Debug)]
pub(crate) struct Shell {
    pub(crate) faces: Vec<FaceIndex>,
    pub(crate) boundary: Vec<HalfEdgeIndex>,
    leaving: BTreeMap<VertexIndex, HalfEdgeIndex>,
    arriving: BTreeMap<VertexIndex, HalfEdgeIndex>,
    pub(crate) interior: Vec<VertexIndex>,
}

impl Shell {
    /// The region of `faces`.
    ///
    /// # Parameters
    /// - `topology`: the topology of the cage.
    /// - `faces`: the dense indices of the faces, ascending and without repeats.
    ///
    /// # Errors
    /// [`CageError::NotManifold`] naming a vertex at which the boundary of the region touches itself.
    pub(crate) fn new(topology: &CageTopology, faces: Vec<FaceIndex>) -> Result<Shell, CageError> {
        let inside = |face: FaceIndex| faces.binary_search(&face).is_ok();
        let mut boundary = Vec::new();
        for &face in &faces {
            for h in topology.face_half_edges(face) {
                if topology.twin(h).is_none_or(|twin| !inside(topology.face(twin))) {
                    boundary.push(h);
                }
            }
        }
        boundary.sort_unstable();
        let mut leaving = BTreeMap::new();
        let mut arriving = BTreeMap::new();
        for &h in &boundary {
            let (from, to) = (topology.origin(h), topology.target(h));
            if leaving.insert(from, h).is_some() {
                return Err(CageError::NotManifold(Element::Vertex(topology.vertex_id(from))));
            }
            if arriving.insert(to, h).is_some() {
                return Err(CageError::NotManifold(Element::Vertex(topology.vertex_id(to))));
            }
        }
        let interior: BTreeSet<VertexIndex> = faces
            .iter()
            .flat_map(|&face| topology.face_vertices(face))
            .filter(|vertex| !leaving.contains_key(vertex))
            .collect();
        Ok(Shell {
            faces,
            boundary,
            leaving,
            arriving,
            interior: interior.into_iter().collect(),
        })
    }

    /// The vertices on the boundary, ascending.
    pub(crate) fn rim(&self) -> impl Iterator<Item = VertexIndex> + '_ {
        self.leaving.keys().copied()
    }

    /// The boundary half-edge that leaves a vertex of the boundary.
    pub(crate) fn leaving(&self, vertex: VertexIndex) -> Option<HalfEdgeIndex> {
        self.leaving.get(&vertex).copied()
    }

    /// The boundary half-edge that arrives at a vertex of the boundary.
    pub(crate) fn arriving(&self, vertex: VertexIndex) -> Option<HalfEdgeIndex> {
        self.arriving.get(&vertex).copied()
    }

    /// True if the face is in the region.
    pub(crate) fn contains(&self, face: FaceIndex) -> bool {
        self.faces.binary_search(&face).is_ok()
    }
}

/// The regions of the faces: one per connected part, or one per face.
///
/// # Parameters
/// - `topology`: the topology of the cage.
/// - `faces`: the dense indices of the faces, ascending and without repeats.
/// - `grouping`: how to divide them.
///
/// # Errors
/// [`CageError::NotManifold`] if the boundary of a region touches itself at a vertex.
pub(crate) fn shells(
    topology: &CageTopology,
    faces: &[FaceIndex],
    grouping: Grouping,
) -> Result<Vec<Shell>, CageError> {
    match grouping {
        Grouping::PerFace => faces.iter().map(|&face| Shell::new(topology, vec![face])).collect(),
        Grouping::Region => {
            let mut sets = DisjointSets::new(faces.len());
            for (at, &face) in faces.iter().enumerate() {
                for h in topology.face_half_edges(face) {
                    if let Some(twin) = topology.twin(h)
                        && let Ok(other) = faces.binary_search(&topology.face(twin))
                    {
                        sets.union(at, other);
                    }
                }
            }
            sets.groups_of(faces)
                .into_iter()
                .map(|group| Shell::new(topology, group))
                .collect()
        }
    }
}

/// Moves the regions away from the rest of the cage: every vertex on the boundary of a region gets a copy, the faces of
/// the region move onto the copies, and a quad per boundary edge joins the old vertices and the copies.
///
/// A vertex inside a region (all its faces are in it) is not copied; it is moved itself. The copies are numbered region
/// by region and, within a region, in the order of the vertices; then the quads in the order of the boundary half-edges.
/// A new edge that is the image of an edge of a region face (the copy of a side, with one end or both on the copies) has
/// the tag of that edge; the edges that join an old vertex to its copy are smooth; the old edges keep their tags.
///
/// # Parameters
/// - `cage`: the cage.
/// - `shells`: the regions, which share no face and no vertex inside them.
/// - `displacement`: asked for every vertex that moves, region by region (the vertices of the boundary in ascending
///   order, then those inside): the region's index in `shells` and the vertex; returns the vector the vertex or its copy
///   is moved by.
///
/// # Returns
/// The cage as built and the faces of the regions, which keep their handles and numbers, in the order of the regions.
///
/// # Errors
/// What `displacement` returns.
pub(crate) fn raise(
    cage: &Cage,
    shells: &[Shell],
    displacement: &mut dyn FnMut(usize, VertexIndex) -> Result<Vec3, CageError>,
) -> Result<(Built, Elements), CageError> {
    let topology = cage.topology();
    let mut builder = CageBuilder::new(cage);
    let mut moved = Elements::default();
    for (k, shell) in shells.iter().enumerate() {
        let mut copies: BTreeMap<VertexIndex, CageVertexId> = BTreeMap::new();
        for vertex in shell.rim() {
            let at = cage.position_at(vertex) + displacement(k, vertex)?;
            copies.insert(vertex, builder.add_vertex(at));
        }
        for &vertex in &shell.interior {
            let at = cage.position_at(vertex) + displacement(k, vertex)?;
            builder.set_position(topology.vertex_id(vertex), at);
        }
        let image = |vertex: VertexIndex| {
            copies
                .get(&vertex)
                .copied()
                .unwrap_or_else(|| topology.vertex_id(vertex))
        };
        for &face in &shell.faces {
            let corners: Vec<CageVertexId> = topology.face_vertices(face).map(image).collect();
            builder.replace_face(topology.face_id(face), &corners);
            moved.faces.push(topology.face_id(face));
        }
        add_walls(&mut builder, topology, &shell.boundary, &image, WallRuns::WithHalfEdge);
        for &face in &shell.faces {
            copy_tags(cage, &mut builder, topology.face_half_edges(face), &image);
        }
    }
    Ok((builder.finish(), moved))
}

/// How a wall runs along the old side it stands on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WallRuns {
    /// Along the half-edge: the wall takes the place of the face of the half-edge, which has moved away. The face on the
    /// other side of the old edge, if there is one, runs against it.
    WithHalfEdge,
    /// Against the half-edge: the wall is a new face beside the face of the half-edge, which stays.
    AgainstHalfEdge,
}

/// Adds a quad over every half-edge of `boundary` between its two ends and their images: the old side, the vertical
/// edge at its target, the image of the side run backwards, the vertical edge at its origin.
///
/// # Parameters
/// - `builder`: the builder to add the quads to.
/// - `topology`: the topology of the cage the half-edges belong to.
/// - `boundary`: the half-edges to wall.
/// - `image`: the vertex a vertex is copied to (itself, where it has no copy).
/// - `runs`: which way the wall runs along the old side.
///
/// # Returns
/// The new faces, in the order of the half-edges.
pub(crate) fn add_walls(
    builder: &mut CageBuilder,
    topology: &CageTopology,
    boundary: &[HalfEdgeIndex],
    image: &dyn Fn(VertexIndex) -> CageVertexId,
    runs: WallRuns,
) -> Vec<CageFaceId> {
    boundary
        .iter()
        .map(|&h| {
            let (a, b) = (topology.origin(h), topology.target(h));
            let (from, to) = (topology.vertex_id(a), topology.vertex_id(b));
            match runs {
                WallRuns::WithHalfEdge => builder.add_face(&[from, to, image(b), image(a)]),
                WallRuns::AgainstHalfEdge => builder.add_face(&[to, from, image(a), image(b)]),
            }
        })
        .collect()
}

/// Gives the image of every side the tag of the side, where the image is a new edge.
///
/// # Parameters
/// - `cage`: the cage the half-edges belong to.
/// - `builder`: the builder; the faces that hold the images are in it.
/// - `sides`: the half-edges whose images get their tag.
/// - `image`: the vertex a vertex is copied to (itself, where it has no copy).
pub(crate) fn copy_tags(
    cage: &Cage,
    builder: &mut CageBuilder,
    sides: impl Iterator<Item = HalfEdgeIndex>,
    image: &dyn Fn(VertexIndex) -> CageVertexId,
) {
    let topology = cage.topology();
    for h in sides {
        let (a, b) = (topology.origin(h), topology.target(h));
        let (image_a, image_b) = (image(a), image(b));
        if image_a == topology.vertex_id(a) && image_b == topology.vertex_id(b) {
            continue;
        }
        let tag = cage.edge(topology.edge_id(topology.edge(h))).sharpness();
        if tag == Sharpness::Smooth {
            continue;
        }
        let new = builder
            .edge_between(image_a, image_b)
            .expect("the faces of the region hold the images of their sides");
        builder.set_sharpness(new, tag);
    }
}
