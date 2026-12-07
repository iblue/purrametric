//! The refined meshes of the levels: the first level for the whole cage, deeper levels only around the cells that need
//! them.
//!
//! The mesh of level 1 is the refinement of the cage as a whole. A mesh of level ℓ + 1 is the refinement of the part of
//! the mesh of level ℓ that lies in the cells of level 1 that need the level ℓ + 1 and in the margin around them
//! ([`Level::refined`]); its points that the cells use are exactly the points the refinement of the whole cage would have
//! at that level.
//!
//! **Which points are exact.** Cut out of a mesh, a part has edges that the whole mesh has two faces at and the part one
//! (artificial edges), where the rules of the refinement would see a boundary. A point of the next level is exact, i.e.
//! equal to the point of the whole mesh, if it is computed from exact points and from the whole of what the rule
//! reads. The vertex point of V reads the vertices of all faces around V and the sharpness of all edges at V, so it is
//! exact if V and every vertex of every face around V is exact and no edge at V is artificial; the edge point of an edge
//! reads the vertices of its two faces, so it is exact if they are exact and the edge is not artificial; the face
//! point reads the vertices of its face. This is computed, per point, with every refinement, and the cells check that
//! every point they use is exact.
//!
//! **The margin.** Level 1 is exact everywhere. At level 2 the inexact points are those on the boundary of the part: its
//! vertices that lie on an artificial edge. At each further level the inexact set grows by the points that read an
//! inexact point, one ring of faces of the previous level, half a face of level 1 at level 3, a quarter at level 4, and so
//! on: in all the inexact points stay within one face of level 1 of the boundary of the part. The points a cell of level ℓ
//! ≥ 2 uses lie within one face of level ℓ of the cell, at most half a face of level 1, so a part that reaches two
//! faces of level 1 beyond the cells that need it ([`MARGIN`]) has exact points everywhere the cells look, with a face of
//! level 1 to spare.

use crate::refine::{Mesh, PointOrigin, Refined};
use crate::sites::Sites;
use crate::stencil::Stencil;

/// The marker of a site that has no point in a mesh.
pub(crate) const ABSENT: u32 = u32::MAX;

/// The bits of a path that one level takes: the corner of the parent is one of four.
pub(crate) const PATH_BITS: u32 = 2;

/// The rings of faces of level 1 the part of a level reaches beyond the cells that need the next level: see the
/// module description for why two are enough.
pub(crate) const MARGIN: usize = 2;

/// Lists per element of one kind of the elements of another: for every vertex its faces, or its edges.
///
/// Invariant: `start` has one entry more than there are vertices and rises; `items[start[v]..start[v + 1]]` are the items
/// of vertex v, ascending. Established by [`Lists::new`].
#[derive(Clone, Debug)]
pub(crate) struct Lists {
    start: Vec<u32>,
    items: Vec<u32>,
}

impl Lists {
    /// The lists of `count` vertices from pairs (vertex, item): the items of a vertex in the order of the pairs.
    ///
    /// # Cost
    /// O(count + pairs), two passes over the pairs.
    pub(crate) fn new(count: usize, pairs: impl Iterator<Item = (u32, u32)> + Clone) -> Lists {
        let mut start = vec![0u32; count + 1];
        for (v, _) in pairs.clone() {
            start[v as usize + 1] += 1;
        }
        for v in 0..count {
            start[v + 1] += start[v];
        }
        let mut filled = start.clone();
        let mut items = vec![0u32; start[count] as usize];
        for (v, item) in pairs {
            items[filled[v as usize] as usize] = item;
            filled[v as usize] += 1;
        }
        Lists { start, items }
    }

    /// The items of vertex `v`.
    pub(crate) fn of(&self, v: usize) -> &[u32] {
        &self.items[self.start[v] as usize..self.start[v + 1] as usize]
    }
}

/// One level of the refinement of the cage: a mesh, which of its points are exact, and where its elements lie.
///
/// Invariants: `exact` has one entry per point, `artificial` and `on_cage_edge` one per edge, `root` and `path` one per
/// face, `site` one per point; `descendant` has one entry per site of the first level. A point is exact if it equals the
/// point of the whole refinement of the cage. `root[f]` is the face of level 1 that face f lies in, `path[f]` the
/// corners by which it was reached from there: two bits per level, the corner of the parent the child is the quarter at,
/// first level in the highest bits. Established by [`Level::first`] and [`Level::refined`].
///
/// # Cost
/// The mesh with a stencil per point, and 4 bytes per point for the site, 1 per point for the flag, 4 per face for the
/// root, and the lists of the faces and edges of every vertex.
#[derive(Clone, Debug)]
pub(crate) struct Level {
    pub(crate) number: usize,
    pub(crate) mesh: Mesh<Stencil>,
    pub(crate) exact: Vec<bool>,
    pub(crate) artificial: Vec<bool>,
    pub(crate) root: Vec<u32>,
    pub(crate) path: Vec<u32>,
    pub(crate) on_cage_edge: Vec<bool>,
    pub(crate) site: Vec<u32>,
    pub(crate) descendant: Vec<u32>,
    faces_at: Lists,
    edges_at: Lists,
}

impl Level {
    /// The level 1: the refinement of the whole cage.
    ///
    /// # Parameters
    /// - `refined`: the cage refined once, with stencils as points.
    /// - `cage_edges`: the number of edges of the cage: the first 2 · `cage_edges` edges of the refined mesh are their
    ///   halves.
    ///
    /// # Cost
    /// O(corners).
    pub(crate) fn first(refined: Refined<Stencil>, cage_edges: usize) -> Level {
        let mesh = refined.mesh;
        let points = mesh.point_count();
        let edges = mesh.edge_count();
        let faces = mesh.face_count();
        let level = Level {
            number: 1,
            exact: vec![true; points],
            artificial: vec![false; edges],
            root: (0..faces as u32).collect(),
            path: vec![0; faces],
            on_cage_edge: (0..edges).map(|e| e < 2 * cage_edges).collect(),
            site: (0..points as u32).collect(),
            descendant: (0..points as u32).collect(),
            faces_at: faces_at(&mesh),
            edges_at: edges_at(&mesh),
            mesh,
        };
        level.checked()
    }

    /// The faces around a vertex, ascending.
    pub(crate) fn faces_around(&self, vertex: usize) -> &[u32] {
        self.faces_at.of(vertex)
    }

    /// The edges at a vertex, ascending.
    pub(crate) fn edges_of(&self, vertex: usize) -> &[u32] {
        self.edges_at.of(vertex)
    }

    /// The next level, refined from the part of this level in the faces of level 1 that `keep` marks.
    ///
    /// # Parameters
    /// - `keep`: for every face of level 1 whether the part contains the faces of this level that lie in it.
    /// - `sites`: the sites of the layout, which gain the middles of the new points.
    ///
    /// # Returns
    /// The level with the children of the kept faces, with its exact points flagged.
    ///
    /// # Cost
    /// O(corners of the kept faces · valence).
    pub(crate) fn refined(&self, keep: &[bool], sites: &mut Sites) -> Level {
        let faces: Vec<usize> = (0..self.mesh.face_count())
            .filter(|&f| keep[self.root[f] as usize])
            .collect();
        let part = self.mesh.restricted(&faces);
        let refined = part.mesh.refine();
        let part_points = part.mesh.point_count();
        let part_edges = part.mesh.edge_count();
        let around_faces = faces_at(&part.mesh);
        let around_edges = edges_at(&part.mesh);
        let exact_in: Vec<bool> = part.points.iter().map(|&p| self.exact[p]).collect();
        let lost: Vec<bool> = part
            .edges
            .iter()
            .zip(&part.artificial)
            .map(|(&e, &artificial)| artificial || self.artificial[e])
            .collect();
        let all_exact = |face: usize| part.mesh.face_vertices(face).iter().all(|&v| exact_in[v as usize]);

        let mut exact = Vec::with_capacity(refined.mesh.point_count());
        for v in 0..part_points {
            exact.push(
                exact_in[v]
                    && around_edges.of(v).iter().all(|&e| !lost[e as usize])
                    && around_faces.of(v).iter().all(|&f| all_exact(f as usize)),
            );
        }
        for e in 0..part_edges {
            let (first, second) = part.mesh.edge_faces(e);
            exact.push(!lost[e] && all_exact(first) && second.is_none_or(all_exact));
        }
        for f in 0..part.mesh.face_count() {
            exact.push(all_exact(f));
        }

        let mut site = Vec::with_capacity(exact.len());
        for origin in &refined.origins {
            site.push(match *origin {
                PointOrigin::Vertex(v) => self.site[part.points[v]],
                PointOrigin::Edge(e) => {
                    let [a, b] = part.mesh.edge_ends(e);
                    sites.middle(self.site[part.points[a]], self.site[part.points[b]])
                }
                PointOrigin::Face(f) => {
                    let corners = part.mesh.face_vertices(f);
                    sites.middle(
                        self.site[part.points[corners[0] as usize]],
                        self.site[part.points[corners[2] as usize]],
                    )
                }
            });
        }

        let root = refined
            .parents
            .iter()
            .map(|parent| self.root[part.faces[parent.face]])
            .collect();
        let path = refined
            .parents
            .iter()
            .map(|parent| (self.path[part.faces[parent.face]] << PATH_BITS) | parent.corner as u32)
            .collect();
        let edges = refined.mesh.edge_count();
        let half = |edge: usize| edge < 2 * part_edges;
        let artificial = (0..edges).map(|e| half(e) && lost[e / 2]).collect();
        let on_cage_edge = (0..edges)
            .map(|e| half(e) && self.on_cage_edge[part.edges[e / 2]])
            .collect();
        let mut descendant = vec![ABSENT; self.descendant.len()];
        for (p, &s) in site.iter().enumerate() {
            if let Some(slot) = descendant.get_mut(s as usize) {
                *slot = p as u32;
            }
        }
        let mesh = refined.mesh;
        Level {
            number: self.number + 1,
            exact,
            artificial,
            root,
            path,
            on_cage_edge,
            site,
            descendant,
            faces_at: faces_at(&mesh),
            edges_at: edges_at(&mesh),
            mesh,
        }
        .checked()
    }

    /// The level itself, after a check that its tables fit its mesh.
    fn checked(self) -> Level {
        assert_eq!(self.exact.len(), self.mesh.point_count(), "one flag per point");
        assert_eq!(self.site.len(), self.mesh.point_count(), "one site per point");
        assert_eq!(self.artificial.len(), self.mesh.edge_count(), "one flag per edge");
        assert_eq!(self.on_cage_edge.len(), self.mesh.edge_count(), "one flag per edge");
        assert_eq!(self.root.len(), self.mesh.face_count(), "one root per face");
        assert_eq!(self.path.len(), self.mesh.face_count(), "one path per face");
        self
    }
}

/// The faces around every vertex of a mesh.
fn faces_at<P>(mesh: &Mesh<P>) -> Lists {
    Lists::new(
        mesh.point_count(),
        (0..mesh.face_count()).flat_map(|f| mesh.face_vertices(f).iter().map(move |&v| (v, f as u32))),
    )
}

/// The edges at every vertex of a mesh.
fn edges_at<P>(mesh: &Mesh<P>) -> Lists {
    Lists::new(
        mesh.point_count(),
        (0..mesh.edge_count()).flat_map(|e| mesh.edge_ends(e).map(|v| (v as u32, e as u32))),
    )
}

/// The faces of level 1 that lie within `rings` rings of faces of the marked ones: a ring adds every face that shares a
/// vertex with a face already in the set.
///
/// # Parameters
/// - `first`: the level 1.
/// - `marked`: for every face of level 1 whether it is in the set.
/// - `rings`: how many rings to add.
///
/// # Cost
/// O(rings · corners).
pub(crate) fn grown(first: &Level, marked: &[bool], rings: usize) -> Vec<bool> {
    let mut set = marked.to_vec();
    for _ in 0..rings {
        let mut next = set.clone();
        for (f, &inside) in set.iter().enumerate() {
            if inside {
                for &v in first.mesh.face_vertices(f) {
                    for &g in first.faces_around(v as usize) {
                        next[g as usize] = true;
                    }
                }
            }
        }
        set = next;
    }
    set
}
