//! The refinement of a mesh: the rules of Catmull and Clark with the creases of DeRose, Kass and Truong, in the form
//! that keeps semi-sharp creases consistent between levels. A [`Mesh`] is one level, dense and without tags that need
//! the cage; [`Mesh::refine`] computes the next level and the links to its parents.
//!
//! One step replaces a mesh by a finer one: a face point per face, an edge point per edge, a vertex point per vertex;
//! every face of n sides becomes n quads (vertex point, edge point, face point, edge point). Write s(e) for the
//! sharpness of an edge as a number: 0 for `Smooth`, s for `Semi(s)`, infinity for `Crease` and for a boundary edge.
//! The two halves of an edge inherit max(s − 1, 0); the new edges inside a face are smooth; a corner tag stays on its
//! vertex point.
//!
//! | Point | Rule |
//! |---|---|
//! | face point | the average of the vertices of the face |
//! | edge point, s = 0 | (v₀ + v₁ + f₀ + f₁) / 4, with the face points of its two faces |
//! | edge point, s ≥ 1 | (v₀ + v₁) / 2 |
//! | edge point, 0 < s < 1 | (1 − s) · the smooth rule + s · the crease rule |
//! | vertex point, rule Smooth | ((n − 2) v + (Σ neighbours) / n + (Σ face points) / n) / n, n the number of edges |
//! | vertex point, rule Crease | (a + 6 v + b) / 8, a and b the other ends of its two sharp edges |
//! | vertex point, rule Corner | v |
//!
//! The rule of a vertex at a level is chosen by the number k of its edges with s > 0 at that level: Smooth for k ≤ 1,
//! Crease for k = 2, Corner for k ≥ 3 and for a corner tag. Where the rule at the level, R, differs from the rule at
//! the next level, R′ (computed from the inherited sharpness), the vertex point is the blend (1 − w) R′(v) + w R(v),
//! with w the mean of the sharpness of the edges that are sharp at this level and smooth at the next. This is the only
//! place the rule depends on two levels.
//!
//! The refinement is generic over the point type, so that one code computes positions, and stencils that say which
//! vertices of the cage a refined point is a weighted sum of.

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::ids::{CageFaceId, CageVertexId, EdgeIndex, FaceIndex, VertexIndex};
use crate::sharpness::{EdgePointRule, Sharpness};
use crate::stencil::RefinePoint;

/// The weight of each of the two ends of an edge in its crease point, the middle of the edge.
const MIDPOINT_WEIGHT: f64 = 0.5;

/// The weight of each of the four points (the two ends, the two face points) in the smooth point of an edge.
const SMOOTH_EDGE_WEIGHT: f64 = 0.25;

/// The weight of each sharp neighbour in the crease rule of a vertex point: an eighth, so that with the weight of the
/// vertex itself the three weights are the uniform cubic B-spline subdivision (1, 6, 1) / 8.
const CREASE_NEIGHBOUR_WEIGHT: f64 = 0.125;

/// The weight of the vertex itself in the crease rule of a vertex point: six eighths.
const CREASE_CENTRE_WEIGHT: f64 = 0.75;

/// The number subtracted from the valence n in the smooth rule of a vertex point, ((n − 2) v + …) / n: the vertex keeps
/// the weight (n − 2) / n, the neighbours and the face points share the rest equally.
const SMOOTH_RULE_OFFSET: f64 = 2.0;

/// How many edges a vertex needs for its rule: the number of its sharp edges (those with s > 0) at which it turns from
/// a smooth vertex or a dart to a crease vertex.
const CREASE_SHARP_EDGES: usize = 2;

/// The rule that places a vertex point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum VertexRule {
    Smooth,
    Crease,
    Corner,
}

impl VertexRule {
    /// The rule of a vertex with `sharp` sharp edges, or a corner tag.
    fn of(sharp: usize, corner: bool) -> VertexRule {
        if corner {
            return VertexRule::Corner;
        }
        match sharp {
            0 | 1 => VertexRule::Smooth,
            CREASE_SHARP_EDGES => VertexRule::Crease,
            _ => VertexRule::Corner,
        }
    }
}

/// Where a point of a refined mesh comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PointOrigin {
    /// The vertex point of the vertex of the coarser mesh with this index.
    Vertex(usize),
    /// The edge point of the edge with this index.
    Edge(usize),
    /// The face point of the face with this index.
    Face(usize),
}

/// The face of the coarser mesh a refined face lies in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FaceParent {
    /// The face of the coarser mesh.
    pub face: usize,
    /// The corner of that face the refined quad is the quarter at.
    pub corner: usize,
}

impl Cage {
    /// The cage after one Catmull-Clark step. Its limit surface is the one of this cage.
    /// Every face becomes one quad per corner, all added interior vertices are regular
    /// except the centres of faces with other than four corners. Creases stay creases,
    /// and corners stay corners. Vertices keep neither names nor the frozen tag.
    ///
    /// Returns the cage and for each of its faces, in the order of its topology, the face
    /// of this cage it lies in.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements · valence). The result has as many faces as this cage has face corners.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let v = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// let face = builder.add_face(&v);
    /// let (fine, parents) = builder.finish().cage.subdivided();
    /// assert_eq!((fine.vertex_count(), fine.face_count()), (7, 3));
    /// assert_eq!(parents, [face; 3]);
    /// ```
    pub fn subdivided(&self) -> (Cage, Vec<CageFaceId>) {
        let refined = Mesh::from_tagged_cage(self, |id, _| self.vertex(id).position()).refine();
        let mesh = &refined.mesh;
        let mut builder = CageBuilder::new(&Cage::new());
        let ids: Vec<_> = mesh.points().iter().map(|&p| builder.add_vertex(p)).collect();
        for face in 0..mesh.face_count() {
            let corners: Vec<_> = mesh.face_vertices(face).iter().map(|&v| ids[v as usize]).collect();
            builder.add_face(&corners);
        }
        for (v, &id) in ids.iter().enumerate() {
            if mesh.is_corner(v) {
                builder.set_corner(id, true);
            }
        }
        for edge in 0..mesh.edge_count() {
            if let (_, Some(_)) = mesh.edge_faces(edge)
                && mesh.edge_sharpness(edge).is_sharp()
            {
                let [a, b] = mesh.edge_ends(edge).map(|v| ids[v]);
                let id = builder
                    .edge_between(a, b)
                    .expect("the faces of the mesh created every edge");
                builder.set_sharpness(id, mesh.edge_sharpness(edge));
            }
        }
        let faces = self.topology().face_ids();
        let parents = refined.parents.iter().map(|parent| faces[parent.face]).collect();
        (builder.finish().cage, parents)
    }
}

/// One level of refinement: points, faces, edges with their sharpness and the vertices that are corners.
///
/// Invariant: every face has at least 3 distinct vertices and one edge per side (`face_edges` at position k joins
/// corner k to the next); every edge has one or two faces and two distinct points; an edge with one face has the
/// sharpness `Crease`; a face of a mesh that came from a refinement step is a quad. Established by [`Mesh::from_cage`]
/// and [`Mesh::refine`].
///
/// # Cost
/// A point and a flag per vertex; 12 bytes per edge, 24 with its two faces; 8 bytes per side of a face.
#[derive(Clone, Debug)]
pub struct Mesh<P> {
    points: Vec<P>,
    corner: Vec<bool>,
    edge_ends: Vec<[u32; 2]>,
    sharpness: Vec<Sharpness>,
    edge_faces: Vec<[Option<u32>; 2]>,
    face_start: Vec<u32>,
    face_vertices: Vec<u32>,
    face_edges: Vec<u32>,
}

/// A mesh refined once, and where its points and faces come from.
#[derive(Clone, Debug)]
pub struct Refined<P> {
    /// The finer mesh: first the vertex points in the order of the vertices of the coarser mesh, then the edge points in
    /// the order of its edges, then the face points in the order of its faces.
    pub mesh: Mesh<P>,
    /// For every point of the mesh whether it is the vertex point of a vertex, the edge point of an edge or the face
    /// point of a face of the coarser mesh.
    pub origins: Vec<PointOrigin>,
    /// For every face of the mesh the face of the coarser mesh it lies in and its corner. The faces of one parent are
    /// consecutive, in the order of its corners.
    pub parents: Vec<FaceParent>,
}

/// The index of a mesh element as the `u32` the tables hold.
fn small(index: usize) -> u32 {
    u32::try_from(index).expect("a mesh has fewer than u32::MAX elements")
}

impl<P> Mesh<P> {
    /// The mesh of a cage, the level 0 of its refinement.
    ///
    /// The tags decided on the cage enter here: a boundary edge is `Crease` whatever its tag, and a vertex is a corner
    /// if it is tagged, if three or more sharp edges meet at it, or if it is an automatic corner (a crease that turns
    /// around a single face), which the refinement keeps as a corner at every level.
    ///
    /// # Parameters
    /// - `cage`: the cage.
    /// - `position`: the point of a vertex of the cage, from its id and its dense index in the topology of the cage;
    ///   e.g. its position, or [`Stencil::unit`](crate::Stencil::unit) of the index.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements · valence).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Mesh};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners: Vec<_> = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y]
    ///     .into_iter()
    ///     .map(|p| builder.add_vertex(p))
    ///     .collect();
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let mesh = Mesh::from_cage(&cage, |id, _| cage.vertex(id).position());
    /// assert_eq!((mesh.point_count(), mesh.edge_count(), mesh.face_count()), (4, 4, 1));
    /// // A single quad is a sheet whose four corners are automatic corners.
    /// assert!((0..4).all(|v| mesh.is_corner(v)));
    /// ```
    pub fn from_cage(cage: &Cage, position: impl FnMut(CageVertexId, usize) -> P) -> Mesh<P> {
        Self::from_cage_with(cage, position, crate::VertexKind::is_corner)
    }

    /// Level zero with continuous creases through untagged turns. A crease
    /// that borders a single face at a vertex uses the cubic crease rule there.
    /// Tagged corners and intersections of at least three hard creases stay fixed.
    ///
    /// # Parameters
    /// - `cage` supplies the topology and tags.
    /// - `position` supplies each position or stencil by id and dense index.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// Linear in the size of the cage plus one call to `position` per vertex.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Mesh};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let v = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&v);
    /// builder.set_corner(v[1], true);
    /// let cage = builder.finish().cage;
    /// let mesh = Mesh::from_tagged_cage(&cage, |id, _| cage.vertex(id).position());
    /// assert!(!mesh.is_corner(0));
    /// assert!(mesh.is_corner(1));
    /// ```
    pub fn from_tagged_cage(cage: &Cage, position: impl FnMut(CageVertexId, usize) -> P) -> Mesh<P> {
        Self::from_cage_with(cage, position, |kind| kind == crate::VertexKind::Corner)
    }

    fn from_cage_with(
        cage: &Cage,
        mut position: impl FnMut(CageVertexId, usize) -> P,
        corner_at: impl Fn(crate::VertexKind) -> bool,
    ) -> Mesh<P> {
        let topology = cage.topology();
        let points: Vec<P> = topology
            .vertex_ids()
            .iter()
            .enumerate()
            .map(|(rank, &id)| position(id, rank))
            .collect();
        let corner: Vec<bool> = (0..topology.vertex_count())
            .map(|v| corner_at(cage.vertex_kind(VertexIndex::from_at(v))))
            .collect();
        let mut edge_ends = Vec::with_capacity(topology.edge_count());
        let mut sharpness = Vec::with_capacity(topology.edge_count());
        for e in 0..topology.edge_count() {
            let edge = EdgeIndex::from_at(e);
            let [a, b] = topology.edge_ends(edge);
            edge_ends.push([small(a.at()), small(b.at())]);
            sharpness.push(cage.edge_sharpness(edge));
        }
        let mut face_start = Vec::with_capacity(topology.face_count() + 1);
        let mut face_vertices = Vec::with_capacity(topology.half_edge_count());
        let mut face_edges = Vec::with_capacity(topology.half_edge_count());
        for f in 0..topology.face_count() {
            face_start.push(small(face_vertices.len()));
            for h in topology.face_half_edges(FaceIndex::from_at(f)) {
                face_vertices.push(small(topology.origin(h).at()));
                face_edges.push(small(topology.edge(h).at()));
            }
        }
        face_start.push(small(face_vertices.len()));
        Mesh::assemble(
            points,
            corner,
            edge_ends,
            sharpness,
            face_start,
            face_vertices,
            face_edges,
        )
    }

    /// The mesh from its tables; the faces of the edges follow from the faces.
    fn assemble(
        points: Vec<P>,
        corner: Vec<bool>,
        edge_ends: Vec<[u32; 2]>,
        sharpness: Vec<Sharpness>,
        face_start: Vec<u32>,
        face_vertices: Vec<u32>,
        face_edges: Vec<u32>,
    ) -> Mesh<P> {
        let mut edge_faces = vec![[None, None]; edge_ends.len()];
        for f in 0..face_start.len() - 1 {
            for &e in &face_edges[face_start[f] as usize..face_start[f + 1] as usize] {
                let slot = &mut edge_faces[e as usize];
                let place = if slot[0].is_none() { 0 } else { 1 };
                assert!(slot[place].is_none(), "an edge of a mesh has at most two faces");
                slot[place] = Some(small(f));
            }
        }
        Mesh {
            points,
            corner,
            edge_ends,
            sharpness,
            edge_faces,
            face_start,
            face_vertices,
            face_edges,
        }
    }

    /// The number of points.
    pub fn point_count(&self) -> usize {
        self.points.len()
    }

    /// The number of edges.
    pub fn edge_count(&self) -> usize {
        self.edge_ends.len()
    }

    /// The number of faces.
    pub fn face_count(&self) -> usize {
        self.face_start.len() - 1
    }

    /// The points, in the order of the vertices.
    pub fn points(&self) -> &[P] {
        &self.points
    }

    /// True if refinement keeps this vertex fixed as a corner. An untagged
    /// crease turning around one face is a corner only with [`Self::from_cage`].
    ///
    /// # Preconditions
    /// `vertex` < [`Mesh::point_count`].
    pub fn is_corner(&self, vertex: usize) -> bool {
        self.corner[vertex]
    }

    /// The two vertices of an edge.
    ///
    /// # Preconditions
    /// `edge` < [`Mesh::edge_count`].
    pub fn edge_ends(&self, edge: usize) -> [usize; 2] {
        self.edge_ends[edge].map(|v| v as usize)
    }

    /// The sharpness of an edge; `Crease` for an edge with one face.
    ///
    /// # Preconditions
    /// `edge` < [`Mesh::edge_count`].
    pub fn edge_sharpness(&self, edge: usize) -> Sharpness {
        self.sharpness[edge]
    }

    /// The faces of an edge: the first, and the second if it has one.
    ///
    /// # Preconditions
    /// `edge` < [`Mesh::edge_count`].
    pub fn edge_faces(&self, edge: usize) -> (usize, Option<usize>) {
        let [first, second] = self.edge_faces[edge];
        (first.expect("an edge has a face") as usize, second.map(|f| f as usize))
    }

    /// The vertices of a face in the order of its boundary.
    ///
    /// # Preconditions
    /// `face` < [`Mesh::face_count`].
    pub fn face_vertices(&self, face: usize) -> &[u32] {
        &self.face_vertices[self.face_start[face] as usize..self.face_start[face + 1] as usize]
    }

    /// The edges of a face: the edge k joins corner k to corner k + 1.
    ///
    /// # Preconditions
    /// `face` < [`Mesh::face_count`].
    pub fn face_edges(&self, face: usize) -> &[u32] {
        &self.face_edges[self.face_start[face] as usize..self.face_start[face + 1] as usize]
    }
}

/// A part of a mesh: some of its faces with the points and edges they use, and where each comes from.
///
/// Invariant: the mesh holds exactly the given faces, the points of their corners and the edges of their sides, each in
/// the order of its index in the whole mesh; `points`, `edges` and `faces` give the index in the whole mesh of every
/// element of the part. An edge of the whole mesh that has two faces and keeps only one of them is `artificial`: it is
/// no boundary of the surface, only of the part, and the part treats it as a crease so that it can be refined.
/// Established by [`Mesh::restricted`].
#[derive(Clone, Debug)]
pub struct Restricted<P> {
    /// The part, a mesh of its own.
    pub mesh: Mesh<P>,
    /// For every point of the part its index in the whole mesh.
    pub points: Vec<usize>,
    /// For every edge of the part its index in the whole mesh.
    pub edges: Vec<usize>,
    /// For every face of the part its index in the whole mesh.
    pub faces: Vec<usize>,
    /// For every edge of the part whether it lost a face: the whole mesh has two faces at it, the part one.
    pub artificial: Vec<bool>,
}

impl<P: Clone> Mesh<P> {
    /// The part of the mesh that consists of the given faces.
    ///
    /// # Parameters
    /// - `faces`: the faces to keep, in ascending order without repeats.
    ///
    /// # Returns
    /// The part with the maps from its elements to those of this mesh; see [`Restricted`].
    ///
    /// # Preconditions
    /// `faces` is strictly ascending and every face is below [`Mesh::face_count`].
    ///
    /// # Cost
    /// O(corners of the kept faces + points + edges of this mesh) for the marks, one allocation per table.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Mesh};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let ids: Vec<_> = (0..6)
    ///     .map(|k| builder.add_vertex(Vec3::new((k % 3) as f64, (k / 3) as f64, 0.0)))
    ///     .collect();
    /// builder.add_face(&[ids[0], ids[1], ids[4], ids[3]]);
    /// builder.add_face(&[ids[1], ids[2], ids[5], ids[4]]);
    /// let cage = builder.finish().cage;
    /// let mesh = Mesh::from_cage(&cage, |id, _| cage.vertex(id).position());
    /// let part = mesh.restricted(&[1]);
    /// // The second face alone: its four points, its four edges, of which the one shared with the first is artificial.
    /// assert_eq!((part.mesh.point_count(), part.mesh.edge_count(), part.mesh.face_count()), (4, 4, 1));
    /// assert_eq!(part.artificial.iter().filter(|&&lost| lost).count(), 1);
    /// ```
    pub fn restricted(&self, faces: &[usize]) -> Restricted<P> {
        assert!(
            faces.windows(2).all(|pair| pair[0] < pair[1]),
            "the faces of a part are strictly ascending"
        );
        let absent = u32::MAX;
        let mut point_of = vec![absent; self.points.len()];
        let mut edge_of = vec![absent; self.edge_count()];
        let mut sides = vec![0u8; self.edge_count()];
        for &f in faces {
            assert!(
                f < self.face_count(),
                "face {f} of a mesh of {} faces",
                self.face_count()
            );
            for &v in self.face_vertices(f) {
                point_of[v as usize] = 0;
            }
            for &e in self.face_edges(f) {
                edge_of[e as usize] = 0;
                sides[e as usize] += 1;
            }
        }
        let mut points = Vec::new();
        for (v, mark) in point_of.iter_mut().enumerate() {
            if *mark != absent {
                *mark = small(points.len());
                points.push(v);
            }
        }
        let mut edges = Vec::new();
        for (e, mark) in edge_of.iter_mut().enumerate() {
            if *mark != absent {
                *mark = small(edges.len());
                edges.push(e);
            }
        }
        let mut artificial = Vec::with_capacity(edges.len());
        let mut sharpness = Vec::with_capacity(edges.len());
        let mut edge_ends = Vec::with_capacity(edges.len());
        for &e in &edges {
            let lost = self.edge_faces[e][1].is_some() && sides[e] == 1;
            artificial.push(lost);
            sharpness.push(if lost { Sharpness::Crease } else { self.sharpness[e] });
            let [a, b] = self.edge_ends[e];
            edge_ends.push([point_of[a as usize], point_of[b as usize]]);
        }
        let mut face_start = Vec::with_capacity(faces.len() + 1);
        let mut face_vertices = Vec::new();
        let mut face_edges = Vec::new();
        for &f in faces {
            face_start.push(small(face_vertices.len()));
            face_vertices.extend(self.face_vertices(f).iter().map(|&v| point_of[v as usize]));
            face_edges.extend(self.face_edges(f).iter().map(|&e| edge_of[e as usize]));
        }
        face_start.push(small(face_vertices.len()));
        let mesh = Mesh::assemble(
            points.iter().map(|&v| self.points[v].clone()).collect(),
            points.iter().map(|&v| self.corner[v]).collect(),
            edge_ends,
            sharpness,
            face_start,
            face_vertices,
            face_edges,
        );
        Restricted {
            mesh,
            points,
            edges,
            faces: faces.to_vec(),
            artificial,
        }
    }
}

impl<P: RefinePoint> Mesh<P> {
    /// The mesh refined once, with the links to its parents.
    ///
    /// # Returns
    /// The finer mesh with the origin of every point and the parent of every face; see [`Refined`].
    ///
    /// # Preconditions
    /// The mesh meets its invariant; in particular an edge that is not `Crease` has two faces, and a vertex with the
    /// smooth rule has as many faces as edges.
    ///
    /// # Cost
    /// O(corners · valence) point additions; one allocation per table.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Mesh, PointOrigin};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners: Vec<_> = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y]
    ///     .into_iter()
    ///     .map(|p| builder.add_vertex(p))
    ///     .collect();
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let refined = Mesh::from_cage(&cage, |id, _| cage.vertex(id).position()).refine();
    /// // 4 vertex points, 4 edge points and 1 face point; the face becomes 4 quads.
    /// assert_eq!(refined.mesh.point_count(), 9);
    /// assert_eq!(refined.mesh.face_count(), 4);
    /// assert_eq!(refined.origins[8], PointOrigin::Face(0));
    /// // The face point is the middle of the square.
    /// assert_eq!(refined.mesh.points()[8], Vec3::new(0.5, 0.5, 0.0));
    /// ```
    pub fn refine(&self) -> Refined<P> {
        let vertices = self.points.len();
        let edges = self.edge_count();
        let faces = self.face_count();
        let adjacency = Adjacency::new(self);

        let face_points: Vec<P> = (0..faces)
            .map(|f| {
                let corners = self.face_vertices(f);
                let weight = 1.0 / corners.len() as f64;
                P::sum(corners.iter().map(|&v| (weight, &self.points[v as usize])))
            })
            .collect();
        let edge_points: Vec<P> = (0..edges).map(|e| self.edge_point(e, &face_points)).collect();
        let vertex_points: Vec<P> = (0..vertices)
            .map(|v| self.vertex_point(v, &adjacency, &face_points))
            .collect();

        let mut points = vertex_points;
        points.extend(edge_points);
        points.extend(face_points);
        let mut origins: Vec<PointOrigin> = (0..vertices).map(PointOrigin::Vertex).collect();
        origins.extend((0..edges).map(PointOrigin::Edge));
        origins.extend((0..faces).map(PointOrigin::Face));
        let mut corner = self.corner.clone();
        corner.resize(points.len(), false);

        // The two halves of edge e are 2e (from its first end to its edge point) and 2e + 1 (from its edge point to its
        // second end); the edge inside face f from its side k to the face point is 2 * edges + the position of that
        // side among all sides of all faces.
        let half = |edge: usize, vertex: u32| {
            if self.edge_ends[edge][0] == vertex {
                small(2 * edge)
            } else {
                small(2 * edge + 1)
            }
        };
        let mut edge_ends = Vec::with_capacity(2 * edges + self.face_edges.len());
        let mut sharpness = Vec::with_capacity(edge_ends.capacity());
        for e in 0..edges {
            let [a, b] = self.edge_ends[e];
            let inherited = self.sharpness[e].after_step();
            edge_ends.push([a, small(vertices + e)]);
            edge_ends.push([small(vertices + e), b]);
            sharpness.push(inherited);
            sharpness.push(inherited);
        }
        for f in 0..faces {
            for &e in self.face_edges(f) {
                edge_ends.push([small(vertices + e as usize), small(vertices + edges + f)]);
                sharpness.push(Sharpness::Smooth);
            }
        }

        let mut face_vertices = Vec::with_capacity(4 * self.face_edges.len());
        let mut face_edges = Vec::with_capacity(4 * self.face_edges.len());
        let mut parents = Vec::with_capacity(self.face_edges.len());
        for f in 0..faces {
            let corners = self.face_vertices(f);
            let sides = self.face_edges(f);
            let n = corners.len();
            let start = self.face_start[f] as usize;
            for i in 0..n {
                let before = (i + n - 1) % n;
                let (here, behind) = (sides[i] as usize, sides[before] as usize);
                face_vertices.extend([
                    corners[i],
                    small(vertices + here),
                    small(vertices + edges + f),
                    small(vertices + behind),
                ]);
                face_edges.extend([
                    half(here, corners[i]),
                    small(2 * edges + start + i),
                    small(2 * edges + start + before),
                    half(behind, corners[i]),
                ]);
                parents.push(FaceParent { face: f, corner: i });
            }
        }
        let face_start = (0..=parents.len()).map(|k| small(4 * k)).collect();

        Refined {
            mesh: Mesh::assemble(
                points,
                corner,
                edge_ends,
                sharpness,
                face_start,
                face_vertices,
                face_edges,
            ),
            origins,
            parents,
        }
    }

    /// The edge point of an edge.
    fn edge_point(&self, edge: usize, face_points: &[P]) -> P {
        let [a, b] = self.edge_ends[edge];
        let (a, b) = (&self.points[a as usize], &self.points[b as usize]);
        let crease = || P::sum([(MIDPOINT_WEIGHT, a), (MIDPOINT_WEIGHT, b)].into_iter());
        let smooth = || {
            let (first, second) = self.edge_faces(edge);
            let second = second.expect("an edge that is not a crease has two faces");
            P::sum(
                [
                    (SMOOTH_EDGE_WEIGHT, a),
                    (SMOOTH_EDGE_WEIGHT, b),
                    (SMOOTH_EDGE_WEIGHT, &face_points[first]),
                    (SMOOTH_EDGE_WEIGHT, &face_points[second]),
                ]
                .into_iter(),
            )
        };
        match self.sharpness[edge].edge_point_rule() {
            EdgePointRule::Sharp => crease(),
            EdgePointRule::Smooth => smooth(),
            EdgePointRule::Blend(s) => {
                let (smooth, crease) = (smooth(), crease());
                P::sum([(1.0 - s, &smooth), (s, &crease)].into_iter())
            }
        }
    }

    /// The vertex point of a vertex: its rule at this level, or the blend with its rule at the next.
    fn vertex_point(&self, vertex: usize, adjacency: &Adjacency, face_points: &[P]) -> P {
        let edges = adjacency.edges(vertex);
        let corner = self.corner[vertex];
        let now = |s: Sharpness| s.is_sharp();
        let next = |s: Sharpness| s.after_step().is_sharp();
        let sharp_now = edges.iter().filter(|&&e| now(self.sharpness[e as usize])).count();
        let sharp_next = edges.iter().filter(|&&e| next(self.sharpness[e as usize])).count();
        let (rule_now, rule_next) = (VertexRule::of(sharp_now, corner), VertexRule::of(sharp_next, corner));
        if rule_now == rule_next {
            return self.apply_rule(rule_now, vertex, adjacency, face_points, now);
        }
        // The rule changes between this level and the next: the edges that are sharp now and smooth after the step
        // decide how far the vertex has moved from one rule to the other.
        let fading: Vec<f64> = edges
            .iter()
            .filter_map(|&e| self.sharpness[e as usize].fading())
            .collect();
        assert!(
            !fading.is_empty(),
            "a vertex whose rule changes has an edge that fades in this step"
        );
        let weight = fading.iter().sum::<f64>() / fading.len() as f64;
        let after = self.apply_rule(rule_next, vertex, adjacency, face_points, next);
        let before = self.apply_rule(rule_now, vertex, adjacency, face_points, now);
        P::sum([(1.0 - weight, &after), (weight, &before)].into_iter())
    }

    /// The vertex point by one rule. `sharp` says which edges the crease rule takes as its two sharp edges.
    fn apply_rule(
        &self,
        rule: VertexRule,
        vertex: usize,
        adjacency: &Adjacency,
        face_points: &[P],
        sharp: impl Fn(Sharpness) -> bool,
    ) -> P {
        let centre = &self.points[vertex];
        let edges = adjacency.edges(vertex);
        match rule {
            VertexRule::Corner => P::sum([(1.0, centre)].into_iter()),
            VertexRule::Crease => {
                let mut others = edges
                    .iter()
                    .filter(|&&e| sharp(self.sharpness[e as usize]))
                    .map(|&e| self.other_end(e as usize, vertex));
                let (a, b) = (
                    others.next().expect("the crease rule has two sharp edges"),
                    others.next().expect("the crease rule has two sharp edges"),
                );
                assert!(others.next().is_none(), "the crease rule has two sharp edges");
                P::sum(
                    [
                        (CREASE_NEIGHBOUR_WEIGHT, &self.points[a]),
                        (CREASE_CENTRE_WEIGHT, centre),
                        (CREASE_NEIGHBOUR_WEIGHT, &self.points[b]),
                    ]
                    .into_iter(),
                )
            }
            VertexRule::Smooth => {
                let faces = adjacency.faces(vertex);
                assert_eq!(
                    faces.len(),
                    edges.len(),
                    "a vertex with the smooth rule is inside the surface, with as many faces as edges"
                );
                let n = edges.len() as f64;
                let share = 1.0 / (n * n);
                P::sum(
                    std::iter::once(((n - SMOOTH_RULE_OFFSET) / n, centre))
                        .chain(
                            edges
                                .iter()
                                .map(|&e| (share, &self.points[self.other_end(e as usize, vertex)])),
                        )
                        .chain(faces.iter().map(|&f| (share, &face_points[f as usize]))),
                )
            }
        }
    }

    /// The end of an edge that is not `vertex`.
    fn other_end(&self, edge: usize, vertex: usize) -> usize {
        let [a, b] = self.edge_ends[edge];
        if a as usize == vertex { b as usize } else { a as usize }
    }
}

/// The edges and the faces around every vertex of a mesh, each as a list ascending by index.
struct Adjacency {
    edge_start: Vec<usize>,
    edge_list: Vec<u32>,
    face_start: Vec<usize>,
    face_list: Vec<u32>,
}

impl Adjacency {
    fn new<P>(mesh: &Mesh<P>) -> Adjacency {
        let vertices = mesh.points.len();
        let (edge_start, edge_list) = lists(
            vertices,
            (0..mesh.edge_count()).flat_map(|e| mesh.edge_ends[e].map(|v| (v as usize, small(e)))),
        );
        let (face_start, face_list) = lists(
            vertices,
            (0..mesh.face_count()).flat_map(|f| mesh.face_vertices(f).iter().map(move |&v| (v as usize, small(f)))),
        );
        Adjacency {
            edge_start,
            edge_list,
            face_start,
            face_list,
        }
    }

    fn edges(&self, vertex: usize) -> &[u32] {
        &self.edge_list[self.edge_start[vertex]..self.edge_start[vertex + 1]]
    }

    fn faces(&self, vertex: usize) -> &[u32] {
        &self.face_list[self.face_start[vertex]..self.face_start[vertex + 1]]
    }
}

/// Groups the pairs (vertex, item) by vertex, keeping the order of the pairs within a vertex: the offsets per vertex
/// and the items.
fn lists(vertices: usize, pairs: impl Iterator<Item = (usize, u32)> + Clone) -> (Vec<usize>, Vec<u32>) {
    let mut start = vec![0usize; vertices + 1];
    for (v, _) in pairs.clone() {
        start[v + 1] += 1;
    }
    for v in 0..vertices {
        start[v + 1] += start[v];
    }
    let mut filled = start.clone();
    let mut list = vec![0u32; start[vertices]];
    for (v, item) in pairs {
        list[filled[v]] = item;
        filled[v] += 1;
    }
    (start, list)
}

#[cfg(test)]
#[path = "refine_tests.rs"]
mod tests;
