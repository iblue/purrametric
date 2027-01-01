//! The layout of a cage: everything about its surface that depends on connectivity and tags only.
//!
//! Every control point of every face of the surface is a fixed weighted sum of the positions of the vertices of the cage;
//! the layout holds those sums (the stencils of [`PointStore`]), the faces made of them, their sides and the edges and
//! vertices they meet in. [`Layout::surface`] applies the stencils to positions and builds the surfaces;
//! [`Layout::update`] recomputes what the vertices that moved reach. A layout is built once per version of the
//! connectivity and the tags of a cage ([`Cage::layout`](crate::Cage::layout)).
//!
//! # How it is built
//!
//! 1. The fans of the irregular sectors, and the level of every cell of level 1 ([`crate::fans`]).
//! 2. The cage refined once with stencils for points, and deeper levels around the cells that need them
//!    ([`crate::local`]).
//! 3. The cells of a fan become the patches of its cap; the other cells of every level are grouped into rectangles
//!    ([`crate::cuts`]); the control net of a rectangle is read off the neighbours of its cells ([`crate::grid`]).
//! 4. The vertices, the edges and the sides of the faces ([`crate::joints`]).

use std::ops::Range as IndexRange;
use std::sync::{Arc, Mutex, PoisonError};

use pm_arena::{Arena, Id};
use pm_numerics::Vec3;

use crate::cage::{Cage, CageEdge};
use crate::complex::{CapVertex, CellKey, FaceKind, Partition, SideEdge, SubdFaces};
use crate::cuts::{GridCell, Rectangle, cuts, rectangles};
use crate::fan::FanShape;
use crate::fans::{Fans, cell_levels};
use crate::grid::{Combo, NET_SIZE, Quad, Side, fan_cells, fan_ids, regular_net};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::joints::{Boundaries, joints};
use crate::limit::LimitWeights;
use crate::local::{ABSENT, Level, Lists, level_stack};
use crate::locator::{CellEntry, Locator};
use crate::refine::Mesh;
use crate::sharpness::Sharpness;
use crate::stencil::{RefinePoint, Stencil};
use crate::store::PointStore;
use crate::subd_error::SubdError;
use crate::topology::CageTopology;

mod limits;

/// How far a periodic net lies from the net of the cells that is indexed by the place of the cell: a periodic cubic
/// spline over the knots 0 … m uses on the interval [i, i + 1] the control points i − 3 … i, the net of a cell the
/// points one before the cell to two after it, i − 1 … i + 2, so that the control point c is the net point c + 2.
pub(crate) const PERIODIC_OFFSET: i32 = 2;

/// The degree of a rectangle in each direction.
pub(crate) const RECTANGLE_DEGREE: usize = 3;

/// What the layout keeps of the faces of the cage: the dense corners of every face, the numbers and the components.
///
/// Invariant: indices are dense indices of the topology the layout was built from; `corners[start[f]..start[f + 1]]` are
/// the vertices of face f in order. Established by [`CageData::new`].
#[derive(Clone, Debug)]
pub(crate) struct CageData {
    pub(crate) control: Arc<pm_geometry::subd::ControlMesh>,
    pub(crate) face_ids: Vec<CageFaceId>,
    pub(crate) vertex_ids: Vec<CageVertexId>,
    pub(crate) face_component: Vec<u32>,
    pub(crate) component_closed: Vec<bool>,
    /// For every cell of level 1 the dense index of the face of the cage it lies in and the vertex it is at.
    pub(crate) cell_face: Vec<u32>,
    pub(crate) cell_vertex: Vec<u32>,
    /// For every vertex the first cell at it, and whether the surface has a normal at it.
    pub(crate) vertex_cell: Vec<u32>,
    pub(crate) normal_defined: Vec<bool>,
}

impl CageData {
    fn new(cage: &Cage, fans: &Fans) -> CageData {
        let topology = cage.topology();
        let mut normal_defined: Vec<bool> = fans.vertices.iter().map(|vertex| vertex.count == 1).collect();
        for fan in fans.fans.iter().filter(|fan| !fan.shape.has_cap()) {
            if let Some(defined) = normal_defined.get_mut(fan.centre as usize) {
                *defined = false;
            }
        }
        let mut start = Vec::with_capacity(topology.face_count() + 1);
        let mut corners = Vec::with_capacity(topology.half_edge_count());
        for f in 0..topology.face_count() {
            start.push(corners.len() as u32);
            corners.extend(topology.face_vertices(FaceIndex::from_at(f)).map(|v| v.at() as u32));
        }
        start.push(corners.len() as u32);
        let control = pm_geometry::subd::ControlMesh {
            start,
            corners,
            tags: cage
                .edges()
                .filter(|(_, edge)| edge.sharpness().is_sharp())
                .map(|(_, edge)| {
                    let ends = edge.vertices().map(|id| {
                        topology
                            .vertex_index(id)
                            .expect("a cage Edge joins two cage vertices")
                            .at() as u32
                    });
                    (ends, edge.sharpness())
                })
                .collect(),
            fixed: topology
                .vertex_ids()
                .iter()
                .map(|&id| cage.vertex(id).is_corner())
                .collect(),
            face_numbers: topology.face_ids().iter().map(|&id| cage.face(id).number()).collect(),
            vertex_numbers: topology
                .vertex_ids()
                .iter()
                .map(|&id| cage.vertex(id).number())
                .collect(),
        };
        CageData {
            control: Arc::new(control),
            vertex_ids: topology.vertex_ids().to_vec(),
            face_ids: topology.face_ids().to_vec(),
            face_component: (0..topology.face_count())
                .map(|f| topology.component_of(FaceIndex::from_at(f)) as u32)
                .collect(),
            component_closed: (0..topology.component_count())
                .map(|c| topology.is_component_closed(c))
                .collect(),
            cell_face: (0..topology.half_edge_count())
                .map(|h| topology.face(HalfEdgeIndex::from_at(h)).at() as u32)
                .collect(),
            cell_vertex: (0..topology.half_edge_count())
                .map(|h| topology.origin(HalfEdgeIndex::from_at(h)).at() as u32)
                .collect(),
            vertex_cell: (0..topology.vertex_count())
                .map(|v| topology.outgoing(VertexIndex::from_at(v)).at() as u32)
                .collect(),
            normal_defined,
        }
    }

    /// The corners of the face with dense index `face`.
    pub(crate) fn face_corners(&self, face: usize) -> &[u32] {
        &self.control.corners[self.control.start[face] as usize..self.control.start[face + 1] as usize]
    }

    /// The number of faces of the cage.
    pub(crate) fn face_count(&self) -> usize {
        self.face_ids.len()
    }

    /// The key of the cell of level 1 with this index.
    fn key(&self, cell: usize) -> CellKey {
        CellKey {
            face: self.control.face_numbers[self.cell_face[cell] as usize],
            corner: self.control.vertex_numbers[self.cell_vertex[cell] as usize],
        }
    }
}

/// The points of the cap of a fan, as indices into the store, in the order [`FanPoints`](crate::FanPoints) has them,
/// with the limit point of the centre.
///
/// Invariant: `spokes` has [`FanShape::spokes`] entries and `cells` has [`FanShape::cells`] entries; `patches` has an entry
/// per cell, the index of its face. Established by the build.
#[derive(Clone, Debug)]
pub(crate) struct FanData {
    pub(crate) shape: FanShape,
    pub(crate) centre: u32,
    pub(crate) limit: u32,
    pub(crate) spokes: Vec<[u32; 2]>,
    pub(crate) cells: Vec<[u32; 4]>,
    pub(crate) patches: Vec<u32>,
}

/// The surface of a patch as a function of the points of the store.
#[derive(Clone, Debug)]
pub(crate) enum Geometry {
    /// A rectangle of m × n cells with the control net the store points `net` give, as the [`Rectangle`] says: (m + 3) × (n + 3)
    /// points, or m (n) in a periodic direction, row by row along u.
    Rectangle {
        size: [usize; 2],
        periodic: [bool; 2],
        net: Vec<u32>,
        /// The dense index of the face of the cage every cell lies in, cell (i, j) at i · n + j.
        faces: Vec<u32>,
    },
    /// Cell `cell` of the cap of fan `fan`.
    Cell { fan: u32, cell: u32 },
}

/// A face of the complex before it has a surface.
///
/// Invariant: `cage_faces` are the dense indices of the faces of the cage the face lies over, ascending. Established by
/// the build.
#[derive(Clone, Debug)]
pub(crate) struct Patch {
    pub(crate) geometry: Geometry,
    pub(crate) key: CellKey,
    pub(crate) kind: FaceKind,
    pub(crate) component: u32,
    pub(crate) level: u8,
    pub(crate) cage_faces: Vec<u32>,
    pub(crate) sides: Arc<[Vec<SideEdge>; 4]>,
}

/// What belongs to what, in the direction the update of a surface asks: which points a vertex enters, which faces of
/// the surface a point is in, which faces of the cage a vertex is at and a component has, and which edges and vertices
/// of the complex a face of the surface owns.
///
/// Invariant: the faces of a component are listed in ascending order, the order its volume is summed in. Established by
/// [`Inverse::new`].
///
/// # Cost
/// 4 bytes per entry; the lists of vertices and of components have one entry per corner and per face of the cage.
#[derive(Clone, Debug)]
pub(crate) struct Inverse {
    pub(crate) vertex_points: Lists,
    pub(crate) point_patches: Lists,
    /// The faces of the cage a vertex is a corner of.
    pub(crate) vertex_faces: Lists,
    /// The faces of the cage of a component.
    pub(crate) component_faces: Lists,
    /// The edges of the complex a face of the surface owns: those whose curve is its iso-curve.
    pub(crate) patch_edges: Lists,
    /// The vertices of the complex a face of the surface owns: those at a corner of its surface.
    pub(crate) patch_vertices: Lists,
}

/// The layout of a cage: stencils, faces, edges and vertices of its surface. See the module description.
///
/// Invariants: every point a face reads is in the store; the faces are ordered by component, then key; the `sides` of every face
/// are edges of `edges`; every edge is the piece of a side of its owner. Established by [`Layout::build`].
///
/// # Cost
/// The store: 12 bytes per term and about 16 points of about 10 terms per cell of level 1 (less where cells share
/// points); per face its net or its fan; 40 bytes per edge; the inverse index, 4 bytes per term.
#[derive(Clone, Debug)]
pub struct Layout {
    pub(crate) option: SubdFaces,
    pub(crate) cage: CageData,
    pub(crate) levels: Vec<u8>,
    pub(crate) store: PointStore,
    /// The limit point of every vertex of the cage, by dense index, as a point of a store of its own.
    pub(crate) limits: PointStore,
    pub(crate) fans: Vec<FanData>,
    pub(crate) patches: Vec<Patch>,
    pub(crate) smooth_pairs: Arc<[[u32; 2]]>,
    pub(crate) edges: Vec<crate::joints::EdgeSpec>,
    pub(crate) vertices: Vec<crate::joints::VertexSpec>,
    pub(crate) components: Vec<IndexRange<usize>>,
    pub(crate) inverse: Inverse,
    pub(crate) locator: Locator,
}

/// A face with its boundary while the layout is built.
struct Pending {
    patch: Patch,
    /// The face of the boundaries the face has its chains in.
    boundary: usize,
    order: (u32, CellKey, u8, CapVertex, u32),
    cells: Vec<(u32, u32, u32, u32, u8)>,
}

/// The state of the build: the levels, and the store with the places of the level points in it.
struct Build<'a> {
    data: &'a CageData,
    levels: &'a [u8],
    fans: &'a Fans,
    stack: &'a [Level],
    store: PointStore,
    store_of: Vec<Vec<u32>>,
    cap_cell: Vec<Vec<bool>>,
    fan_data: Vec<FanData>,
    pending: Vec<Pending>,
    boundaries: Boundaries,
}

impl Layout {
    /// The layout of a cage.
    ///
    /// # Parameters
    /// - `cage`: the cage.
    /// - `partition`: the rules for regular cell groups and shared Edge ownership.
    ///
    /// # Errors
    /// [`SubdError::Empty`] for a cage without a face, [`SubdError::FanUnsupported`] for a vertex whose fan has no
    /// cap.
    ///
    /// # Preconditions
    /// The cage meets its invariants ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements · valence) for the first level plus the deeper levels around the cells that need them.
    pub(crate) fn build(cage: &Cage, partition: Partition) -> Result<Layout, SubdError> {
        if cage.is_empty() {
            return Err(SubdError::Empty);
        }
        let fans = Fans::new(cage)?;
        let data = CageData::new(cage, &fans);
        let levels = cell_levels(cage, &fans);
        let top = levels.iter().copied().max().expect("a cage with a face has a cell") as usize;
        let (stack, sites) = level_stack(cage, &levels);

        let mut build = Build {
            data: &data,
            levels: &levels,
            fans: &fans,
            stack: &stack,
            store: PointStore::new(),
            store_of: stack.iter().map(|l| vec![ABSENT; l.mesh.point_count()]).collect(),
            cap_cell: stack.iter().map(|l| vec![false; l.mesh.face_count()]).collect(),
            fan_data: Vec::new(),
            pending: Vec::new(),
            boundaries: Boundaries::new(),
        };
        for fan in 0..fans.fans.len() {
            build.fan(fan);
        }
        for level in 1..=top {
            build.rectangles(level, partition);
        }
        let limits = build.limits(cage);
        let Build {
            store,
            mut fan_data,
            pending,
            boundaries,
            ..
        } = build;

        // The faces in order: by component, then key, rectangles before caps, then the cells of a cap in order.
        let mut sorted: Vec<_> = pending
            .iter()
            .enumerate()
            .map(|(item, face)| (face.order, item))
            .collect();
        sorted.sort_unstable();
        let mut pending: Vec<Option<Pending>> = pending.into_iter().map(Some).collect();
        let mut patches = Vec::with_capacity(pending.len());
        let mut boundary_of_patch: Vec<u32> = Vec::with_capacity(pending.len());
        let mut locator = Locator::new(&levels);
        for (index, (_, item)) in sorted.into_iter().enumerate() {
            let item = pending[item].take().expect("every face is placed once");
            if let Geometry::Cell { fan, cell } = item.patch.geometry {
                fan_data[fan as usize].patches[cell as usize] = index as u32;
            }
            for &(root, path, i, j, corner) in &item.cells {
                locator.set(
                    root,
                    path,
                    CellEntry {
                        patch: index as u32,
                        i,
                        j,
                        corner,
                    },
                );
            }
            patches.push(item.patch);
            boundary_of_patch.push(item.boundary as u32);
        }
        let joined = joints(&boundaries, &boundary_of_patch, &sites, partition);
        let mut smooth_pairs = Vec::new();
        for (index, (patch, sides)) in patches.iter_mut().zip(joined.sides).enumerate() {
            for side in sides.iter().flatten() {
                let edge = &joined.edges[side.edge];
                if !edge.sharp && edge.owner as usize != index {
                    let mut pair = [edge.owner, index as u32];
                    pair.sort_unstable();
                    smooth_pairs.push(pair);
                }
            }
            patch.sides = Arc::new(sides);
        }
        smooth_pairs.sort_unstable();
        smooth_pairs.dedup();

        let mut components: Vec<IndexRange<usize>> = Vec::new();
        for (index, patch) in patches.iter().enumerate() {
            match components.last_mut() {
                Some(range) if patches[range.start].component == patch.component => range.end = index + 1,
                _ => components.push(index..index + 1),
            }
        }
        let inverse = Inverse::new(&store, &data, &patches, &fan_data, &joined.edges, &joined.vertices);
        Ok(Layout {
            option: partition.faces(),
            cage: data,
            levels,
            store,
            limits,
            fans: fan_data,
            patches,
            smooth_pairs: smooth_pairs.into(),
            edges: joined.edges,
            vertices: joined.vertices,
            components,
            inverse,
            locator,
        })
    }

    /// The number of faces the surface has.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The 24 cells of the six faces of a cube are the faces of the surface: caps around its eight vertices.
    /// assert_eq!(layout.face_count(), 24);
    /// ```
    pub fn face_count(&self) -> usize {
        self.patches.len()
    }

    /// The number of control points of all faces together, counting shared points once: the points the layout stores.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// assert!(layout.point_count() > 0 && layout.term_count() >= layout.point_count());
    /// ```
    pub fn point_count(&self) -> usize {
        self.store.len()
    }

    /// The number of terms of all stencils: what applying the layout to positions costs.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // Every point of the surface is a weighted sum of vertices of the cage: at least one term each.
    /// assert!(layout.term_count() >= layout.point_count());
    /// ```
    pub fn term_count(&self) -> usize {
        self.store.term_count()
    }

    /// The option the layout was built with.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// assert_eq!(layout.faces_option(), SubdFaces::Merged);
    /// ```
    pub fn faces_option(&self) -> SubdFaces {
        self.option
    }

    /// The level the cell of level 1 with the index `cell` is refined to: the quarter of a face of the cage at one of its
    /// corners. Cells are indexed by the half-edges of the cage: the half-edge that leaves the corner in the face.
    ///
    /// # Preconditions
    /// `cell` is the index of a half-edge of the cage.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The quarters of the faces of a cube are cap cells of level 1.
    /// assert_eq!(layout.cell_level(0), 1);
    /// ```
    pub fn cell_level(&self, cell: usize) -> usize {
        self.levels[cell] as usize
    }

    /// The number of fans: the irregular sectors of the vertices of the cage and the face points of its faces that are not
    /// quads, each covered by a cap.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // One at each of the eight vertices of a cube.
    /// assert_eq!(layout.fan_count(), 8);
    /// ```
    pub fn fan_count(&self) -> usize {
        self.fans.len()
    }
}

impl Inverse {
    /// The inverse index of a layout: for every vertex the points that read it and the faces of the cage at it, for
    /// every point the faces of the surface that read it, for every component its faces of the cage, for every face of
    /// the surface the edges and vertices of the complex it owns.
    fn new(
        store: &PointStore,
        cage: &CageData,
        patches: &[Patch],
        fans: &[FanData],
        edges: &[crate::joints::EdgeSpec],
        vertices: &[crate::joints::VertexSpec],
    ) -> Inverse {
        let vertex_points = Lists::new(
            cage.vertex_ids.len(),
            (0..store.len()).flat_map(|p| store.terms(p).0.iter().map(move |&v| (v, p as u32))),
        );
        let vertex_faces = Lists::new(
            cage.vertex_ids.len(),
            (0..cage.face_count()).flat_map(|f| cage.face_corners(f).iter().map(move |&v| (v, f as u32))),
        );
        let component_faces = Lists::new(
            cage.component_closed.len(),
            (0..cage.face_count()).map(|f| (cage.face_component[f], f as u32)),
        );
        let patch_edges = Lists::new(
            patches.len(),
            edges.iter().enumerate().map(|(e, spec)| (spec.owner, e as u32)),
        );
        let patch_vertices = Lists::new(
            patches.len(),
            vertices.iter().enumerate().map(|(v, spec)| (spec.patch, v as u32)),
        );
        let mut pairs: Vec<(u32, u32)> = Vec::new();
        for (index, patch) in patches.iter().enumerate() {
            match &patch.geometry {
                Geometry::Rectangle { net, .. } => pairs.extend(net.iter().map(|&p| (p, index as u32))),
                Geometry::Cell { fan, .. } => {
                    let fan = &fans[*fan as usize];
                    pairs.push((fan.centre, index as u32));
                    pairs.push((fan.limit, index as u32));
                    for spoke in &fan.spokes {
                        pairs.extend(spoke.iter().map(|&p| (p, index as u32)));
                    }
                    for cell in &fan.cells {
                        pairs.extend(cell.iter().map(|&p| (p, index as u32)));
                    }
                }
            }
        }
        let point_patches = Lists::new(store.len(), pairs.iter().copied());
        Inverse {
            vertex_points,
            point_patches,
            vertex_faces,
            component_faces,
            patch_edges,
            patch_vertices,
        }
    }
}

impl<'a> Build<'a> {
    /// The point `point` of the mesh of level `level` (from 1) as a point of the store, made on first use.
    ///
    /// # Preconditions
    /// The point is exact: the cells use only points the whole refinement has; a bug otherwise.
    fn point(&mut self, level: usize, point: u32) -> u32 {
        let slot = self.store_of[level - 1][point as usize];
        if slot != ABSENT {
            return slot;
        }
        let stack = self.stack;
        let l = &stack[level - 1];
        assert!(
            l.exact[point as usize],
            "the point {point} of level {level} is read by a cell but is not the point of the whole refinement: the part \
             of the level is too small"
        );
        let index = self.store.push(&l.mesh.points()[point as usize]);
        self.store_of[level - 1][point as usize] = index;
        index
    }

    /// A point of a net as a point of the store: a point of the mesh itself, or the stencil of the combination.
    fn combo(&mut self, level: usize, combo: &Combo) -> u32 {
        if let Some(point) = combo.as_point() {
            return self.point(level, point);
        }
        for &(point, _) in combo.terms() {
            // Reading the point checks that it is exact.
            self.point(level, point);
        }
        let stack = self.stack;
        let points = stack[level - 1].mesh.points();
        let stencil = Stencil::combination(combo.terms().iter().map(|&(p, w)| (w, &points[p as usize])));
        self.store.push(&stencil)
    }

    /// Makes the patches of the cells of the fan `fan`: the cap of its centre.
    fn fan(&mut self, fan: usize) {
        let (data, levels, fans, stack) = (self.data, self.levels, self.fans, self.stack);
        let spec = &fans.fans[fan];
        let level_number = levels[spec.cells[0] as usize] as usize;
        let level = &stack[level_number - 1];
        let mesh = &level.mesh;
        let centre = level.descendant[spec.centre as usize];
        let first_root = spec.cells[0];
        let face = level
            .faces_around(centre as usize)
            .iter()
            .copied()
            .find(|&f| level.root[f as usize] == first_root)
            .expect("the centre of a fan has a face of the level in its first cell") as usize;
        let corner = mesh
            .face_vertices(face)
            .iter()
            .position(|&v| v == centre)
            .expect("the face has the centre as a corner");
        let quads = fan_cells(mesh, Quad::new(face, corner), spec.shape.cells());
        let ids = fan_ids(mesh, &quads, spec.shape.spokes());
        for (i, quad) in quads.iter().enumerate() {
            assert_eq!(
                level.root[quad.face as usize], spec.cells[i],
                "the cells of a fan on a level are the children of the cells of the fan in the same order"
            );
        }

        let vertex = self.point(level_number, ids.vertex);
        let spokes: Vec<[u32; 2]> = ids
            .spokes
            .iter()
            .map(|s| [self.combo(level_number, &s[0]), self.combo(level_number, &s[1])])
            .collect();
        let cells: Vec<[u32; 4]> = ids
            .cells
            .iter()
            .map(|c| std::array::from_fn(|k| self.combo(level_number, &c[k])))
            .collect();
        let points = level.mesh.points();
        let of_point = |combo: &Combo| {
            &points[combo
                .as_point()
                .expect("the end of a spoke and the point across a cell are points of the mesh")
                as usize]
        };
        let limit = LimitWeights::of(spec.shape).combine(
            &points[ids.vertex as usize],
            ids.spokes.iter().map(|s| of_point(&s[0])),
            ids.cells.iter().map(|c| of_point(&c[0])),
        );
        let limit = self.store.push(&limit);

        let shape = spec.shape;
        let kind = if shape.has_cap() {
            FaceKind::Cap { vertex: spec.vertex }
        } else {
            FaceKind::CornerFrame { vertex: spec.vertex }
        };
        let frame_spokes = !shape.has_cap();
        let site = |p: u32| level.site[p as usize];
        let crease = |e: u32| matches!(mesh.edge_sharpness(e as usize), Sharpness::Crease);
        for (i, quad) in quads.iter().enumerate() {
            let c = quad.corners(mesh);
            let root = level.root[quad.face as usize];
            let key = data.key(root as usize);
            let component = data.face_component[data.cell_face[root as usize] as usize];
            let degree = if shape.has_cap() {
                crate::frame::CAP_DEGREE
            } else {
                crate::frame::FRAME_DEGREE
            };
            // The sides, each from the corner it starts at to the corner it ends at.
            let mut face = self.boundaries.begin_face(degree, key);
            for (side, from, to, sharp) in [
                (
                    Side::Bottom,
                    c[0],
                    c[1],
                    frame_spokes || crease(quad.edge(mesh, Side::Bottom)),
                ),
                (Side::Right, c[1], c[2], crease(quad.edge(mesh, Side::Right))),
                (Side::Top, c[3], c[2], crease(quad.edge(mesh, Side::Top))),
                (
                    Side::Left,
                    c[0],
                    c[3],
                    frame_spokes || crease(quad.edge(mesh, Side::Left)),
                ),
            ] {
                face.chain(side as usize, [site(from), site(to)], [sharp], false);
            }
            let boundary = face.index();
            self.cap_cell[level_number - 1][quad.face as usize] = true;
            self.pending.push(Pending {
                patch: Patch {
                    geometry: Geometry::Cell {
                        fan: fan as u32,
                        cell: i as u32,
                    },
                    key,
                    kind,
                    component,
                    level: level_number as u8,
                    cage_faces: vec![data.cell_face[root as usize]],
                    sides: Default::default(),
                },
                boundary,
                order: (component, key, 1, spec.vertex, i as u32),
                cells: vec![(root, level.path[quad.face as usize], 0, 0, quad.corner)],
            });
        }
        self.fan_data.push(FanData {
            shape,
            centre: vertex,
            limit,
            spokes,
            cells,
            patches: vec![0; quads.len()],
        });
    }

    /// Makes the patches of the rectangles of a level.
    fn rectangles(&mut self, level_number: usize, partition: Partition) {
        let (data, levels, stack) = (self.data, self.levels, self.stack);
        let level = &stack[level_number - 1];
        let regular: Vec<bool> = (0..level.mesh.face_count())
            .map(|f| levels[level.root[f] as usize] as usize == level_number && !self.cap_cell[level_number - 1][f])
            .collect();
        if !regular.iter().any(|&r| r) {
            return;
        }
        let cut = cuts(level, &regular, partition);
        let found = rectangles(level, &regular, &cut, &|root| data.key(root as usize));
        self.pending.reserve(found.len());
        for rectangle in &found {
            self.rectangle(level_number, rectangle);
        }
    }

    /// Makes the patch of a rectangle: its control net as store points, its chains and the places of its cells.
    fn rectangle(&mut self, level_number: usize, rectangle: &Rectangle) {
        let (data, stack) = (self.data, self.stack);
        let level = &stack[level_number - 1];
        let mesh = &level.mesh;
        let [m, n] = rectangle.size;
        let [periodic_u, periodic_v] = rectangle.periodic;
        let (lattice, quad_at) = rectangle_lattice(mesh, rectangle);
        let combos = rectangle_net(mesh, rectangle, &lattice, NetCells::Border);
        let net: Vec<u32> = combos.iter().map(|combo| self.combo(level_number, combo)).collect();
        let site = |i: usize, j: usize| level.site[lattice[i * (n + 1) + j] as usize];
        let crease =
            |quad: Quad, side: Side| matches!(mesh.edge_sharpness(quad.edge(mesh, side) as usize), Sharpness::Crease);
        let cell = |i: usize, j: usize| quad_at[i * n + j];
        let roots: Vec<u32> = rectangle
            .cells
            .iter()
            .map(|cell| level.root[cell.quad.face as usize])
            .collect();
        let key = roots
            .iter()
            .map(|&root| data.key(root as usize))
            .min()
            .expect("a rectangle has a cell");
        // The chains of the sides, which a direction in which the surface is periodic does not have across it.
        let mut face = self.boundaries.begin_face(RECTANGLE_DEGREE, key);
        if !periodic_v {
            let count = if periodic_u { m } else { m + 1 };
            for (side, j, cell_row) in [(Side::Bottom, 0, 0), (Side::Top, n, n - 1)] {
                face.chain(
                    side as usize,
                    (0..count).map(|i| site(i, j)),
                    (0..m).map(|i| crease(cell(i, cell_row), side)),
                    periodic_u,
                );
            }
        }
        if !periodic_u {
            let count = if periodic_v { n } else { n + 1 };
            for (side, i, cell_column) in [(Side::Right, m, m - 1), (Side::Left, 0, 0)] {
                face.chain(
                    side as usize,
                    (0..count).map(|j| site(i, j)),
                    (0..n).map(|j| crease(cell(cell_column, j), side)),
                    periodic_v,
                );
            }
        }
        let boundary = face.index();
        let first_root = roots[0];
        let component = data.face_component[data.cell_face[first_root as usize] as usize];
        let mut cage_faces: Vec<u32> = roots.iter().map(|&r| data.cell_face[r as usize]).collect();
        cage_faces.sort_unstable();
        cage_faces.dedup();
        let mut faces = vec![0u32; m * n];
        for cell in &rectangle.cells {
            faces[cell.i * n + cell.j] = data.cell_face[level.root[cell.quad.face as usize] as usize];
        }
        let cells = rectangle
            .cells
            .iter()
            .map(|cell| {
                let root = level.root[cell.quad.face as usize];
                (
                    root,
                    level.path[cell.quad.face as usize],
                    cell.i as u32,
                    cell.j as u32,
                    cell.quad.corner,
                )
            })
            .collect();
        self.pending.push(Pending {
            patch: Patch {
                geometry: Geometry::Rectangle {
                    size: rectangle.size,
                    periodic: rectangle.periodic,
                    net,
                    faces,
                },
                key,
                kind: FaceKind::Rectangle,
                component,
                level: level_number as u8,
                cage_faces,
                sides: Default::default(),
            },
            boundary,
            order: (component, key, 0, CapVertex::Vertex(0), 0),
            cells,
        });
    }
}

/// The vertices of the lattice of the cells of a rectangle, and the cell at every place.
///
/// # Parameters
/// - `mesh`: the mesh the cells lie in.
/// - `rectangle`: the rectangle of m × n cells.
///
/// # Returns
/// The vertex at every place (i, j) of the lattice, 0 ≤ i ≤ m and 0 ≤ j ≤ n, at i · (n + 1) + j, and the cell at every
/// place (i, j) of the grid, 0 ≤ i < m and 0 ≤ j < n, at i · n + j. In a periodic direction the place m (n) is the vertex
/// of the place 0.
///
/// # Cost
/// O(m · n), two allocations.
pub(crate) fn rectangle_lattice<P>(mesh: &Mesh<P>, rectangle: &Rectangle) -> (Vec<u32>, Vec<Quad>) {
    let [m, n] = rectangle.size;
    let mut lattice = vec![0u32; (m + 1) * (n + 1)];
    let mut quad_at = vec![Quad::new(0, 0); m * n];
    for cell in &rectangle.cells {
        let c = cell.quad.corners(mesh);
        for (di, dj, k) in [(0, 0, 0), (1, 0, 1), (1, 1, 2), (0, 1, 3)] {
            lattice[(cell.i + di) * (n + 1) + cell.j + dj] = c[k];
        }
        quad_at[cell.i * n + cell.j] = cell.quad;
    }
    (lattice, quad_at)
}

/// Which cells of a rectangle give its control net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NetCells {
    /// The vertices of the lattice give the points inside the net, the cells at an end of a direction in which the
    /// rectangle is not periodic give the points beyond the lattice.
    Border,
    /// Every cell gives its 16 points.
    All,
}

/// The control net of a rectangle: for every point of the net, row by row along u, the combination of points of the mesh.
///
/// A rectangle of m × n cells has (m + 3) × (n + 3) points, m or n in a periodic direction ([`PERIODIC_OFFSET`] says how
/// the points of the net are numbered there). The net of a cell holds the cell's own corners and the ring of points
/// around them, which the neighbours across its sides and the reflections beyond sharp sides give; the cells agree on
/// every point they share. The points inside the lattice of the vertices of the cells are those vertices; only a cell at
/// the border of the rectangle reaches beyond the lattice, so the points of the net are the same from the border cells and
/// the lattice as from all cells.
///
/// # Parameters
/// - `mesh`: the mesh the cells lie in.
/// - `rectangle`: the rectangle.
/// - `lattice`: the vertex at every place (i, j) of the lattice, 0 ≤ i ≤ m and 0 ≤ j ≤ n, at i · (n + 1) + j.
/// - `cells`: which cells give the points; [`NetCells::All`] is the general case that [`NetCells::Border`] is tested
///   against.
///
/// # Preconditions
/// The cells of the rectangle are regular cells that cover its grid ([`Rectangle`]), and `lattice` holds their corners.
///
/// # Cost
/// O(m · n) for [`NetCells::All`]; O(m + n) neighbours crossed and O(m · n) lattice points for [`NetCells::Border`].
pub(crate) fn rectangle_net<P>(mesh: &Mesh<P>, rectangle: &Rectangle, lattice: &[u32], cells: NetCells) -> Vec<Combo> {
    let [m, n] = rectangle.size;
    let [periodic_u, periodic_v] = rectangle.periodic;
    let (nu, nv) = (if periodic_u { m } else { m + 3 }, if periodic_v { n } else { n + 3 });
    let index = |place: i32, count: usize, periodic: bool| -> usize {
        if periodic {
            (place - PERIODIC_OFFSET).rem_euclid(count as i32) as usize
        } else {
            (place + 1) as usize
        }
    };
    let mut table: Vec<Option<Combo>> = vec![None; nu * nv];
    let at_border = |cell: &GridCell| {
        (!periodic_u && (cell.i == 0 || cell.i + 1 == m)) || (!periodic_v && (cell.j == 0 || cell.j + 1 == n))
    };
    if cells == NetCells::Border {
        for i in 0..=m {
            for j in 0..=n {
                let slot = &mut table[index(i as i32, m, periodic_u) * nv + index(j as i32, n, periodic_v)];
                slot.get_or_insert(Combo::point(lattice[i * (n + 1) + j]));
            }
        }
    }
    for cell in rectangle
        .cells
        .iter()
        .filter(|cell| cells == NetCells::All || at_border(cell))
    {
        let net = regular_net(mesh, cell.quad);
        // The place in the table of the points of the net along each direction.
        let rows: [usize; NET_SIZE] = std::array::from_fn(|a| index(cell.i as i32 + a as i32 - 1, m, periodic_u) * nv);
        let columns: [usize; NET_SIZE] = std::array::from_fn(|b| index(cell.j as i32 + b as i32 - 1, n, periodic_v));
        for (row, points) in rows.into_iter().zip(&net) {
            for (&column, &combo) in columns.iter().zip(points) {
                let slot = &mut table[row + column];
                match slot {
                    None => *slot = Some(combo),
                    Some(known) => {
                        debug_assert_eq!(*known, combo, "neighbouring cells agree on the points of the net")
                    }
                }
            }
        }
    }
    table
        .into_iter()
        .map(|combo| combo.expect("the cells of a rectangle cover its net"))
        .collect()
}

/// The identity of a layout among the layouts of a cage: what it depends on.
///
/// Invariant: two cages with the same key have the same layout: the same topology (one shared index), edges of the same
/// version (so the same tags), the same vertices tagged as corners, and the same partition.
#[derive(Clone, Debug)]
pub(crate) struct LayoutKey {
    topology: Arc<CageTopology>,
    edges: Arena<CageEdgeId, CageEdge>,
    corners: Vec<u32>,
    partition: Partition,
}

impl LayoutKey {
    /// The key of the layout of `cage` with `partition`.
    ///
    /// # Cost
    /// O(vertices) for the list of the corner tags.
    pub(crate) fn of(cage: &Cage, partition: Partition) -> LayoutKey {
        LayoutKey {
            topology: Arc::clone(cage.topology()),
            edges: cage.edges.clone(),
            corners: cage
                .vertices()
                .filter(|(_, vertex)| vertex.is_corner())
                .map(|(id, _)| id.index())
                .collect(),
            partition,
        }
    }

    fn same(&self, other: &LayoutKey) -> bool {
        Arc::ptr_eq(&self.topology, &other.topology)
            && self.edges.same_version(&other.edges)
            && self.corners == other.corners
            && self.partition == other.partition
    }
}

/// The layouts of a cage that are built, one per partition, with the key they were built for.
///
/// Invariant: at most one entry per partition; an entry is valid for the cages that have its key. Established by
/// [`LayoutSlot::insert`].
#[derive(Debug, Default)]
pub(crate) struct LayoutSlot {
    entries: Mutex<Vec<(LayoutKey, Arc<Layout>)>>,
}

impl Clone for LayoutSlot {
    /// A clone holds the layouts built so far: they depend on the topology and the tags the clone shares.
    fn clone(&self) -> LayoutSlot {
        LayoutSlot {
            entries: Mutex::new(self.entries.lock().unwrap_or_else(PoisonError::into_inner).clone()),
        }
    }
}

impl LayoutSlot {
    /// The layout built for `key`, if there is one.
    pub(crate) fn find(&self, key: &LayoutKey) -> Option<Arc<Layout>> {
        let entries = self.entries.lock().unwrap_or_else(PoisonError::into_inner);
        entries
            .iter()
            .find(|(k, _)| k.same(key))
            .map(|(_, layout)| Arc::clone(layout))
    }

    /// Keeps `layout` as the layout of `key`, replacing the entry of the same partition.
    pub(crate) fn insert(&self, key: LayoutKey, layout: Arc<Layout>) {
        let mut entries = self.entries.lock().unwrap_or_else(PoisonError::into_inner);
        entries.retain(|(k, _)| k.partition != key.partition);
        entries.push((key, layout));
    }
}

impl Cage {
    /// The layout of the surface of this cage with the option `option`, built on the first call for a version of the
    /// connectivity and the tags and kept: a change of positions keeps it.
    ///
    /// # Parameters
    /// - `option`: whether the faces may reach across the edges of the cage.
    ///
    /// # Errors
    /// [`SubdError::Empty`] for a cage without a face, [`SubdError::FanUnsupported`] for a vertex whose fan has no cap.
    ///
    /// # Preconditions
    /// The cage meets its invariants ([`Cage::check`]).
    ///
    /// # Cost
    /// O(vertices) for the key of a cached layout; otherwise the build: O(elements · valence) for the first level plus
    /// the deeper levels around the cells that need them.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The layout of the same version is kept; a cage that differs only in positions shares it.
    /// assert!(Arc::ptr_eq(&layout, &cage.layout(SubdFaces::Merged).expect("kept")));
    /// // The six faces of a cube are 24 cells of eight caps: 24 faces.
    /// assert_eq!(layout.face_count(), 24);
    /// ```
    pub fn layout(&self, option: SubdFaces) -> Result<Arc<Layout>, SubdError> {
        self.layout_for(Partition::Standard(option))
    }

    /// The merged layout with regular walls kept continuous across cuts on the other side of a crease.
    ///
    /// Cuts stop at a pair of transverse creases. On a shared Edge the side with more spans supplies the Curve
    /// when the two Faces have the same degree. This can give consecutive Edges the same underlying iso-curve.
    /// The layout is cached separately from [`Cage::layout`] and reports [`SubdFaces::Merged`].
    ///
    /// # Errors
    /// [`SubdError::Empty`] for a cage without a Face, [`SubdError::FanUnsupported`] for a vertex whose fan has no cap.
    ///
    /// # Preconditions
    /// The cage meets its invariants ([`Cage::check`]).
    ///
    /// # Cost
    /// O(vertices) to look up a cached layout. A new layout costs O(elements · valence) for the first level plus
    /// the deeper levels around the cells that need them.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, SubdFaces};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let layout = cage.compact_layout().expect("a triangle has a layout");
    /// assert_eq!(layout.faces_option(), SubdFaces::Merged);
    /// ```
    pub fn compact_layout(&self) -> Result<Arc<Layout>, SubdError> {
        self.layout_for(Partition::Compact)
    }

    /// The layout for this partition, shared by cages that differ only in positions.
    fn layout_for(&self, partition: Partition) -> Result<Arc<Layout>, SubdError> {
        let key = LayoutKey::of(self, partition);
        if let Some(layout) = self.layout_slot.find(&key) {
            return Ok(layout);
        }
        let layout = Arc::new(Layout::build(self, partition)?);
        self.layout_slot.insert(key, Arc::clone(&layout));
        Ok(layout)
    }

    /// The positions of the vertices in the order of their dense indices, as [`Layout::surface`] takes them.
    ///
    /// # Cost
    /// O(vertices), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// assert_eq!(cage.positions().len(), cage.vertex_count());
    /// ```
    pub fn positions(&self) -> Vec<Vec3> {
        self.vertices().map(|(_, vertex)| vertex.position()).collect()
    }
}
