//! The irregular sectors of the cells of level 1 and the levels the cells are refined to.
//!
//! A cell of level 1 is the quarter of a face of the cage at one of its vertices: the quad (vertex point, edge point,
//! face point, edge point) the first refinement makes of it. It is identified by the half-edge of the cage that leaves
//! that vertex in that face, which is also its index in the mesh of level 1. A cell has an irregular corner where the
//! sector of the vertex it lies in is irregular: at its vertex point if the sector of the cage vertex is, and at its face
//! point if the face of the cage is not a quad. The cells around an irregular corner are its **fan**.
//!
//! The level of a cell follows from three rules, each a function of the cage near the cell:
//!
//! 1. **Polynomial:** no edge at a corner of the cell has finite sharpness left. The edges at the corners of a cell are
//!    the edges at its vertex of the cage (the halves of them at the vertex point and at the two edge points) and inner
//!    edges; a cell is refined until the greatest finite sharpness of the edges at its vertex has decayed.
//! 2. **Isolated:** a cap cell has exactly one irregular corner. A cell with two (the vertex point and the face point of a
//!    face that is not a quad) is refined once more, which separates the corners.
//! 3. **One level per fan:** all cells of a fan have the same level, the highest any of them needs by rules 1 and 2; fans
//!    that share a cell (by rule 2) are one group.

use pm_numerics::DisjointSets;

use crate::cage::Cage;
use crate::complex::CapVertex;
use crate::fan::FanShape;
use crate::ids::{FaceIndex, HalfEdgeIndex, VertexIndex};
use crate::kinds::VertexKind;
use crate::local::ABSENT;
use crate::sharpness::Sharpness;
use crate::subd_error::SubdError;
use crate::topology::{CageTopology, Sector};

/// The level of a cell without finite sharpness and with one irregular corner at most: the first refinement.
pub(crate) const FIRST_LEVEL: u8 = 1;

/// The level a cell with two irregular corners needs at least: one refinement more than the first, which separates the
/// corners.
pub(crate) const SEPARATED_LEVEL: u8 = FIRST_LEVEL + 1;

/// The cells of the fan of one irregular corner.
///
/// Invariant: `cells` has [`FanShape::cells`] entries, in the order around the centre with the first spoke in the
/// first cell; the centre is a vertex of the mesh of level 1 that is a corner of all of them, at the origin of the chart
/// of each. Established by [`Fans::new`].
#[derive(Clone, Debug)]
pub(crate) struct Fan {
    pub(crate) shape: FanShape,
    pub(crate) centre: u32,
    pub(crate) cells: Vec<u32>,
    pub(crate) vertex: CapVertex,
}

/// What the layout needs to know of the sectors of a vertex of the cage, found once for all of them.
///
/// Invariant: `count` is the number of sectors of the vertex ([`Cage::sectors`]), at least 1; `first_faces` the number of
/// faces of the first, `first_cell` the cell of level 1 of its first face at the vertex. Established by [`Fans::new`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct VertexSectors {
    pub(crate) kind: VertexKind,
    pub(crate) count: u32,
    pub(crate) first_faces: u32,
    pub(crate) first_cell: u32,
}

/// The fans of a cage and, per cell of level 1, the fans it belongs to.
///
/// Invariant: a cell belongs to at most two fans (its vertex point and its face point); `cell_fans[c]` lists them,
/// `ABSENT` where it has none; `vertices` has an entry per vertex of the cage. Established by [`Fans::new`].
#[derive(Clone, Debug)]
pub(crate) struct Fans {
    pub(crate) fans: Vec<Fan>,
    pub(crate) cell_fans: Vec<[u32; 2]>,
    pub(crate) vertices: Vec<VertexSectors>,
}

impl Fans {
    /// The fans of the irregular sectors of a cage: every sector of a vertex that is not regular, and the face point of
    /// every face with other than four sides.
    ///
    /// # Errors
    /// [`SubdError::FanUnsupported`] for the first vertex (in the order of the cage) whose sector no fan shape covers.
    ///
    /// # Cost
    /// O(corners · valence).
    pub(crate) fn new(cage: &Cage) -> Result<Fans, SubdError> {
        let topology = cage.topology();
        let (vertices, edges) = (topology.vertex_count(), topology.edge_count());
        let mut fans = Vec::new();
        let mut summaries = Vec::with_capacity(vertices);
        for v in 0..vertices {
            let vertex = VertexIndex::from_at(v);
            let kind = cage.vertex_kind(vertex);
            let sectors = cage.sectors(vertex);
            summaries.push(VertexSectors {
                kind,
                count: u32::try_from(sectors.len()).expect("a vertex has fewer than u32::MAX sectors"),
                first_faces: u32::try_from(sectors[0].faces.len()).expect("a sector has fewer than u32::MAX faces"),
                first_cell: sector_cell(topology, vertex, sectors[0].faces[0]),
            });
            for sector in sectors {
                let count = sector.faces.len();
                let regular = match kind {
                    VertexKind::Smooth => count == 4,
                    VertexKind::Crease => count == 2,
                    VertexKind::Corner | VertexKind::AutomaticCorner => count == 1,
                    VertexKind::Dart => false,
                };
                if regular {
                    continue;
                }
                // The faces of a corner that run all the way around it with no sharp edge are one closed fan, whose
                // spokes are all smooth edges of the cage; with a sharp edge the sector starts and ends at it.
                let ring = kind.is_corner() && sector.closed && !cage.is_sharp_edge(sector.spokes[0]);
                let shape = if ring {
                    FanShape::corner_ring(count)
                } else {
                    FanShape::try_new(kind, count)
                };
                let Some(shape) = shape else {
                    return Err(SubdError::FanUnsupported {
                        vertex: topology.vertex_id(vertex),
                    });
                };
                fans.push(Fan {
                    shape,
                    centre: v as u32,
                    cells: sector_cells(topology, vertex, &sector),
                    vertex: CapVertex::Vertex(cage.vertex(topology.vertex_id(vertex)).number()),
                });
            }
        }
        for f in 0..topology.face_count() {
            let face = FaceIndex::from_at(f);
            let sides = topology.face_sides(face);
            if sides == 4 {
                continue;
            }
            let id = topology.face_id(face);
            let shape = FanShape::try_new(VertexKind::Smooth, sides)
                .expect("a face has 3 to FACE_SIDES_MAX sides, and so many cells around its face point");
            fans.push(Fan {
                shape,
                centre: (vertices + edges + f) as u32,
                cells: topology.face_half_edges(face).map(|h| h.at() as u32).collect(),
                vertex: CapVertex::FacePoint(cage.face(id).number()),
            });
        }
        let mut cell_fans = vec![[ABSENT; 2]; topology.half_edge_count()];
        for (index, fan) in fans.iter().enumerate() {
            for &cell in &fan.cells {
                let slots = &mut cell_fans[cell as usize];
                let free = slots
                    .iter_mut()
                    .find(|slot| **slot == ABSENT)
                    .expect("a cell has at most two irregular corners, its vertex point and its face point");
                *free = index as u32;
            }
        }
        Ok(Fans {
            fans,
            cell_fans,
            vertices: summaries,
        })
    }

    /// The fans a cell belongs to.
    pub(crate) fn of_cell(&self, cell: usize) -> impl Iterator<Item = usize> + '_ {
        self.cell_fans[cell]
            .iter()
            .filter(|&&fan| fan != ABSENT)
            .map(|&fan| fan as usize)
    }
}

/// The cell of level 1 of a face at a vertex: the half-edge that leaves the vertex in the face.
///
/// # Preconditions
/// The face has a corner at the vertex.
///
/// # Cost
/// O(valence), no allocation.
pub(crate) fn sector_cell(topology: &CageTopology, vertex: VertexIndex, face: FaceIndex) -> u32 {
    let half_edge = topology
        .fan(vertex)
        .find(|&h| topology.face(h) == face)
        .expect("a face of a sector has a half-edge that leaves the vertex");
    half_edge.at() as u32
}

/// The cells of level 1 of a sector of a vertex: the half-edges that leave the vertex in the faces of the sector, in the
/// order of the sector.
///
/// # Parameters
/// - `topology`: the topology of the cage.
/// - `vertex`: the vertex.
/// - `sector`: a sector of the vertex ([`Cage::sectors`](crate::Cage::sectors)).
///
/// # Cost
/// O(valence · faces of the sector).
pub(crate) fn sector_cells(topology: &CageTopology, vertex: VertexIndex, sector: &Sector) -> Vec<u32> {
    sector
        .faces
        .iter()
        .map(|&face| sector_cell(topology, vertex, face))
        .collect()
}

/// The level every cell of level 1 is refined to.
///
/// # Parameters
/// - `cage`: the cage.
/// - `fans`: its fans.
///
/// # Returns
/// For every cell of level 1, by the index of its half-edge, its level: the levels of rules 1 to 3 of the module.
///
/// # Cost
/// O(corners · valence).
pub(crate) fn cell_levels(cage: &Cage, fans: &Fans) -> Vec<u8> {
    let topology = cage.topology();
    let steps: Vec<u8> = (0..topology.vertex_count())
        .map(|v| sharpness_levels(cage, VertexIndex::from_at(v)))
        .collect();
    let mut need: Vec<u8> = (0..topology.half_edge_count())
        .map(|h| steps[topology.origin(HalfEdgeIndex::from_at(h)).at()])
        .collect();
    let mut groups = DisjointSets::new(fans.fans.len());
    for (cell, need) in need.iter_mut().enumerate() {
        let mut around = fans.of_cell(cell);
        if let (Some(first), Some(second)) = (around.next(), around.next()) {
            *need = (*need).max(SEPARATED_LEVEL);
            groups.union(first, second);
        }
    }
    let labels = groups.labels();
    let mut group_level = vec![FIRST_LEVEL; fans.fans.len()];
    for (index, fan) in fans.fans.iter().enumerate() {
        for &cell in &fan.cells {
            let level = &mut group_level[labels[index]];
            *level = (*level).max(need[cell as usize]);
        }
    }
    let mut levels = need;
    for (index, fan) in fans.fans.iter().enumerate() {
        for &cell in &fan.cells {
            levels[cell as usize] = group_level[labels[index]];
        }
    }
    levels
}

/// The level the cells at a vertex need by rule 1: the number of refinement steps after which the finite sharpness of
/// the greatest semi-sharp edge at the vertex is gone, at least the first level. A boundary edge has no finite
/// sharpness, whatever its tag ([`Cage::edge_sharpness`]).
fn sharpness_levels(cage: &Cage, vertex: VertexIndex) -> u8 {
    let topology = cage.topology();
    let mut steps = FIRST_LEVEL;
    for edge in topology.spokes(vertex) {
        if let Sharpness::Semi(s) = cage.edge_sharpness(edge) {
            steps = steps.max(f64::from(s).ceil() as u8);
        }
    }
    steps
}
