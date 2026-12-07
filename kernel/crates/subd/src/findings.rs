//! The findings of Check: what a cage will make of its surface that the designer may want to know before the cage is
//! converted, with the elements they concern.
//!
//! Counted and listed are the irregular vertices with their valences, the faces that are not quads, the boundary loops,
//! the vertices that are automatic corners, the sectors at a corner that are frames (no cap makes them smooth across
//! their spokes) and what the conversion refuses.

use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::fan::FanShape;
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, VertexIndex};
use crate::kinds::VertexKind;
use crate::subd_error::SubdError;
use crate::walk::QUAD_SIDES;

/// A vertex where the surface is not a regular spline, with the number of its edges.
///
/// Invariant: `vertex` is irregular in the sense of [`Cage::is_irregular_vertex`] and `valence` is the number of its
/// edges. Established by [`Cage::findings`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IrregularVertex {
    /// The vertex.
    pub vertex: CageVertexId,
    /// The number of edges at the vertex.
    pub valence: u32,
}

/// A sector at a corner that is covered by its frames alone: its spokes are sharp over the cap cell, so the surface is
/// not smooth across them.
///
/// Invariant: `vertex` is a corner or an automatic corner and the sector has `faces` faces, a number for which a corner
/// has neither the regular fan nor a cap. Established by [`Cage::findings`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CornerFrame {
    /// The corner.
    pub vertex: CageVertexId,
    /// The number of faces of the sector.
    pub faces: u32,
}

/// What Check reports about a cage.
///
/// Invariant: every list is in ascending order of the handles of its elements (the irregular vertices and the frames of
/// one vertex by sector order); the boundary loops are closed chains of boundary edges, each starting at its edge of
/// the smallest index. Established by [`Cage::findings`].
///
/// # Cost
/// 8 bytes per irregular vertex, 4 per face that is no quad and per automatic corner, 4 per boundary edge.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Findings {
    /// The vertices where the surface is not a regular spline, with their valences.
    pub irregular_vertices: Vec<IrregularVertex>,
    /// The faces with a number of sides other than four.
    pub non_quad_faces: Vec<CageFaceId>,
    /// The boundary loops of the cage, each as its edges in order.
    pub boundary_loops: Vec<Vec<CageEdgeId>>,
    /// The vertices where a crease turns around a single face: sharp points by the automatic rule.
    pub automatic_corners: Vec<CageVertexId>,
    /// The sectors at a corner that are frames.
    pub corner_frames: Vec<CornerFrame>,
    /// What the conversion of the cage into a surface refuses, with the elements of the cage.
    pub conversion: Option<SubdError>,
}

/// The numbers of a [`Findings`], what travels with every view of an open cage.
///
/// Invariant: each is the length of the list of the same name; `refused` is true exactly if the conversion fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FindingCounts {
    /// The number of irregular vertices.
    pub irregular_vertices: u32,
    /// The highest valence among them, 0 if there is none.
    pub highest_valence: u32,
    /// The number of faces that are no quads.
    pub non_quad_faces: u32,
    /// The number of boundary loops.
    pub boundary_loops: u32,
    /// The number of automatic corners.
    pub automatic_corners: u32,
    /// The number of sectors at a corner that are frames.
    pub corner_frames: u32,
    /// True if the conversion of the cage fails.
    pub refused: bool,
}

impl Findings {
    /// The numbers of the lists.
    ///
    /// # Cost
    /// O(irregular vertices).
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
    /// let counts = cage.findings(SubdFaces::Merged).counts();
    /// // The eight vertices of a cube have three edges each.
    /// assert_eq!((counts.irregular_vertices, counts.highest_valence, counts.non_quad_faces), (8, 3, 0));
    /// ```
    pub fn counts(&self) -> FindingCounts {
        FindingCounts {
            irregular_vertices: count(self.irregular_vertices.len()),
            highest_valence: self.irregular_vertices.iter().map(|v| v.valence).max().unwrap_or(0),
            non_quad_faces: count(self.non_quad_faces.len()),
            boundary_loops: count(self.boundary_loops.len()),
            automatic_corners: count(self.automatic_corners.len()),
            corner_frames: count(self.corner_frames.len()),
            refused: self.conversion.is_some(),
        }
    }
}

/// A length as a count: a cage has far fewer than 2³² elements of a kind.
fn count(length: usize) -> u32 {
    u32::try_from(length).expect("a cage has fewer than 2³² elements of a kind")
}

impl Cage {
    /// What the conversion of the cage into a surface refuses: the error of its layout or of its surface; empty if the
    /// cage converts, and for a cage without a face, which has no surface to refuse.
    ///
    /// # Parameters
    /// - `option`: whether the faces of the surface may reach across the edges of the cage.
    ///
    /// # Cost
    /// The layout of the cage (kept with the cage) and its surface: O(faces of the complex).
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{Cage, SubdFaces};
    ///
    /// assert_eq!(Cage::new().conversion_error(SubdFaces::Merged), None);
    /// ```
    pub fn conversion_error(&self, option: SubdFaces) -> Option<SubdError> {
        match self.layout(option).and_then(|layout| layout.surface(&self.positions())) {
            Ok(_) | Err(SubdError::Empty) => None,
            Err(error) => Some(error),
        }
    }

    /// The findings of Check for this cage: the structure of the cage, and what its conversion refuses.
    ///
    /// # Parameters
    /// - `option`: whether the faces of the surface may reach across the edges of the cage; the conversion is tried with
    ///   it.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements · valence) for the structure, plus the conversion ([`Cage::conversion_error`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, SubdFaces};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let findings = cage.findings(SubdFaces::Merged);
    /// // A grid of quads: no irregular vertex, no face with other than four sides, one boundary loop of eight edges.
    /// assert!(findings.irregular_vertices.is_empty() && findings.non_quad_faces.is_empty());
    /// assert_eq!(findings.boundary_loops.len(), 1);
    /// assert_eq!(findings.boundary_loops[0].len(), 8);
    /// assert_eq!(findings.conversion, None);
    /// ```
    pub fn findings(&self, option: SubdFaces) -> Findings {
        let mut findings = self.structure_findings();
        findings.conversion = self.conversion_error(option);
        findings
    }

    /// The findings that follow from the structure of the cage alone, without the conversion (`conversion` is empty).
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]).
    ///
    /// # Cost
    /// O(elements · valence).
    pub fn structure_findings(&self) -> Findings {
        let topology = self.topology();
        let mut irregular_vertices = Vec::new();
        let mut automatic_corners = Vec::new();
        let mut corner_frames = Vec::new();
        for (id, _) in self.vertices() {
            let vertex: VertexIndex = topology.vertex_index(id).expect("a vertex of the cage is in its index");
            if self.is_irregular_vertex(vertex) {
                irregular_vertices.push(IrregularVertex {
                    vertex: id,
                    valence: count(topology.valence(vertex)),
                });
            }
            let kind = self.vertex_kind(vertex);
            if kind == VertexKind::AutomaticCorner {
                automatic_corners.push(id);
            }
            if kind.is_corner() {
                for sector in self.sectors(vertex) {
                    let frame = FanShape::try_new(VertexKind::Corner, sector.faces.len())
                        .is_some_and(|shape| !shape.has_cap() && !shape.is_regular());
                    if frame {
                        corner_frames.push(CornerFrame {
                            vertex: id,
                            faces: count(sector.faces.len()),
                        });
                    }
                }
            }
        }
        let non_quad_faces = self
            .faces()
            .filter(|(_, face)| face.corners().len() != QUAD_SIDES)
            .map(|(id, _)| id)
            .collect();
        let boundary_loops = topology
            .boundary_chains()
            .into_iter()
            .map(|chain| {
                chain
                    .edges
                    .iter()
                    .map(|&edge: &EdgeIndex| topology.edge_id(edge))
                    .collect()
            })
            .collect();
        Findings {
            irregular_vertices,
            non_quad_faces,
            boundary_loops,
            automatic_corners,
            corner_frames,
            conversion: None,
        }
    }
}
