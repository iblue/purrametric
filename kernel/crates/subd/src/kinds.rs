//! The kind of a vertex and its sectors: what the tags and the edges around a vertex make of it.
//!
//! The kind follows from the tag and the edges around the vertex and is never stored. A sharp edge is a boundary edge
//! or an edge tagged `Crease`; a semi-sharp edge is not sharp here, its sharpness decays during the refinement.

use crate::cage::Cage;
use crate::ids::{EdgeIndex, VertexIndex};
use crate::sharpness::Sharpness;
use crate::topology::Sector;

/// The kind of a vertex, from the number of its sharp edges and its corner tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum VertexKind {
    /// No sharp edge, no corner tag: the surface is smooth through the vertex.
    Smooth,
    /// One sharp edge: a crease ends here.
    Dart,
    /// Two sharp edges: the crease runs through the vertex smoothly.
    Crease,
    /// A corner tag, or three or more sharp edges: a sharp point.
    Corner,
    /// Two sharp edges of which one of the two sectors between them has exactly one face: the crease turns around a
    /// single face, which would have a corner of 180° and a patch without a normal there, so the vertex is sharp.
    AutomaticCorner,
}

impl VertexKind {
    /// True for `Corner` and `AutomaticCorner`: the vertex is a sharp point.
    pub fn is_corner(self) -> bool {
        matches!(self, VertexKind::Corner | VertexKind::AutomaticCorner)
    }
}

impl Cage {
    /// True if the edge is sharp: a boundary edge or an edge tagged `Crease`.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge in the topology of this cage.
    ///
    /// # Preconditions
    /// The cage meets the invariants the index depends on ([`Cage::topology`]).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, EdgeIndex};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// // Every edge of a lone triangle is a boundary edge, and so sharp.
    /// assert!(cage.is_sharp_edge(EdgeIndex::from_at(0)));
    /// ```
    pub fn is_sharp_edge(&self, edge: EdgeIndex) -> bool {
        matches!(self.edge_sharpness(edge), Sharpness::Crease)
    }

    /// The sharpness by which the surface runs across the edge: `Crease` for a boundary edge, whatever its tag (the
    /// surface ends there and has nothing to run on into), the tag of the edge otherwise. Every rule of the surface
    /// reads the sharpness of an edge through this; the tag of a boundary edge acts once a face is added beside it.
    ///
    /// # Parameters
    /// - `edge`: the dense index of the edge in the topology of this cage.
    ///
    /// # Preconditions
    /// The cage meets the invariants the index depends on ([`Cage::topology`]).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, Sharpness};
    ///
    /// // Two triangles on the diagonal b-d of a square; the diagonal and the side a-b are tagged alike.
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let [a, b, c, d] = [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&[a, b, d]);
    /// builder.add_face(&[b, c, d]);
    /// let diagonal = builder.edge_between(b, d).expect("the shared side");
    /// let side = builder.edge_between(a, b).expect("a side of the first triangle");
    /// builder.set_sharpness(diagonal, Sharpness::Semi(2.0));
    /// builder.set_sharpness(side, Sharpness::Semi(2.0));
    /// let cage = builder.finish().cage;
    /// let index = |edge| cage.topology().edge_index(edge).expect("an edge of the cage");
    /// // The surface runs across the diagonal as tagged and ends at the side, a boundary edge.
    /// assert_eq!(cage.edge_sharpness(index(diagonal)), Sharpness::Semi(2.0));
    /// assert_eq!(cage.edge_sharpness(index(side)), Sharpness::Crease);
    /// ```
    pub fn edge_sharpness(&self, edge: EdgeIndex) -> Sharpness {
        let topology = self.topology();
        if topology.is_boundary_edge(edge) {
            Sharpness::Crease
        } else {
            self.edge(topology.edge_id(edge)).sharpness()
        }
    }

    /// The sectors of a vertex: the maximal runs of its faces between two sharp edges, or all its faces if it has at
    /// most one sharp edge. A vertex on the boundary has no sector for the outside. The sectors are in the order of the
    /// fan; a sector of a closed fan with one sharp edge starts at that edge.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex in the topology of this cage.
    ///
    /// # Preconditions
    /// The cage meets the invariants the index depends on ([`Cage::topology`]).
    ///
    /// # Cost
    /// O(valence), an allocation per sector.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let vertex = cage.topology().vertex_index(corners[0]).expect("a vertex");
    /// // A vertex of a lone triangle: one open sector of one face between its two boundary edges.
    /// let sectors = cage.sectors(vertex);
    /// assert_eq!((sectors.len(), sectors[0].faces.len(), sectors[0].closed), (1, 1, false));
    /// ```
    pub fn sectors(&self, vertex: VertexIndex) -> Vec<Sector> {
        let ring = self.topology().ring(vertex);
        let sharp: Vec<bool> = ring.spokes.iter().map(|&edge| self.is_sharp_edge(edge)).collect();
        let cuts: Vec<usize> = (0..sharp.len()).filter(|&k| sharp[k]).collect();
        let faces = ring.faces.len();
        if ring.closed && cuts.len() <= 1 {
            // One sector with every face; a single sharp edge is where it starts.
            let first = cuts.first().copied().unwrap_or(0);
            return vec![Sector {
                faces: (0..faces).map(|k| ring.faces[(first + k) % faces]).collect(),
                spokes: (0..faces).map(|k| ring.spokes[(first + k) % faces]).collect(),
                closed: true,
            }];
        }
        let sectors = if ring.closed { cuts.len() } else { cuts.len() - 1 };
        (0..sectors)
            .map(|k| {
                let from = cuts[k];
                // The open fan runs from its first to its last spoke without wrapping, the closed one around.
                let to = if ring.closed {
                    cuts[(k + 1) % cuts.len()]
                } else {
                    cuts[k + 1]
                };
                let count = if to > from { to - from } else { to + faces - from };
                Sector {
                    faces: (0..count).map(|j| ring.faces[(from + j) % faces]).collect(),
                    spokes: (0..=count)
                        .map(|j| ring.spokes[(from + j) % ring.spokes.len()])
                        .collect(),
                    closed: false,
                }
            })
            .collect()
    }

    /// The kind of a vertex; see [`VertexKind`] for the rows of the table.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex in the topology of this cage.
    ///
    /// # Preconditions
    /// The cage meets the invariants the index depends on ([`Cage::topology`]).
    ///
    /// # Cost
    /// O(valence).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Cage, CageBuilder, VertexKind};
    ///
    /// let mut builder = CageBuilder::new(&Cage::new());
    /// let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    /// builder.add_face(&corners);
    /// let cage = builder.finish().cage;
    /// let vertex = cage.topology().vertex_index(corners[0]).expect("a vertex");
    /// // The boundary turns around a single face: the vertex is an automatic corner.
    /// assert_eq!(cage.vertex_kind(vertex), VertexKind::AutomaticCorner);
    /// ```
    pub fn vertex_kind(&self, vertex: VertexIndex) -> VertexKind {
        let topology = self.topology();
        if self.vertex(topology.vertex_id(vertex)).is_corner() {
            return VertexKind::Corner;
        }
        let ring = topology.ring(vertex);
        let sharp = ring.spokes.iter().filter(|&&edge| self.is_sharp_edge(edge)).count();
        match sharp {
            0 => VertexKind::Smooth,
            1 => VertexKind::Dart,
            2 => {
                if self.sectors(vertex).iter().any(|sector| sector.faces.len() == 1) {
                    VertexKind::AutomaticCorner
                } else {
                    VertexKind::Crease
                }
            }
            _ => VertexKind::Corner,
        }
    }
}
