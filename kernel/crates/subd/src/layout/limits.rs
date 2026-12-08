//! The limit points of the vertices of a cage as stencils: for every vertex the fixed weighted sum of the positions of
//! the vertices of the cage that is the point where the surface passes through it.
//!
//! A vertex that is the centre of a fan already has its limit point in the store of the layout (the centre of the cap).
//! Every other vertex has only regular sectors, and its limit point is the limit of the fan of its first sector: the
//! weights of [`LimitWeights`] applied to the points of that fan on the level its cells are refined to, which are
//! stencils of the cage like all points of the layout.

use super::Build;
use crate::cage::Cage;
use crate::complex::CapVertex;
use crate::fan::FanShape;
use crate::grid::{Quad, fan_cells};
use crate::ids::VertexIndex;
use crate::limit::LimitWeights;
use crate::local::ABSENT;
use crate::stencil::Stencil;
use crate::store::PointStore;

impl Build<'_> {
    /// The limit points of all vertices of the cage, one point per vertex in the order of the dense indices, in a store of
    /// their own.
    ///
    /// # Parameters
    /// - `cage`: the cage the layout is built for.
    ///
    /// # Preconditions
    /// The fans, the rectangles and the caps are made: the store holds the limit points of the centres of the fans.
    ///
    /// # Cost
    /// O(vertices · valence) stencil merges, each over the points of one ring of the vertex.
    pub(super) fn limits(&self, cage: &Cage) -> PointStore {
        let vertices = cage.topology().vertex_count();
        let mut fan_at = vec![ABSENT; vertices];
        for (index, fan) in self.fans.fans.iter().enumerate() {
            if matches!(fan.vertex, CapVertex::Vertex(_)) && fan_at[fan.centre as usize] == ABSENT {
                fan_at[fan.centre as usize] = index as u32;
            }
        }
        let mut limits = PointStore::new();
        for (v, &fan) in fan_at.iter().enumerate() {
            if fan == ABSENT {
                limits.push(&self.regular_limit(VertexIndex::from_at(v)));
            } else {
                limits.push_copy(&self.store, self.fan_data[fan as usize].limit as usize);
            }
        }
        limits
    }

    /// The limit point of a vertex all of whose sectors are regular, as a stencil.
    ///
    /// # Preconditions
    /// The vertex is no centre of a fan. The points of its first sector on the level of its first cell are exact: the
    /// cell of the vertex is a regular cell, or the vertex is a regular corner of a cap cell, for which the levels
    /// guarantee the ring around the vertex.
    fn regular_limit(&self, vertex: VertexIndex) -> Stencil {
        let sectors = self.fans.vertices[vertex.at()];
        let shape = FanShape::try_new(sectors.kind, sectors.first_faces as usize)
            .expect("a regular sector is the sector of a fan shape");
        let first_cell = sectors.first_cell;
        let level_number = self.levels[first_cell as usize] as usize;
        let level = &self.stack[level_number - 1];
        let mesh = &level.mesh;
        let centre = level.descendant[vertex.at()];
        assert_ne!(centre, ABSENT, "the vertex has a point on the level of its cell");
        let face = level
            .faces_around(centre as usize)
            .iter()
            .copied()
            .find(|&f| level.root[f as usize] == first_cell)
            .expect("the vertex has a face of the level in its first cell") as usize;
        let corner = mesh
            .face_vertices(face)
            .iter()
            .position(|&v| v == centre)
            .expect("the face has the vertex as a corner");
        let quads = fan_cells(mesh, Quad::new(face, corner), shape.cells());
        let points = mesh.points();
        let exact = |p: u32| {
            assert!(
                level.exact[p as usize],
                "the point {p} of level {level_number} around a vertex is not the point of the whole refinement"
            );
            &points[p as usize]
        };
        // The end of every spoke, and for an open fan the end of the last one beyond the last cell.
        let spokes = quads
            .iter()
            .map(|quad| exact(quad.corners(mesh)[1]))
            .chain((shape.spokes() > quads.len()).then(|| {
                let last = quads.last().expect("a fan has a cell");
                exact(last.corners(mesh)[3])
            }));
        let diagonals = quads.iter().map(|quad| exact(quad.corners(mesh)[2]));
        LimitWeights::of(shape).combine(exact(centre), spokes, diagonals)
    }
}
