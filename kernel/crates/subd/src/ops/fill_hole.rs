//! Fill Hole: faces that close a boundary loop.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::{Outcome, edge_index};
use crate::sharpness::{FACE_SIDES_MAX, VALENCE_MAX};
use crate::source::GeometrySource;

/// How a hole is filled.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HoleFill {
    /// One face over the loop; the loop has at most [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) vertices.
    Face,
    /// A new vertex at the average of the vertices of the loop and a triangle per edge of the loop; the loop has at most
    /// [`VALENCE_MAX`](crate::VALENCE_MAX) vertices.
    Fan,
    /// A grid of `a` × `b` quads: the loop has 2 (`a` + `b`) vertices, `a` and `b` at least 1. The corners of the grid are
    /// the vertices at `corner`, `corner` + `a`, `corner` + `a` + `b` and `corner` + 2 `a` + `b` in the list of the
    /// vertices of the loop (see [`FillHoleParameters`]); the inner vertices are placed by bilinear blending of the four
    /// sides.
    Grid {
        /// The number of quads along the first side of the grid, which starts at the starting corner.
        a: u32,
        /// The position in the list of the vertices of the loop of the first corner of the grid, below its length.
        corner: u32,
    },
}

/// The parameters of the tool Fill Hole.
///
/// The loop is the boundary loop through the edge. Its vertices are listed from the origin of the edge in the direction
/// the faces beside the loop run along it, and the faces that fill the hole run the other way along it, so that the cage
/// keeps its orientation.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FillHoleParameters {
    /// A boundary edge of the loop to fill.
    pub edge: CageEdgeId,
    /// How to fill it.
    pub fill: HoleFill,
}

/// Runs the tool Fill Hole.
///
/// The new faces are numbered in the order they are listed: one face, the triangles in the order of the loop, the quads of
/// the grid row by row. The new vertices (the centre of a fan, the inner vertices of a grid, row by row) are numbered
/// before them. The new edges are smooth, the edges of the loop keep their tags. The new faces are left selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the loop and how to fill it.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::UnknownElement`] for an edge the cage does not hold, [`CageError::NotALoop`] for an edge that is not on the
/// boundary, [`CageError::CountOutOfRange`] with [`Parameter::LoopLength`] for a loop too long for one face or a fan, and
/// with [`Parameter::Corner`] for a starting corner that is not a position in the loop, [`CageError::GridCount`] for a loop
/// whose number of vertices is not 2 (`a` + `b`) with `a` and `b` at least 1, and the violations of [`Cage::check`] a
/// result can have (a new edge between two vertices that an edge already joins has three faces).
///
/// # Cost
/// O(vertices of the loop + new faces) with the builder's cost per element, and the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &FillHoleParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let topology = cage.topology();
    let edge = edge_index(cage, parameters.edge)?;
    let chain = topology
        .boundary_chain(edge)
        .ok_or(CageError::NotALoop(parameters.edge))?;
    let ring: Vec<CageVertexId> = chain.vertices.iter().map(|&v| topology.vertex_id(v)).collect();
    let n = ring.len();
    let mut builder = CageBuilder::new(cage);
    let mut selection = Elements::default();
    match parameters.fill {
        HoleFill::Face => {
            if n > FACE_SIDES_MAX {
                return Err(CageError::CountOutOfRange(Parameter::LoopLength));
            }
            // The faces beside the loop run along it; the new face runs back.
            let corners: Vec<CageVertexId> = std::iter::once(ring[0])
                .chain(ring[1..].iter().rev().copied())
                .collect();
            selection.faces.push(builder.add_face(&corners));
        }
        HoleFill::Fan => {
            if n > VALENCE_MAX {
                return Err(CageError::CountOutOfRange(Parameter::LoopLength));
            }
            let sum = chain
                .vertices
                .iter()
                .fold(Vec3::ZERO, |sum, &v| sum + cage.position_at(v));
            let centre = builder.add_vertex(sum * (1.0 / n as f64));
            for k in 0..n {
                let (from, to) = (ring[k], ring[(k + 1) % n]);
                selection.faces.push(builder.add_face(&[to, from, centre]));
            }
        }
        HoleFill::Grid { a, corner } => {
            let a = a as usize;
            let half = n / 2;
            if !n.is_multiple_of(2) || a < 1 || a >= half {
                return Err(CageError::GridCount(parameters.edge));
            }
            let b = half - a;
            if corner as usize >= n {
                return Err(CageError::CountOutOfRange(Parameter::Corner));
            }
            let grid = Grid::new(&mut builder, cage, &ring, a, b, corner as usize);
            for j in 0..b {
                for i in 0..a {
                    let corners = [
                        grid.at(i, j),
                        grid.at(i, j + 1),
                        grid.at(i + 1, j + 1),
                        grid.at(i + 1, j),
                    ];
                    selection.faces.push(builder.add_face(&corners));
                }
            }
        }
    }
    Outcome::checked(builder.finish(), selection)
}

/// The vertices of a grid over a loop: those of the loop on its sides, new ones inside.
struct Grid {
    columns: usize,
    vertices: Vec<CageVertexId>,
}

impl Grid {
    /// The vertices of a grid of `a` × `b` quads over the loop `ring`, whose first corner is at `start`: the four sides
    /// are the stretches of the loop between the corners (the first `a` edges of the loop from the start, then `b`, `a`
    /// and `b`), and every vertex inside is a new vertex placed by bilinear blending of the four sides.
    ///
    /// # Preconditions
    /// The loop has 2 (`a` + `b`) vertices and `start` is a position in it.
    fn new(builder: &mut CageBuilder, cage: &Cage, ring: &[CageVertexId], a: usize, b: usize, start: usize) -> Grid {
        let n = ring.len();
        let on_loop = |k: usize| ring[(start + k) % n];
        let position = |id: CageVertexId| cage.vertex(id).position();
        let mut vertices: Vec<Option<CageVertexId>> = vec![None; (a + 1) * (b + 1)];
        let at = |i: usize, j: usize| j * (a + 1) + i;
        // The sides: bottom and top run along the grid, right and left across it.
        for i in 0..=a {
            vertices[at(i, 0)] = Some(on_loop(i));
            vertices[at(i, b)] = Some(on_loop(a + b + (a - i)));
        }
        for j in 0..=b {
            vertices[at(a, j)] = Some(on_loop(a + j));
            vertices[at(0, j)] = Some(on_loop(2 * a + b + (b - j)));
        }
        let side = |vertices: &[Option<CageVertexId>], i: usize, j: usize| {
            position(vertices[at(i, j)].expect("the vertex is on a side of the grid"))
        };
        let (p00, p10, p01, p11) = (
            side(&vertices, 0, 0),
            side(&vertices, a, 0),
            side(&vertices, 0, b),
            side(&vertices, a, b),
        );
        for j in 1..b {
            for i in 1..a {
                let (u, v) = (i as f64 / a as f64, j as f64 / b as f64);
                let blended = side(&vertices, i, 0) * (1.0 - v)
                    + side(&vertices, i, b) * v
                    + side(&vertices, 0, j) * (1.0 - u)
                    + side(&vertices, a, j) * u
                    - (p00 * ((1.0 - u) * (1.0 - v)) + p10 * (u * (1.0 - v)) + p01 * ((1.0 - u) * v) + p11 * (u * v));
                vertices[at(i, j)] = Some(builder.add_vertex(blended));
            }
        }
        Grid {
            columns: a + 1,
            vertices: vertices
                .into_iter()
                .map(|vertex| vertex.expect("every vertex of the grid is on a side or new"))
                .collect(),
        }
    }

    /// The vertex of the grid at column `i` and row `j`.
    fn at(&self, i: usize, j: usize) -> CageVertexId {
        self.vertices[j * self.columns + i]
    }
}

#[cfg(test)]
#[path = "fill_hole_tests.rs"]
mod tests;
