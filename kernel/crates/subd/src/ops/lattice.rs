//! Lattices: the grid of vertices that the tools which take Curves (Extrude Curves, Revolve, Sweep, Loft, Pipe) share.
//!
//! A lattice is a grid of quads over a table of samples: the places the surface is to pass through. Its two directions
//! are strands ([`Strand`](crate::Strand)): each closes on itself or not and has kinks at some of its points. Where a
//! strand has a kink the edges across it are creased, so the surface has a sharp edge along it; where it is open the
//! lattice has a boundary.
//!
//! **The cage points.** The vertices of a lattice are first given the cage points that put the limit points at the
//! samples for a grid that is a plain tensor product: the fit along every column of the table and then along every row
//! ([`Fitter::fit`](crate::Fitter::fit)). They are exact where the grid is regular, and a good start where it is not (at
//! a pole, at the cap of a pipe); the limit solve of the blueprint ([`Blueprint::place`]) then places every vertex so
//! that its limit point is its sample, and changes nothing that was exact.
//!
//! **Poles.** A column of the table whose samples are one point (the point of a profile on the axis of a Revolve) is one
//! vertex, and the quads that would touch it twice become triangles.

use std::collections::BTreeMap;

use pm_numerics::Vec3;

use crate::fit::Strand;
use crate::ops::round::Blueprint;

/// What the vertex of a pole is: where the surface is smooth, or where it comes to a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PoleKind {
    /// The surface has a tangent plane at the vertex: the fan of triangles around it is a smooth vertex.
    Smooth,
    /// The surface comes to a point at the vertex (the tip of a cone): a corner.
    Corner,
}

/// A table of samples with the structure of its two directions, from which [`add_lattice`] makes the vertices and faces.
///
/// Invariant: `samples` has `rows.len()` rows of `columns.len()` points each; `poles` name columns whose samples are one
/// point. Established by the tool that makes it.
pub(crate) struct LatticeSpec<'a> {
    /// The samples, `samples[row][column]`.
    pub samples: &'a [Vec<Vec3>],
    /// The structure along the rows' index: closed or not, and its kinks.
    pub rows: &'a Strand,
    /// The structure along the columns' index.
    pub columns: &'a Strand,
    /// The columns that are poles, each with its kind.
    pub poles: &'a [(usize, PoleKind)],
    /// Whether the faces run against the order (row, column) → (row, column + 1) → (row + 1, column + 1): by default the
    /// normal of a quad is the direction of the columns' index crossed with that of the rows'.
    pub reversed: bool,
}

/// Vertices that lattices share: a class number for every place of a lattice, and the vertex a class has been given.
///
/// Two places with one class are one vertex, in one lattice or in several that are added with the same `known`. Where the
/// samples of two places of one class differ (they agree to the linear resolution, as the points of a common side of two
/// Faces do), the vertex has those of the first lattice that made it.
pub(crate) struct Shared<'a> {
    /// The class of every place, `classes[row][column]`.
    pub classes: &'a [Vec<usize>],
    /// The blueprint vertex of every class that has one; filled by [`add_lattice_sharing`].
    pub known: &'a mut BTreeMap<usize, usize>,
}

/// The vertices a lattice made, by row and column. They are added to the blueprint row by row, each row along the
/// columns, a pole at its first row.
pub(crate) struct Lattice {
    /// The blueprint index of the vertex at each row and column; a pole is the same vertex in every row.
    pub vertices: Vec<Vec<usize>>,
}

/// The cage points of a table of samples that is a tensor product: fitted along each column, then along each row.
fn fitted_table(samples: &[Vec<Vec3>], rows: &Strand, columns: &Strand) -> Vec<Vec<Vec3>> {
    let along_rows = rows.fitter();
    let along_columns = columns.fitter();
    let mut table = samples.to_vec();
    for column in 0..columns.len() {
        let line: Vec<Vec3> = samples.iter().map(|row| row[column]).collect();
        for (row, point) in along_rows.fit(&line).into_iter().enumerate() {
            table[row][column] = point;
        }
    }
    table.iter().map(|row| along_columns.fit(row)).collect()
}

/// Adds the vertices, faces and creases of a lattice to a blueprint.
///
/// The quad of row r and column c has the corners (r, c), (r, c + 1), (r + 1, c + 1), (r + 1, c) (indices modulo the
/// number of points of a closed strand), in the opposite order if `reversed`; a corner that coincides with the next
/// (a pole) is left out, so a quad at a pole is a triangle. The edges across a kink of the columns (from (r, k) to
/// (r + 1, k)) and across a kink of the rows (from (k, c) to (k, c + 1)) are creases; a pole of the corner kind is a
/// corner.
///
/// # Parameters
/// - `blueprint`: where the vertices, faces and tags go.
/// - `spec`: the samples, the structure of both directions, the poles and the orientation.
///
/// # Returns
/// The vertices by row and column.
///
/// # Preconditions
/// The invariant of [`LatticeSpec`]; a pole is a column of one point, in no kink of the columns, and at most one end
/// column of an open strand or any column of a closed one.
pub(crate) fn add_lattice(blueprint: &mut Blueprint, spec: &LatticeSpec<'_>) -> Lattice {
    add_lattice_sharing(blueprint, spec, None)
}

/// Adds a lattice whose places may be vertices that other lattices share ([`Shared`]); see [`add_lattice`].
///
/// # Parameters
/// - `blueprint`: where the vertices, faces and creases go.
/// - `spec`: the samples, the structure of both directions, the poles and the orientation.
/// - `shared`: the classes of the places and the vertices the classes have been given so far, if any.
///
/// # Preconditions
/// As for [`add_lattice`]; `shared.classes` has the shape of the table of samples.
pub(crate) fn add_lattice_sharing(
    blueprint: &mut Blueprint,
    spec: &LatticeSpec<'_>,
    mut shared: Option<Shared<'_>>,
) -> Lattice {
    let (rows, columns) = (spec.rows, spec.columns);
    assert!(
        spec.samples.len() == rows.len() && spec.samples.iter().all(|row| row.len() == columns.len()),
        "a table of samples has a row per point of the rows and a column per point of the columns"
    );
    let starts = fitted_table(spec.samples, rows, columns);
    let pole_of = |column: usize| spec.poles.iter().find(|&&(c, _)| c == column).map(|&(_, kind)| kind);
    let mut vertices = vec![vec![usize::MAX; columns.len()]; rows.len()];
    let mut pole_vertices: Vec<Option<usize>> = vec![None; columns.len()];
    for row in 0..rows.len() {
        for column in 0..columns.len() {
            let vertex = match (pole_of(column), pole_vertices[column]) {
                (Some(_), Some(vertex)) => vertex,
                (pole, _) => {
                    let class = shared.as_ref().map(|shared| shared.classes[row][column]);
                    let known = class.and_then(|c| shared.as_ref().and_then(|s| s.known.get(&c).copied()));
                    if let (Some(vertex), None) = (known, pole) {
                        vertices[row][column] = vertex;
                        continue;
                    }
                    let vertex = blueprint.vertex_from(spec.samples[row][column], starts[row][column]);
                    if let (Some(class), Some(shared)) = (class, shared.as_mut()) {
                        shared.known.insert(class, vertex);
                    }
                    if pole == Some(PoleKind::Corner) {
                        blueprint.corner(vertex);
                    }
                    if pole.is_some() {
                        pole_vertices[column] = Some(vertex);
                    }
                    vertex
                }
            };
            vertices[row][column] = vertex;
        }
    }
    for row in 0..rows.faces() {
        for column in 0..columns.faces() {
            let (next_row, next_column) = ((row + 1) % rows.len(), (column + 1) % columns.len());
            let mut corners = vec![
                vertices[row][column],
                vertices[row][next_column],
                vertices[next_row][next_column],
                vertices[next_row][column],
            ];
            // A pole repeats a vertex: the quad beside it is a triangle.
            corners.dedup();
            if corners.len() > 1 && corners[0] == corners[corners.len() - 1] {
                corners.pop();
            }
            if spec.reversed {
                corners.reverse();
            }
            blueprint.face(&corners);
        }
    }
    for &kink in columns.kinks() {
        for row in 0..rows.faces() {
            let (a, b) = (vertices[row][kink], vertices[(row + 1) % rows.len()][kink]);
            if a != b {
                blueprint.crease(a, b);
            }
        }
    }
    for &kink in rows.kinks() {
        for column in 0..columns.faces() {
            let (a, b) = (vertices[kink][column], vertices[kink][(column + 1) % columns.len()]);
            if a != b {
                blueprint.crease(a, b);
            }
        }
    }
    Lattice { vertices }
}
