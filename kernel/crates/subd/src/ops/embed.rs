//! The barycentric embedding of a net of faces in the plane: every vertex that is not given lies at the mean of its
//! neighbours.
//!
//! **The guarantee.** For a net that is a planar, 3-connected graph and whose outer face has its vertices
//! given in strictly convex position, the embedding has no fold: every face is a strictly convex polygon seen
//! counter-clockwise, and no two faces overlap (Tutte's theorem). The rule has no parameter: it does not depend on how
//! many faces there are, on which vertices have an irregular valence, or on how the faces of one ring are matched to
//! those of the next.

use pm_numerics::{ConjugateGradient, LINEAR_RESOLUTION, MODEL_EXTENT, Vec2};

/// By how much the residual of the system of the means must fall, relative to its start, for the places to be those of the
/// embedding: the relative resolution of the model space, the smallest relative amount at which two places of a model
/// differ.
const RESIDUAL_FRACTION: f64 = LINEAR_RESOLUTION / MODEL_EXTENT;

/// The adjacency of the vertices of a net as compressed rows: the neighbours of vertex `v` are
/// `neighbours[start[v]..start[v + 1]]`, each once, in ascending order.
///
/// Invariant: `start` has one entry more than there are vertices and rises; symmetric (a is a neighbour of b exactly
/// where b is one of a). Established by [`Adjacency::of`].
struct Adjacency {
    start: Vec<usize>,
    neighbours: Vec<usize>,
}

impl Adjacency {
    /// The adjacency of the vertices `0 … vertices` of the net: two vertices are neighbours where a face has them next to
    /// each other.
    ///
    /// # Preconditions
    /// The faces name vertices below `vertices`.
    ///
    /// # Cost
    /// O(sides log sides) for the sort of the sides.
    fn of(vertices: usize, faces: &[Vec<usize>]) -> Adjacency {
        let mut sides: Vec<(usize, usize)> = Vec::new();
        for face in faces {
            for (k, &a) in face.iter().enumerate() {
                let b = face[(k + 1) % face.len()];
                sides.push((a, b));
                sides.push((b, a));
            }
        }
        sides.sort_unstable();
        sides.dedup();
        let mut start = vec![0; vertices + 1];
        for &(a, _) in &sides {
            start[a + 1] += 1;
        }
        for v in 0..vertices {
            start[v + 1] += start[v];
        }
        Adjacency {
            start,
            neighbours: sides.into_iter().map(|(_, b)| b).collect(),
        }
    }

    /// The neighbours of a vertex.
    fn of_vertex(&self, vertex: usize) -> &[usize] {
        &self.neighbours[self.start[vertex]..self.start[vertex + 1]]
    }
}

/// The places of the vertices of a net of faces, the vertices in `fixed` where they are given and every other vertex at
/// the mean of its neighbours.
///
/// The places are the solution of the linear system "every free vertex is the mean of its neighbours", positive definite
/// where every free vertex is joined to a given one by a path of free vertices; it is solved for each coordinate by the
/// method of conjugate gradients, started at the mean of the given places.
///
/// # Parameters
/// - `vertices`: the number of vertices of the net.
/// - `faces`: the faces, each a ring of at least 3 vertices; two vertices are neighbours where a face has them next to
///   each other.
/// - `fixed`: the vertices that are given, with their places, each once.
///
/// # Returns
/// The place of every vertex, in the order of the numbers.
///
/// # Preconditions
/// `faces` name vertices below `vertices`; `fixed` has at least one vertex, none twice, with finite places; every vertex
/// is in a face and the net is connected. For the result to have no fold the net must also be planar and 3-connected and
/// the fixed vertices the outer face with strictly convex places (see the module).
///
/// # Cost
/// A system of the free vertices with at most as many entries as there are sides: O(sides) per round of the method of
/// conjugate gradients, which takes of the order of the width of the net in vertices rounds.
pub(crate) fn barycentric(vertices: usize, faces: &[Vec<usize>], fixed: &[(usize, Vec2)]) -> Vec<Vec2> {
    assert!(!fixed.is_empty(), "a net with no given vertex has no embedding");
    let adjacency = Adjacency::of(vertices, faces);
    let mut given: Vec<Option<Vec2>> = vec![None; vertices];
    for &(vertex, place) in fixed {
        assert!(given[vertex].is_none(), "a vertex is given once");
        assert!(place.x.is_finite() && place.y.is_finite(), "a given place is finite");
        given[vertex] = Some(place);
    }
    // The free vertices, numbered in the order of the vertices, and their rows: the free neighbours, the number of
    // neighbours and the sum of the given neighbours.
    let mut column = vec![usize::MAX; vertices];
    let mut free: Vec<usize> = Vec::new();
    for (vertex, place) in given.iter().enumerate() {
        if place.is_none() {
            column[vertex] = free.len();
            free.push(vertex);
        }
    }
    let mut row_start = vec![0];
    let mut row_columns: Vec<usize> = Vec::new();
    let mut degree: Vec<f64> = Vec::with_capacity(free.len());
    let mut wanted: [Vec<f64>; 2] = [Vec::with_capacity(free.len()), Vec::with_capacity(free.len())];
    for &vertex in &free {
        let neighbours = adjacency.of_vertex(vertex);
        assert!(!neighbours.is_empty(), "every vertex of the net is in a face");
        let mut sum = Vec2::new(0.0, 0.0);
        for &other in neighbours {
            match given[other] {
                Some(place) => sum = Vec2::new(sum.x + place.x, sum.y + place.y),
                None => row_columns.push(column[other]),
            }
        }
        row_start.push(row_columns.len());
        degree.push(neighbours.len() as f64);
        wanted[0].push(sum.x);
        wanted[1].push(sum.y);
    }
    let apply = |v: &[f64], out: &mut [f64]| {
        for (k, row) in out.iter_mut().enumerate() {
            let mut value = degree[k] * v[k];
            for &other in &row_columns[row_start[k]..row_start[k + 1]] {
                value -= v[other];
            }
            *row = value;
        }
    };
    let count = fixed.len() as f64;
    let centre = fixed.iter().fold(Vec2::new(0.0, 0.0), |sum, &(_, place)| {
        Vec2::new(sum.x + place.x, sum.y + place.y)
    });
    let centre = Vec2::new(centre.x / count, centre.y / count);
    let solved: Vec<Vec<f64>> = [centre.x, centre.y]
        .iter()
        .zip(&wanted)
        .map(|(&middle, rhs)| {
            ConjugateGradient::solve(apply, rhs, &vec![middle; free.len()], RESIDUAL_FRACTION)
                .expect("the means of a connected net with a given vertex make a positive definite system")
                .x
        })
        .collect();
    (0..vertices)
        .map(|vertex| match given[vertex] {
            Some(place) => place,
            None => Vec2::new(solved[0][column[vertex]], solved[1][column[vertex]]),
        })
        .collect()
}

#[cfg(test)]
#[path = "embed_tests.rs"]
mod tests;
