//! The middle of a disc without a hole: the polygon of faces the rings of the disc start from, and how the vertices of
//! the circle are paired with the vertices of its outline.
//!
//! **One rule for every count.** A ring of `n` faces around has `n` vertices on its circle. The middle is a polygon whose
//! outline has the largest even number of vertices not above `n` (`k = 2 ⌊n / 2⌋`), meshed as a grid of p × q quads with
//! p + q = k / 2, the sides differing by at most one. The first ring of faces is one face per edge of the circle: a quad
//! over each edge of the outline, and, where `n` is odd and one edge of the circle is left over, one triangle on that edge
//! whose apex is a vertex of the outline. For even `n` that is a ring of quads only. The smallest count, `n = 3`, has no
//! grid (a polygon of two vertices does not exist): its middle is one triangle, the polygon of `k = 3` vertices, and no
//! edge is left over.
//!
//! **Symmetry.** The graph of the whole disc has a mirror symmetry, and the ring is turned so that the disc is symmetric
//! about the x axis. For even `n` the axis runs through the middle of the right and the left side of the grid. For odd `n`
//! it is the line through the apex of the triangle and the middle of its base; the apex is chosen on a line of symmetry of
//! the grid: a corner where the grid is a square (the vertex then has valence 4, a regular one), else the middle of the
//! side whose number of edges is even (valence 5).
//!
//! The module knows the graph of the middle only, not where its vertices lie: the places come from the layout of the disc
//! ([`DiscNet`](super::disc_net)).

use crate::ops::round::FACES_AROUND_MIN;

/// The number of faces around at which the middle is one triangle: the smallest count of a ring.
const TRIANGLE_AROUND: usize = FACES_AROUND_MIN as usize;

/// The middle of an interval, as a share of it: half way between two vertices of the circle.
const MIDDLE: f64 = 0.5;

/// The middle of a disc without a hole, for a number of faces around.
///
/// Invariants (established by [`Centre::of`]): a grid has both sides at least 1, its sides sum to `⌊around / 2⌋`, and an
/// apex is an index into its outline whose vertex lies on a line of symmetry of the grid; the outline has as many vertices
/// as the circle, or one fewer where the apex is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Centre {
    /// One triangle: the middle of a ring of 3 faces.
    Triangle,
    /// A grid of `sides[0]` × `sides[1]` quads, `sides[0]` along the x axis.
    Grid {
        /// The number of quads along the x axis and along the y axis.
        sides: [usize; 2],
        /// The vertex of the outline, counted from the lower right corner of the grid counter-clockwise, that is the
        /// apex of the triangle on the one edge of the circle that the outline has no edge for; none for even faces
        /// around.
        apex: Option<usize>,
    },
}

/// The vertices and faces of the middle, by local number.
///
/// Invariants (established by [`Centre::net`]): the vertices are numbered from 0, the outline first; `faces` list vertices
/// counter-clockwise seen from +z, each face over distinct vertices, every vertex in at least one face.
#[derive(Clone, Debug)]
pub(crate) struct CentreNet {
    /// The number of vertices: the outline and the vertices inside it.
    pub(crate) vertices: usize,
    /// The vertices of the outline, counter-clockwise from the lower right corner of a grid (from the vertex at −60° of
    /// a triangle): the numbers 0 … [`Centre::outline_len`] − 1.
    pub(crate) outline: Vec<usize>,
    /// The faces inside the outline: the quads of the grid row by row, or the triangle.
    pub(crate) faces: Vec<Vec<usize>>,
}

impl Centre {
    /// The middle of a disc of `around` faces around.
    ///
    /// For 3 the middle is a triangle. For even `around` the grid has p = ⌊around / 4⌋ quads along the x axis and
    /// q = around / 2 − p along the y axis. For odd `around` the sides are ⌊⌊around / 2⌋ / 2⌋ and the rest; where they
    /// are equal the apex is the lower right corner, else the middle of the right side, which then is the side along the
    /// y axis, the one with an even number of edges.
    ///
    /// # Preconditions
    /// `around` is at least [`FACES_AROUND_MIN`].
    pub(crate) fn of(around: usize) -> Centre {
        assert!(
            around >= TRIANGLE_AROUND,
            "a disc has at least {FACES_AROUND_MIN} faces around"
        );
        if around == TRIANGLE_AROUND {
            return Centre::Triangle;
        }
        let half = around / 2;
        let (short, long) = (half / 2, half - half / 2);
        if around.is_multiple_of(2) {
            return Centre::Grid {
                sides: [short, long],
                apex: None,
            };
        }
        if short == long {
            return Centre::Grid {
                sides: [short, long],
                apex: Some(0),
            };
        }
        // The sides differ by one, so exactly one is even: it is the side the line of symmetry crosses.
        let sides = if long.is_multiple_of(2) {
            [short, long]
        } else {
            [long, short]
        };
        Centre::Grid {
            sides,
            apex: Some(sides[1] / 2),
        }
    }

    /// The vertices of the outline of the middle: 3 for the triangle, 2 (p + q) for a grid.
    pub(crate) fn outline_len(&self) -> usize {
        match self {
            Centre::Triangle => TRIANGLE_AROUND,
            Centre::Grid { sides, .. } => 2 * (sides[0] + sides[1]),
        }
    }

    /// The vertex of the outline that the vertex `k` of the circle is joined to in the first ring: the vertex of the same
    /// place in the ring, where the apex takes the two vertices of the circle at the ends of its triangle.
    ///
    /// # Preconditions
    /// `k` is less than the number of vertices of the circle, `around`.
    pub(crate) fn partner(&self, k: usize) -> usize {
        match self {
            Centre::Grid { apex: Some(apex), .. } if k > *apex => k - 1,
            _ => k,
        }
    }

    /// The angle of the vertex 0 of the circle from the x axis, in steps of the ring, at which the disc is symmetric
    /// about the x axis.
    ///
    /// The ring is turned so that the vertex or the edge of the circle that the anchor of the outline is joined to lies on
    /// the x axis: for even `around` the anchor is the middle of the right side of the grid, for odd `around` the apex,
    /// whose place on the circle is the middle of the base of its triangle, for the triangle the middle of its edge from
    /// the vertex 0 to the vertex 1.
    pub(crate) fn phase(&self) -> f64 {
        match self {
            // The vertex 0 of the circle at −60° and an edge on the x axis.
            Centre::Triangle => -MIDDLE,
            Centre::Grid { sides, apex: None } => -(sides[1] as f64) * MIDDLE,
            // The apex is joined to the vertices `apex` and `apex` + 1 of the circle: the middle of their edge.
            Centre::Grid { apex: Some(apex), .. } => -(*apex as f64 + MIDDLE),
        }
    }

    /// The lattice coordinates (along x, along y) of the vertices of the outline of a grid, counter-clockwise from the
    /// lower right corner, so that they are in the order of the ring of the circle: up the right side, along the top to
    /// the left, down the left side, along the bottom to the right.
    ///
    /// # Preconditions
    /// The middle is a grid.
    fn outline_lattice(&self) -> Vec<(usize, usize)> {
        let Centre::Grid { sides: [p, q], .. } = *self else {
            unreachable!("only a grid has a lattice")
        };
        let mut order: Vec<(usize, usize)> = Vec::with_capacity(self.outline_len());
        order.extend((0..=q).map(|b| (p, b)));
        order.extend((0..p).rev().map(|a| (a, q)));
        order.extend((0..q).rev().map(|b| (0, b)));
        order.extend((1..p).map(|a| (a, 0)));
        order
    }

    /// The vertices of the middle (the outline first, then the vertices inside it) and its faces, by local number.
    ///
    /// # Cost
    /// O(vertices) time and memory: one list per face.
    pub(crate) fn net(&self) -> CentreNet {
        match *self {
            Centre::Triangle => CentreNet {
                vertices: TRIANGLE_AROUND,
                outline: (0..TRIANGLE_AROUND).collect(),
                faces: vec![(0..TRIANGLE_AROUND).collect()],
            },
            Centre::Grid { sides: [p, q], .. } => {
                let order = self.outline_lattice();
                let mut lattice = vec![usize::MAX; (p + 1) * (q + 1)];
                let mut vertices = 0;
                for &(a, b) in &order {
                    lattice[a * (q + 1) + b] = vertices;
                    vertices += 1;
                }
                for a in 1..p {
                    for b in 1..q {
                        lattice[a * (q + 1) + b] = vertices;
                        vertices += 1;
                    }
                }
                let mut faces = Vec::with_capacity(p * q);
                for a in 0..p {
                    for b in 0..q {
                        faces.push(
                            [(a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1)]
                                .map(|(i, j)| lattice[i * (q + 1) + j])
                                .to_vec(),
                        );
                    }
                }
                CentreNet {
                    vertices,
                    outline: (0..order.len()).collect(),
                    faces,
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "centre_tests.rs"]
mod tests;
