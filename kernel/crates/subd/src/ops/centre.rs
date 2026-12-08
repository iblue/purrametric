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
//! **Symmetry.** The whole disc is mirror-symmetric about a line through its centre. For even `n` that is the x axis,
//! which runs through the middle of the right and the left side of the grid. For odd `n` it is the line through the apex of
//! the triangle and the middle of its base; the apex is chosen on a line of symmetry of the grid: a corner where the grid
//! is a square (the vertex then has valence 4, a regular one), else the middle of the side whose number of edges is even
//! (valence 5).

use std::f64::consts::TAU;

use pm_numerics::{Vec3, atan2, sqrt};

use crate::ops::round::{Blueprint, FACES_AROUND_MIN, ring_point};

/// How far the corners of the centre grid of a disc lie from its centre, as a fraction of the radius of the disc: the
/// grid of quads in the middle then spans about a third of the diameter along its sides and the rings of quads between
/// it and the circle keep a width of the same order as the grid cells. A shape parameter of the layout, not a tolerance.
const CENTRE_GRID_REACH: f64 = 0.5;

/// The number of faces around at which the middle is one triangle: the smallest count of a ring.
const TRIANGLE_AROUND: usize = FACES_AROUND_MIN as usize;

/// The middle of an interval, as a share of it: the middle of a side of the grid, and the point half way between two
/// vertices of the circle.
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

/// What [`Centre::add`] put into the blueprint.
#[derive(Clone, Debug)]
pub(crate) struct CentreFaces {
    /// The vertices of the outline, counter-clockwise from the lower right corner of a grid (from the vertex at −60° of
    /// a triangle).
    pub(crate) outline: Vec<usize>,
    /// The nominal places of those vertices in the plane of the disc, before the lift.
    pub(crate) places: Vec<Vec3>,
    /// The faces inside the outline, counter-clockwise seen from +z: the quads of the grid row by row, or the triangle.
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

    /// The angle of the vertex 0 of the circle from the x axis, in steps of the ring, at which the disc is symmetric.
    ///
    /// The ring is turned so that the vertex or the edge of the circle that lies where the anchor of the outline lies
    /// from the centre is in its direction: for even `around` the anchor is the middle of the right side of the grid (on
    /// the x axis), for odd `around` the apex, whose place on the circle is the middle of the base of its triangle.
    ///
    /// # Parameters
    /// - `around`: the number of faces around, the one `self` was made for.
    pub(crate) fn phase(&self, around: usize) -> f64 {
        match self {
            // The outline of one triangle is the triangle itself, with the vertex 0 at −60° and an edge on the x axis.
            Centre::Triangle => -MIDDLE,
            Centre::Grid { sides, apex: None } => -(sides[1] as f64) * MIDDLE,
            Centre::Grid {
                sides,
                apex: Some(apex),
            } => {
                let (a, b) = self.outline_lattice()[*apex];
                let direction = atan2(b as f64 - sides[1] as f64 * MIDDLE, a as f64 - sides[0] as f64 * MIDDLE);
                around as f64 * direction / TAU - (*apex as f64 + MIDDLE)
            }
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

    /// Adds the vertices of the middle (the outline first, then the vertices inside) and its faces to the blueprint.
    ///
    /// The corners of a grid lie [`CENTRE_GRID_REACH`] of the radius from the centre, its vertices in equal steps along
    /// each side; the vertices of the triangle lie at the same distance, at the angles of the vertices of a ring of 3.
    ///
    /// # Parameters
    /// - `blueprint`: where the vertices go.
    /// - `radius`: the radius of the disc.
    /// - `z`: the height of the plane of the disc.
    /// - `lift`: where the nominal place of a new vertex goes from the plane of the disc ([`add_disc`](super::round)).
    pub(crate) fn add(
        &self,
        blueprint: &mut Blueprint,
        radius: f64,
        z: f64,
        lift: &dyn Fn(Vec3) -> Vec3,
    ) -> CentreFaces {
        match *self {
            Centre::Triangle => {
                let places: Vec<Vec3> = (0..TRIANGLE_AROUND)
                    .map(|k| {
                        ring_point(
                            CENTRE_GRID_REACH * radius,
                            z,
                            k,
                            TRIANGLE_AROUND,
                            self.phase(TRIANGLE_AROUND),
                        )
                    })
                    .collect();
                let outline: Vec<usize> = places.iter().map(|&place| blueprint.vertex(lift(place))).collect();
                let faces = vec![outline.clone()];
                CentreFaces { outline, places, faces }
            }
            Centre::Grid { sides: [p, q], .. } => {
                let step = 2.0 * CENTRE_GRID_REACH * radius / sqrt((p * p + q * q) as f64);
                let place = |a: usize, b: usize| {
                    Vec3::new(
                        (a as f64 - p as f64 * MIDDLE) * step,
                        (b as f64 - q as f64 * MIDDLE) * step,
                        z,
                    )
                };
                let order = self.outline_lattice();
                let mut lattice = vec![usize::MAX; (p + 1) * (q + 1)];
                for &(a, b) in &order {
                    lattice[a * (q + 1) + b] = blueprint.vertex(lift(place(a, b)));
                }
                for a in 1..p {
                    for b in 1..q {
                        lattice[a * (q + 1) + b] = blueprint.vertex(lift(place(a, b)));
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
                CentreFaces {
                    outline: order.iter().map(|&(a, b)| lattice[a * (q + 1) + b]).collect(),
                    places: order.iter().map(|&(a, b)| place(a, b)).collect(),
                    faces,
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "centre_tests.rs"]
mod tests;
