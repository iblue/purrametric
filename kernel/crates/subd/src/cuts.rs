//! Rectangles: the groups of regular cells of one level that continue each other, and their grid coordinates.
//!
//! **Rule.** Two regular cells of one level belong to the same face if they share an edge that is not a cut. The cuts are
//! the smallest set of edges of the level's mesh that contains
//!
//! 1. every sharp edge (a crease, a boundary),
//! 2. every edge that does not have a regular cell of the level on both sides (a cap cell, a cell of another level),
//! 3. with the option "per cage face", every edge that lies on an edge of the cage,
//!
//! and is closed under going straight on: if an edge at a vertex of four edges is a cut, the edge opposite to it at that
//! vertex is a cut, where the two cells beside the opposite edge are regular cells of the level (otherwise it is a cut by
//! rule 2 already). The set is the least fixed point, so it does not depend on the order in which edges are visited.
//!
//! Every group of cells the cuts leave is a rectangle of cells, or a band that closes on itself in one direction (a
//! tube) or in both (a torus): the cuts run on through every vertex of four edges, so a group has no reflex corner and no
//! edge of its boundary ends inside it.

use crate::grid::{Quad, Side};
use crate::local::Level;
use crate::sharpness::Sharpness;
use crate::subd_error::SubdError;

/// A cell of a rectangle with its place in the grid of the rectangle.
///
/// Invariant: `quad` is a face of the level with the corner of its chart in the grid of the rectangle: its corners are at
/// (i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1) for the places `i` and `j`, reduced into the size of the rectangle in a
/// periodic direction. Established by [`Rectangle::of`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct GridCell {
    pub(crate) quad: Quad,
    pub(crate) i: usize,
    pub(crate) j: usize,
}

/// A rectangle of cells: a grid of m × n cells, periodic in the directions in which the band closes.
///
/// Invariants: the cells are exactly the places 0 ≤ i < m, 0 ≤ j < n, each once; neighbours in the grid share an edge
/// that is no cut; the chart of every cell has the same orientation as the chart of the grid. Established by
/// [`Rectangle::of`].
#[derive(Clone, Debug)]
pub(crate) struct Rectangle {
    pub(crate) size: [usize; 2],
    pub(crate) periodic: [bool; 2],
    pub(crate) cells: Vec<GridCell>,
}

/// The cuts of a level: for every edge of its mesh whether it separates faces.
///
/// # Parameters
/// - `level`: the level.
/// - `regular`: for every face of the mesh whether it is a regular cell of the level.
/// - `per_cage_face`: whether the edges that lie on edges of the cage are cuts.
///
/// # Returns
/// The flags of the cuts: the least set that meets the rule of the module.
///
/// # Cost
/// O(edges): every edge is pushed at most once and looks at the four edges at each of its ends.
pub(crate) fn cuts(level: &Level, regular: &[bool], per_cage_face: bool) -> Vec<bool> {
    cuts_visiting(level, regular, per_cage_face, 0..level.mesh.edge_count())
}

/// The cuts of a level, visiting the edges in the order given: the same set for every order, which the tests check.
///
/// # Parameters
/// - `order`: every edge of the mesh once, in the order the closure starts from them.
pub(crate) fn cuts_visiting(
    level: &Level,
    regular: &[bool],
    per_cage_face: bool,
    order: impl Iterator<Item = usize>,
) -> Vec<bool> {
    let mesh = &level.mesh;
    let edges = mesh.edge_count();
    let mut cut = vec![false; edges];
    let mut pending = Vec::new();
    for e in order {
        let (first, second) = mesh.edge_faces(e);
        let both_regular = regular[first] && second.is_some_and(|f| regular[f]);
        let sharp = matches!(mesh.edge_sharpness(e), Sharpness::Crease);
        cut[e] = !both_regular || sharp || (per_cage_face && level.on_cage_edge[e]);
        if cut[e] {
            pending.push(e as u32);
        }
    }
    while let Some(edge) = pending.pop() {
        for end in mesh.edge_ends(edge as usize) {
            if let Some(opposite) = opposite_edge(level, end as u32, edge)
                && !cut[opposite as usize]
            {
                cut[opposite as usize] = true;
                pending.push(opposite);
            }
        }
    }
    cut
}

/// The edge opposite to `edge` at `vertex`, if the vertex has four edges and four faces around it: the edge at the
/// vertex that shares no face with `edge`.
fn opposite_edge(level: &Level, vertex: u32, edge: u32) -> Option<u32> {
    let edges = level.edges_of(vertex as usize);
    if edges.len() != 4 || level.faces_around(vertex as usize).len() != 4 {
        return None;
    }
    let mesh = &level.mesh;
    let (first, second) = mesh.edge_faces(edge as usize);
    let second = second?;
    let on_face = |e: u32, face: usize| mesh.face_edges(face).contains(&e);
    edges
        .iter()
        .copied()
        .find(|&e| e != edge && !on_face(e, first) && !on_face(e, second))
}

/// The rectangles of a level: the groups of regular cells joined across the edges that are no cuts, with grid
/// coordinates.
///
/// # Parameters
/// - `level`: the level.
/// - `regular`: for every face of the mesh whether it is a regular cell of the level.
/// - `cut`: the cuts of the level ([`cuts`]).
/// - `cage_faces`: for the error of a group that is no tensor-product surface, the cage face of every face of level 1
///   (by its index in the first mesh).
///
/// # Returns
/// The rectangles, ordered by their first cell (the lowest face of the mesh that they hold).
///
/// # Errors
/// [`SubdError::TwistedBand`] for a group that closes on itself with a shift, so that its identification of cells is
/// not a product of periods along the two grid directions.
///
/// # Cost
/// O(cells), no allocation per cell beyond the rectangles.
pub(crate) fn rectangles(
    level: &Level,
    regular: &[bool],
    cut: &[bool],
    cage_faces: &dyn Fn(u32) -> crate::ids::CageFaceId,
) -> Result<Vec<Rectangle>, SubdError> {
    let mesh = &level.mesh;
    let mut placed: Vec<Option<(i32, i32, u8)>> = vec![None; mesh.face_count()];
    let mut rectangles = Vec::new();
    for start in 0..mesh.face_count() {
        if !regular[start] || placed[start].is_some() {
            continue;
        }
        let mut members = vec![(Quad::new(start, 0), 0i32, 0i32)];
        placed[start] = Some((0, 0, 0));
        let mut periods: Vec<(i32, i32)> = Vec::new();
        let mut next = 0;
        let mut twisted = false;
        while next < members.len() {
            let (quad, i, j) = members[next];
            next += 1;
            for (side, di, dj) in [
                (Side::Right, 1, 0),
                (Side::Top, 0, 1),
                (Side::Left, -1, 0),
                (Side::Bottom, 0, -1),
            ] {
                if cut[quad.edge(mesh, side) as usize] {
                    continue;
                }
                let across = quad
                    .across(mesh, side)
                    .expect("an edge that is no cut has a cell on each side");
                let (ni, nj) = (i + di, j + dj);
                match placed[across.face as usize] {
                    None => {
                        placed[across.face as usize] = Some((ni, nj, across.corner));
                        members.push((across, ni, nj));
                    }
                    Some((oi, oj, corner)) => {
                        if corner != across.corner {
                            twisted = true;
                        } else if (oi, oj) != (ni, nj) {
                            periods.push((ni - oi, nj - oj));
                        }
                    }
                }
            }
        }
        let faces = |members: &[(Quad, i32, i32)]| {
            let mut faces: Vec<_> = members
                .iter()
                .map(|(quad, _, _)| cage_faces(level.root[quad.face as usize]))
                .collect();
            faces.sort();
            faces.dedup();
            faces
        };
        let Some(rectangle) = Rectangle::of(&members, &periods, twisted) else {
            return Err(SubdError::TwistedBand { faces: faces(&members) });
        };
        rectangles.push(rectangle);
    }
    Ok(rectangles)
}

impl Rectangle {
    /// The rectangle of the cells of a group, placed by a walk over the cells, with the vectors by which the walk met a
    /// cell a second time.
    ///
    /// # Parameters
    /// - `members`: the cells with the places the walk gave them.
    /// - `periods`: for every cell met again the difference of the two places.
    /// - `twisted`: whether a cell was met again with another corner as the origin of its chart.
    ///
    /// # Returns
    /// The rectangle with its places reduced to 0 … m − 1 and 0 … n − 1; empty if the group is twisted: a cell met again
    /// at a place that differs in both directions or in another orientation, or periods that do not belong to one
    /// product of periods.
    ///
    /// # Preconditions
    /// The cells of the group form a grid by the places; a bug otherwise.
    fn of(members: &[(Quad, i32, i32)], periods: &[(i32, i32)], twisted: bool) -> Option<Rectangle> {
        if twisted || periods.iter().any(|&(di, dj)| di != 0 && dj != 0) {
            return None;
        }
        let period = |along_i: bool| {
            periods
                .iter()
                .map(|&(di, dj)| if along_i { di.abs() } else { dj.abs() })
                .fold(0, gcd)
        };
        let (pi, pj) = (period(true), period(false));
        let least = |f: &dyn Fn(&(Quad, i32, i32)) -> i32| members.iter().map(f).min().unwrap_or(0);
        let (low_i, low_j) = (least(&|m| m.1), least(&|m| m.2));
        let place = |value: i32, low: i32, period: i32| -> usize {
            if period == 0 {
                (value - low) as usize
            } else {
                value.rem_euclid(period) as usize
            }
        };
        let extent = |f: &dyn Fn(&(Quad, i32, i32)) -> i32, low: i32, period: i32| -> usize {
            if period == 0 {
                (members.iter().map(f).max().unwrap_or(0) - low + 1) as usize
            } else {
                period as usize
            }
        };
        let size = [extent(&|m| m.1, low_i, pi), extent(&|m| m.2, low_j, pj)];
        let cells: Vec<GridCell> = members
            .iter()
            .map(|&(quad, i, j)| GridCell {
                quad,
                i: place(i, low_i, pi),
                j: place(j, low_j, pj),
            })
            .collect();
        assert_eq!(
            cells.len(),
            size[0] * size[1],
            "a group of cells the cuts leave is a full rectangle, with {} cells in {} × {} places",
            cells.len(),
            size[0],
            size[1]
        );
        Some(Rectangle {
            size,
            periodic: [pi != 0, pj != 0],
            cells,
        })
    }
}

/// The greatest common divisor of two non-negative numbers, 0 for 0 and 0.
fn gcd(a: i32, b: i32) -> i32 {
    if b == 0 { a } else { gcd(b, a % b) }
}
