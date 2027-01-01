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
//! rule 2 already). In a compact layout a cut stops at a pair of transverse creases. The creases already bound the
//! rectangles on either side. The set is the least fixed point, independent of the order in which edges are visited.
//!
//! # Closures
//!
//! Walking from one cell of a group across the edges that are no cuts places every cell at a place (i, j) of the grid, in
//! the chart of the cell the walk started at. A cell the walk meets a second time at another place gives a **period**,
//! the translation by which the group closes on itself, and the periods generate a lattice Λ of translations: the
//! group is the region D of the places divided by Λ.
//!
//! At a vertex of four edges each cut continues straight or meets a transverse line of cuts. Thus D has no reflex
//! corner and no boundary ending inside it. D is a product I × J of intervals, each finite or all integers.
//! If (a, b) translates D onto itself, a ≠ 0 needs I to be all integers and b ≠ 0 needs J to be. A rotation would
//! have a fixed place inside D: a vertex of fewer than four cells, a cell glued to itself or an edge glued to itself,
//! none of which a group of regular cells has. So Λ holds translations only, and the closures that exist are:
//!
//! | Closure | D | Λ | Face |
//! |---|---|---|---|
//! | rectangle | finite × finite | {0} | m × n cells, a side per side of the rectangle |
//! | tube | all × finite, or finite × all | ⟨(P, 0)⟩ or ⟨(0, Q)⟩ | periodic along its closing direction, a ring side at each end |
//! | torus | all × all | ⟨(P, 0), (0, Q)⟩ | periodic in both directions, no side |
//! | torus with a shift | all × all | any other lattice of rank 2 | cut into a tube, see the rule |
//!
//! A tube has no shift: its closing translation has the other component 0, since J (I) is finite. A group with D = all ×
//! all has no boundary at all, so a torus, with or without a shift, is a whole component of the cage, every cell of one
//! level. The lattice of a torus has N cells to its index; P is its shortest period along i alone and Q its shortest
//! along j alone. The lattice ⟨(P, 0), (0, Q)⟩ lies in Λ with the index P · Q / N, so Λ is a product exactly when
//! N = P · Q. Every other lattice has the form ⟨(P, 0), (s, Q′)⟩ with 0 < s < P and Q′ = N / P: going once around the
//! closing loop that is not a period along i, the walk has come back s cells aside along i. The loops of the grid that
//! close the torus may both run helically, ⟨(P′, t), (s′, Q″)⟩ with t and s′ not 0: it is such a torus as well.
//!
//! **Rule for a closure.** A group is one periodic surface exactly when its closure is a translation by a whole period in
//! one direction and zero in the other, in each direction it closes in: the first three rows. Otherwise it is cut where
//! the closure shifts, along the straight line of cell edges through the edge with the smallest key. The key of an edge
//! is the pair of the identities of the two cells beside it, the smaller first (a cell is identified by the key of its
//! cell of level 1 and its path down to its level), then the sites at its two ends. The line goes on straight through
//! every vertex of four edges until it comes back to the edge it started at, which it does after the shortest period
//! along its own direction alone, P cells say. Cut there, the torus is a tube of P cells around and N / P along, periodic
//! along the line, whose two ring sides are the same ring of edges, joined after the shift: one Edge with both its Lanes
//! in the Face of the tube, whose two uses start at places of the two sides that the shift sets apart.

use crate::complex::{CellKey, Partition, SubdFaces};
use crate::grid::{Quad, Side};
use crate::local::Level;
use crate::sharpness::Sharpness;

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
/// - `partition`: the rules for cuts at cage edges and transverse creases.
///
/// # Returns
/// The flags of the cuts: the least set that meets the rule of the module.
///
/// # Cost
/// O(edges): every edge is pushed at most once and looks at the four edges at each of its ends.
pub(crate) fn cuts(level: &Level, regular: &[bool], partition: Partition) -> Vec<bool> {
    cuts_visiting(level, regular, partition, 0..level.mesh.edge_count())
}

/// The cuts of a level, visiting the edges in the order given: the same set for every order, which the tests check.
///
/// # Parameters
/// - `order`: every edge of the mesh once, in the order the closure starts from them.
pub(crate) fn cuts_visiting(
    level: &Level,
    regular: &[bool],
    partition: Partition,
    order: impl Iterator<Item = usize>,
) -> Vec<bool> {
    let mesh = &level.mesh;
    let per_cage_face = partition.faces() == SubdFaces::PerCageFace;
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
                && (partition != Partition::Compact || !transverse_creases(level, end, edge, opposite))
            {
                cut[opposite as usize] = true;
                pending.push(opposite);
            }
        }
    }
    cut
}

/// Whether the two other edges at a regular vertex form a line of creases.
///
/// # Preconditions
/// `edge` and `opposite` are opposite edges at the four-valent vertex `end`.
fn transverse_creases(level: &Level, end: usize, edge: u32, opposite: u32) -> bool {
    level
        .edges_of(end)
        .iter()
        .all(|&e| e == edge || e == opposite || matches!(level.mesh.edge_sharpness(e as usize), Sharpness::Crease))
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

/// A group of regular cells developed on the grid: the cells with their places, and the periods found on the way.
///
/// Invariant: `members` holds each cell of the group once, its place in the chart of the first cell; `periods` holds, for
/// every cell the walk met again, the difference of the two places. Established by [`Group::develop`].
struct Group {
    members: Vec<(Quad, i32, i32)>,
    periods: Vec<(i32, i32)>,
    twisted: bool,
}

impl Group {
    /// The group of the regular cell `start`: the cells reached from it across the edges that are no cuts, placed by a
    /// walk in the chart of `start`.
    ///
    /// # Parameters
    /// - `level`: the level.
    /// - `cut`: the cuts of the level.
    /// - `placed`: for every face of the mesh the place the walk gave it and the corner that is the origin of its chart;
    ///   the cells of the group are set.
    /// - `start`: the first cell, not placed yet.
    ///
    /// # Cost
    /// O(cells of the group), one allocation per list.
    fn develop(level: &Level, cut: &[bool], placed: &mut [Option<(i32, i32, u8)>], start: usize) -> Group {
        let mesh = &level.mesh;
        let mut group = Group {
            members: vec![(Quad::new(start, 0), 0i32, 0i32)],
            periods: Vec::new(),
            twisted: false,
        };
        placed[start] = Some((0, 0, 0));
        let mut next = 0;
        while next < group.members.len() {
            let (quad, i, j) = group.members[next];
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
                        group.members.push((across, ni, nj));
                    }
                    Some((oi, oj, corner)) => {
                        if corner != across.corner {
                            group.twisted = true;
                        } else if (oi, oj) != (ni, nj) {
                            group.periods.push((ni - oi, nj - oj));
                        }
                    }
                }
            }
        }
        group
    }

    /// The edge of the group with the smallest key: the pair of the identities of its two cells, the smaller first, then
    /// the sites at its two ends in ascending order. The identity of a cell is the key of its cell of level 1 and its
    /// path down to its level.
    ///
    /// # Preconditions
    /// The group has an edge that is no cut.
    fn smallest_edge(&self, level: &Level, cut: &[bool], cell_key: &dyn Fn(u32) -> CellKey) -> u32 {
        let mesh = &level.mesh;
        let identity = |face: usize| (cell_key(level.root[face]), level.path[face]);
        self.members
            .iter()
            .flat_map(|(quad, _, _)| {
                [Side::Bottom, Side::Right, Side::Top, Side::Left]
                    .map(|side| quad.edge(mesh, side))
                    .into_iter()
            })
            .filter(|&edge| !cut[edge as usize])
            .min_by_key(|&edge| {
                let (first, second) = mesh.edge_faces(edge as usize);
                let (a, b) = (
                    identity(first),
                    identity(second.expect("an edge that is no cut has a cell on each side")),
                );
                let [x, y] = mesh.edge_ends(edge as usize).map(|v| level.site[v]);
                (a.min(b), a.max(b), x.min(y), x.max(y))
            })
            .expect("a group that closes with a shift has edges")
    }
}

/// The edges of the straight line through `edge`: from each end on to the edge opposite at the vertex, until the line
/// comes back to `edge`.
///
/// # Preconditions
/// Every vertex the line passes has four edges and four faces, and the line closes: it lies in a group without a
/// boundary.
///
/// # Cost
/// O(length of the line), one allocation.
fn straight_line(level: &Level, edge: u32) -> Vec<u32> {
    let mesh = &level.mesh;
    let mut line = vec![edge];
    let [_, mut vertex] = mesh.edge_ends(edge as usize);
    let mut current = edge;
    loop {
        let next = opposite_edge(level, vertex as u32, current)
            .expect("a line through a group without a boundary goes on at every vertex");
        if next == edge {
            return line;
        }
        line.push(next);
        let [a, b] = mesh.edge_ends(next as usize);
        vertex = if a == vertex { b } else { a };
        current = next;
    }
}

/// The rectangles of a level: the groups of regular cells joined across the edges that are no cuts, with grid
/// coordinates. A group that closes on itself with a shift is cut along a straight line first (see the module).
///
/// # Parameters
/// - `level`: the level.
/// - `regular`: for every face of the mesh whether it is a regular cell of the level.
/// - `cut`: the cuts of the level ([`cuts`]).
/// - `cell_key`: the key of the cell of level 1 (by its index in the first mesh) a face of the level lies in, which
///   identifies the cells for the choice of the line.
///
/// # Returns
/// The rectangles, ordered by their first cell (the lowest face of the mesh that they hold).
///
/// # Cost
/// O(cells), no allocation per cell beyond the rectangles; a group that closes with a shift is walked twice.
pub(crate) fn rectangles(
    level: &Level,
    regular: &[bool],
    cut: &[bool],
    cell_key: &dyn Fn(u32) -> CellKey,
) -> Vec<Rectangle> {
    let mesh = &level.mesh;
    let mut cut = cut.to_vec();
    let mut placed: Vec<Option<(i32, i32, u8)>> = vec![None; mesh.face_count()];
    let mut rectangles = Vec::new();
    for start in 0..mesh.face_count() {
        if !regular[start] || placed[start].is_some() {
            continue;
        }
        let mut group = Group::develop(level, &cut, &mut placed, start);
        assert!(
            !group.twisted,
            "a group of regular cells closes with a rotation, which only a vertex of other than four cells inside it can make"
        );
        if Rectangle::of(&group.members, &group.periods).is_none() {
            let edge = group.smallest_edge(level, &cut, cell_key);
            for cut_edge in straight_line(level, edge) {
                cut[cut_edge as usize] = true;
            }
            for (quad, _, _) in &group.members {
                placed[quad.face as usize] = None;
            }
            group = Group::develop(level, &cut, &mut placed, start);
        }
        let rectangle =
            Rectangle::of(&group.members, &group.periods).expect("a group cut along a line has pure periods only");
        rectangles.push(rectangle);
    }
    rectangles
}

impl Rectangle {
    /// The rectangle of the cells of a group, placed by a walk over the cells, with the vectors by which the walk met a
    /// cell a second time.
    ///
    /// # Parameters
    /// - `members`: the cells with the places the walk gave them.
    /// - `periods`: for every cell met again the difference of the two places.
    ///
    /// # Returns
    /// The rectangle with its places reduced to 0 … m − 1 and 0 … n − 1, periodic in the directions in which the group
    /// closes; empty if the group closes with a shift: a period that differs in both directions, which a lattice that is
    /// no product of a period along i and one along j has.
    ///
    /// # Preconditions
    /// The cells of the group form a grid by the places; a bug otherwise.
    fn of(members: &[(Quad, i32, i32)], periods: &[(i32, i32)]) -> Option<Rectangle> {
        let Closure::Periods { i: pi, j: pj } = Closure::of(periods) else {
            return None;
        };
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

/// How a group closes on itself: the lattice of its periods.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Closure {
    /// The lattice is generated by a period along i alone and one along j alone, each 0 where the group does not close in
    /// that direction: a rectangle (0, 0), a tube (P, 0) or (0, Q), a torus (P, Q).
    Periods {
        /// The shortest period along i, in cells, 0 for none.
        i: i32,
        /// The shortest period along j, in cells, 0 for none.
        j: i32,
    },
    /// The lattice has rank 2 and is no product of a period along i and one along j: a torus with a shift.
    Shifted,
}

impl Closure {
    /// The closure of a group with the periods the walk found.
    ///
    /// The lattice they generate is brought to its Hermite form ⟨(P, 0), (s, Q)⟩ by the Euclidean algorithm on the
    /// components along j: Q is the greatest common divisor of those components, P the shortest period along i alone, and
    /// s the shift along i after Q cells along j, reduced modulo P. The lattice is a product exactly where s is 0 modulo P.
    ///
    /// # Parameters
    /// - `periods`: the differences of the places of the cells the walk met again.
    ///
    /// # Preconditions
    /// A lattice of rank 1 is generated by a period along i alone or one along j alone: a group that closes in one
    /// direction only has the interval of its places in the other, which no shift along it keeps. A bug otherwise.
    ///
    /// # Cost
    /// O(periods), integer arithmetic only.
    fn of(periods: &[(i32, i32)]) -> Closure {
        // The vector of the lattice with the least positive component along j, and the greatest common divisor of the
        // components along i of the vectors with none.
        let mut lead = (0i64, 0i64);
        let mut along_i = 0i64;
        for &(a, b) in periods {
            let (mut u, mut v) = (lead, (i64::from(a), i64::from(b)));
            while v.1 != 0 {
                let quotient = u.1 / v.1;
                (u, v) = (v, (u.0 - quotient * v.0, u.1 - quotient * v.1));
            }
            along_i = gcd(along_i, v.0.abs());
            lead = u;
        }
        if lead.1 < 0 {
            lead = (-lead.0, -lead.1);
        }
        if lead.1 == 0 {
            along_i = gcd(along_i, lead.0.abs());
            lead = (0, 0);
        }
        let (shift, along_j) = lead;
        let period = |value: i64| i32::try_from(value).expect("a period of a group is below 2³¹ cells");
        if along_i == 0 {
            assert!(
                along_j == 0 || shift == 0,
                "a group that closes along one direction only closes by a period along it, not with a shift {shift} along the other"
            );
            return Closure::Periods {
                i: 0,
                j: period(along_j),
            };
        }
        if along_j == 0 {
            return Closure::Periods {
                i: period(along_i),
                j: 0,
            };
        }
        if shift.rem_euclid(along_i) == 0 {
            Closure::Periods {
                i: period(along_i),
                j: period(along_j),
            }
        } else {
            Closure::Shifted
        }
    }
}

/// The greatest common divisor of two non-negative numbers, 0 for 0 and 0.
fn gcd(a: i64, b: i64) -> i64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

#[cfg(test)]
mod tests {
    use pm_numerics::SplitMix64;

    use super::*;

    /// The greatest common divisor of two whole numbers of any sign.
    fn divisor(a: i64, b: i64) -> i64 {
        gcd(a.abs(), b.abs())
    }

    #[test]
    fn a_group_without_a_period_is_a_rectangle_and_one_with_a_period_along_one_direction_a_tube() {
        assert_eq!(Closure::of(&[]), Closure::Periods { i: 0, j: 0 });
        assert_eq!(
            Closure::of(&[(8, 0), (-8, 0), (16, 0)]),
            Closure::Periods { i: 8, j: 0 }
        );
        assert_eq!(Closure::of(&[(0, -6), (0, 12)]), Closure::Periods { i: 0, j: 6 });
    }

    #[test]
    fn a_lattice_of_a_period_along_i_and_one_along_j_is_a_torus_whatever_vectors_generate_it() {
        for periods in [
            vec![(8, 0), (0, 6)],
            vec![(8, 0), (8, 6)],
            vec![(8, 6), (0, 6)],
            vec![(8, 6), (8, 0), (0, 6)],
            vec![(8, 6), (16, 6), (0, -6)],
        ] {
            assert_eq!(Closure::of(&periods), Closure::Periods { i: 8, j: 6 }, "{periods:?}");
        }
    }

    #[test]
    fn a_lattice_that_is_no_product_of_a_period_along_i_and_one_along_j_is_shifted() {
        for periods in [
            vec![(8, 0), (1, 6)],
            vec![(1, 6), (8, 0)],
            vec![(8, 0), (4, 6)],
            vec![(8, 1), (1, 8)],
            vec![(8, 6), (8, -6)],
            vec![(8, 0), (-7, 6)],
        ] {
            assert_eq!(Closure::of(&periods), Closure::Shifted, "{periods:?}");
        }
    }

    #[test]
    fn the_closure_of_a_lattice_is_that_of_its_index_and_its_shortest_periods_for_every_order_of_its_vectors() {
        // A lattice of the vectors (a, b) and (c, d) has the index a d − b c, the shortest period along i alone that
        // index over the greatest common divisor of b and d, and the shortest along j alone that index over the greatest
        // common divisor of a and c; it is a product exactly where the two periods multiply to the index.
        let mut random = SplitMix64::new(17);
        let mut shifted = 0;
        for _ in 0..400 {
            let mut vector = || (random.below(15) as i64 - 7, random.below(15) as i64 - 7);
            let (first, second) = (vector(), vector());
            let index = (first.0 * second.1 - first.1 * second.0).abs();
            if index == 0 {
                continue;
            }
            let (along_i, along_j) = (index / divisor(first.1, second.1), index / divisor(first.0, second.0));
            let expected = if along_i * along_j == index {
                Closure::Periods {
                    i: along_i as i32,
                    j: along_j as i32,
                }
            } else {
                shifted += 1;
                Closure::Shifted
            };
            let sum = (first.0 + second.0, first.1 + second.1);
            for periods in [vec![first, second], vec![second, first], vec![second, sum, first]] {
                let periods: Vec<(i32, i32)> = periods.iter().map(|&(a, b)| (a as i32, b as i32)).collect();
                assert_eq!(Closure::of(&periods), expected, "{periods:?}");
            }
        }
        assert!(shifted > 20, "the sample has lattices with a shift");
    }

    #[test]
    #[should_panic(expected = "closes along one direction only")]
    fn a_group_that_closes_in_one_direction_with_a_shift_along_the_other_is_a_bug() {
        Closure::of(&[(6, 1)]);
    }
}
