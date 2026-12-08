//! Walking over the faces of a refined mesh: oriented quads, the nets of the cells and the points of the fans.
//!
//! Every face of a refined mesh is a quad. An **oriented quad** is a face together with the corner that counts as its
//! origin, so that its four corners in order around it, counter-clockwise as seen from outside, are (0, 0), (1, 0),
//! (1, 1) and (0, 1) of a chart (r, s): the origin, the corner along the r axis, the diagonal corner, the corner along
//! the s axis. A chart is extended to the neighbours across the sides by [`Quad::across`], and a 4 × 4 net of points
//! around a cell, as the uniform bicubic B-spline of a regular cell has it, is read off the neighbours of the cell
//! ([`regular_net`]). Beyond a sharp side the net holds the phantom row 2 P₀ − P₁, which is a combination of points
//! ([`Combo`]), not a point of the mesh.

use crate::refine::Mesh;
use crate::sharpness::Sharpness;

/// The most terms a phantom point has: the phantom corner beyond two sharp sides, 4 P₀₀ − 2 P₁₀ − 2 P₀₁ + P₁₁.
const COMBO_TERMS: usize = 4;

/// The number of points per direction of the net of a cell.
pub(crate) const NET_SIZE: usize = 4;

/// An oriented quad: a face of a mesh and the corner that is the origin of its chart.
///
/// Invariant: `corner` is below the number of corners of the face, which is 4. Established by the constructors of the
/// walks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Quad {
    pub(crate) face: u32,
    pub(crate) corner: u8,
}

/// A side of an oriented quad, in the order around it from the origin: the bottom along r at s = 0, the right along s
/// at r = 1, the top at s = 1, the left at r = 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Side {
    Bottom = 0,
    Right = 1,
    Top = 2,
    Left = 3,
}

impl Quad {
    /// The oriented quad of `face` with the corner `corner` as origin.
    pub(crate) fn new(face: usize, corner: usize) -> Quad {
        Quad {
            face: u32::try_from(face).expect("a mesh has fewer than u32::MAX faces"),
            corner: u8::try_from(corner).expect("a corner of a quad is below 4"),
        }
    }

    /// The four vertices in the order of the chart: (0, 0), (1, 0), (1, 1), (0, 1).
    pub(crate) fn corners<P>(self, mesh: &Mesh<P>) -> [u32; 4] {
        let vertices = mesh.face_vertices(self.face as usize);
        std::array::from_fn(|k| vertices[(self.corner as usize + k) % 4])
    }

    /// The edge of a side.
    pub(crate) fn edge<P>(self, mesh: &Mesh<P>, side: Side) -> u32 {
        mesh.face_edges(self.face as usize)[(self.corner as usize + side as usize) % 4]
    }

    /// The oriented quad across a side, in the chart of this one: across the right side the quad at (1, 0), across
    /// the top the quad at (0, 1), across the left the quad at (−1, 0), across the bottom the one at (0, −1), each with
    /// its origin at the corner of its own chart. Empty where the side is a boundary edge of the mesh.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn across<P>(self, mesh: &Mesh<P>, side: Side) -> Option<Quad> {
        let edge = self.edge(mesh, side) as usize;
        let (first, second) = mesh.edge_faces(edge);
        let other = if first == self.face as usize { second? } else { first };
        let own = mesh.face_vertices(self.face as usize);
        let own_corner = |k: usize| own[(self.corner as usize + k) % 4];
        let position = |vertex: u32| {
            mesh.face_vertices(other)
                .iter()
                .position(|&v| v == vertex)
                .expect("the neighbour across an edge has the ends of the edge as corners")
        };
        // The neighbour runs through the shared side the other way. Its chart is the one that keeps the shared vertices
        // where this chart has them: across the right the origin is the first end of the side, across the top the
        // second end, across the left the corner before the second end, across the bottom the corner after it.
        let corner = match side {
            Side::Right => position(own_corner(1)),
            Side::Top => position(own_corner(3)),
            Side::Left => (position(own_corner(0)) + 3) % 4,
            Side::Bottom => (position(own_corner(0)) + 1) % 4,
        };
        Some(Quad::new(other, corner))
    }
}

/// A point of a net: a weighted sum of up to four points of a mesh. A point of the mesh itself is the sum of one point
/// with the weight 1; a phantom point beyond a sharp side has two terms (2 P₀ − P₁), beyond two sharp sides four.
///
/// Invariant: `len` terms are in use, their points are distinct, and their weights sum to 1 (the net is affine in the
/// points). Established by [`Combo::point`] and [`Combo::reflection`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Combo {
    terms: [(u32, f64); COMBO_TERMS],
    len: usize,
}

impl Combo {
    /// The combination of the point `point` alone.
    pub(crate) fn point(point: u32) -> Combo {
        let mut terms = [(0, 0.0); COMBO_TERMS];
        terms[0] = (point, 1.0);
        Combo { terms, len: 1 }
    }

    /// The reflection 2 `at` − `beyond` of `beyond` in `at`: the point of the phantom row beyond a sharp side.
    ///
    /// # Preconditions
    /// The sum has at most four distinct points; a bug otherwise.
    pub(crate) fn reflection(at: &Combo, beyond: &Combo) -> Combo {
        let mut sum = Combo {
            terms: [(0, 0.0); COMBO_TERMS],
            len: 0,
        };
        for (factor, combo) in [(2.0, at), (-1.0, beyond)] {
            for &(point, weight) in combo.terms() {
                match sum.terms[..sum.len].iter_mut().find(|(p, _)| *p == point) {
                    Some(term) => term.1 += factor * weight,
                    None => {
                        assert!(sum.len < COMBO_TERMS, "a phantom point has at most {COMBO_TERMS} terms");
                        sum.terms[sum.len] = (point, factor * weight);
                        sum.len += 1;
                    }
                }
            }
        }
        sum
    }

    /// The terms: the points of the mesh and their weights.
    pub(crate) fn terms(&self) -> &[(u32, f64)] {
        &self.terms[..self.len]
    }

    /// The point of the mesh this combination is, if it is one point with the weight 1.
    pub(crate) fn as_point(&self) -> Option<u32> {
        match self.terms() {
            [(point, weight)] if pm_numerics::equal_exact(weight, &1.0, "the weight of a point of a net, set to 1") => {
                Some(*point)
            }
            _ => None,
        }
    }
}

/// A net of 4 × 4 points around a cell: entry `[r + 1][s + 1]` is the point at (r, s) of the chart of the cell, for r
/// and s from −1 to 2, the cell being the square from (0, 0) to (1, 1).
pub(crate) type Net = [[Combo; NET_SIZE]; NET_SIZE];

/// True if the edge is a sharp edge of the mesh: a crease, or a boundary.
///
/// # Preconditions
/// The edge has no finite sharpness left: the mesh is refined far enough for the cells that use it.
pub(crate) fn is_sharp<P>(mesh: &Mesh<P>, edge: u32) -> bool {
    match mesh.edge_sharpness(edge as usize) {
        Sharpness::Smooth => false,
        Sharpness::Crease => true,
        Sharpness::Semi(s) => panic!("an edge with the sharpness {s} left is no edge of a regular cell"),
    }
}

/// The net of a regular cell: the 16 points of the uniform bicubic B-spline whose pieces the cell is, with the phantom
/// points beyond sharp sides.
///
/// The points of the cell are its corners. The sides of the cell that are not sharp lead to the neighbours, which give
/// the points beyond; a sharp side gives the reflection 2 P₀ − P₁ of the row beyond it. The points at the four
/// diagonal corners come from the diagonal neighbours, or, where one of the two sides they touch is sharp, from the
/// reflection of the row or the column already known, so that a phantom corner beyond two sharp sides is
/// 4 P₀₀ − 2 P₁₀ − 2 P₀₁ + P₁₁.
///
/// # Parameters
/// - `mesh`: the mesh the cell lies in.
/// - `cell`: the cell, with the chart the net is read in.
///
/// # Preconditions
/// The four corners of the cell are regular vertices, and its sides have no finite sharpness left: then every
/// neighbour the net needs exists. A bug otherwise.
///
/// # Cost
/// 8 neighbours crossed, O(1), no allocation.
pub(crate) fn regular_net<P>(mesh: &Mesh<P>, cell: Quad) -> Net {
    let at = |net: &Net, r: i32, s: i32| net[(r + 1) as usize][(s + 1) as usize];
    let blank = Combo::point(0);
    let mut net: Net = [[blank; NET_SIZE]; NET_SIZE];
    let put = |net: &mut Net, r: i32, s: i32, point: Combo| net[(r + 1) as usize][(s + 1) as usize] = point;
    let need = |quad: Option<Quad>| quad.expect("a regular cell has the neighbours its net needs");
    let sharp = |side: Side| is_sharp(mesh, cell.edge(mesh, side));

    let own = cell.corners(mesh);
    for (r, s, vertex) in [(0, 0, own[0]), (1, 0, own[1]), (1, 1, own[2]), (0, 1, own[3])] {
        put(&mut net, r, s, Combo::point(vertex));
    }

    // The columns beyond the right and the left side, in the rows of the cell.
    let (right, left) = (sharp(Side::Right), sharp(Side::Left));
    let right_quad = (!right).then(|| need(cell.across(mesh, Side::Right)));
    let left_quad = (!left).then(|| need(cell.across(mesh, Side::Left)));
    for s in 0..=1 {
        let (a, b) = (at(&net, 1, s), at(&net, 0, s));
        let beyond = match right_quad {
            Some(quad) => Combo::point(quad.corners(mesh)[if s == 0 { 1 } else { 2 }]),
            None => Combo::reflection(&a, &b),
        };
        put(&mut net, 2, s, beyond);
        let beyond = match left_quad {
            Some(quad) => Combo::point(quad.corners(mesh)[if s == 0 { 0 } else { 3 }]),
            None => Combo::reflection(&b, &a),
        };
        put(&mut net, -1, s, beyond);
    }

    // The rows beyond the top and the bottom side, in the columns of the cell.
    let (top, bottom) = (sharp(Side::Top), sharp(Side::Bottom));
    let top_quad = (!top).then(|| need(cell.across(mesh, Side::Top)));
    let bottom_quad = (!bottom).then(|| need(cell.across(mesh, Side::Bottom)));
    for r in 0..=1 {
        let (a, b) = (at(&net, r, 1), at(&net, r, 0));
        let beyond = match top_quad {
            Some(quad) => Combo::point(quad.corners(mesh)[if r == 0 { 3 } else { 2 }]),
            None => Combo::reflection(&a, &b),
        };
        put(&mut net, r, 2, beyond);
        let beyond = match bottom_quad {
            Some(quad) => Combo::point(quad.corners(mesh)[if r == 0 { 0 } else { 1 }]),
            None => Combo::reflection(&b, &a),
        };
        put(&mut net, r, -1, beyond);
    }

    // The four diagonal corners: from the sides that are sharp, else from the diagonal neighbour.
    for (r, s) in [(-1, -1), (2, -1), (2, 2), (-1, 2)] {
        let horizontal = if r == -1 { left } else { right };
        let vertical = if s == -1 { bottom } else { top };
        let (column_near, column_far) = if r == -1 { (0, 1) } else { (1, 0) };
        let (row_near, row_far) = if s == -1 { (0, 1) } else { (1, 0) };
        let corner = if horizontal {
            Combo::reflection(&at(&net, column_near, s), &at(&net, column_far, s))
        } else if vertical {
            Combo::reflection(&at(&net, r, row_near), &at(&net, r, row_far))
        } else {
            // Across the horizontal neighbour and then across its top or bottom side, which is not sharp at a regular
            // corner.
            let (neighbour, side, place) = match (r, s) {
                (-1, -1) => (left_quad, Side::Bottom, 0),
                (2, -1) => (right_quad, Side::Bottom, 1),
                (2, 2) => (right_quad, Side::Top, 2),
                _ => (left_quad, Side::Top, 3),
            };
            let diagonal = need(need(neighbour).across(mesh, side));
            Combo::point(diagonal.corners(mesh)[place])
        };
        put(&mut net, r, s, corner);
    }
    net
}

/// The cells of a fan around the vertex `centre`, the first of them given, in the order around the vertex.
///
/// Cell i+1 is the quad across the left side of cell i, which both have the vertex at its origin. A closed fan comes
/// back to the first cell after `count` cells; an open one ends at a sharp or boundary edge.
///
/// # Parameters
/// - `mesh`: the mesh.
/// - `first`: the first cell, with the centre as its origin.
/// - `count`: the number of cells of the fan.
///
/// # Preconditions
/// The mesh has `count` consecutive faces around the origin of `first`, entered from the side of the first cell's
/// bottom edge; a bug otherwise.
pub(crate) fn fan_cells<P>(mesh: &Mesh<P>, first: Quad, count: usize) -> Vec<Quad> {
    let centre = first.corners(mesh)[0];
    let mut cells = Vec::with_capacity(count);
    let mut cell = first;
    for k in 0..count {
        cells.push(cell);
        if k + 1 < count {
            let across = cell.across(mesh, Side::Left).expect(
                "a fan of the stated number of cells has the cell across the left side of every cell but the last",
            );
            let corner = mesh
                .face_vertices(across.face as usize)
                .iter()
                .position(|&v| v == centre)
                .expect("the next cell of a fan has the centre as a corner");
            cell = Quad::new(across.face as usize, corner);
        }
    }
    cells
}

/// The points around the centre of a fan, in the order [`FanPoints`](crate::FanPoints) has them: the centre, a point of
/// the mesh, and the others as points of the mesh or, beyond a sharp outer side of a cell, as phantom points.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FanIds {
    /// The centre V.
    pub(crate) vertex: u32,
    /// The end of every spoke and the point beyond it.
    pub(crate) spokes: Vec<[Combo; 2]>,
    /// The four points (1, 1), (2, 1), (1, 2) and (2, 2) of every cell.
    pub(crate) cells: Vec<[Combo; 4]>,
}

/// The points of a fan whose cells are given, around the origin of the first cell.
///
/// The two outer sides of a cell, those that do not touch the centre, lead to the neighbours across them, which give the
/// points beyond. Where an outer side is sharp, which it is for the cells around the face point of a face that lies at a
/// crease or the boundary of the cage, the points beyond are the phantom points 2 P₁ − P₀, as for the net of a regular
/// cell.
///
/// # Parameters
/// - `mesh`: the mesh.
/// - `cells`: the cells in the order around the centre ([`fan_cells`]).
/// - `spokes`: the number of different spokes of the fan, k for a closed fan and k + 1 for an open one; in a fan that
///   lies around a closed ring with a corner the last spoke is the first once more.
///
/// # Preconditions
/// The neighbours across the outer sides that are not sharp exist: the corners other than the centre are regular. A bug
/// otherwise.
///
/// # Cost
/// O(k), 4 neighbours crossed per cell.
pub(crate) fn fan_ids<P>(mesh: &Mesh<P>, cells: &[Quad], spokes: usize) -> FanIds {
    let need = |quad: Option<Quad>| quad.expect("the corners of a cap cell other than its centre are regular");
    let mut ids = FanIds {
        vertex: cells[0].corners(mesh)[0],
        spokes: vec![[Combo::point(0); 2]; spokes],
        cells: Vec::with_capacity(cells.len()),
    };
    for (i, &cell) in cells.iter().enumerate() {
        let c = cell.corners(mesh);
        let [centre, first, diagonal, next] = c.map(Combo::point);
        let (right_sharp, top_sharp) = (
            is_sharp(mesh, cell.edge(mesh, Side::Right)),
            is_sharp(mesh, cell.edge(mesh, Side::Top)),
        );
        let right = (!right_sharp).then(|| need(cell.across(mesh, Side::Right)));
        let top = (!top_sharp).then(|| need(cell.across(mesh, Side::Top)));
        // The points at (2, 0), (2, 1), (1, 2) and (0, 2) of the chart of the cell.
        let (second, p21) = match right {
            Some(quad) => {
                let beyond = quad.corners(mesh);
                (Combo::point(beyond[1]), Combo::point(beyond[2]))
            }
            None => (Combo::reflection(&first, &centre), Combo::reflection(&diagonal, &next)),
        };
        let (p12, next_second) = match top {
            Some(quad) => {
                let beyond = quad.corners(mesh);
                (Combo::point(beyond[2]), Combo::point(beyond[3]))
            }
            None => (Combo::reflection(&diagonal, &first), Combo::reflection(&next, &centre)),
        };
        let p22 = if right_sharp {
            Combo::reflection(&p12, &next_second)
        } else if top_sharp {
            Combo::reflection(&p21, &second)
        } else {
            let across = need(need(right).across(mesh, Side::Top));
            Combo::point(across.corners(mesh)[2])
        };
        ids.spokes[i] = [first, second];
        ids.cells.push([diagonal, p21, p12, p22]);
        if i + 1 == cells.len() && spokes > cells.len() {
            ids.spokes[i + 1] = [next, next_second];
        }
    }
    ids
}
