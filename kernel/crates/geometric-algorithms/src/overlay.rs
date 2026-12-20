//! Triangle meshes in the plane laid over each other: the pieces into which the triangles of one mesh, the base
//! ([`OverlayBase`]), cut what lies over them, the triangles of another mesh, the cover ([`OverlayBase::overlay`]), or a
//! region bounded by polygons ([`OverlayBase::within`]). Every piece lies within one triangle of the base, and every
//! corner of a piece is given by that triangle and its weights at the corners of it, so that whoever holds more per
//! corner of the base (a point in space, a point at another stage) interpolates it within that triangle: the pieces lie
//! on the triangles of the base wherever the base is carried.
//!
//! **Pieces.** A piece is the part of a triangle of a cover within a triangle of the base, clipped against the three
//! sides of the base triangle (Sutherland–Hodgman; the intersection of two triangles is convex) and split into a fan.
//! Which side of a side a corner lies on is decided exactly ([`orient`]), and where a side of the piece crosses a side
//! of the base triangle the share along it comes from the same exact orientations ([`crossing_share`]); a corner on
//! the side is kept, so that a cover triangle that only touches a base triangle leaves at most a piece without area. A
//! base triangle without area holds nothing.
//!
//! **Regions.** A triangle of the base that no side of the polygons touches lies wholly inside the region or wholly
//! outside, and so do all that hang together with it through sides of such triangles: one of them tells for all, and
//! each inside is one piece, the triangle itself. A triangle the boundary touches is cut by the sides that touch it and
//! by nothing else: they and its corners are triangulated (constrained Delaunay, the sides kept as sides), and every
//! triangle of that triangulation that overlaps it is a cover triangle, its piece taken where the region lies on it.
//! That is told by the sides themselves, since the region lies on their left: a triangle of the triangulation with such
//! a side on the base triangle lies on the side's left or right, and one beside it across a side that is none of the
//! boundary's, both meeting on the base triangle, lies where it lies. Every decision is taken on the points given, by
//! the exact orientation; only the corners of the clipped pieces are computed. So a region has one piece per triangle of
//! the base in it, and in a triangle its boundary touches a number bounded by the sides that touch that triangle.
//!
//! **Cost** for b triangles of the base: a box tree over them and their neighbours, O(b log b), once. An overlay with c
//! triangles of a cover: per triangle of the cover a query of the tree, and per triangle of the base its box meets a clip
//! of O(1), and with each piece of p corners p corners and p − 2 triangles. A region with s sides: per side a query of
//! the tree, O(b) for the triangles untouched with O(s) per set of them that hangs together, and per triangle touched by
//! k sides a triangulation of k + 3 points and a few more, O(k log k) with its allocations, and a clip per triangle of it
//! that overlaps the base triangle, O(k) of them.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::ops::{Add, Mul};

use pm_numerics::{Box2, Box3, BoxTree, Vec2, compare_exact, crossing_share, orient};

use crate::{Polygon, Side, Triangulation, TriangulationError};

/// A corner of the overlay: a point within a triangle of the base.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverlayCorner {
    /// The triangle of the base: the k-th, whose corners are the indices 3k to 3k + 2 of the triangles of the base.
    pub triangle: u32,
    /// Its weights at the three corners of that triangle, in their order; they sum to 1 and lie in [0, 1] up to
    /// rounding.
    pub weights: [f64; 3],
}

/// What lies over the triangles of a base, in pieces (module doc).
///
/// Invariant: every index of `triangles` is below the number of corners; the three corners of a triangle lie in the
/// same triangle of the base. Established by [`OverlayBase::overlay`] and [`OverlayBase::within`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    /// The corners of the pieces; a corner is listed once per piece it bounds.
    pub corners: Vec<OverlayCorner>,
    /// Indices into the corners, three per triangle, each turning the way the triangle of the cover it lies in turns,
    /// the triangles of a region counterclockwise.
    pub triangles: Vec<u32>,
}

impl OverlayCorner {
    /// What `values` holds at the corners of the base whose triangles are `triangles`, interpolated at this corner
    /// within its triangle: its point in the plane of the base for the corners of the base, its point in space for
    /// their points in space.
    ///
    /// # Preconditions
    /// `triangles` are the triangles of the base of the overlay this corner belongs to; `values` has one value per
    /// corner of the base.
    ///
    /// # Cost
    /// O(1).
    pub fn interpolated<T>(&self, values: &[T], triangles: &[u32]) -> T
    where
        T: Copy + Add<Output = T> + Mul<f64, Output = T>,
    {
        let at = 3 * self.triangle as usize;
        let value = |i: usize| values[triangles[at + i] as usize] * self.weights[i];
        value(0) + value(1) + value(2)
    }
}

impl Overlay {
    /// [`OverlayCorner::interpolated`] at every corner.
    ///
    /// # Preconditions
    /// As there.
    ///
    /// # Cost
    /// O(corners); the values are allocated.
    pub fn interpolated<T>(&self, values: &[T], triangles: &[u32]) -> Vec<T>
    where
        T: Copy + Add<Output = T> + Mul<f64, Output = T>,
    {
        self.corners
            .iter()
            .map(|corner| corner.interpolated(values, triangles))
            .collect()
    }
}

/// The triangles of a mesh in the plane, prepared for what is laid over them (module doc).
///
/// Invariant: per triangle its corners, the way it turns (`Equal` without area) and per side, from corner i to the next,
/// a triangle with the same side the other way round, if one has it; `tree` holds the boxes of the triangles in their
/// order. Established by [`OverlayBase::new`].
///
/// # Cost
/// About 200 bytes per triangle.
#[derive(Clone, Debug)]
pub struct OverlayBase {
    corners: Vec<[Vec2; 3]>,
    turning: Vec<Ordering>,
    beside: Vec<[Option<u32>; 3]>,
    tree: BoxTree,
}

impl OverlayBase {
    /// The base of the triangles `triangles`, three indices each into the corners `points`.
    ///
    /// # Preconditions
    /// Every index is below the number of corners; the corners are finite.
    ///
    /// # Cost
    /// O(b log b) for b triangles.
    pub fn new(points: &[Vec2], triangles: &[u32]) -> OverlayBase {
        let triangles = triangles.as_chunks::<3>().0;
        let corners: Vec<[Vec2; 3]> = triangles.iter().map(|t| t.map(|i| points[i as usize])).collect();
        let sides = |t: &[u32; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
        let with_side: BTreeMap<(u32, u32), u32> = (0u32..)
            .zip(triangles)
            .flat_map(|(k, t)| sides(t).map(|side| (side, k)))
            .collect();
        OverlayBase {
            turning: corners.iter().map(|&[a, b, c]| orient(a, b, c)).collect(),
            beside: triangles
                .iter()
                .map(|t| sides(t).map(|(a, b)| with_side.get(&(b, a)).copied()))
                .collect(),
            tree: BoxTree::new(corners.iter().map(|t| box_of(t)).collect()),
            corners,
        }
    }

    /// The overlay of the triangles `cover_triangles` over the corners `cover` with this base (module doc).
    ///
    /// # Preconditions
    /// Every index of the triangles is below the number of corners; the corners are finite.
    ///
    /// # Cost
    /// See the module.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::OverlayBase;
    /// use pm_numerics::Vec2;
    ///
    /// // The unit square as two triangles, under a triangle over its lower left half and beyond.
    /// let square = [Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
    /// let cover = [Vec2::new(-1.0, -1.0), Vec2::new(2.0, -1.0), Vec2::new(-1.0, 2.0)];
    /// let overlay = OverlayBase::new(&square, &[0, 1, 2, 0, 2, 3]).overlay(&cover, &[0, 1, 2]);
    /// // The square below its diagonal from (1, 0) to (0, 1): a piece in each of its triangles.
    /// let points = overlay.interpolated(&square, &[0, 1, 2, 0, 2, 3]);
    /// let area: f64 = overlay
    ///     .triangles
    ///     .chunks(3)
    ///     .map(|t| {
    ///         let [a, b, c] = [0, 1, 2].map(|i| points[t[i] as usize]);
    ///         (b - a).cross(c - a) / 2.0
    ///     })
    ///     .sum();
    /// assert!((area - 0.5).abs() < 1e-12);
    /// ```
    pub fn overlay(&self, cover: &[Vec2], cover_triangles: &[u32]) -> Overlay {
        let mut overlay = Overlay::default();
        let mut clip = Clip::default();
        for t in cover_triangles.as_chunks::<3>().0 {
            let triangle = t.map(|i| cover[i as usize]);
            for b in self.tree.query(&box_of(&triangle)) {
                self.add_piece(b, &triangle, &mut clip, &mut overlay);
            }
        }
        overlay
    }

    /// The part of this base within the region the polygons `polygons` bound (module doc): every triangle no side of a
    /// polygon touches whole, the others cut. The pieces come in the order of the triangles of the base, each turning
    /// counterclockwise.
    ///
    /// # Preconditions
    /// The corners of the polygons are finite; the region lies left of every side, so that its winding number is 1
    /// inside it and 0 outside (outer polygons counterclockwise, holes clockwise, none overlapping another).
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] where two sides of the polygons that touch one triangle of the base cross.
    ///
    /// # Cost
    /// See the module.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::{OverlayBase, Polygon};
    /// use pm_numerics::Vec2;
    ///
    /// // Two triangles apart, and a square around the first that the second lies outside of: the first, whole.
    /// let points = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (5.0, 0.0), (6.0, 0.0), (5.0, 1.0)].map(|(x, y)| Vec2::new(x, y));
    /// let square = [(-1.0, -1.0), (3.0, -1.0), (3.0, 3.0), (-1.0, 3.0)].map(|(x, y)| Vec2::new(x, y));
    /// let square = Polygon::closed(square.to_vec(), false);
    /// let within = OverlayBase::new(&points, &[0, 1, 2, 3, 4, 5]).within(&[square]).expect("simple");
    /// assert_eq!(within.triangles, [0, 1, 2]);
    /// assert!(within.corners.iter().all(|corner| corner.triangle == 0));
    /// ```
    pub fn within(&self, polygons: &[Polygon]) -> Result<Overlay, TriangulationError> {
        let sides: Vec<[Vec2; 2]> = polygons
            .iter()
            .flat_map(|p| (0..p.points.len()).map(|k| [p.points[k], p.points[(k + 1) % p.points.len()]]))
            .collect();
        // Every side with each triangle of the base it touches, in the order of the triangles.
        let mut touching: Vec<(usize, usize)> = Vec::new();
        let mut near = Vec::new();
        for (s, side) in sides.iter().enumerate() {
            self.tree.query_into(&box_of(side), &mut near);
            touching.extend(
                near.iter()
                    .filter(|&&t| touches(&self.corners[t], side[0], side[1]))
                    .map(|&t| (t, s)),
            );
        }
        touching.sort_unstable();
        let mut touched = vec![false; self.corners.len()];
        for &(t, _) in &touching {
            touched[t] = true;
        }
        let whole = self.untouched_within(&touched, polygons);
        let mut overlay = Overlay::default();
        let mut clip = Clip::default();
        let mut cuts = touching.chunk_by(|a, b| a.0 == b.0);
        let mut cutting = Vec::new();
        for t in 0..self.corners.len() {
            if whole[t] {
                let order = if self.turning[t] == Ordering::Greater {
                    [0, 1, 2]
                } else {
                    [0, 2, 1]
                };
                let first = overlay.corners.len() as u32;
                overlay.corners.extend(order.map(|i| OverlayCorner {
                    triangle: t as u32,
                    weights: [0, 1, 2].map(|k| if k == i { 1.0 } else { 0.0 }),
                }));
                overlay.triangles.extend([first, first + 1, first + 2]);
            } else if touched[t] {
                let cut = cuts
                    .next()
                    .expect("the sides touching the triangles come in the order of the triangles");
                cutting.clear();
                cutting.extend(cut.iter().map(|&(_, s)| sides[s]));
                self.add_cut(t, &cutting, &mut clip, &mut overlay)?;
            }
        }
        Ok(overlay)
    }

    /// Per triangle whether it has an area, no side of `polygons` touches it (`touched`) and it lies inside an odd number
    /// of them: told by one triangle for all that hang together with it through the sides of such triangles.
    fn untouched_within(&self, touched: &[bool], polygons: &[Polygon]) -> Vec<bool> {
        let mut within = vec![false; self.corners.len()];
        let mut open: Vec<bool> = touched
            .iter()
            .zip(&self.turning)
            .map(|(&touched, &turning)| !touched && turning != Ordering::Equal)
            .collect();
        let mut pending = Vec::new();
        for start in 0..self.corners.len() {
            if !std::mem::take(&mut open[start]) {
                continue;
            }
            let turns: i32 = polygons.iter().map(|p| p.winding(self.corners[start][0])).sum();
            let inside = turns % 2 != 0;
            pending.push(start);
            while let Some(t) = pending.pop() {
                within[t] = inside;
                for beside in self.beside[t].into_iter().flatten() {
                    if std::mem::take(&mut open[beside as usize]) {
                        pending.push(beside as usize);
                    }
                }
            }
        }
        within
    }

    /// Adds the part of triangle `t` of this base within the region whose sides that touch it are `near` to `overlay`
    /// (module doc): of the triangulation of its corners and these sides, every triangle that overlaps it and lies in
    /// the region, clipped to it.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] where two of the sides cross.
    ///
    /// # Cost
    /// See the module.
    fn add_cut(
        &self,
        t: usize,
        near: &[[Vec2; 2]],
        clip: &mut Clip,
        overlay: &mut Overlay,
    ) -> Result<(), TriangulationError> {
        let (corners, turning) = (self.corners[t], self.turning[t]);
        if turning == Ordering::Equal {
            return Ok(());
        }
        let local = match Triangulation::new(&cut_polygons(&corners, near)) {
            Ok(local) => local,
            Err(TriangulationError::Crossing) => return Err(TriangulationError::Crossing),
            Err(TriangulationError::Open) => {
                unreachable!("the box about a triangle bounds a region, and a side or a corner in it bounds nothing")
            }
        };
        let points = |l: u32| local.corners(l).map(|v| local.point(v));
        let slots = local.triangles().max().map_or(0, |l| l as usize + 1);
        let mut meets = vec![Meeting::Apart; slots];
        for l in local.triangles() {
            meets[l as usize] = meeting(&corners, turning, &points(l), Ordering::Greater);
        }
        // Whether a triangle of the triangulation that meets the base triangle lies in the region: told by a side of
        // the boundary on the base triangle, and handed on across the other sides on it.
        let mut inside: Vec<Option<bool>> = vec![None; slots];
        let mut pending = Vec::new();
        let on_the_base = |l: u32, i: usize| {
            let (x, y) = Triangulation::side_ends(local.corners(l), i);
            let (p, q) = (local.point(x), local.point(y));
            touches(&corners, p, q).then_some((p, q))
        };
        for l in local.triangles() {
            if meets[l as usize] == Meeting::Apart {
                continue;
            }
            for i in 0..3 {
                if local.side(l, i) == Side::Interior {
                    continue;
                }
                let Some((p, q)) = on_the_base(l, i) else {
                    continue;
                };
                // The triangle lies left of p → q, as every triangle of the triangulation turns counterclockwise.
                settle(&mut inside[l as usize], left_of_region(near, p, q), &mut pending, l);
            }
        }
        while let Some(l) = pending.pop() {
            let here = inside[l as usize];
            for i in 0..3 {
                if local.side(l, i) != Side::Interior || on_the_base(l, i).is_none() {
                    continue;
                }
                let Some((m, _)) = local.across(l, i) else {
                    continue;
                };
                if meets[m as usize] != Meeting::Apart {
                    settle(
                        &mut inside[m as usize],
                        here.expect("a pending triangle is settled"),
                        &mut pending,
                        m,
                    );
                }
            }
        }
        for l in local.triangles() {
            if meets[l as usize] == Meeting::Overlapping
                && inside[l as usize].expect(
                    "every triangle of the triangulation that overlaps the base triangle is reached from a side of the \
                     boundary on it, through sides on it",
                )
            {
                self.add_piece(t, &points(l), clip, overlay);
            }
        }
        Ok(())
    }

    /// Adds the part of `triangle`, a triangle of a cover, within triangle `b` of this base to `overlay`, if any.
    ///
    /// # Cost
    /// O(1); no allocation but those of `overlay` and, once, of `clip`.
    fn add_piece(&self, b: usize, triangle: &[Vec2; 3], clip: &mut Clip, overlay: &mut Overlay) {
        let (corners, turning) = (self.corners[b], self.turning[b]);
        if turning == Ordering::Equal {
            return;
        }
        let Clip { piece, scratch } = clip;
        piece.clear();
        piece.extend_from_slice(triangle);
        for i in 0..3 {
            let (p, q) = (corners[i], corners[(i + 1) % 3]);
            // The inside of the triangle of the base lies left of its sides where it turns counterclockwise.
            let (p, q) = if turning == Ordering::Greater { (p, q) } else { (q, p) };
            clipped(piece, p, q, scratch);
            std::mem::swap(piece, scratch);
        }
        if piece.len() < 3 {
            return;
        }
        let first = overlay.corners.len() as u32;
        overlay.corners.extend(piece.iter().map(|&x| OverlayCorner {
            triangle: b as u32,
            weights: weights(&corners, x),
        }));
        for k in 1..piece.len() as u32 - 1 {
            overlay.triangles.extend([first, first + k, first + k + 1]);
        }
    }
}

/// How two triangles with area meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Meeting {
    /// They share no point.
    Apart,
    /// They share points of their rims only.
    Touching,
    /// Their insides share a point.
    Overlapping,
}

/// How the triangles `a` and `b`, which have area and turn as `turning_a` and `turning_b` say, meet: apart where all of
/// one lies beyond the line of a side of the other, on its outer side; touching where all of one lies there or on that
/// line; overlapping otherwise. Two convex polygons whose insides, or the polygons themselves, do not meet have a line
/// between them through a side of one of them, so that these six lines decide; exact.
fn meeting(a: &[Vec2; 3], turning_a: Ordering, b: &[Vec2; 3], turning_b: Ordering) -> Meeting {
    let mut overlapping = true;
    for (sides, turning, other) in [(a, turning_a, b), (b, turning_b, a)] {
        for i in 0..3 {
            let beside = other.map(|x| orient(sides[i], sides[(i + 1) % 3], x));
            if beside.iter().all(|&side| side == turning.reverse()) {
                return Meeting::Apart;
            }
            if beside.iter().all(|&side| side != turning) {
                overlapping = false;
            }
        }
    }
    if overlapping {
        Meeting::Overlapping
    } else {
        Meeting::Touching
    }
}

/// The polygons whose triangulation cuts the triangle `corners` by the sides `near` of a region (module doc): a box
/// around all of them as the region, which every point lies strictly inside; each corner as a polygon of one point;
/// and each side as a polygon of its two ends, whose two sides run either way between them, so that the side is a side
/// of the triangulation and bounds nothing of the box.
fn cut_polygons(corners: &[Vec2; 3], near: &[[Vec2; 2]]) -> Vec<Polygon> {
    let bounds = Box2::from_points(corners.iter().chain(near.iter().flatten()).copied());
    let margin = Vec2::new(bounds.diagonal(), bounds.diagonal());
    let (lo, hi) = (bounds.min - margin, bounds.max + margin);
    let polygon = |points: Vec<Vec2>| Polygon::closed(points, false);
    let mut polygons = Vec::with_capacity(1 + corners.len() + near.len());
    polygons.push(polygon(vec![lo, Vec2::new(hi.x, lo.y), hi, Vec2::new(lo.x, hi.y)]));
    polygons.extend(corners.iter().map(|&c| polygon(vec![c])));
    polygons.extend(near.iter().map(|side| polygon(side.to_vec())));
    polygons
}

/// True if the region whose sides are `near` lies left of the way from `p` to `q`, a side of a triangulation along one
/// of them: if that side runs the same way. The four points lie on one line, so that the sign of the dot product of
/// their differences is exact.
///
/// # Preconditions
/// p and q lie on one of the sides.
fn left_of_region(near: &[[Vec2; 2]], p: Vec2, q: Vec2) -> bool {
    let on = |[a, b]: [Vec2; 2], x: Vec2| orient(a, b, x) == Ordering::Equal && Box2::from_points([a, b]).contains(x);
    let &[a, b] = near
        .iter()
        .find(|&&side| on(side, p) && on(side, q))
        .expect("a side of the triangulation that is a side of the boundary lies along one of the sides");
    compare_exact(
        (q - p).dot(b - a),
        0.0,
        "the dot product of differences of exactly collinear points, whose sign rounding keeps",
    ) == Ordering::Greater
}

/// Settles `state`, the side of the region a triangle `l` lies on, as `inside`, and has it handed on (`pending`) if it
/// was open.
///
/// # Preconditions
/// A settled state is `inside`: the polygons bound the region on their left.
fn settle(state: &mut Option<bool>, inside: bool, pending: &mut Vec<u32>, l: u32) {
    match *state {
        None => {
            *state = Some(inside);
            pending.push(l);
        }
        Some(settled) => assert_eq!(
            settled, inside,
            "a triangle lies on one side of the region, as the polygons bound it on their left"
        ),
    }
}

/// The room a clip works in, kept from one to the next.
#[derive(Default)]
struct Clip {
    piece: Vec<Vec2>,
    scratch: Vec<Vec2>,
}

/// The box of points of the plane, in the plane z = 0.
fn box_of(points: &[Vec2]) -> Box3 {
    Box3::from_points(points.iter().map(|p| p.with_z(0.0)))
}

/// True if the segment from `a` to `b` touches the triangle `corners`, its sides and corners included: unless the
/// triangle lies on one side of the line of the segment, or the segment beyond one side of the triangle, one of which
/// parts them wherever they are apart. Exact for a triangle with an area; always true for one without.
fn touches(corners: &[Vec2; 3], a: Vec2, b: Vec2) -> bool {
    let turning = orient(corners[0], corners[1], corners[2]);
    if turning == Ordering::Equal {
        return true;
    }
    let beside = corners.map(|c| orient(a, b, c));
    if beside[0] != Ordering::Equal && beside.iter().all(|&side| side == beside[0]) {
        return false;
    }
    !(0..3).any(|i| {
        let (p, q) = (corners[i], corners[(i + 1) % 3]);
        [a, b].iter().all(|&x| orient(p, q, x) == turning.reverse())
    })
}

/// The part of the convex polygon `polygon` left of the line from `p` to `q`, the line included, into `kept`.
fn clipped(polygon: &[Vec2], p: Vec2, q: Vec2, kept: &mut Vec<Vec2>) {
    kept.clear();
    let side = |x: Vec2| orient(p, q, x);
    for k in 0..polygon.len() {
        let (a, b) = (polygon[k], polygon[(k + 1) % polygon.len()]);
        let (sa, sb) = (side(a), side(b));
        if sa != Ordering::Less {
            kept.push(a);
        }
        if matches!(
            (sa, sb),
            (Ordering::Less, Ordering::Greater) | (Ordering::Greater, Ordering::Less)
        ) {
            kept.push(a + (b - a) * crossing_share(p, q, a, b));
        }
    }
}

/// The weights of `x` at the corners of the triangle `corners`, which has area.
fn weights(corners: &[Vec2; 3], x: Vec2) -> [f64; 3] {
    let [a, b, c] = *corners;
    let area = (b - a).cross(c - a);
    let wa = (b - x).cross(c - x) / area;
    let wb = (c - x).cross(a - x) / area;
    [wa, wb, 1.0 - wa - wb]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The overlay of a base and a cover, each its corners and its triangles.
    fn overlay(base: &[Vec2], base_triangles: &[u32], cover: &[Vec2], cover_triangles: &[u32]) -> Overlay {
        OverlayBase::new(base, base_triangles).overlay(cover, cover_triangles)
    }

    /// A grid of `n` × `n` squares over [0, size]², each split into two counterclockwise triangles.
    fn grid(n: u32, size: f64) -> (Vec<Vec2>, Vec<u32>) {
        let step = size / f64::from(n);
        let points = (0..=n)
            .flat_map(|j| (0..=n).map(move |i| Vec2::new(f64::from(i) * step, f64::from(j) * step)))
            .collect();
        let at = |i: u32, j: u32| j * (n + 1) + i;
        let triangles = (0..n)
            .flat_map(|j| (0..n).map(move |i| (i, j)))
            .flat_map(|(i, j)| {
                [
                    at(i, j),
                    at(i + 1, j),
                    at(i + 1, j + 1),
                    at(i, j),
                    at(i + 1, j + 1),
                    at(i, j + 1),
                ]
            })
            .collect();
        (points, triangles)
    }

    /// The signed areas of the triangles of the overlay, at its points over the base.
    fn areas(overlay: &Overlay, base: &[Vec2], base_triangles: &[u32]) -> Vec<f64> {
        let points = overlay.interpolated(base, base_triangles);
        overlay
            .triangles
            .chunks(3)
            .map(|t| {
                let [a, b, c] = [0, 1, 2].map(|i| points[t[i] as usize]);
                (b - a).cross(c - a) / 2.0
            })
            .collect()
    }

    /// Every corner lies within its triangle of the base, its weights summing to one.
    fn assert_within(overlay: &Overlay) {
        for corner in &overlay.corners {
            let sum: f64 = corner.weights.iter().sum();
            assert!((sum - 1.0).abs() < 1e-12, "{corner:?}");
            assert!(
                corner.weights.iter().all(|&w| w > -1e-12 && w < 1.0 + 1e-12),
                "{corner:?}"
            );
        }
        for t in overlay.triangles.chunks(3) {
            let triangle = overlay.corners[t[0] as usize].triangle;
            assert!(t.iter().all(|&c| overlay.corners[c as usize].triangle == triangle));
        }
    }

    #[test]
    fn a_cover_over_a_grid_is_cut_into_pieces_whose_area_is_that_of_the_part_over_the_grid() {
        // A triangle reaching beyond the grid on two sides: the part over the grid is the grid's square less the
        // corner beyond the line x + y = 1.5 · size, an area of size² − (size / 2)² / 2.
        let size = 4.0;
        let (base, base_triangles) = grid(5, size);
        let reach = 1.5 * size + 1.0;
        let cover = [Vec2::new(-1.0, -1.0), Vec2::new(reach, -1.0), Vec2::new(-1.0, reach)];
        let overlay = overlay(&base, &base_triangles, &cover, &[0, 1, 2]);
        assert_within(&overlay);
        let areas = areas(&overlay, &base, &base_triangles);
        assert!(areas.iter().all(|&a| a > -1e-12), "{areas:?}");
        let expected = size * size - (size / 2.0) * (size / 2.0) / 2.0;
        assert!(
            (areas.iter().sum::<f64>() - expected).abs() < 1e-9,
            "{}",
            areas.iter().sum::<f64>()
        );
        // Every point of the overlay lies over the grid and below the line.
        for p in overlay.interpolated(&base, &base_triangles) {
            assert!(
                p.x > -1e-9 && p.y > -1e-9 && p.x < size + 1e-9 && p.y < size + 1e-9,
                "{p:?}"
            );
            assert!(p.x + p.y < 1.5 * size + 1e-9, "{p:?}");
        }
    }

    #[test]
    fn a_cover_equal_to_the_base_gives_each_triangle_of_the_base_once() {
        // The cover is the base itself: each triangle meets itself and touches its neighbours, which leave no area.
        let (base, base_triangles) = grid(3, 1.0);
        let overlay = overlay(&base, &base_triangles, &base, &base_triangles);
        assert_within(&overlay);
        let areas = areas(&overlay, &base, &base_triangles);
        let with_area: Vec<f64> = areas.iter().copied().filter(|&a| a > 1e-12).collect();
        assert_eq!(with_area.len(), base_triangles.len() / 3);
        assert!(
            with_area.iter().all(|&a| (a - 1.0 / 18.0).abs() < 1e-12),
            "{with_area:?}"
        );
        assert!((areas.iter().sum::<f64>() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn the_pieces_turn_as_the_cover_whichever_way_the_base_turns() {
        // The grid turned clockwise (every triangle reversed) under a clockwise cover: the same pieces, clockwise.
        let (base, ccw) = grid(2, 2.0);
        let cw: Vec<u32> = ccw.chunks(3).flat_map(|t| [t[0], t[2], t[1]]).collect();
        let cover = [Vec2::new(0.5, 0.5), Vec2::new(0.5, 1.5), Vec2::new(1.5, 0.5)];
        let overlay = overlay(&base, &cw, &cover, &[0, 1, 2]);
        assert_within(&overlay);
        let areas = areas(&overlay, &base, &cw);
        assert!(areas.iter().all(|&a| a < 1e-12), "{areas:?}");
        assert!((areas.iter().sum::<f64>() + 0.5).abs() < 1e-12);
    }

    #[test]
    fn a_base_triangle_without_area_and_a_cover_apart_hold_nothing() {
        let base = [Vec2::ZERO, Vec2::new(1.0, 1.0), Vec2::new(2.0, 2.0)];
        let cover = [Vec2::ZERO, Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0)];
        assert_eq!(overlay(&base, &[0, 1, 2], &cover, &[0, 1, 2]), Overlay::default());
        let base = [Vec2::new(5.0, 5.0), Vec2::new(6.0, 5.0), Vec2::new(5.0, 6.0)];
        assert_eq!(overlay(&base, &[0, 1, 2], &cover, &[0, 1, 2]), Overlay::default());
    }

    #[test]
    fn values_at_the_corners_of_the_base_are_interpolated_within_its_triangles() {
        // The base carried into space by an affine map: a corner of the overlay carried by the same map is the value
        // interpolated from the carried corners, since the weights are affine.
        let (base, base_triangles) = grid(2, 2.0);
        let carry = |p: Vec2| pm_numerics::Vec3::new(2.0 * p.x + 1.0, p.y - p.x, 3.0 * p.y);
        let carried: Vec<pm_numerics::Vec3> = base.iter().map(|&p| carry(p)).collect();
        let cover = [Vec2::new(0.3, 0.2), Vec2::new(1.7, 0.4), Vec2::new(0.6, 1.9)];
        let overlay = overlay(&base, &base_triangles, &cover, &[0, 1, 2]);
        let flat = overlay.interpolated(&base, &base_triangles);
        let in_space = overlay.interpolated(&carried, &base_triangles);
        assert_eq!(flat.len(), overlay.corners.len());
        for (p, q) in flat.iter().zip(&in_space) {
            assert!((carry(*p) - *q).length() < 1e-12, "{p:?} {q:?}");
        }
        assert_eq!(overlay.corners[0].interpolated(&carried, &base_triangles), in_space[0]);
    }

    #[test]
    fn the_weights_of_a_corner_give_its_point_in_its_triangle() {
        let corners = [Vec2::new(1.0, 1.0), Vec2::new(4.0, 2.0), Vec2::new(2.0, 5.0)];
        let x = Vec2::new(2.2, 2.6);
        let w = weights(&corners, x);
        let back = corners[0] * w[0] + corners[1] * w[1] + corners[2] * w[2];
        assert!((back - x).length() < 1e-12, "{back:?}");
        let at_corner = weights(&corners, corners[1]);
        assert!(
            (at_corner[0]).abs() < 1e-15 && (at_corner[1] - 1.0).abs() < 1e-15,
            "{at_corner:?}"
        );
    }

    /// The polygon through `points`.
    fn polygon(points: &[(f64, f64)]) -> Polygon {
        Polygon::closed(points.iter().map(|&(x, y)| Vec2::new(x, y)).collect(), false)
    }

    /// A regular polygon of `n` corners about `center`, counterclockwise.
    fn ring(center: Vec2, radius: f64, n: usize) -> Polygon {
        let corners: Vec<(f64, f64)> = (0..n)
            .map(|k| {
                let (sin, cos) = pm_numerics::sin_cos(std::f64::consts::TAU * k as f64 / n as f64);
                (center.x + radius * cos, center.y + radius * sin)
            })
            .collect();
        polygon(&corners)
    }

    /// The polygon run the other way round.
    fn reversed(mut polygon: Polygon) -> Polygon {
        polygon.points.reverse();
        polygon
    }

    /// The overlay of the base with the triangulation of `polygons`: the general way to the part within them.
    fn general(base: &[Vec2], triangles: &[u32], polygons: &[Polygon]) -> Overlay {
        let cover = Triangulation::new(polygons).expect("simple polygons");
        let points: Vec<Vec2> = cover
            .triangles()
            .flat_map(|t| cover.corners(t).map(|v| cover.point(v)))
            .collect();
        let indices: Vec<u32> = (0..points.len() as u32).collect();
        overlay(base, triangles, &points, &indices)
    }

    /// Per triangle of the base the area of the pieces in it.
    fn area_per_triangle(overlay: &Overlay, base: &[Vec2], triangles: &[u32]) -> Vec<f64> {
        let mut sums = vec![0.0; triangles.len() / 3];
        for (t, area) in overlay.triangles.chunks(3).zip(areas(overlay, base, triangles)) {
            sums[overlay.corners[t[0] as usize].triangle as usize] += area;
        }
        sums
    }

    #[test]
    fn a_region_has_on_every_triangle_the_area_the_overlay_with_its_triangulation_has() {
        // A ring with a hole that holds an island, over grids turned both ways, and a region reaching beyond the grid.
        let middle = Vec2::new(2.1, 1.9);
        let nested = [
            ring(middle, 1.6, 48),
            reversed(ring(middle, 1.0, 31)),
            ring(middle, 0.4, 12),
        ];
        let beyond = [polygon(&[(1.3, -2.0), (9.0, 1.1), (2.2, 7.0)])];
        // Along the sides and through the corners of the triangles of the grid.
        let on_the_grid = [polygon(&[(1.0, 1.0), (3.0, 1.0), (3.0, 3.0), (2.0, 3.0), (1.0, 2.0)])];
        let (base, ccw) = grid(20, 4.0);
        let cw: Vec<u32> = ccw.chunks(3).flat_map(|t| [t[0], t[2], t[1]]).collect();
        for triangles in [&ccw, &cw] {
            for polygons in [&nested[..], &beyond, &on_the_grid] {
                let within = OverlayBase::new(&base, triangles)
                    .within(polygons)
                    .expect("simple polygons");
                assert_within(&within);
                assert!(areas(&within, &base, triangles).iter().all(|&a| a > -1e-12));
                let found = area_per_triangle(&within, &base, triangles);
                let expected = area_per_triangle(&general(&base, triangles, polygons), &base, triangles);
                for (t, (a, b)) in found.iter().zip(&expected).enumerate() {
                    assert!((a - b).abs() < 1e-12, "triangle {t}: {a} against {b}");
                }
            }
        }
    }

    #[test]
    fn a_region_has_one_piece_per_triangle_its_boundary_does_not_touch_however_fine_the_boundary_is() {
        let (base, triangles) = grid(40, 4.0);
        let prepared = OverlayBase::new(&base, &triangles);
        for corners in [24, 400] {
            let region = [ring(Vec2::new(2.0, 2.0), 1.5, corners)];
            let within = prepared.within(&region).expect("a simple polygon");
            let mut pieces = vec![0; triangles.len() / 3];
            for t in within.triangles.chunks(3) {
                pieces[within.corners[t[0] as usize].triangle as usize] += 1;
            }
            let side = |k: usize| (region[0].points[k], region[0].points[(k + 1) % corners]);
            for (t, &count) in pieces.iter().enumerate() {
                let untouched = !(0..corners).any(|k| touches(&prepared.corners[t], side(k).0, side(k).1));
                let inside = region[0].winding(prepared.corners[t][0]) != 0;
                if untouched {
                    assert_eq!(count, usize::from(inside), "triangle {t}");
                }
            }
        }
    }

    #[test]
    fn polygons_that_cross_bound_no_region() {
        let (base, triangles) = grid(2, 2.0);
        let crossing = polygon(&[(0.0, 0.0), (1.0, 1.0), (1.0, 0.0), (0.0, 1.0)]);
        assert_eq!(
            OverlayBase::new(&base, &triangles).within(&[crossing]),
            Err(TriangulationError::Crossing)
        );
        assert_eq!(OverlayBase::new(&base, &triangles).within(&[]), Ok(Overlay::default()));
    }

    /// The most pieces the cut of a triangle of the base by k sides of a region gives: the triangulation of its 3
    /// corners, the 2k ends of the sides and the 4 corners of the box around them, 2 (7 + 2k) − 6 triangles as the 4
    /// corners of the box bound its hull, each clipped to the triangle into a polygon of at most 6 corners, a fan of 4.
    fn most_pieces(k: usize) -> usize {
        4 * (2 * (7 + 2 * k) - 6)
    }

    /// A fan of triangles from the first corner of the regular polygon of `n` corners about `center`: a mesh of the
    /// polygon without a point inside it, as a planar Face has, every triangle with a side on the rim.
    fn fan(center: Vec2, radius: f64, n: usize) -> (Vec<Vec2>, Vec<u32>) {
        let points = ring(center, radius, n).points;
        let triangles = (1..n as u32 - 1).flat_map(|k| [0, k, k + 1]).collect();
        (points, triangles)
    }

    #[test]
    fn a_region_along_the_rim_of_a_fan_is_cut_by_the_sides_that_touch_each_triangle_alone() {
        // The fan of a polygon of 40 corners, and the region of the circle through them sampled at 57 other points with
        // two holes, a circle sampled at 23 points about the middle and a small one near the rim: every triangle of the
        // fan touches the boundary, at least at the corner all share. Each has the area the overlay with the triangulation of the region
        // gives it, and pieces bounded by the sides that touch it, where the overlay has many more.
        let middle = Vec2::new(0.3, -0.2);
        let (base, triangles) = fan(middle, 3.0, 40);
        let region = [
            ring(middle, 3.0, 57),
            reversed(ring(middle, 1.0, 23)),
            reversed(ring(Vec2::new(2.4, -0.4), 0.1, 9)),
        ];
        let prepared = OverlayBase::new(&base, &triangles);
        let within = prepared.within(&region).expect("simple polygons");
        assert_within(&within);
        let found = area_per_triangle(&within, &base, &triangles);
        let general = general(&base, &triangles, &region);
        let expected = area_per_triangle(&general, &base, &triangles);
        for (t, (a, b)) in found.iter().zip(&expected).enumerate() {
            assert!((a - b).abs() < 1e-12, "triangle {t}: {a} against {b}");
        }
        let sides: Vec<[Vec2; 2]> = region
            .iter()
            .flat_map(|p| (0..p.points.len()).map(|k| [p.points[k], p.points[(k + 1) % p.points.len()]]))
            .collect();
        let mut pieces = vec![0; triangles.len() / 3];
        for t in within.triangles.chunks(3) {
            pieces[within.corners[t[0] as usize].triangle as usize] += 1;
        }
        for (t, &count) in pieces.iter().enumerate() {
            let touching = sides
                .iter()
                .filter(|[a, b]| touches(&prepared.corners[t], *a, *b))
                .count();
            assert!(touching > 0, "triangle {t} touches the boundary");
            assert!(
                count <= most_pieces(touching),
                "triangle {t}: {count} pieces, {touching} sides"
            );
        }
        let (count, overlaid) = (within.triangles.len() / 3, general.triangles.len() / 3);
        assert!(
            2 * count < overlaid,
            "{count} triangles against {overlaid} of the overlay"
        );
    }

    #[test]
    fn two_triangles_meet_apart_touching_or_overlapping_whichever_way_they_turn() {
        let t = [Vec2::ZERO, Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0)];
        let at = |points: [(f64, f64); 3]| points.map(|(x, y)| Vec2::new(x, y));
        for (other, expected) in [
            (at([(3.0, 3.0), (4.0, 3.0), (3.0, 4.0)]), Meeting::Apart),
            (at([(2.0, 0.0), (3.0, 0.0), (2.0, 1.0)]), Meeting::Touching),
            (at([(1.0, 1.0), (2.0, 2.0), (0.0, 2.0)]), Meeting::Touching),
            (at([(0.5, 0.5), (3.0, 0.5), (0.5, 3.0)]), Meeting::Overlapping),
            (at([(0.2, 0.2), (0.4, 0.2), (0.2, 0.4)]), Meeting::Overlapping),
            (at([(1.5, 1.5), (3.0, 0.5), (3.0, 3.0)]), Meeting::Apart),
        ] {
            let turned = [other[0], other[2], other[1]];
            let turning = orient(other[0], other[1], other[2]);
            assert_eq!(meeting(&t, Ordering::Greater, &other, turning), expected, "{other:?}");
            assert_eq!(
                meeting(&turned, turning.reverse(), &t, Ordering::Greater),
                expected,
                "{other:?} turned"
            );
        }
    }

    #[test]
    fn a_segment_touches_a_triangle_also_at_a_corner_and_along_a_side() {
        let corners = [Vec2::ZERO, Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0)];
        let turned = [corners[0], corners[2], corners[1]];
        let at = |x: f64, y: f64| Vec2::new(x, y);
        for (a, b, expected) in [
            (at(0.2, 0.2), at(0.4, 0.3), true),
            (at(-1.0, 0.5), at(3.0, 0.5), true),
            (at(-1.0, 1.0), at(1.0, -1.0), true),
            (at(0.5, 0.0), at(1.5, 0.0), true),
            (at(2.0, 0.0), at(3.0, 4.0), true),
            (at(3.0, 0.0), at(4.0, 0.0), false),
            (at(1.5, 1.5), at(3.0, -0.5), false),
            (at(-1.0, 0.5), at(0.5, -1.0), false),
        ] {
            assert_eq!(touches(&corners, a, b), expected, "{a:?} to {b:?}");
            assert_eq!(touches(&turned, b, a), expected, "{b:?} to {a:?}, turned");
        }
    }
}
