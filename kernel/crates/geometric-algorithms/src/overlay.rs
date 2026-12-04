//! The overlay of two triangle meshes in the plane: the pieces into which the triangles of one mesh, the base, cut the
//! triangles of another, the cover. Every piece lies within one triangle of the base and one of the cover, and every
//! corner of a piece is given by the triangle of the base it lies in and its weights at the corners of that triangle,
//! so that whoever holds more per corner of the base (a point in space, a point at another stage) interpolates it
//! within that triangle: the pieces lie on the triangles of the base wherever the base is carried.
//!
//! A piece is the part of a triangle of the cover within a triangle of the base, clipped against the three sides of
//! the base triangle (Sutherland–Hodgman; the intersection of two triangles is convex) and split into a fan. Which side
//! of a side a corner lies on is decided exactly ([`orient`]); a corner on the side is kept, so that a cover triangle
//! that only touches a base triangle leaves at most a piece without area. A base triangle without area holds nothing.
//!
//! **Cost** for b triangles of the base and c of the cover: a box tree over the base, O(b log b); per triangle of the
//! cover a query of the tree, and per triangle of the base its box meets a clip of O(1), and with each piece of p
//! corners p corners and p − 2 triangles. One allocation per query of the tree.

use std::cmp::Ordering;
use std::ops::{Add, Mul};

use pm_numerics::{Box3, BoxTree, Vec2, clamp_exact, orient};

/// A corner of the overlay: a point within a triangle of the base.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OverlayCorner {
    /// The triangle of the base: the k-th, whose corners are the indices 3k to 3k + 2 of the triangles of the base.
    pub triangle: u32,
    /// Its weights at the three corners of that triangle, in their order; they sum to 1 and lie in [0, 1] up to
    /// rounding.
    pub weights: [f64; 3],
}

/// The overlay of two triangle meshes in the plane (module doc).
///
/// Invariant: every index of `triangles` is below the number of corners; the three corners of a triangle lie in the
/// same triangle of the base. Established by [`overlay`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlay {
    /// The corners of the pieces; a corner is listed once per piece it bounds.
    pub corners: Vec<OverlayCorner>,
    /// Indices into the corners, three per triangle, each turning the way the triangle of the cover it lies in turns.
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

/// The overlay of the triangles `cover_triangles` over the corners `cover` with the triangles `base_triangles` over
/// the corners `base` (module doc).
///
/// # Preconditions
/// Every index of the triangles is below the number of corners of its mesh; the corners are finite.
///
/// # Cost
/// See the module.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::overlay;
/// use pm_numerics::Vec2;
///
/// // The unit square as two triangles, under a triangle over its lower left half and beyond.
/// let base = [Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
/// let cover = [Vec2::new(-1.0, -1.0), Vec2::new(2.0, -1.0), Vec2::new(-1.0, 2.0)];
/// let overlay = overlay(&base, &[0, 1, 2, 0, 2, 3], &cover, &[0, 1, 2]);
/// // The square below its diagonal from (1, 0) to (0, 1): a piece in each of its triangles.
/// let points = overlay.interpolated(&base, &[0, 1, 2, 0, 2, 3]);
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
pub fn overlay(base: &[Vec2], base_triangles: &[u32], cover: &[Vec2], cover_triangles: &[u32]) -> Overlay {
    let corners_of = |points: &[Vec2], t: &[u32; 3]| t.map(|i| points[i as usize]);
    let base_corners: Vec<[Vec2; 3]> = base_triangles
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| corners_of(base, t))
        .collect();
    let in_space = |corners: &[Vec2; 3]| Box3::from_points(corners.iter().map(|p| p.with_z(0.0)));
    let tree = BoxTree::new(base_corners.iter().map(in_space).collect());
    let mut overlay = Overlay::default();
    let (mut piece, mut scratch) = (Vec::new(), Vec::new());
    for t in cover_triangles.as_chunks::<3>().0 {
        let triangle = corners_of(cover, t);
        for b in tree.query(&in_space(&triangle)) {
            let corners = base_corners[b];
            let turning = orient(corners[0], corners[1], corners[2]);
            if turning == Ordering::Equal {
                continue;
            }
            piece.clear();
            piece.extend_from_slice(&triangle);
            for i in 0..3 {
                let (p, q) = (corners[i], corners[(i + 1) % 3]);
                // The inside of the triangle of the base lies left of its sides where it turns counterclockwise.
                let (p, q) = if turning == Ordering::Greater { (p, q) } else { (q, p) };
                clipped(&piece, p, q, &mut scratch);
                std::mem::swap(&mut piece, &mut scratch);
            }
            if piece.len() < 3 {
                continue;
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
    overlay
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
            // The share of b where the side from a to b meets the line; the signs decided exactly, the distances
            // rounded, so that it is held within the side.
            let (da, db) = ((q - p).cross(a - p), (q - p).cross(b - p));
            let share = clamp_exact(da / (da - db), 0.0, 1.0, "a share along a side, held within it");
            kept.push(a + (b - a) * share);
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
}
