//! Oriented boxes in space: a box along three orthonormal axes of its own, the frame of a quadrilateral to align it
//! with, and the test of two of them for a separating axis with a tolerance.
//!
//! An oriented box bounds a set tighter than an axis-aligned one wherever the set is flat or long along a direction
//! that is not an axis, e.g. a piece of a surface whose tangent plane is oblique. The separating axis theorem decides
//! whether two of them meet: two convex sets are apart exactly if their extents part along some direction, and for
//! two boxes it suffices to try the axes of both and the cross products of an axis of each, fifteen directions.

use crate::accuracy::ANGULAR_RESOLUTION;
use crate::compare::{Comparison, compare_with_tolerance};
use crate::range::Range;
use crate::vector::Vec3;

/// A box along three orthonormal axes: the points p with `axes[i]` · p in `ranges[i]` for every i.
///
/// Invariant: the axes are unit vectors and pairwise perpendicular to rounding (each product within
/// [`ANGULAR_RESOLUTION`]); each range is finite or the whole line, which makes no statement along its axis (e.g. a
/// piece of a surface that reaches to infinity). Established by [`OrientedBox::new`].
///
/// The extent of the box along any other direction ([`OrientedBox::extent_along`]) writes a point as the sum of its
/// coordinates along the axes, which holds for orthonormal axes to rounding: the extents are those of the box to a few
/// ulps of its coordinates, far below every tolerance they are compared with.
///
/// # Cost
/// 120 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrientedBox {
    axes: [Vec3; 3],
    ranges: [Range; 3],
}

impl OrientedBox {
    /// The box along `axes` over `ranges`.
    ///
    /// # Preconditions
    /// The axes are unit vectors ([`Vec3::is_unit`]), pairwise perpendicular within [`ANGULAR_RESOLUTION`]; each range
    /// is finite or the whole line.
    pub fn new(axes: [Vec3; 3], ranges: [Range; 3]) -> OrientedBox {
        for (i, a) in axes.iter().enumerate() {
            assert!(a.is_unit(), "the axes of an oriented box are unit vectors, got {a:?}");
            for b in &axes[i + 1..] {
                assert!(
                    a.dot(*b).abs() <= ANGULAR_RESOLUTION,
                    "the axes of an oriented box are perpendicular, got {a:?} and {b:?}"
                );
            }
        }
        for r in &ranges {
            let whole = r.lo() == f64::NEG_INFINITY && r.hi() == f64::INFINITY;
            assert!(
                whole || (r.lo().is_finite() && r.hi().is_finite()),
                "the ranges of an oriented box are finite or the whole line, got {r:?}"
            );
        }
        OrientedBox { axes, ranges }
    }

    /// The axes, in their order.
    pub fn axes(&self) -> [Vec3; 3] {
        self.axes
    }

    /// The range along each axis, in the order of the axes.
    pub fn ranges(&self) -> [Range; 3] {
        self.ranges
    }

    /// The orthonormal frame of the quadrilateral with the corners `corners` = [p₀₀, p₁₀, p₀₁, p₁₁] (the first index
    /// along its first direction), in which a box about a patch with those corners is tight: e₁ along the first
    /// direction, e₂ across it in the plane of both directions, e₃ = e₁ × e₂ about the normal.
    ///
    /// The corners are first moved by d = (−p₀₀ + p₁₀ + p₀₁ − p₁₁) / 4, p₀₀ and p₁₁ by +d, p₁₀ and p₀₁ by −d, so that
    /// e₁ follows (p₁₀ − p₀₀ + p₁₁ − p₀₁) / 2, the mean of both sides along the first direction, and the second
    /// direction the mean of the sides along it, (p₀₁ − p₀₀ + p₁₁ − p₁₀) / 2: the frame of a twisted patch lies between
    /// its sides instead of along one of them. e₂ is that second direction made perpendicular to e₁ (Gram and Schmidt),
    /// built as e₃ = e₁ × (second direction) first, which is made perpendicular to e₁ once more, and e₂ = e₃ × e₁, so
    /// that the frame is orthonormal to rounding also where the second direction is nearly along e₁. This is the frame
    /// of the fast oriented box of Li et al. (2026) for the patches of a bounding volume hierarchy.
    ///
    /// Empty where the mean of the sides along the first direction vanishes (a patch collapsed in it, e.g. at a pole
    /// on both of its sides): the caller takes another frame, e.g. the axes of space.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn quad_axes(corners: [Vec3; 4]) -> Option<[Vec3; 3]> {
        let [p00, p10, p01, p11] = corners;
        let d = (p10 + p01 - p00 - p11) * 0.25;
        let (v00, v10, v01) = (p00 + d, p10 - d, p01 - d);
        let e1 = (v10 - v00).normalized()?;
        let across = e1.cross(v01 - v00);
        // The second direction along e₁ (no second direction at all, or the patch a strip along e₁): any normal
        // to e₁ is as good as another.
        let normal = match across.normalized() {
            Some(n) => n,
            None => e1.any_perpendicular(),
        };
        let e3 = normal
            .perpendicular_to(e1)
            .normalized()
            .expect("a unit vector perpendicular to e1 to rounding keeps its length when made perpendicular to it");
        Some([e1, e3.cross(e1), e3])
    }

    /// The range of d · p over the points p of the box: per axis its range scaled by the component of d along it,
    /// summed.
    ///
    /// # Cost
    /// O(1).
    pub fn extent_along(&self, d: Vec3) -> Range {
        (0..3)
            .map(|i| self.ranges[i].scaled(self.axes[i].dot(d)))
            .fold(Range::point(0.0), Range::plus)
    }

    /// True if the boxes part by more than `tol` along a separating axis: one of the axes of either box, or the cross
    /// product of an axis of each (the separating axis theorem; a cross product of parallel axes vanishes, and their
    /// direction is among the axes already). Then no point of the one lies within `tol` of the other. Where the
    /// extents along every axis meet or part by at most `tol`, the boxes may hold points within `tol` of each other,
    /// and they are not apart.
    ///
    /// # Preconditions
    /// `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// Up to fifteen directions, each the extents of both boxes along it; no allocation.
    pub fn parts_from(&self, other: &OrientedBox, tol: f64) -> bool {
        let apart = |d: Vec3| {
            let (a, b) = (self.extent_along(d), other.extent_along(d));
            let beyond = |lo: f64, hi: f64| match compare_with_tolerance(hi, lo, tol) {
                Comparison::Less => true,
                Comparison::Within | Comparison::Greater => false,
            };
            beyond(b.lo(), a.hi()) || beyond(a.lo(), b.hi())
        };
        if self.axes.iter().chain(&other.axes).any(|&d| apart(d)) {
            return true;
        }
        // Any direction is a valid test, as both extents are taken along the same one: a cross product of nearly
        // parallel axes, whose direction rounding decides, needs no threshold, and one of zero length is skipped.
        self.axes
            .iter()
            .any(|&x| other.axes.iter().any(|&y| x.cross(y).normalized().is_some_and(apart)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boxes::Box3;

    fn boxed(centre: Vec3, axes: [Vec3; 3], halves: [f64; 3]) -> OrientedBox {
        let mut ranges = [Range::point(0.0); 3];
        for k in 0..3 {
            ranges[k] = Range::new(axes[k].dot(centre) - halves[k], axes[k].dot(centre) + halves[k]);
        }
        OrientedBox::new(axes, ranges)
    }

    fn unit_box(centre: Vec3, axes: [Vec3; 3], half: f64) -> OrientedBox {
        boxed(centre, axes, [half; 3])
    }

    fn turned(angle: f64) -> [Vec3; 3] {
        let (s, c) = crate::sin_cos(angle);
        [Vec3::new(c, s, 0.0), Vec3::new(-s, c, 0.0), Vec3::Z]
    }

    #[test]
    fn the_frame_of_a_quadrilateral_follows_the_means_of_its_sides_and_is_orthonormal() {
        // A flat rectangle: the frame of its sides.
        let flat = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
            Vec3::new(4.0, 2.0, 0.0),
        ];
        let axes = OrientedBox::quad_axes(flat).expect("a frame");
        assert!(axes[0].dist(Vec3::X) < 1e-15 && axes[1].dist(Vec3::Y) < 1e-15 && axes[2].dist(Vec3::Z) < 1e-15);
        // A twisted patch: e₁ along the mean of its sides along the first direction, not along one of them.
        let twisted = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 0.0, 1.0),
            Vec3::new(0.0, 2.0, 1.0),
            Vec3::new(4.0, 2.0, 0.0),
        ];
        let axes = OrientedBox::quad_axes(twisted).expect("a frame");
        assert!(axes[0].dist(Vec3::X) < 1e-15, "the mean of (4, 0, 1) and (4, 0, −1)");
        for (i, a) in axes.iter().enumerate() {
            assert!((a.length() - 1.0).abs() < 1e-15);
            for b in &axes[i + 1..] {
                assert!(a.dot(*b).abs() < 1e-15);
            }
        }
        assert!(axes[0].cross(axes[1]).dist(axes[2]) < 1e-15, "right-handed");
    }

    #[test]
    fn the_frame_of_a_strip_or_a_collapsed_quadrilateral() {
        // All corners on a line: any frame about it.
        let strip = [Vec3::ZERO, Vec3::X, Vec3::X * 0.5, Vec3::X * 1.5];
        let axes = OrientedBox::quad_axes(strip).expect("a frame along the line");
        assert!(axes[0].dist(Vec3::X) < 1e-15);
        assert!(axes[1].dot(Vec3::X).abs() < 1e-15 && axes[2].dot(Vec3::X).abs() < 1e-15);
        // Both sides along the first direction collapsed: no frame.
        let pole = [Vec3::ZERO, Vec3::ZERO, Vec3::Y, Vec3::Y];
        assert_eq!(OrientedBox::quad_axes(pole), None);
    }

    #[test]
    fn the_extent_along_a_direction_is_that_of_the_corners() {
        let b = unit_box(Vec3::new(1.0, 2.0, 3.0), turned(0.3), 0.5);
        let d = Vec3::new(0.2, -0.7, 0.4);
        let range = b.extent_along(d);
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for i in 0..8 {
            let p = (0..3).fold(Vec3::ZERO, |p, k| {
                let r = b.ranges()[k];
                p + b.axes()[k] * if i & (1 << k) == 0 { r.lo() } else { r.hi() }
            });
            lo = lo.min(p.dot(d));
            hi = hi.max(p.dot(d));
        }
        assert!((range.lo() - lo).abs() < 1e-14 && (range.hi() - hi).abs() < 1e-14);
    }

    #[test]
    fn boxes_part_along_an_axis_of_either_or_a_cross_product_by_more_than_the_tolerance() {
        let tol = 1e-3;
        let a = unit_box(Vec3::ZERO, turned(0.0), 1.0);
        // Along an axis of a: apart beyond the tolerance, within it, overlapping.
        assert!(a.parts_from(&unit_box(Vec3::new(2.0 + 2.0 * tol, 0.0, 0.0), turned(0.0), 1.0), tol));
        assert!(!a.parts_from(&unit_box(Vec3::new(2.0 + 0.5 * tol, 0.0, 0.0), turned(0.0), 1.0), tol));
        assert!(!a.parts_from(&unit_box(Vec3::new(1.5, 0.0, 0.0), turned(0.0), 1.0), tol));
        // A box turned by 45° about z beside a corner of a: their axis-aligned boxes meet, the axes of b part them.
        let b = unit_box(Vec3::new(2.2, 2.2, 0.0), turned(std::f64::consts::FRAC_PI_4), 1.0);
        let corners = |o: &OrientedBox| {
            Box3::from_points((0..8).map(|i| {
                (0..3).fold(Vec3::ZERO, |p, k| {
                    let r = o.ranges()[k];
                    p + o.axes()[k] * if i & (1 << k) == 0 { r.lo() } else { r.hi() }
                })
            }))
        };
        assert!(corners(&a).intersects(&corners(&b)), "the axis-aligned boxes meet");
        assert!(
            a.parts_from(&b, tol) && b.parts_from(&a, tol),
            "the oriented ones part, both ways"
        );
        // Two thin boxes along skew edges, turned about their long axes, apart only along the cross product of the
        // long axes.
        let edge_a = boxed(Vec3::ZERO, [Vec3::X, Vec3::Y, Vec3::Z], [1.0, 0.01, 0.01]);
        let along = Vec3::new(0.0, 1.0, 1.0).normalized().expect("not zero");
        let common = Vec3::X.cross(along).normalized().expect("not parallel");
        let f1 = (Vec3::X + common).normalized().expect("not parallel");
        let edge_b = |h: f64| boxed(common * h, [along, f1, along.cross(f1)], [1.0, 0.01, 0.01]);
        assert!(!edge_a.parts_from(&edge_b(0.0), tol), "crossing edges meet");
        let apart = edge_b(0.2);
        assert!(edge_a.parts_from(&apart, tol), "edges passing one above the other part");
        let only_cross = edge_a
            .axes()
            .iter()
            .chain(&apart.axes())
            .all(|&d| edge_a.extent_along(d).overlap(apart.extent_along(d)).is_some());
        assert!(only_cross, "no axis of either box parts them");
    }
}
