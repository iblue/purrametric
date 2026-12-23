//! Oriented boxes in space: a box along three orthonormal axes of its own, the frame of a quadrilateral to align it
//! with, and the test of two of them for a separating axis with a tolerance.
//!
//! An oriented box bounds a set tighter than an axis-aligned one wherever the set is flat or long along a direction
//! that is not an axis, e.g. a piece of a surface whose tangent plane is oblique. The separating axis theorem decides
//! whether two of them meet: two convex sets are apart exactly if their extents part along some direction, and for
//! two boxes it suffices to try the axes of both and the cross products of an axis of each, fifteen directions.

use crate::accuracy::{ANGULAR_RESOLUTION, MODEL_SPACING};
use crate::boxes::Box3;
use crate::compare::{Comparison, compare_with_tolerance};
use crate::math::sqrt;
use crate::range::Range;
use crate::transform::Transform;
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

    /// The diagonal of the box, its size for a subdivision that splits the larger of two pieces: infinite where a range is
    /// the whole line.
    ///
    /// # Cost
    /// O(1): a square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box3, OrientedBox, Transform, Vec3};
    ///
    /// let b = OrientedBox::from_box(&Box3::new(Vec3::ZERO, Vec3::new(2.0, 3.0, 6.0)));
    /// assert_eq!(b.diagonal(), 7.0);
    /// // A rigid motion keeps it to the rounding of its ends.
    /// let moved = b.moved(&Transform::from_rotation(Vec3::Z, 0.4));
    /// assert!((moved.diagonal() - 7.0).abs() < 1e-12);
    /// ```
    pub fn diagonal(&self) -> f64 {
        let [x, y, z] = self.ranges.map(|r| r.hi() - r.lo());
        Vec3::new(x, y, z).length()
    }

    /// The box `b` as an oriented box along the axes of space, x, y and z in this order, over its ranges: the same set
    /// of points, e.g. the box of a body in its own coordinates before it is moved ([`OrientedBox::moved`]), or a box
    /// to test against oriented boxes ([`OrientedBox::parts_from`]).
    ///
    /// # Parameters
    /// - `b`: the box, in mm.
    ///
    /// # Returns
    /// The oriented box with the axes x, y and z and the ranges of `b` along them.
    ///
    /// # Preconditions
    /// `b` is not empty and finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box3, OrientedBox, Vec3};
    ///
    /// let b = Box3::new(Vec3::new(0.0, 1.0, 2.0), Vec3::new(3.0, 4.0, 5.0));
    /// let oriented = OrientedBox::from_box(&b);
    /// assert_eq!(oriented.axes(), [Vec3::X, Vec3::Y, Vec3::Z]);
    /// // Along y the box runs from 1 to 4.
    /// assert_eq!(oriented.ranges()[1].ends(), (1.0, 4.0));
    /// ```
    pub fn from_box(b: &Box3) -> OrientedBox {
        assert!(
            !b.is_empty() && b.is_finite(),
            "an oriented box is made of a box that is not empty and finite, got {b:?}"
        );
        OrientedBox::new(
            [Vec3::X, Vec3::Y, Vec3::Z],
            std::array::from_fn(|k| Range::new(b.min.component(k), b.max.component(k))),
        )
    }

    /// The image of the box under the rigid motion `motion`: its axes turned by the motion, each range shifted by the
    /// translation along the turned axis. With the image a′ = Q a of an axis a under the orthogonal part Q, a point
    /// p moves to Q p + t, and a′ · (Q p + t) = a · p + a′ · t: the box holds the image of every point it holds,
    /// exactly up to the rounding of the products. A range of the whole line stays the whole line.
    ///
    /// # Parameters
    /// - `motion`: the rigid motion, e.g. from the coordinates of a body into those of its assembly.
    ///
    /// # Returns
    /// The moved box, as tight as this one.
    ///
    /// # Preconditions
    /// `motion` is rigid ([`Transform::is_rigid`]); a reflection is rigid and gives axes of the other handedness.
    ///
    /// # Cost
    /// O(1): three directions and three dot products.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_numerics::{Box3, OrientedBox, Transform, Vec3};
    ///
    /// // A box from the origin to (2, 1, 1), turned a quarter about z and shifted by 10 along x, covers x from 9 to
    /// // 10 and y from 0 to 2.
    /// let b = OrientedBox::from_box(&Box3::new(Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0)));
    /// let motion = Transform::from_rotation(Vec3::Z, FRAC_PI_2).then(&Transform::from_translation(Vec3::X * 10.0));
    /// let moved = b.moved(&motion).bounding_box();
    /// assert!(moved.min.dist(Vec3::new(9.0, 0.0, 0.0)) < 1e-12 && moved.max.dist(Vec3::new(10.0, 2.0, 1.0)) < 1e-12);
    /// ```
    pub fn moved(&self, motion: &Transform) -> OrientedBox {
        assert!(
            motion.is_rigid(),
            "an oriented box is moved by a rigid motion, got the scale {}",
            motion.scale()
        );
        let axes = self.axes.map(|a| motion.apply_direction(a));
        let shift = motion.translation();
        let ranges = std::array::from_fn(|k| self.ranges[k].plus(Range::point(axes[k].dot(shift))));
        OrientedBox::new(axes, ranges)
    }

    /// The box along the axes of space around this box: per axis of space its extent along it
    /// ([`OrientedBox::extent_along`]), e.g. for a tree of boxes along the axes ([`crate::BoxTree`]) in front of the
    /// tighter test of oriented boxes.
    ///
    /// # Returns
    /// The smallest box along the axes of space that holds this box, up to the rounding of its extents; infinite
    /// along an axis of space wherever a range of the whole line reaches it.
    ///
    /// # Cost
    /// O(1): three extents.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_4;
    ///
    /// use pm_numerics::{Box3, OrientedBox, Transform, Vec3, sqrt};
    ///
    /// // The unit cube turned an eighth of a turn about z reaches √2 / 2 on either side of its axis along x.
    /// let cube = OrientedBox::from_box(&Box3::new(Vec3::new(-0.5, -0.5, 0.0), Vec3::new(0.5, 0.5, 1.0)));
    /// let around = cube.moved(&Transform::from_rotation(Vec3::Z, FRAC_PI_4)).bounding_box();
    /// assert!((around.max.x - 0.5 * sqrt(2.0)).abs() < 1e-12);
    /// assert!((around.max.z - 1.0).abs() < 1e-12);
    /// ```
    pub fn bounding_box(&self) -> Box3 {
        let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|d| self.extent_along(d));
        Box3::new(Vec3::new(x.lo(), y.lo(), z.lo()), Vec3::new(x.hi(), y.hi(), z.hi()))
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

    /// Whether this box and an enclosure projected directly onto one of its axes part by more than `tol`.
    /// The same margin as in [`Self::parts_from`] covers rounding of the projections.
    ///
    /// # Parameters
    /// - `axis`: the index of the separating direction in [`Self::axes`].
    /// - `other`: the coordinate range of the other set along that direction.
    /// - `tol`: the distance up to which the two sets count as meeting, in model units.
    ///
    /// # Returns
    /// True for a gap larger than the tolerance and rounding margin. False leaves contact possible.
    ///
    /// # Preconditions
    /// `axis` < 3, `tol` is finite and nonnegative. `other` is finite or the whole line.
    ///
    /// # Cost
    /// Constant time, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{OrientedBox, Range, Vec3};
    ///
    /// let cube = OrientedBox::new([Vec3::X, Vec3::Y, Vec3::Z], [Range::new(0.0, 1.0); 3]);
    /// assert!(cube.parts_along(2, Range::new(2.0, 3.0), 0.5));
    /// assert!(!cube.parts_along(2, Range::new(2.0, 3.0), 1.0));
    /// ```
    pub fn parts_along(&self, axis: usize, other: Range, tol: f64) -> bool {
        self.ranges[axis].minus(other).distance_to(0.0) > tol + ROUNDING_MARGIN
    }

    /// True if the boxes part by more than `tol` along a separating axis: one of the axes of either box, or the cross
    /// product of an axis of each (the separating axis theorem). Then no point of the one lies within `tol` of the
    /// other. Where the extents along every axis meet or part by at most `tol`, the boxes may hold points within
    /// `tol` of each other, and they are not apart.
    ///
    /// The extents are taken in the form of a centre and a half extent per axis, and along a cross product of axes
    /// without forming it: its extent follows from the products of the axes of both boxes, with the rounding of a
    /// few dozen operations absorbed by a margin far below the tolerances (see `Centred::parts_from`). A box with a
    /// range that is the whole line has no centre and takes the extents of ranges rounded outward, the general case
    /// the other is tested against.
    ///
    /// # Preconditions
    /// `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// Fifteen directions of a few multiplications each; no allocation.
    pub fn parts_from(&self, other: &OrientedBox, tol: f64) -> bool {
        match (self.centred(), other.centred()) {
            (Some(a), Some(b)) => a.parts_from(&b, tol),
            _ => self.parts_from_by_extents(other, tol),
        }
    }

    /// The box as a centre and a half extent per axis, empty where a range is the whole line.
    fn centred(&self) -> Option<Centred> {
        let mut centre = Vec3::ZERO;
        let mut half = [0.0; 3];
        for ((axis, range), half) in self.axes.iter().zip(&self.ranges).zip(&mut half) {
            if !(range.lo().is_finite() && range.hi().is_finite()) {
                return None;
            }
            centre = centre + *axis * range.middle();
            *half = (range.hi() - range.lo()) / 2.0;
        }
        Some(Centred {
            axes: self.axes,
            centre,
            half,
        })
    }

    /// [`OrientedBox::parts_from`] by the extents of both boxes along each of the fifteen directions
    /// ([`OrientedBox::extent_along`], rounded outward): along the axes of both and along the normalized cross
    /// product of an axis of each, a cross product of zero length skipped. Any direction is a valid test, as both
    /// extents are taken along the same one: a cross product of nearly parallel axes, whose direction rounding decides,
    /// needs no threshold.
    ///
    /// # Cost
    /// Fifteen directions, each the extents of both boxes along it, which are products rounded outward.
    fn parts_from_by_extents(&self, other: &OrientedBox, tol: f64) -> bool {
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
        self.axes
            .iter()
            .any(|&x| other.axes.iter().any(|&y| x.cross(y).normalized().is_some_and(apart)))
    }
}

/// The sine of the angle between two axes below which the direction of their cross product is not tested
/// ([`Centred::parts_from`]): a thousandth, 0.06°. The cross product of two axes the angle of which is θ has the
/// length sin θ, and the gap along its direction is computed from sums of terms the size of the boxes with the
/// rounding of those, divided by sin θ: about 10⁻¹⁵ times the size of the boxes over sin θ, which at the edge of the
/// model ([`crate::MODEL_EXTENT`]) is 5 · 10⁻¹⁰ mm over a thousandth, 5 · 10⁻⁷ mm, below the linear resolution by a
/// factor of twenty. For axes that close to parallel the cross product adds nothing to the axes themselves except in
/// slivers of angles; a test left out leaves boxes not apart, never apart wrongly.
const NEAR_PARALLEL_SINE: f64 = 1e-3;

/// The margin by which a gap along a direction must exceed the tolerance for boxes to part ([`Centred::parts_from`]),
/// which absorbs the rounding of the centres and the products: thirty-two times the spacing of numbers at the edge of
/// the model ([`MODEL_SPACING`], about 10⁻¹⁰ mm) is 3.5 · 10⁻⁹ mm, a few dozen operations at that spacing and three
/// orders below the linear resolution.
const ROUNDING_MARGIN: f64 = 32.0 * MODEL_SPACING;

/// An oriented box as a centre and a half extent per axis, for the test of two of them ([`OrientedBox::parts_from`]).
struct Centred {
    axes: [Vec3; 3],
    centre: Vec3,
    half: [f64; 3],
}

impl Centred {
    /// The separating axis test of two boxes by their centres and half extents (Gottschalk et al.): along an axis of
    /// either box the distance of the centres less both radii, along the cross product of the axes i of this box and
    /// j of the other the same with the radii of the boxes along it, from the products r = a_i · b_j of the axes.
    /// Boxes part where that gap, along a unit direction, exceeds `tol` by [`ROUNDING_MARGIN`]; a cross product of
    /// axes closer to parallel than [`NEAR_PARALLEL_SINE`] is not tried.
    fn parts_from(&self, other: &Centred, tol: f64) -> bool {
        let reach = tol + ROUNDING_MARGIN;
        let t = other.centre - self.centre;
        let r: [[f64; 3]; 3] = std::array::from_fn(|i| std::array::from_fn(|j| self.axes[i].dot(other.axes[j])));
        let abs_r = r.map(|row| row.map(f64::abs));
        let ta: [f64; 3] = std::array::from_fn(|i| t.dot(self.axes[i]));
        for i in 0..3 {
            let radii = self.half[i] + (0..3).map(|j| other.half[j] * abs_r[i][j]).sum::<f64>();
            if ta[i].abs() - radii > reach {
                return true;
            }
        }
        for j in 0..3 {
            let radii = other.half[j] + (0..3).map(|i| self.half[i] * abs_r[i][j]).sum::<f64>();
            if t.dot(other.axes[j]).abs() - radii > reach {
                return true;
            }
        }
        for i in 0..3 {
            let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
            for j in 0..3 {
                let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
                let sine_squared = 1.0 - r[i][j] * r[i][j];
                if sine_squared <= NEAR_PARALLEL_SINE * NEAR_PARALLEL_SINE {
                    continue;
                }
                let radii = self.half[i1] * abs_r[i2][j]
                    + self.half[i2] * abs_r[i1][j]
                    + other.half[j1] * abs_r[i][j2]
                    + other.half[j2] * abs_r[i][j1];
                let along = (ta[i2] * r[i1][j] - ta[i1] * r[i2][j]).abs();
                // The gap along the cross product, whose length is its sine, against the tolerance along a unit
                // direction.
                if along - radii > tol * sqrt(sine_squared) + ROUNDING_MARGIN {
                    return true;
                }
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    fn the_diagonal_of_a_box_is_that_of_its_sides_however_it_is_turned() {
        for angle in [0.0, 0.7, 2.0] {
            let sides = boxed(Vec3::new(5.0, -3.0, 1.0), turned(angle), [1.0, 1.5, 3.0]);
            assert!((sides.diagonal() - 7.0).abs() < 1e-12, "{}", sides.diagonal());
        }
        assert_eq!(boxed(Vec3::X, turned(0.0), [0.0; 3]).diagonal(), 0.0);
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

    /// A pseudo-random sequence in [0, 1): a linear congruence, the same on every run.
    struct Sequence(u64);

    impl Sequence {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }

        fn between(&mut self, lo: f64, hi: f64) -> f64 {
            lo + (hi - lo) * self.next()
        }

        /// A box of random orientation, centre and half extents.
        fn oriented_box(&mut self, spread: f64) -> OrientedBox {
            let first = Vec3::new(
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
            )
            .normalized()
            .expect("not zero");
            let second = Vec3::new(
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
                self.between(-1.0, 1.0),
            );
            let e2 = second.perpendicular_to(first).normalized().expect("not parallel");
            let axes = [first, e2, first.cross(e2)];
            let centre = Vec3::new(
                self.between(-spread, spread),
                self.between(-spread, spread),
                self.between(-spread, spread),
            );
            let halves = [
                self.between(0.01, 3.0),
                self.between(0.01, 3.0),
                self.between(0.01, 3.0),
            ];
            boxed(centre, axes, halves)
        }
    }

    #[test]
    fn the_test_by_centres_agrees_with_the_test_by_extents_and_never_parts_what_they_do_not() {
        let mut random = Sequence(7);
        let (mut by_extents, mut by_centres, mut both) = (0, 0, 0);
        for k in 0..20000 {
            let (a, b) = (random.oriented_box(6.0), random.oriented_box(6.0));
            let tol = if k % 3 == 0 { 0.0 } else { 1e-3 };
            let (general, special) = (a.parts_from_by_extents(&b, tol), a.parts_from(&b, tol));
            by_extents += usize::from(general);
            by_centres += usize::from(special);
            both += usize::from(general && special);
            assert!(
                !special || general,
                "the test by centres parts boxes the general case does not: {a:?} {b:?}"
            );
            assert_eq!(special, b.parts_from(&a, tol), "the order of the boxes changes nothing");
        }
        assert!(
            by_extents > 5000,
            "the boxes part often enough to compare: {by_extents}"
        );
        assert_eq!(by_centres, both);
        assert!(
            by_extents - both <= by_extents / 100,
            "the test by centres leaves apart at most a hundredth of what the general case parts: {by_extents} against {both}"
        );
    }

    #[test]
    fn boxes_of_nearly_parallel_axes_are_parted_by_their_faces_and_never_wrongly() {
        let mut random = Sequence(11);
        for _ in 0..4000 {
            let a = random.oriented_box(4.0);
            // The same axes turned by a few millionths about a random one: every cross product is short.
            let tiny = random.between(-1e-6, 1e-6);
            let (s, c) = crate::sin_cos(tiny);
            let axes = a.axes();
            let turned = [axes[0] * c + axes[1] * s, axes[1] * c - axes[0] * s, axes[2]];
            let b = boxed(
                Vec3::new(
                    random.between(-4.0, 4.0),
                    random.between(-4.0, 4.0),
                    random.between(-4.0, 4.0),
                ),
                turned,
                [
                    random.between(0.01, 3.0),
                    random.between(0.01, 3.0),
                    random.between(0.01, 3.0),
                ],
            );
            for tol in [0.0, 1e-3] {
                assert!(!a.parts_from(&b, tol) || a.parts_from_by_extents(&b, tol));
            }
        }
    }

    #[test]
    fn a_box_with_a_range_of_the_whole_line_takes_the_general_test() {
        let whole = OrientedBox::new(
            [Vec3::X, Vec3::Y, Vec3::Z],
            [
                Range::new(0.0, 1.0),
                Range::new(f64::NEG_INFINITY, f64::INFINITY),
                Range::new(0.0, 1.0),
            ],
        );
        let beside = unit_box(Vec3::new(5.0, 0.0, 0.5), turned(0.0), 0.5);
        assert!(whole.parts_from(&beside, 1e-3), "apart along x");
        let across = unit_box(Vec3::new(0.5, 50.0, 0.5), turned(0.0), 0.5);
        assert!(!whole.parts_from(&across, 1e-3), "the whole line along y holds it");
    }

    #[test]
    fn direct_projection_has_the_same_gap_as_aligned_boxes() {
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let unit = [Range::new(0.0, 1.0); 3];
        let cube = OrientedBox::new(axes, unit);
        for axis in 0..3 {
            for start in [-2.0, -0.5, 0.0, 1.0, 2.0] {
                let mut other = unit;
                other[axis] = Range::new(start, start + 1.0);
                let b = OrientedBox::new(axes, other);
                for tol in [0.0, 0.5, 1.0] {
                    assert_eq!(cube.parts_along(axis, other[axis], tol), cube.parts_from(&b, tol));
                }
            }
            assert!(!cube.parts_along(axis, Range::new(f64::NEG_INFINITY, f64::INFINITY), 0.0));
        }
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

    /// The eight corners of an oriented box with finite ranges.
    fn corners_of(o: &OrientedBox) -> [Vec3; 8] {
        std::array::from_fn(|i| {
            (0..3).fold(Vec3::ZERO, |p, k| {
                let r = o.ranges()[k];
                p + o.axes()[k] * if i & (1 << k) == 0 { r.lo() } else { r.hi() }
            })
        })
    }

    #[test]
    fn a_box_along_the_axes_holds_the_points_of_its_box() {
        let b = Box3::new(Vec3::new(-1.0, 2.0, 0.5), Vec3::new(3.0, 2.5, 7.0));
        let oriented = OrientedBox::from_box(&b);
        assert_eq!(oriented.axes(), [Vec3::X, Vec3::Y, Vec3::Z]);
        assert_eq!(Box3::from_points(corners_of(&oriented)), b);
        assert_eq!(oriented.bounding_box(), b, "the box around it is the box itself");
    }

    #[test]
    #[should_panic(expected = "not empty and finite")]
    fn an_empty_box_has_no_oriented_box() {
        OrientedBox::from_box(&Box3::empty());
    }

    #[test]
    fn a_moved_box_holds_the_images_of_its_corners() {
        let mut random = Sequence(13);
        for _ in 0..200 {
            let b = random.oriented_box(5.0);
            let axis = Vec3::new(random.between(-1.0, 1.0), random.between(-1.0, 1.0), 1.0);
            let shift = Vec3::new(
                random.between(-9.0, 9.0),
                random.between(-9.0, 9.0),
                random.between(-9.0, 9.0),
            );
            let turn = Transform::from_rotation(axis.normalized().expect("not zero"), random.between(-3.0, 3.0));
            for motion in [
                turn.then(&Transform::from_translation(shift)),
                Transform::from_reflection(shift, Vec3::Y).then(&turn),
            ] {
                let moved = b.moved(&motion);
                let images = corners_of(&b).map(|c| motion.apply_point(c));
                let mut holds = images.to_vec();
                holds.sort_by(|p, q| p.total_cmp(q));
                let mut corners = corners_of(&moved).to_vec();
                corners.sort_by(|p, q| p.total_cmp(q));
                for (image, corner) in holds.iter().zip(&corners) {
                    assert!(
                        image.dist(*corner) < 1e-12,
                        "the corners move with the box: {image:?} {corner:?}"
                    );
                }
                // The box around the moved box is the box around the images of the corners.
                let around = moved.bounding_box();
                let expected = Box3::from_points(images);
                assert!(around.min.dist(expected.min) < 1e-12 && around.max.dist(expected.max) < 1e-12);
            }
        }
    }

    #[test]
    fn moved_boxes_part_as_the_boxes_before_the_common_motion() {
        let mut random = Sequence(17);
        let motion = Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0).normalized().expect("not zero"), 0.7)
            .then(&Transform::from_translation(Vec3::new(40.0, -3.0, 12.0)));
        let (mut apart, mut tried) = (0, 0);
        for _ in 0..2000 {
            let (a, b) = (random.oriented_box(4.0), random.oriented_box(4.0));
            let before = a.parts_from(&b, 1e-3);
            let after = a.moved(&motion).parts_from(&b.moved(&motion), 1e-3);
            assert_eq!(before, after, "a common motion keeps whether boxes part: {a:?} {b:?}");
            apart += usize::from(before);
            tried += 1;
        }
        assert!(
            apart > tried / 10 && apart < tried,
            "both answers occur: {apart} of {tried}"
        );
    }

    #[test]
    fn a_range_of_the_whole_line_stays_the_whole_line_when_moved() {
        let whole = OrientedBox::new(
            [Vec3::X, Vec3::Y, Vec3::Z],
            [
                Range::new(0.0, 1.0),
                Range::new(f64::NEG_INFINITY, f64::INFINITY),
                Range::new(0.0, 1.0),
            ],
        );
        let moved = whole.moved(&Transform::from_translation(Vec3::new(1.0, 2.0, 3.0)));
        assert_eq!(moved.ranges()[0].ends(), (1.0, 2.0));
        assert_eq!(moved.ranges()[1].ends(), (f64::NEG_INFINITY, f64::INFINITY));
        let around = moved.bounding_box();
        assert_eq!((around.min.y, around.max.y), (f64::NEG_INFINITY, f64::INFINITY));
    }

    #[test]
    #[should_panic(expected = "rigid motion")]
    fn a_box_is_not_scaled() {
        OrientedBox::from_box(&Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))).moved(&Transform::from_scale(2.0));
    }
}
