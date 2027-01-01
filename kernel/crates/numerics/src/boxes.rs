//! Axis-aligned boxes in the plane and in space, and the test for a finite range on the line, e.g. of a curve
//! parameter.
//!
//! A box is closed: points on its boundary are inside, and boxes that touch intersect. The empty box has `min` = +∞
//! and `max` = −∞ in every coordinate; it is the neutral element of `union`, contains nothing and intersects nothing.
//!
//! Comparisons with operators: bounds against bounds and points. A box is exact data and conservative by construction;
//! who needs a tolerance grows it (`expanded`), so that containment itself has two answers.

use std::cmp::Ordering;

use crate::accuracy::{MODEL_EXTENT, MODEL_SPACING, parameter_resolution_at};
use crate::compare::{clamp_exact, largest_exact};
use crate::range::Range;
use crate::total_order_key;
use crate::transform::Transform;
use crate::vector::{Vec2, Vec3};

/// True if [`lo`, `hi`] is a finite range: `lo` ≤ `hi`, both finite. The precondition of every algorithm that samples
/// or subdivides a range of a curve parameter.
pub fn is_finite_range(lo: f64, hi: f64) -> bool {
    lo <= hi && lo.is_finite() && hi.is_finite()
}

/// An axis-aligned rectangle, e.g. a parameter range (u, v). `min` and `max` may be ±∞, e.g. the range of a plane.
///
/// Invariant: either `min` ≤ `max` in both coordinates, or the box is empty ([`Box2::is_empty`]).
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box2 {
    /// The smallest coordinates.
    pub min: Vec2,
    /// The largest coordinates.
    pub max: Vec2,
}

impl Box2 {
    /// The box from `min` to `max`.
    ///
    /// # Preconditions
    /// `min` ≤ `max` in both coordinates; no coordinate is NaN.
    pub fn new(min: Vec2, max: Vec2) -> Box2 {
        assert!(
            min.x <= max.x && min.y <= max.y,
            "a box needs min <= max, got {min:?} and {max:?}"
        );
        Box2 { min, max }
    }

    /// The exact ordered keys of the four stored coordinates, in the order min.x, min.y, max.x, max.y.
    /// A cache of a calculation over a rectangle can use them to identify its input.
    ///
    /// # Returns
    /// The result of [`total_order_key`] for each coordinate, including for an empty or unbounded box.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Vec2, total_order_key};
    /// let region = Box2::new(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 2.0));
    /// assert_eq!(region.total_order_key(), [-1.0, 0.0, 1.0, 2.0].map(total_order_key));
    /// ```
    pub fn total_order_key(&self) -> [i64; 4] {
        [self.min.x, self.min.y, self.max.x, self.max.y].map(total_order_key)
    }

    /// The whole plane, unbounded in both directions, e.g. to ask a surface for its whole domain.
    pub const fn unbounded() -> Box2 {
        Box2 {
            min: Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
            max: Vec2::new(f64::INFINITY, f64::INFINITY),
        }
    }

    /// The box that contains exactly the point `p`.
    pub fn from_point(p: Vec2) -> Box2 {
        Box2 { min: p, max: p }
    }

    /// The box of `reach` about `center` in each direction, from `center − reach` to `center + reach`; unbounded in a
    /// direction whose reach is infinite.
    ///
    /// # Preconditions
    /// Both components of `reach` are not negative; no coordinate is NaN.
    pub fn around(center: Vec2, reach: Vec2) -> Box2 {
        Box2::new(center - reach, center + reach)
    }

    /// The smallest box around `points`; empty for none.
    ///
    /// # Cost
    /// O(points), no allocation.
    pub fn from_points(points: impl IntoIterator<Item = Vec2>) -> Box2 {
        points
            .into_iter()
            .fold(Box2::empty(), |b, p| b.union(&Box2::from_point(p)))
    }

    /// The empty box, neutral for [`Box2::union`].
    pub const fn empty() -> Box2 {
        Box2 {
            min: Vec2::new(f64::INFINITY, f64::INFINITY),
            max: Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    /// True if the box contains no point.
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y
    }

    /// True if both corners are finite; false for the empty and for an unbounded box.
    pub fn is_finite(&self) -> bool {
        self.min.is_finite() && self.max.is_finite()
    }

    /// The area: the product of the extents. 0 for the empty box and for a box without extent in one direction.
    pub fn area(&self) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        let d = self.max - self.min;
        d.x * d.y
    }

    /// The centre.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn center(&self) -> Vec2 {
        assert!(!self.is_empty(), "the empty box has no centre");
        (self.min + self.max) * 0.5
    }

    /// The four quarters about the centre, in the order lower left (min, centre), lower right, upper left, upper
    /// right (centre, max): x runs fastest. Together they are the box, and they share the centre.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn quarters(&self) -> [Box2; 4] {
        let c = self.center();
        [
            Box2::new(self.min, c),
            Box2::new(Vec2::new(c.x, self.min.y), Vec2::new(self.max.x, c.y)),
            Box2::new(Vec2::new(self.min.x, c.y), Vec2::new(c.x, self.max.y)),
            Box2::new(c, self.max),
        ]
    }

    /// The two parts of the box cut at `at` in the direction `axis` (0 for x, 1 for y): the lower one up to the cut,
    /// the upper one from it.
    ///
    /// # Preconditions
    /// `axis` < 2; `at` lies in the box in that direction.
    pub fn split(&self, axis: usize, at: f64) -> (Box2, Box2) {
        (
            Box2::new(self.min, self.max.with_component(axis, at)),
            Box2::new(self.min.with_component(axis, at), self.max),
        )
    }

    /// The length of the diagonal, a measure of size. 0 for the empty box.
    pub fn diagonal(&self) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        (self.max - self.min).length()
    }

    /// The box both boxes share, empty if they do not meet.
    ///
    /// # Cost
    /// O(1).
    pub fn intersection(&self, other: &Box2) -> Box2 {
        let b = Box2 {
            min: Vec2::new(self.min.x.max(other.min.x), self.min.y.max(other.min.y)),
            max: Vec2::new(self.max.x.min(other.max.x), self.max.y.min(other.max.y)),
        };
        if b.min.x > b.max.x || b.min.y > b.max.y {
            Box2::empty()
        } else {
            b
        }
    }

    /// The smallest box containing both.
    pub fn union(&self, other: &Box2) -> Box2 {
        Box2 {
            min: Vec2::new(self.min.x.min(other.min.x), self.min.y.min(other.min.y)),
            max: Vec2::new(self.max.x.max(other.max.x), self.max.y.max(other.max.y)),
        }
    }

    /// True if `p` lies in the box or on its boundary.
    pub fn contains(&self, p: Vec2) -> bool {
        self.min.x <= p.x && p.x <= self.max.x && self.min.y <= p.y && p.y <= self.max.y
    }

    /// True if every point of `other` lies in this box, boundary included. Every box contains the empty box.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None.
    pub fn contains_box(&self, other: &Box2) -> bool {
        other.is_empty() || (self.contains(other.min) && self.contains(other.max))
    }

    /// The four corners: corner k takes `max` in the coordinates whose bit is set in k (x = 1, y = 2), `min` in the
    /// others.
    ///
    /// # Preconditions
    /// The box is not empty.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// let b = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, 3.0));
    /// assert_eq!(b.corners(), [Vec2::new(0.0, 1.0), Vec2::new(2.0, 1.0), Vec2::new(0.0, 3.0), Vec2::new(2.0, 3.0)]);
    /// ```
    pub fn corners(&self) -> [Vec2; 4] {
        assert!(!self.is_empty(), "the empty box has no corners");
        std::array::from_fn(|k| {
            let pick = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
            Vec2::new(pick(1, self.min.x, self.max.x), pick(2, self.min.y, self.max.y))
        })
    }

    /// The point of the box nearest to `p`: `p` itself in the box, coordinate by coordinate its end beyond that.
    ///
    /// # Preconditions
    /// The box is not empty.
    ///
    /// # Cost
    /// O(1).
    pub fn held(&self, p: Vec2) -> Vec2 {
        let reason = "a coordinate held in a box, whose end is the decision";
        Vec2::new(
            clamp_exact(p.x, self.min.x, self.max.x, reason),
            clamp_exact(p.y, self.min.y, self.max.y, reason),
        )
    }

    /// The distance of `p` from the box: 0 inside or on it, otherwise to the nearest point of the box.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn distance_to(&self, p: Vec2) -> f64 {
        assert!(!self.is_empty(), "the empty box has no distance");
        let gap = |lo: f64, x: f64, hi: f64| (lo - x).max(x - hi).max(0.0);
        Vec2::new(gap(self.min.x, p.x, self.max.x), gap(self.min.y, p.y, self.max.y)).length()
    }

    /// True if the boxes share at least one point.
    pub fn intersects(&self, other: &Box2) -> bool {
        self.min.x <= other.max.x && other.min.x <= self.max.x && self.min.y <= other.max.y && other.min.y <= self.max.y
    }

    /// True if the segment from `a` to `b` shares at least one point with the box, as [`Box3::intersects_segment`].
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// assert!(unit.intersects_segment(Vec2::new(-1.0, 0.5), Vec2::new(2.0, 0.5)));
    /// assert!(unit.intersects_segment(Vec2::new(0.2, 0.2), Vec2::new(0.3, 0.3)), "a segment inside");
    /// assert!(!unit.intersects_segment(Vec2::new(-1.0, 2.0), Vec2::new(2.0, 1.5)), "above it");
    /// assert!(unit.intersects_segment(Vec2::new(1.0, 2.0), Vec2::new(1.0, 1.0)), "ending on its corner");
    /// ```
    pub fn intersects_segment(&self, a: Vec2, b: Vec2) -> bool {
        self.clip_line(a, b - a)
            .is_some_and(|line| line.meet_exact(Range::new(0.0, 1.0)).is_some())
    }

    /// True if the segment from `a` to `b` passes through the inside of the box: it meets the box in a piece whose
    /// middle lies off its sides. A segment along a side or through a corner only meets the box on its boundary, and
    /// the box lies wholly on one side of it; a piece through the inside, not lying in a side, has its middle inside,
    /// since the inside of a box is convex.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    /// assert!(unit.intersects_segment_inside(Vec2::new(-1.0, 0.5), Vec2::new(2.0, 0.5)));
    /// assert!(!unit.intersects_segment_inside(Vec2::new(-1.0, 0.0), Vec2::new(2.0, 0.0)), "along its lower side");
    /// assert!(!unit.intersects_segment_inside(Vec2::new(0.0, 2.0), Vec2::new(2.0, 0.0)), "through its corner");
    /// assert!(unit.intersects_segment(Vec2::new(-1.0, 0.0), Vec2::new(2.0, 0.0)), "which meets it");
    /// ```
    pub fn intersects_segment_inside(&self, a: Vec2, b: Vec2) -> bool {
        let Some(piece) = self
            .clip_line(a, b - a)
            .and_then(|line| line.meet_exact(Range::new(0.0, 1.0)))
        else {
            return false;
        };
        let m = a + (b - a) * piece.middle();
        self.min.x < m.x && m.x < self.max.x && self.min.y < m.y && m.y < self.max.y
    }

    /// The range of t in which the line `origin` + t · `direction` lies in the box, as [`Box3::clip_line`].
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn clip_line(&self, origin: Vec2, direction: Vec2) -> Option<Range> {
        clip_slabs((0..2).map(|axis| {
            (
                origin.component(axis),
                direction.component(axis),
                self.min.component(axis),
                self.max.component(axis),
            )
        }))
    }

    /// The box grown by `d` in every direction. The empty box stays empty.
    ///
    /// # Preconditions
    /// `d` ≥ 0.
    pub fn expanded(&self, d: f64) -> Box2 {
        assert!(d >= 0.0, "a box grows by a non-negative distance, got {d}");
        Box2 {
            min: Vec2::new(self.min.x - d, self.min.y - d),
            max: Vec2::new(self.max.x + d, self.max.y + d),
        }
    }

    /// The box moved by `d`. The empty box stays empty.
    pub fn translated(&self, d: Vec2) -> Box2 {
        Box2 {
            min: self.min + d,
            max: self.max + d,
        }
    }

    /// The box with a direction without width widened about its middle to the width of the other direction, so that
    /// it has a width in both; the box itself where it has a width in both; empty where it has none in either. E.g.
    /// the region over which the bounds of the higher derivatives of a surface are asked for a curve along a parameter
    /// line, whose box in the parameter plane has no width across it.
    ///
    /// # Preconditions
    /// The box is not empty and finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Vec2};
    ///
    /// // A segment along x of length 2 becomes a square of side 2 about it.
    /// let line = Box2::new(Vec2::new(1.0, 3.0), Vec2::new(3.0, 3.0));
    /// assert_eq!(line.with_width(), Some(Box2::new(Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0))));
    /// assert_eq!(Box2::from_point(Vec2::new(1.0, 3.0)).with_width(), None);
    /// ```
    pub fn with_width(&self) -> Option<Box2> {
        assert!(
            !self.is_empty() && self.is_finite(),
            "a box widened to a width is finite and not empty, got {self:?}"
        );
        let size = self.max - self.min;
        let grown = |d: Vec2| Box2::new(self.min - d, self.max + d);
        match (size.x == 0.0, size.y == 0.0) {
            (false, false) => Some(*self),
            (true, true) => None,
            (true, false) => Some(grown(Vec2::new(size.y / 2.0, 0.0))),
            (false, true) => Some(grown(Vec2::new(0.0, size.x / 2.0))),
        }
    }
}

/// An axis-aligned cuboid in space, e.g. a bounding box.
///
/// Invariant: either `min` ≤ `max` in every coordinate, or the box is empty ([`Box3::is_empty`]).
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Box3 {
    /// The smallest coordinates.
    pub min: Vec3,
    /// The largest coordinates.
    pub max: Vec3,
}

impl Box3 {
    /// The box from `min` to `max`.
    ///
    /// # Preconditions
    /// `min` ≤ `max` in every coordinate; no coordinate is NaN.
    pub fn new(min: Vec3, max: Vec3) -> Box3 {
        assert!(
            min.x <= max.x && min.y <= max.y && min.z <= max.z,
            "a box needs min <= max, got {min:?} and {max:?}"
        );
        Box3 { min, max }
    }

    /// The lexicographic order by `min`, then `max` ([`Vec3::total_cmp`]): a total order, so that sorting boxes is
    /// deterministic.
    pub fn total_cmp(&self, other: &Box3) -> Ordering {
        self.min.total_cmp(&other.min).then(self.max.total_cmp(&other.max))
    }

    /// The box that contains exactly the point `p`.
    pub fn from_point(p: Vec3) -> Box3 {
        Box3 { min: p, max: p }
    }

    /// The model space: the cube of every coordinate in [−[`MODEL_EXTENT`], [`MODEL_EXTENT`]], in which every point of
    /// every body lies.
    ///
    /// # Returns
    /// A box that contains exactly the finite points of the model space; no point with a NaN coordinate, and none
    /// beyond the extent.
    pub fn model_space() -> Box3 {
        Box3 {
            min: Vec3::new(-MODEL_EXTENT, -MODEL_EXTENT, -MODEL_EXTENT),
            max: Vec3::new(MODEL_EXTENT, MODEL_EXTENT, MODEL_EXTENT),
        }
    }

    /// The smallest box around `points`; empty for none.
    ///
    /// # Cost
    /// O(points), no allocation.
    pub fn from_points(points: impl IntoIterator<Item = Vec3>) -> Box3 {
        points
            .into_iter()
            .fold(Box3::empty(), |b, p| b.union(&Box3::from_point(p)))
    }

    /// The smallest box around the image of this box under `t`: around the images of its eight corners, exact for
    /// the affine `t`. The empty box stays empty.
    ///
    /// # Cost
    /// Eight transformed points.
    pub fn transformed(&self, t: &Transform) -> Box3 {
        if self.is_empty() {
            return *self;
        }
        Box3::from_points(self.corners().map(|c| t.apply_point(c)))
    }

    /// The eight corners: corner k takes `max` in the coordinates whose bit is set in k (x = 1, y = 2, z = 4), `min` in
    /// the others.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn corners(&self) -> [Vec3; 8] {
        assert!(!self.is_empty(), "the empty box has no corners");
        std::array::from_fn(|k| {
            let pick = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
            Vec3::new(
                pick(1, self.min.x, self.max.x),
                pick(2, self.min.y, self.max.y),
                pick(4, self.min.z, self.max.z),
            )
        })
    }

    /// The empty box, neutral for [`Box3::union`].
    pub const fn empty() -> Box3 {
        Box3 {
            min: Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    /// True if the box contains no point.
    pub fn is_empty(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    /// True if both corners are finite; false for the empty and for an unbounded box.
    pub fn is_finite(&self) -> bool {
        self.min.is_finite() && self.max.is_finite()
    }

    /// The smallest box containing both.
    pub fn union(&self, other: &Box3) -> Box3 {
        Box3 {
            min: Vec3::new(
                self.min.x.min(other.min.x),
                self.min.y.min(other.min.y),
                self.min.z.min(other.min.z),
            ),
            max: Vec3::new(
                self.max.x.max(other.max.x),
                self.max.y.max(other.max.y),
                self.max.z.max(other.max.z),
            ),
        }
    }

    /// True if `p` lies in the box or on its boundary.
    pub fn contains(&self, p: Vec3) -> bool {
        self.min.x <= p.x
            && p.x <= self.max.x
            && self.min.y <= p.y
            && p.y <= self.max.y
            && self.min.z <= p.z
            && p.z <= self.max.z
    }

    /// True if every point of `other` lies in this box, boundary included. Every box contains the empty box.
    pub fn contains_box(&self, other: &Box3) -> bool {
        other.is_empty() || (self.contains(other.min) && self.contains(other.max))
    }

    /// True if the boxes share at least one point.
    pub fn intersects(&self, other: &Box3) -> bool {
        self.min.x <= other.max.x
            && other.min.x <= self.max.x
            && self.min.y <= other.max.y
            && other.min.y <= self.max.y
            && self.min.z <= other.max.z
            && other.min.z <= self.max.z
    }

    /// True if the segment from `a` to `b` shares at least one point with the box: [`Box3::clip_line`] of the line
    /// through both met with the parameter range [0, 1] of the segment.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn intersects_segment(&self, a: Vec3, b: Vec3) -> bool {
        self.clip_line(a, b - a)
            .is_some_and(|line| line.meet_exact(Range::new(0.0, 1.0)).is_some())
    }

    /// The range of t in which the line `origin` + t · `direction` lies in the box (its boundary included), by the
    /// slab test; empty if it misses the box. Unbounded at an end if the box is unbounded in that direction, and on
    /// both ends for a zero direction whose origin lies in the box.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn clip_line(&self, origin: Vec3, direction: Vec3) -> Option<Range> {
        clip_slabs((0..3).map(|axis| {
            (
                origin.component(axis),
                direction.component(axis),
                self.min.component(axis),
                self.max.component(axis),
            )
        }))
    }

    /// The box grown by `d` in every direction. The empty box stays empty.
    ///
    /// # Preconditions
    /// `d` ≥ 0.
    pub fn expanded(&self, d: f64) -> Box3 {
        assert!(d >= 0.0, "a box grows by a non-negative distance, got {d}");
        let e = Vec3::new(d, d, d);
        Box3 {
            min: self.min - e,
            max: self.max + e,
        }
    }

    /// The box grown in every direction by the resolution of its largest coordinate ([`parameter_resolution_at`]): what
    /// the rounding of the points it was formed from may have moved them. An unbounded box stays as it is, and so does
    /// the empty one.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let flat = Box3::new(Vec3::ZERO, Vec3::new(100.0, 50.0, 0.0)).grown_by_rounding();
    /// assert!(flat.max.z > 0.0 && flat.max.z < 1e-9);
    /// ```
    pub fn grown_by_rounding(&self) -> Box3 {
        if !self.is_finite() {
            return *self;
        }
        let ends = [self.min, self.max].map(|p| [p.x.abs(), p.y.abs(), p.z.abs()]);
        let size = largest_exact(
            ends.into_iter().flatten(),
            0.0,
            "coordinates of one box, the largest of which scales it; a tie changes nothing",
        );
        self.expanded(parameter_resolution_at(size))
    }

    /// The box both boxes share, empty if they do not meet.
    pub fn intersection(&self, other: &Box3) -> Box3 {
        let b = Box3 {
            min: Vec3::new(
                self.min.x.max(other.min.x),
                self.min.y.max(other.min.y),
                self.min.z.max(other.min.z),
            ),
            max: Vec3::new(
                self.max.x.min(other.max.x),
                self.max.y.min(other.max.y),
                self.max.z.min(other.max.z),
            ),
        };
        if b.min.x > b.max.x || b.min.y > b.max.y || b.min.z > b.max.z {
            Box3::empty()
        } else {
            b
        }
    }

    /// This box cut by `other`, two boxes of the same set computed in different ways (e.g. from the points of a curve
    /// and from the surface it lies on): their intersection, with `other` grown by the spacing of coordinates at the
    /// edge of the model space ([`MODEL_SPACING`]). Each holds the set only up to the rounding of the coordinates it
    /// is computed from, so where the set is flat in a coordinate the plain intersection may miss it by that rounding
    /// and come out empty; grown, it holds the set wherever both do up to the rounding.
    ///
    /// # Preconditions
    /// Neither box is empty.
    ///
    /// # Cost
    /// O(1).
    pub fn common(&self, other: &Box3) -> Box3 {
        assert!(
            !self.is_empty() && !other.is_empty(),
            "two boxes of the same set are not empty, got {self:?} and {other:?}"
        );
        self.intersection(&other.expanded(MODEL_SPACING))
    }

    /// The distance of `p` from the box: 0 inside or on it, otherwise to the nearest point of the box.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn distance_to(&self, p: Vec3) -> f64 {
        assert!(!self.is_empty(), "the empty box has no distance");
        let gap = |lo: f64, x: f64, hi: f64| (lo - x).max(x - hi).max(0.0);
        Vec3::new(
            gap(self.min.x, p.x, self.max.x),
            gap(self.min.y, p.y, self.max.y),
            gap(self.min.z, p.z, self.max.z),
        )
        .length()
    }

    /// The distance of `p` from the farthest point of the box, one of its corners: an upper bound of the distance of `p`
    /// from anything inside the box.
    ///
    /// # Preconditions
    /// The box is not empty.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let b = Box3::from_points([Vec3::new(-3.0, 0.0, 0.0), Vec3::new(0.0, 4.0, 12.0)]);
    /// // The farthest corner is (−3, 4, 12), neither the least nor the largest one.
    /// assert_eq!(b.farthest_from(Vec3::ZERO), 13.0);
    /// ```
    pub fn farthest_from(&self, p: Vec3) -> f64 {
        assert!(!self.is_empty(), "the empty box has no farthest point");
        let far = |lo: f64, x: f64, hi: f64| (x - lo).abs().max((x - hi).abs());
        Vec3::new(
            far(self.min.x, p.x, self.max.x),
            far(self.min.y, p.y, self.max.y),
            far(self.min.z, p.z, self.max.z),
        )
        .length()
    }

    /// The distance between the boxes: 0 where they share a point, otherwise that between their nearest points, a
    /// lower bound of the distance between any two points of them.
    ///
    /// # Preconditions
    /// Neither box is empty.
    pub fn distance_to_box(&self, other: &Box3) -> f64 {
        assert!(
            !self.is_empty() && !other.is_empty(),
            "the empty box has no distance, got {self:?} and {other:?}"
        );
        let gap = |lo: f64, hi: f64, other_lo: f64, other_hi: f64| (lo - other_hi).max(other_lo - hi).max(0.0);
        Vec3::new(
            gap(self.min.x, self.max.x, other.min.x, other.max.x),
            gap(self.min.y, self.max.y, other.min.y, other.max.y),
            gap(self.min.z, self.max.z, other.min.z, other.max.z),
        )
        .length()
    }

    /// The length of the space diagonal, a measure of size. 0 for the empty box.
    pub fn diagonal(&self) -> f64 {
        if self.is_empty() {
            return 0.0;
        }
        self.max.dist(self.min)
    }

    /// The centre, (min + max) / 2.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn center(&self) -> Vec3 {
        assert!(!self.is_empty(), "the empty box has no centre");
        (self.min + self.max) * 0.5
    }

    /// The range [lo, hi] of d · p over the points p of the box: per axis the range of the box scaled by the component
    /// of d, summed. An axis along which d has no component adds nothing, also where the box is unbounded.
    ///
    /// # Preconditions
    /// The box is not empty.
    pub fn extent_along(&self, d: Vec3) -> (f64, f64) {
        assert!(!self.is_empty(), "the empty box has no extent");
        (0..3)
            .map(|k| Range::new(self.min.component(k), self.max.component(k)).scaled(d.component(k)))
            .fold(Range::point(0.0), Range::plus)
            .ends()
    }
}

/// The slab test of a line against a box, per axis (origin, direction, lo, hi): the range of the parameter in which
/// the line lies between lo and hi on every axis, empty if there is none. An axis along which the line does not move
/// keeps the whole range if the origin lies between its bounds, otherwise nothing.
fn clip_slabs(axes: impl Iterator<Item = (f64, f64, f64, f64)>) -> Option<Range> {
    let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, dir, lo, hi) in axes {
        if dir == 0.0 {
            if o < lo || o > hi {
                return None;
            }
            continue;
        }
        let (mut near, mut far) = ((lo - o) / dir, (hi - o) / dir);
        if near > far {
            std::mem::swap(&mut near, &mut far);
        }
        t0 = t0.max(near);
        t1 = t1.min(far);
        if t0 > t1 {
            return None;
        }
    }
    Some(Range::new(t0, t1))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_model_space_holds_the_points_of_the_model_and_nothing_else() {
        let space = Box3::model_space();
        assert!(space.contains(Vec3::ZERO));
        assert!(space.contains(Vec3::new(MODEL_EXTENT, -MODEL_EXTENT, 0.0)));
        assert!(!space.contains(Vec3::new(MODEL_EXTENT.next_up(), 0.0, 0.0)));
        assert!(!space.contains(Vec3::new(0.0, f64::NAN, 0.0)));
        assert!(!space.contains(Vec3::new(0.0, 0.0, f64::INFINITY)));
        assert!(space.is_finite());
    }

    #[test]
    fn rectangle_keys_preserve_each_stored_bound() {
        for (x0, y0, x1, y1) in [
            (-2.0, -0.5, 1.0, 3.0),
            (-2.0, -0.5, 1.0_f64.next_up(), 3.0),
            (-0.0, 0.0, 0.0, 0.0),
            (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::INFINITY, f64::INFINITY),
        ] {
            let region = Box2::new(Vec2::new(x0, y0), Vec2::new(x1, y1));
            assert_eq!(region.total_order_key(), [x0, y0, x1, y1].map(total_order_key));
        }
        let inf = f64::INFINITY;
        assert_eq!(
            Box2::empty().total_order_key(),
            [inf, inf, -inf, -inf].map(total_order_key)
        );
    }

    #[test]
    fn a_box_holds_a_point_coordinate_by_coordinate() {
        let b = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(2.0, f64::INFINITY));
        assert_eq!(b.held(Vec2::new(1.0, 5.0)), Vec2::new(1.0, 5.0), "inside it stays");
        assert_eq!(b.held(Vec2::new(-1.0, 0.0)), Vec2::new(0.0, 1.0), "before the ends");
        assert_eq!(
            b.held(Vec2::new(3.0, 1e300)),
            Vec2::new(2.0, 1e300),
            "beyond an end, unbounded in the other"
        );
    }

    #[test]
    fn a_box_without_width_in_one_direction_is_widened_to_the_width_of_the_other() {
        // A box with a width in both stays as it is, the general case of the widening.
        let wide = Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 2.5));
        assert_eq!(wide.with_width(), Some(wide));
        // Along y of length 4: widened by 2 to each side in x, about the line.
        let along_y = Box2::new(Vec2::new(5.0, -1.0), Vec2::new(5.0, 3.0));
        assert_eq!(
            along_y.with_width(),
            Some(Box2::new(Vec2::new(3.0, -1.0), Vec2::new(7.0, 3.0)))
        );
        // A widened box holds the box it was widened from.
        let along_x = Box2::new(Vec2::new(0.5, 7.0), Vec2::new(1.5, 7.0));
        let grown = along_x.with_width().expect("a width along x");
        assert!(grown.contains(along_x.min) && grown.contains(along_x.max));
        assert!(grown.max.y - grown.min.y == 1.0);
        assert_eq!(Box2::from_point(Vec2::new(2.0, 2.0)).with_width(), None);
    }

    #[test]
    fn a_box_around_a_center_reaches_as_far_in_both_directions_of_each_axis() {
        let b = Box2::around(Vec2::new(1.0, 2.0), Vec2::new(0.5, 3.0));
        assert_eq!(b, Box2::new(Vec2::new(0.5, -1.0), Vec2::new(1.5, 5.0)));
        // No reach is the point itself.
        assert_eq!(
            Box2::around(Vec2::new(1.0, 2.0), Vec2::ZERO),
            Box2::from_point(Vec2::new(1.0, 2.0))
        );
        // An infinite reach leaves the box unbounded in that direction only.
        let open = Box2::around(Vec2::new(1.0, 2.0), Vec2::new(f64::INFINITY, 1.0));
        assert_eq!(
            open,
            Box2::new(Vec2::new(f64::NEG_INFINITY, 1.0), Vec2::new(f64::INFINITY, 3.0))
        );
    }

    #[test]
    #[should_panic(expected = "finite and not empty")]
    fn only_a_finite_box_is_widened_to_a_width() {
        let _ = Box2::empty().with_width();
    }

    #[test]
    fn the_quarters_of_a_box_are_the_box_in_the_order_of_x_then_y() {
        let b = Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(3.0, 4.0));
        let q = b.quarters();
        let c = b.center();
        assert_eq!(q[0], Box2::new(b.min, c));
        assert_eq!(q[1], Box2::new(Vec2::new(c.x, b.min.y), Vec2::new(b.max.x, c.y)));
        assert_eq!(q[2], Box2::new(Vec2::new(b.min.x, c.y), Vec2::new(c.x, b.max.y)));
        assert_eq!(q[3], Box2::new(c, b.max));
        assert_eq!(q.iter().fold(Box2::empty(), |all, part| all.union(part)), b);
        assert_eq!(q.iter().map(Box2::area).sum::<f64>(), b.area());
    }

    #[test]
    fn a_box_splits_into_two_that_make_it_whole_also_at_its_boundary() {
        let b = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(4.0, 3.0));
        let (low, high) = b.split(0, 1.0);
        assert_eq!(low, Box2::new(b.min, Vec2::new(1.0, 3.0)));
        assert_eq!(high, Box2::new(Vec2::new(1.0, 1.0), b.max));
        let (low, high) = b.split(1, 2.0);
        assert_eq!(low.union(&high), b);
        assert_eq!((low.max.y, high.min.y), (2.0, 2.0));
        let (empty_low, whole) = b.split(1, b.min.y);
        assert_eq!(empty_low.area(), 0.0);
        assert_eq!(whole, b);
    }

    #[test]
    fn the_common_box_of_two_boxes_of_a_flat_set_is_not_lost_to_rounding() {
        // A set flat in z, whose two boxes miss each other there by a rounding: the plain intersection is empty, the
        // common box holds the set; elsewhere it is the intersection, the general case, within the spacing.
        let flat = 30.000_000_008_519_308;
        let points = Box3::new(Vec3::new(13.0, 4.9, flat), Vec3::new(13.1, 5.2, flat));
        let surface = Box3::new(Vec3::new(12.9, 5.0, flat - 2e-14), Vec3::new(13.2, 5.1, flat - 4e-15));
        assert!(points.intersection(&surface).is_empty());
        let common = points.common(&surface);
        assert_eq!((common.min.z, common.max.z), (flat, flat));
        let exact = points
            .intersection(&surface.expanded(1.0))
            .intersection(&surface.expanded(MODEL_SPACING));
        assert_eq!(common, exact);
        assert!(common.min.dist(Vec3::new(13.0, 5.0, flat)) <= 2.0 * MODEL_SPACING);
        assert!(common.max.dist(Vec3::new(13.1, 5.1, flat)) <= 2.0 * MODEL_SPACING);
    }

    fn unit2() -> Box2 {
        Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))
    }

    fn unit3() -> Box3 {
        Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))
    }

    #[test]
    fn the_extent_of_a_box_along_a_direction_is_that_of_its_corners() {
        let b = Box3::new(Vec3::new(-1.0, 2.0, 0.0), Vec3::new(3.0, 5.0, 1.0));
        for d in [Vec3::X, -Vec3::Y, Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.3, 0.4, -1.2)] {
            let dots = b.corners().map(|c| c.dot(d));
            let lo = dots.iter().copied().fold(f64::INFINITY, f64::min);
            let hi = dots.iter().copied().fold(f64::NEG_INFINITY, f64::max);
            let (a, z) = b.extent_along(d);
            assert!(
                (a - lo).abs() < 1e-12 && (z - hi).abs() < 1e-12,
                "{d:?}: {a} {z} against {lo} {hi}"
            );
        }
    }

    #[test]
    fn an_unbounded_box_is_bounded_along_a_direction_across_its_infinite_axis() {
        let inf = f64::INFINITY;
        let b = Box3::new(Vec3::new(-inf, 0.0, 1.0), Vec3::new(inf, 2.0, 3.0));
        assert_eq!(b.extent_along(Vec3::Z), (1.0, 3.0));
        assert_eq!(b.extent_along(Vec3::new(1.0, 0.0, 0.0)), (-inf, inf));
    }

    #[test]
    fn the_distance_to_a_box2_is_zero_inside_and_to_the_nearest_point_outside() {
        let b = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 1.0));
        assert_eq!(b.distance_to(Vec2::new(1.0, 0.5)), 0.0);
        assert_eq!(b.distance_to(Vec2::new(2.0, 1.0)), 0.0);
        assert_eq!(b.distance_to(Vec2::new(5.0, 0.5)), 3.0);
        assert_eq!(b.distance_to(Vec2::new(5.0, 5.0)), 5.0);
        // The special case of the plane against the general one in space.
        let lifted = Box3::new(Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 0.0));
        for p in [Vec2::new(-1.5, 3.0), Vec2::new(0.3, -2.0), Vec2::new(7.0, 0.5)] {
            assert_eq!(b.distance_to(p), lifted.distance_to(Vec3::new(p.x, p.y, 0.0)));
        }
    }

    #[test]
    fn boxes_compare_by_min_then_max() {
        let wide = Box3::new(Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0));
        assert_eq!(unit3().total_cmp(&wide), Ordering::Less);
        assert_eq!(
            wide.total_cmp(&Box3::new(Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 0.0, 1.0))),
            Ordering::Less
        );
        assert_eq!(unit3().total_cmp(&unit3()), Ordering::Equal);
    }

    #[test]
    fn the_centre_of_a_box_is_the_middle_of_its_corners() {
        assert_eq!(unit2().center(), Vec2::new(0.5, 0.5));
        assert_eq!(
            Box2::new(Vec2::new(-2.0, 1.0), Vec2::new(4.0, 2.0)).center(),
            Vec2::new(1.0, 1.5)
        );
    }

    #[test]
    fn box_containment_includes_the_rim_and_the_empty_set() {
        let b = Box2::new(Vec2::ZERO, Vec2::X + Vec2::Y);
        let half = Box2::new(Vec2::ZERO, b.max * 0.5);
        let empty = Box2::empty();
        assert!(b.contains_box(&half) && b.contains_box(&b));
        assert!(!half.contains_box(&b));
        assert!(Box2::unbounded().contains_box(&b));
        assert!(!b.contains_box(&Box2::unbounded()));
        assert!(b.contains_box(&empty) && empty.contains_box(&empty));
        assert!(!empty.contains_box(&b));
    }

    #[test]
    fn the_unbounded_box_contains_every_point() {
        let all = Box2::unbounded();
        assert!(!all.is_empty());
        assert!(all.contains(Vec2::new(-1e300, 1e300)));
        assert_eq!(all.union(&unit2()), all);
    }

    #[test]
    fn boxes_from_points_are_the_smallest_around_them() {
        let b = Box2::from_points([Vec2::new(1.0, -1.0), Vec2::new(-2.0, 3.0), Vec2::new(0.0, 0.0)]);
        assert_eq!(b, Box2::new(Vec2::new(-2.0, -1.0), Vec2::new(1.0, 3.0)));
        assert!(Box2::from_points([]).is_empty());
        let c = Box3::from_points([Vec3::new(1.0, -1.0, 2.0), Vec3::new(-2.0, 3.0, 0.0)]);
        assert_eq!(c, Box3::new(Vec3::new(-2.0, -1.0, 0.0), Vec3::new(1.0, 3.0, 2.0)));
        assert!(Box3::from_points([]).is_empty());
    }

    #[test]
    fn a_transformed_box_contains_the_transformed_corners() {
        let quarter = Transform::new(
            crate::Mat3::from_rows(Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::Z),
            Vec3::new(10.0, 0.0, 0.0),
        );
        let b = Box3::new(Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0));
        assert_eq!(
            b.transformed(&quarter),
            Box3::new(Vec3::new(9.0, 0.0, 0.0), Vec3::new(10.0, 2.0, 1.0))
        );
        assert!(Box3::empty().transformed(&quarter).is_empty());
    }

    #[test]
    fn empty_is_neutral_for_union() {
        assert!(Box2::empty().is_empty());
        assert_eq!(Box2::empty().union(&unit2()), unit2());
        assert_eq!(Box3::empty().union(&unit3()), unit3());
        assert!(!Box3::empty().contains(Vec3::ZERO));
        assert!(!Box3::empty().intersects(&unit3()));
        assert!(Box3::empty().expanded(1.0).is_empty());
        assert_eq!(Box3::empty().diagonal(), 0.0);
    }

    #[test]
    fn boxes_are_closed() {
        assert!(unit2().contains(Vec2::new(1.0, 0.5)));
        assert!(!unit2().contains(Vec2::new(1.0 + f64::EPSILON, 0.5)));
        let touching = Box3::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        assert!(unit3().intersects(&touching));
        let apart = Box3::new(Vec3::new(1.5, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
        assert!(!unit3().intersects(&apart));
    }

    #[test]
    fn infinite_ranges_are_allowed_in_the_plane() {
        let plane = Box2::new(
            Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
            Vec2::new(f64::INFINITY, f64::INFINITY),
        );
        assert!(plane.contains(Vec2::new(1e300, -1e300)));
        assert!(plane.intersects(&unit2()));
        assert_eq!(plane.expanded(1.0), plane);
    }

    #[test]
    fn a_translated_box_holds_the_moved_points() {
        let points = [Vec2::new(1.0, -2.0), Vec2::new(3.5, 0.25)];
        let d = Vec2::new(-0.5, 4.0);
        let moved = Box2::from_points(points).translated(d);
        assert_eq!(moved, Box2::from_points(points.map(|p| p + d)));
        assert!(Box2::empty().translated(d).is_empty());
    }

    #[test]
    fn expanded_and_diagonal() {
        let b = unit3().expanded(1.0);
        assert_eq!(b.min, Vec3::new(-1.0, -1.0, -1.0));
        assert_eq!(Box3::new(Vec3::ZERO, Vec3::new(2.0, 3.0, 6.0)).diagonal(), 7.0);
        assert_eq!(unit3().center(), Vec3::new(0.5, 0.5, 0.5));
        assert_eq!(Box3::from_point(Vec3::X).diagonal(), 0.0);
        assert_eq!(Box2::new(Vec2::new(1.0, -1.0), Vec2::new(4.0, 3.0)).diagonal(), 5.0);
        assert_eq!(Box2::empty().diagonal(), 0.0);
    }

    #[test]
    fn finite_ranges() {
        assert!(is_finite_range(-1.0, 2.0) && is_finite_range(3.0, 3.0));
        assert!(!is_finite_range(2.0, 1.0));
        assert!(!is_finite_range(f64::NEG_INFINITY, 0.0) && !is_finite_range(0.0, f64::INFINITY));
        assert!(!is_finite_range(f64::NAN, 1.0));
    }

    #[test]
    fn the_corners_of_a_box_follow_the_bits_of_their_index() {
        let b = Box3::new(Vec3::new(-1.0, -2.0, -3.0), Vec3::new(1.0, 2.0, 3.0));
        let corners = b.corners();
        assert_eq!(corners[0], b.min);
        assert_eq!(corners[7], b.max);
        assert_eq!(corners[1], Vec3::new(1.0, -2.0, -3.0));
        assert_eq!(corners[6], Vec3::new(-1.0, 2.0, 3.0));
        assert_eq!(Box3::from_points(corners), b);
    }

    #[test]
    #[should_panic(expected = "no corners")]
    fn the_empty_box_has_no_corners() {
        Box3::empty().corners();
    }

    #[test]
    fn finite_boxes() {
        assert!(unit2().is_finite() && unit3().is_finite());
        assert!(!Box2::empty().is_finite() && !Box3::empty().is_finite());
        assert!(!Box2::unbounded().is_finite());
        assert!(!Box2::new(Vec2::ZERO, Vec2::new(f64::INFINITY, 1.0)).is_finite());
        assert!(!Box3::new(Vec3::new(f64::NEG_INFINITY, 0.0, 0.0), Vec3::X).is_finite());
    }

    #[test]
    fn area_of_boxes_in_the_plane() {
        assert_eq!(Box2::new(Vec2::new(-1.0, 2.0), Vec2::new(2.0, 4.0)).area(), 6.0);
        assert_eq!(Box2::empty().area(), 0.0);
        assert_eq!(Box2::new(Vec2::ZERO, Vec2::new(0.0, 5.0)).area(), 0.0);
        assert_eq!(Box2::unbounded().area(), f64::INFINITY);
    }

    #[test]
    fn segments_hit_and_miss() {
        let b = unit3();
        assert!(b.intersects_segment(Vec3::new(-1.0, 0.5, 0.5), Vec3::new(2.0, 0.5, 0.5)));
        assert!(b.intersects_segment(Vec3::new(0.5, 0.5, 0.5), Vec3::new(0.6, 0.6, 0.6)));
        assert!(!b.intersects_segment(Vec3::new(-1.0, 2.0, 0.5), Vec3::new(2.0, 2.0, 0.5)));
        assert!(!b.intersects_segment(Vec3::new(-2.0, 0.5, 0.5), Vec3::new(-1.0, 0.5, 0.5)));
        assert!(b.intersects_segment(Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)));
        assert!(b.intersects_segment(Vec3::new(0.2, 0.2, 0.2), Vec3::new(0.2, 0.2, 0.2)));
        assert!(!b.intersects_segment(Vec3::new(2.0, 2.0, 2.0), Vec3::new(2.0, 2.0, 2.0)));
    }

    #[test]
    #[should_panic(expected = "min <= max")]
    fn inverted_box_is_a_bug() {
        Box3::new(Vec3::X, Vec3::ZERO);
    }

    #[test]
    fn a_box_contains_the_boxes_within_it_and_the_empty_one() {
        let b = Box3::new(Vec3::ZERO, Vec3::new(4.0, 3.0, 2.0));
        let half = Box3::new(Vec3::ZERO, Vec3::new(4.0, 3.0, 1.0));
        assert!(b.contains_box(&half) && b.contains_box(&b));
        assert!(!half.contains_box(&b));
        assert!(b.contains_box(&Box3::empty()) && Box3::empty().contains_box(&Box3::empty()));
        assert!(!Box3::empty().contains_box(&b));
    }

    #[test]
    fn a_line_is_clipped_to_the_slabs_of_a_box() {
        let b = Box3::new(Vec3::ZERO, Vec3::new(2.0, 1.0, 1.0));
        assert_eq!(
            b.clip_line(Vec3::new(-1.0, 0.5, 0.5), Vec3::X),
            Some(Range::new(1.0, 3.0))
        );
        assert_eq!(
            b.clip_line(Vec3::new(-1.0, 0.5, 0.5), -Vec3::X),
            Some(Range::new(-3.0, -1.0))
        );
        assert_eq!(b.clip_line(Vec3::new(-1.0, 2.0, 0.5), Vec3::X), None);
        assert_eq!(b.clip_line(Vec3::new(1.0, 0.5, 0.5), Vec3::ZERO), Some(Range::ALL));
        let wide = Box3::new(
            Vec3::new(f64::NEG_INFINITY, 0.0, 0.0),
            Vec3::new(f64::INFINITY, 1.0, 1.0),
        );
        assert_eq!(wide.clip_line(Vec3::new(0.0, 0.5, 0.5), Vec3::X), Some(Range::ALL));
        let square = unit2();
        assert_eq!(
            square.clip_line(Vec2::new(0.5, -1.0), Vec2::new(0.0, 2.0)),
            Some(Range::new(0.5, 1.0))
        );
        assert_eq!(square.clip_line(Vec2::new(2.0, -1.0), Vec2::new(0.0, 2.0)), None);
    }

    #[test]
    fn boxes_meet_in_a_box_and_measure_the_distance_of_a_point() {
        let a = Box3::new(Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let b = Box3::new(Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 3.0, 3.0));
        assert_eq!(
            a.intersection(&b),
            Box3::new(Vec3::new(1.0, 1.0, 1.0), Vec3::new(2.0, 2.0, 2.0))
        );
        assert!(
            a.intersection(&Box3::new(Vec3::new(5.0, 0.0, 0.0), Vec3::new(6.0, 1.0, 1.0)))
                .is_empty()
        );
        assert_eq!(a.distance_to(Vec3::new(1.0, 1.0, 1.0)), 0.0);
        assert_eq!(a.distance_to(Vec3::new(5.0, 1.0, 6.0)), 5.0);
        // From a point the farthest corner is the one on the other side in every coordinate, also from inside the box.
        for p in [
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(5.0, 1.0, 6.0),
            Vec3::new(-4.0, 7.0, 0.5),
        ] {
            let far = a.corners().map(|c| c.dist(p)).into_iter().fold(0.0, f64::max);
            assert_eq!(a.farthest_from(p), far);
            assert!(a.distance_to(p) < a.farthest_from(p));
        }
    }

    #[test]
    fn plane_boxes_meet_in_a_box_or_not_at_all() {
        let a = Box2::new(Vec2::ZERO, Vec2::new(2.0, 2.0));
        let b = Box2::new(Vec2::new(1.0, -1.0), Vec2::new(3.0, 1.5));
        assert_eq!(a.intersection(&b), Box2::new(Vec2::new(1.0, 0.0), Vec2::new(2.0, 1.5)));
        assert_eq!(b.intersection(&a), a.intersection(&b));
        assert_eq!(a.intersection(&Box2::unbounded()), a);
        assert!(
            a.intersection(&Box2::new(Vec2::new(5.0, 0.0), Vec2::new(6.0, 1.0)))
                .is_empty()
        );
    }

    #[test]
    fn the_distance_between_boxes_is_that_of_their_nearest_corners_or_zero_where_they_meet() {
        let a = Box3::new(Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
        let overlapping = Box3::new(Vec3::new(1.0, 1.0, 1.0), Vec3::new(3.0, 3.0, 3.0));
        assert_eq!(a.distance_to_box(&overlapping), 0.0);
        // Apart by 3 in x and 4 in z, overlapping in y: 5, from either side.
        let apart = Box3::new(Vec3::new(5.0, 1.0, 6.0), Vec3::new(7.0, 3.0, 8.0));
        assert_eq!(a.distance_to_box(&apart), 5.0);
        assert_eq!(apart.distance_to_box(&a), 5.0);
        // The special case of a box of one point: the distance of that point.
        let p = Vec3::new(-3.0, 1.0, 6.0);
        assert_eq!(a.distance_to_box(&Box3::from_point(p)), a.distance_to(p));
    }

    #[test]
    fn a_segment_passes_through_the_inside_of_a_box_only_off_its_sides() {
        let b = Box2::new(Vec2::new(1.0, 2.0), Vec2::new(3.0, 5.0));
        // Through the inside: across it, wholly inside, from a corner inward, ending inside.
        assert!(b.intersects_segment_inside(Vec2::new(0.0, 3.0), Vec2::new(4.0, 4.0)));
        assert!(b.intersects_segment_inside(Vec2::new(1.5, 2.5), Vec2::new(2.5, 4.5)));
        assert!(b.intersects_segment_inside(Vec2::new(1.0, 2.0), Vec2::new(2.0, 3.0)));
        assert!(b.intersects_segment_inside(Vec2::new(0.0, 3.5), Vec2::new(2.0, 3.5)));
        // Only on its boundary: along a side, along part of a side, touching a corner from outside; and off it.
        assert!(!b.intersects_segment_inside(Vec2::new(3.0, 0.0), Vec2::new(3.0, 9.0)));
        assert!(!b.intersects_segment_inside(Vec2::new(1.5, 5.0), Vec2::new(2.0, 5.0)));
        assert!(!b.intersects_segment_inside(Vec2::new(0.0, 3.0), Vec2::new(2.0, 1.0)));
        assert!(!b.intersects_segment_inside(Vec2::new(4.0, 0.0), Vec2::new(5.0, 9.0)));
        // Whatever passes through the inside meets the box.
        assert!(b.intersects_segment(Vec2::new(3.0, 0.0), Vec2::new(3.0, 9.0)));
    }
}
