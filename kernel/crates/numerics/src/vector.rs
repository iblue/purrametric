//! Vectors of fixed size in the plane and in space.
//!
//! Points and directions have the same type; whether a `Vec3` is a point or a direction is decided by its use, e.g.
//! [`crate::Transform::apply_point`] or [`crate::Transform::apply_vector`]. Every operation evaluates in the order
//! written, with one rounding per operation: no fused multiply-add, so that the bits are the same on every platform.
//!
//! Comparisons with operators: a length or a determinant against exactly 0 for what has no direction or no circle, the
//! checks of unit vectors, the choice of the smallest component, a total order of keys, and the rules for directions
//! themselves, where the three-valued rules are written out.

use std::cmp::Ordering;
use std::ops::{Add, Index, Mul, Neg, Sub};

use crate::accuracy::{ANGULAR_RESOLUTION, CONSTRAINT_TARGET};
use crate::compare::{Comparison, classify, compare_exact, compare_with_tolerance};
use crate::math::{atan2, sqrt};

/// A vector in the plane, e.g. a point (u, v) in the parameter space of a surface.
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec2 {
    /// First coordinate.
    pub x: f64,
    /// Second coordinate.
    pub y: f64,
}

/// Which of several places lies nearest to a point ([`Vec2::nearest_of`]), by the index of the place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NearestPlace {
    /// This place.
    At(usize),
    /// These two different places, the lower index first, are equally near within the tolerance.
    Tied(usize, usize),
}

impl Vec2 {
    /// The centre and the middle of the arc of a sketch for an edge on a circle about `center` through `middle`,
    /// between the images `start` and `end` of its vertices, in the plane: [`Vec3::arc_through_ends`] at z = 0.
    ///
    /// # Preconditions
    /// `start` and `end` are different points; `middle` lies off the straight line through them.
    ///
    /// # Cost
    /// O(1).
    pub fn arc_through_ends(center: Vec2, middle: Vec2, start: Vec2, end: Vec2) -> Option<(Vec2, Vec2)> {
        Vec3::arc_through_ends(
            center.with_z(0.0),
            middle.with_z(0.0),
            start.with_z(0.0),
            end.with_z(0.0),
        )
        .map(|(center, through)| (center.xy(), through.xy()))
    }

    /// The zero vector.
    pub const ZERO: Vec2 = Vec2 { x: 0.0, y: 0.0 };
    /// The unit vector along x, e.g. the direction of increasing u in a parameter plane.
    pub const X: Vec2 = Vec2 { x: 1.0, y: 0.0 };
    /// The unit vector along y, e.g. the direction of increasing v in a parameter plane.
    pub const Y: Vec2 = Vec2 { x: 0.0, y: 1.0 };

    /// The vector (x, y).
    pub const fn new(x: f64, y: f64) -> Vec2 {
        Vec2 { x, y }
    }

    /// Dot product, x·x′ + y·y′.
    #[inline]
    pub fn dot(self, other: Vec2) -> f64 {
        self.x * other.x + self.y * other.y
    }

    /// The z component of the cross product, x·y′ − y·x′: positive if `other` lies to the left of `self`.
    #[inline]
    pub fn cross(self, other: Vec2) -> f64 {
        self.x * other.y - self.y * other.x
    }

    /// Euclidean length.
    #[inline]
    pub fn length(self) -> f64 {
        sqrt(self.dot(self))
    }

    /// The vector scaled to length 1. Empty if the length is 0.
    #[inline]
    pub fn normalized(self) -> Option<Vec2> {
        let length = self.length();
        (length > 0.0).then(|| self * (1.0 / length))
    }

    /// True if the length is 1 within [`ANGULAR_RESOLUTION`]: a direction, e.g. an axis of a frame. Relative deviations
    /// of a unit vector after normalizing and rigid motions are a few ulps, far below it; the squared length is
    /// compared, which deviates twice as much as the length near 1.
    #[inline]
    pub fn is_unit(self) -> bool {
        (self.dot(self) - 1.0).abs() <= ANGULAR_RESOLUTION
    }

    /// True if both coordinates are finite.
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }

    /// The coordinate with index 0 (x) or 1 (y), e.g. u or v of a point in a parameter plane.
    ///
    /// # Preconditions
    /// `axis` < 2.
    #[inline]
    pub fn component(self, axis: usize) -> f64 {
        match axis {
            0 => self.x,
            1 => self.y,
            _ => panic!("a vector in the plane has the axes 0 and 1, not {axis}"),
        }
    }

    /// The vector with the coordinate `axis` (0 for x, 1 for y) replaced by `value`.
    ///
    /// # Preconditions
    /// `axis` < 2.
    #[inline]
    pub fn with_component(self, axis: usize, value: f64) -> Vec2 {
        match axis {
            0 => Vec2::new(value, self.y),
            1 => Vec2::new(self.x, value),
            _ => panic!("a vector in the plane has the axes 0 and 1, not {axis}"),
        }
    }

    /// The vector turned by +90° (counterclockwise): (−y, x).
    #[inline]
    pub fn perpendicular(self) -> Vec2 {
        Vec2::new(-self.y, self.x)
    }

    /// Twice the signed area of the triangle `a`, `b`, `c`: (b − a) × (c − a), positive if it runs counterclockwise, 0
    /// (up to rounding) for three points on a line. Measured from a corner, so it does not lose digits far from the
    /// origin as [`Vec2::signed_area`] does. The sign is as rounded; [`crate::orient`] gives it exactly.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn double_area(a: Vec2, b: Vec2, c: Vec2) -> f64 {
        (b - a).cross(c - a)
    }

    /// Distance to the segment from `a` to `b`: to its nearest point, an end where the foot on its line lies beyond
    /// it; to `a` if the segment has no length.
    ///
    /// # Cost
    /// O(1).
    pub fn dist_to_segment(self, a: Vec2, b: Vec2) -> f64 {
        let d = b - a;
        let len2 = d.dot(d);
        if len2 == 0.0 {
            return (self - a).length();
        }
        let s = ((self - a).dot(d) / len2).clamp(0.0, 1.0);
        (self - (a + d * s)).length()
    }

    /// The centre of the circle through `a`, `b` and `c`; empty for three points on a line, which no circle passes
    /// through.
    ///
    /// # Cost
    /// O(1), no square root.
    pub fn circumcentre(a: Vec2, b: Vec2, c: Vec2) -> Option<Vec2> {
        let (p, q) = (b - a, c - a);
        let d = 2.0 * p.cross(q);
        if d == 0.0 {
            return None;
        }
        let (pp, qq) = (p.dot(p), q.dot(q));
        Some(a + Vec2::new(q.y * pp - p.y * qq, p.x * qq - q.x * pp) * (1.0 / d))
    }

    /// The point where the lines n₁ · p = c₁ and n₂ · p = c₂ meet, by Cramer's rule; empty for parallel normals
    /// (n₁ × n₂ = 0), whose lines meet nowhere or everywhere. E.g. the centre of a circle tangent to two lines: the
    /// meeting point of the lines moved by the radius.
    ///
    /// # Cost
    /// O(1), no square root.
    pub fn lines_meet(n1: Vec2, c1: f64, n2: Vec2, c2: f64) -> Option<Vec2> {
        let d = n1.cross(n2);
        if d == 0.0 {
            return None;
        }
        Some(Vec2::new((c1 * n2.y - n1.y * c2) / d, (n1.x * c2 - c1 * n2.x) / d))
    }

    /// The points where the line n · p = c meets the circle about `centre` with `radius`: from the foot of the centre
    /// on the line, the half chord to both sides, first against n turned by +90°, then along it; the same point twice
    /// where the line touches the circle; empty where it misses it.
    ///
    /// # Preconditions
    /// `n` is a unit vector.
    ///
    /// # Cost
    /// O(1), one square root.
    pub fn line_meets_circle(n: Vec2, c: f64, centre: Vec2, radius: f64) -> Option<[Vec2; 2]> {
        assert!(n.is_unit(), "the normal of the line is a unit vector, got {n:?}");
        let distance = n.dot(centre) - c;
        let half_squared = radius * radius - distance * distance;
        if half_squared < 0.0 {
            return None;
        }
        let foot = centre - n * distance;
        let half = n.perpendicular() * sqrt(half_squared);
        Some([foot - half, foot + half])
    }

    /// The points where the circle about `c1` with radius `r1` meets the one about `c2` with radius `r2`: from the foot
    /// on the line of the centres, the half chord to both sides, first against the direction from `c1` to `c2` turned
    /// by +90°, then along it; the same point twice where the circles touch; empty where they miss each other or are
    /// concentric.
    ///
    /// # Cost
    /// O(1), one square root.
    pub fn circles_meet(c1: Vec2, r1: f64, c2: Vec2, r2: f64) -> Option<[Vec2; 2]> {
        let d = c2 - c1;
        let dd = d.dot(d);
        if dd == 0.0 {
            return None;
        }
        let along = (r1 * r1 - r2 * r2 + dd) / (2.0 * dd);
        let half_squared = r1 * r1 / dd - along * along;
        if half_squared < 0.0 {
            return None;
        }
        let foot = c1 + d * along;
        let half = d.perpendicular() * sqrt(half_squared);
        Some([foot - half, foot + half])
    }

    /// The point (x, y, z) in space: the one place where a point of the plane gains a third coordinate, e.g. a point of
    /// a sketch or of a parameter plane drawn in the plane z = 0.
    #[inline]
    pub fn with_z(self, z: f64) -> Vec3 {
        Vec3::new(self.x, self.y, z)
    }

    /// The angle of the direction from the x axis, counterclockwise, in (−π, π]; 0 for the zero vector. As
    /// atan2(y, x), e.g. the angle of a point about the origin, or of a direction given in the local coordinates of a
    /// frame about its axis.
    #[inline]
    pub fn azimuth(self) -> f64 {
        atan2(self.y, self.x)
    }

    /// The signed area of the closed polygon through `corners`, the last back to the first: positive if it runs
    /// counterclockwise. By the shoelace formula ½ Σ pᵢ × pᵢ₊₁, summed in the order of the corners; 0 for fewer than
    /// three corners.
    ///
    /// # Cost
    /// O(corners), no allocation.
    pub fn signed_area(corners: impl IntoIterator<Item = Vec2>) -> f64 {
        let mut corners = corners.into_iter();
        let Some(first) = corners.next() else {
            return 0.0;
        };
        let (mut previous, mut twice) = (first, 0.0);
        for p in corners {
            twice += previous.cross(p);
            previous = p;
        }
        (twice + previous.cross(first)) / 2.0
    }

    /// The angle from the direction of `self` to that of `other`, counterclockwise, in (−π, π]; 0 if one of them is
    /// zero. As atan2(self × other, self · other): accurate also for small angles, where the arccosine of the dot
    /// product loses half the digits, and without normalizing.
    #[inline]
    pub fn angle(self, other: Vec2) -> f64 {
        atan2(self.cross(other), self.dot(other))
    }

    /// True if the points `self` and `other` are the same point within the tolerance `tol`: |self − other| ≤ tol, as
    /// [`Vec3::coincides`]. For two objects with tolerances of their own, `tol` is the **sum** of their tolerances.
    ///
    /// # Preconditions
    /// Both points are finite; `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// O(1), one square root.
    #[inline]
    pub fn coincides(self, other: Vec2, tol: f64) -> bool {
        classify((self - other).length(), tol) == Comparison::Within
    }

    /// Which of `places` lies nearest to `self`. Places that coincide within `tol` are one place, of which the first in
    /// the order of `places` is taken; two different places whose distances from `self` differ by at most `tol` are tied,
    /// and noise decides between them no more than the order does.
    ///
    /// # Returns
    /// The nearest place or a tie, by the indices in `places`; none without places.
    ///
    /// # Preconditions
    /// All points are finite; `tol` ≥ 0 and finite. For places and a point with tolerances of their own, `tol` is the
    /// **sum** of the tolerances of two of them.
    ///
    /// # Cost
    /// O(n) for n places, without allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{NearestPlace, Vec2};
    ///
    /// let places = [Vec2::new(-3.0, 0.0), Vec2::new(1.0, 0.0)];
    /// assert_eq!(Vec2::ZERO.nearest_of(&places, 1e-6), Some(NearestPlace::At(1)));
    /// assert_eq!(Vec2::new(-1.0, 5.0).nearest_of(&places, 1e-6), Some(NearestPlace::Tied(0, 1)));
    /// assert_eq!(Vec2::ZERO.nearest_of(&[], 1e-6), None);
    /// ```
    pub fn nearest_of(self, places: &[Vec2], tol: f64) -> Option<NearestPlace> {
        let distance = |i: usize| (places[i] - self).length();
        let nearest = (0..places.len()).min_by(|&i, &j| {
            compare_exact(
                distance(i),
                distance(j),
                "distances from one point, of which any within the tolerance of the smallest leads to the same answer",
            )
        })?;
        let same = |i: usize| places[i].coincides(places[nearest], tol);
        let other = (0..places.len()).find(|&i| {
            !same(i)
                && match compare_with_tolerance(distance(i), distance(nearest), tol) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                }
        });
        let first = (0..=nearest).find(|&i| same(i)).unwrap_or(nearest);
        Some(match other {
            Some(other) => NearestPlace::Tied(first.min(other), first.max(other)),
            None => NearestPlace::At(first),
        })
    }

    /// True if the directions `self` and `other` are parallel (or opposite) within the tolerance `tol` over the extent
    /// `size`: |self × other| · size ≤ tol, the sine of the angle between them times the extent, as
    /// [`Vec3::is_parallel_within`] with the cross product of the plane.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec2::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn is_parallel_within(self, other: Vec2, size: f64, tol: f64) -> bool {
        assert!(
            self.is_unit() && other.is_unit(),
            "directions are compared as unit vectors, got {self:?} and {other:?}"
        );
        classify(self.cross(other) * size, tol) == Comparison::Within
    }

    /// True if the directions `self` and `other` are perpendicular within the tolerance `tol` over the extent `size`:
    /// |self · other| · size ≤ tol, as [`Vec3::is_perpendicular_within`]. Exactly where [`Vec2::side_within`] is
    /// `Within`.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec2::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn is_perpendicular_within(self, other: Vec2, size: f64, tol: f64) -> bool {
        self.side_within(other, size, tol) == Comparison::Within
    }

    /// The side of the direction `self` against the line perpendicular to the direction `other`, within the tolerance
    /// `tol` over the extent `size`: the sign of self · other, `Within` where |self · other| · size ≤ tol, as
    /// [`Vec3::side_within`].
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec2::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn side_within(self, other: Vec2, size: f64, tol: f64) -> Comparison {
        assert!(
            self.is_unit() && other.is_unit(),
            "directions are compared as unit vectors, got {self:?} and {other:?}"
        );
        classify(self.dot(other) * size, tol)
    }

    /// True if the directions `self` and `other` point the same way within the tolerance `tol` over the extent `size`:
    /// parallel ([`Vec2::is_parallel_within`]) and self · other > 0, as [`Vec3::is_same_direction_within`].
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec2::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    pub fn is_same_direction_within(self, other: Vec2, size: f64, tol: f64) -> bool {
        // The sign of the dot product of parallel directions: ±1 within the angle the parallel test leaves open.
        self.is_parallel_within(other, size, tol) && self.dot(other) > 0.0
    }

    /// The coordinates x, y of every point in order: the flat lists that drawings take, e.g. the buffers of the
    /// protocol.
    ///
    /// # Cost
    /// One allocation of two numbers per point.
    pub fn flatten(points: impl IntoIterator<Item = Vec2>) -> Vec<f64> {
        points.into_iter().flat_map(<[f64; 2]>::from).collect()
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    #[inline]
    fn add(self, other: Vec2) -> Vec2 {
        Vec2::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Vec2 {
    type Output = Vec2;
    #[inline]
    fn sub(self, other: Vec2) -> Vec2 {
        Vec2::new(self.x - other.x, self.y - other.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Vec2;
    #[inline]
    fn mul(self, factor: f64) -> Vec2 {
        Vec2::new(self.x * factor, self.y * factor)
    }
}

impl Neg for Vec2 {
    type Output = Vec2;
    #[inline]
    fn neg(self) -> Vec2 {
        Vec2::new(-self.x, -self.y)
    }
}

/// The coordinates (x, y): the only conversion between `Vec2` and arrays, e.g. for files and the protocol.
impl From<[f64; 2]> for Vec2 {
    #[inline]
    fn from([x, y]: [f64; 2]) -> Vec2 {
        Vec2::new(x, y)
    }
}

/// The vector from its coordinates [x, y].
impl From<Vec2> for [f64; 2] {
    #[inline]
    fn from(v: Vec2) -> [f64; 2] {
        [v.x, v.y]
    }
}

/// A vector in space: a point or a direction, in mm.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    /// First coordinate.
    pub x: f64,
    /// Second coordinate.
    pub y: f64,
    /// Third coordinate.
    pub z: f64,
}

impl Vec3 {
    /// The centre and the middle of the arc of a sketch for an edge on a circle about `center` through `middle`,
    /// between the images `start` and `end` of its vertices. A sketch holds an arc with its ends at equal distance from
    /// its centre, its middle at equal distance from its ends and, in space, its centre in the plane of its start, its
    /// middle and its end, within the target of its solver, and a derived arc cannot move; a vertex lies on the curve
    /// of its edge only within its tolerance, which is ten times that target where the ends of a program were joined.
    /// Where both ends lie within the target of the circle and the centre within it of the plane through start, middle
    /// and end, the arc is the edge as it is: empty. Otherwise the centre moves to the nearest point in that plane at
    /// equal distance from the ends, and the middle to where that circle crosses the bisector in the plane on the side
    /// of the edge. In the plane of the circle the centre moves by no more than the ends lie off; an end off that plane
    /// tilts the plane of the arc about the chord, which moves the centre by that much times the ratio of the radius to
    /// the half chord.
    ///
    /// # Preconditions
    /// `start` and `end` are different points; `middle` lies off the straight line through them.
    ///
    /// # Cost
    /// O(1).
    pub fn arc_through_ends(center: Vec3, middle: Vec3, start: Vec3, end: Vec3) -> Option<(Vec3, Vec3)> {
        let along = end - start;
        let normal = (middle - start)
            .cross(along)
            .normalized()
            .expect("the middle of an arc lies off the chord between its ends, a precondition");
        let radius = (middle - center).length();
        let on_circle = |p: Vec3| classify((p - center).length() - radius, CONSTRAINT_TARGET) == Comparison::Within;
        let in_plane = classify((center - start).dot(normal), CONSTRAINT_TARGET) == Comparison::Within;
        if in_plane && on_circle(start) && on_circle(end) {
            return None;
        }
        let chord = (start + end) * 0.5;
        let across = normal
            .cross(along)
            .normalized()
            .expect("the ends of an arc are different points, a precondition");
        let moved = chord + across * (center - chord).dot(across);
        let radius = (start - moved).length();
        let through = match classify((middle - moved).dot(across), CONSTRAINT_TARGET) {
            Comparison::Less => moved - across * radius,
            // Off the centre by the radius of the arc, the middle is not within the target of it for any arc of a sketch.
            Comparison::Within | Comparison::Greater => moved + across * radius,
        };
        Some((moved, through))
    }

    /// The zero vector.
    pub const ZERO: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 0.0 };
    /// The unit vector along x.
    pub const X: Vec3 = Vec3 { x: 1.0, y: 0.0, z: 0.0 };
    /// The unit vector along y.
    pub const Y: Vec3 = Vec3 { x: 0.0, y: 1.0, z: 0.0 };
    /// The unit vector along z.
    pub const Z: Vec3 = Vec3 { x: 0.0, y: 0.0, z: 1.0 };

    /// The vector (x, y, z).
    pub const fn new(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3 { x, y, z }
    }

    /// Dot product, (x·x′ + y·y′) + z·z′, summed in this order.
    #[inline]
    pub fn dot(self, other: Vec3) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    /// Cross product, perpendicular to both by the right-hand rule.
    #[inline]
    pub fn cross(self, other: Vec3) -> Vec3 {
        Vec3::new(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x,
        )
    }

    /// Euclidean length.
    #[inline]
    pub fn length(self) -> f64 {
        sqrt(self.dot(self))
    }

    /// Distance to another point.
    #[inline]
    pub fn dist(self, other: Vec3) -> f64 {
        (self - other).length()
    }

    /// True if the points `self` and `other` are the same point within the tolerance `tol`: |self − other| ≤ tol
    /// ([`classify`] of the distance is `Within`). For two objects with tolerances of their own (two vertices, a
    /// vertex and an edge), `tol` is the **sum** of their tolerances: each may lie that far from where it is.
    ///
    /// # Preconditions
    /// Both points are finite; `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// O(1), one square root.
    #[inline]
    pub fn coincides(self, other: Vec3, tol: f64) -> bool {
        classify(self.dist(other), tol) == Comparison::Within
    }

    /// The centre of the circle through `a`, `b` and `c` in space; empty for three points on a line, which no circle
    /// passes through.
    ///
    /// # Cost
    /// O(1), no square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // On the middle of the hypotenuse of a right triangle.
    /// let corners = [Vec3::new(0.0, 0.0, 7.0), Vec3::new(4.0, 0.0, 7.0), Vec3::new(0.0, 2.0, 7.0)];
    /// assert_eq!(Vec3::circumcentre(corners[0], corners[1], corners[2]), Some(Vec3::new(2.0, 1.0, 7.0)));
    /// ```
    pub fn circumcentre(a: Vec3, b: Vec3, c: Vec3) -> Option<Vec3> {
        let (p, q) = (b - a, c - a);
        let n = p.cross(q);
        let d = 2.0 * n.dot(n);
        if d == 0.0 {
            return None;
        }
        Some(a + (q.cross(n) * p.dot(p) + n.cross(p) * q.dot(q)) * (1.0 / d))
    }

    /// The centre of the sphere through `a`, `b`, `c` and `d`; empty for four points in a plane, which no sphere passes
    /// through or many do.
    ///
    /// # Cost
    /// O(1), no square root.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // On the middle of the diagonal of a box.
    /// let corners = [Vec3::ZERO, Vec3::X * 2.0, Vec3::Y * 4.0, Vec3::Z * 6.0];
    /// let centre = Vec3::circumsphere_centre(corners[0], corners[1], corners[2], corners[3]);
    /// assert_eq!(centre, Some(Vec3::new(1.0, 2.0, 3.0)));
    /// ```
    pub fn circumsphere_centre(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Option<Vec3> {
        let (p, q, r) = (b - a, c - a, d - a);
        let volume = 2.0 * p.dot(q.cross(r));
        if volume == 0.0 {
            return None;
        }
        let sum = q.cross(r) * p.dot(p) + r.cross(p) * q.dot(q) + p.cross(q) * r.dot(r);
        Some(a + sum * (1.0 / volume))
    }

    /// The smallest ball that holds all of `points`: its centre and its radius, the distance of the farthest of them.
    /// Its centre is the point from which the farthest of them is as near as from no other. Empty without a point.
    ///
    /// At most four of the points carry it: it is the smallest ball around them alone. The search goes from one such
    /// group to the next:
    /// 1. The ball around the first point alone.
    /// 2. Where no point lies outside, that is the ball.
    /// 3. Otherwise the point farthest outside joins the group; the smallest ball around those at most five is the next
    ///    one, and those that carry it the next group. The ball grows with every step, so no group comes twice.
    ///
    /// # Cost
    /// Per step a distance to every point and up to 25 balls around at most five. A step per point that the ball before
    /// did not hold; a handful, however many points there are.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // The third point lies within the ball over the other two.
    /// let points = [Vec3::X * -3.0, Vec3::X * 3.0, Vec3::Y * 2.0];
    /// assert_eq!(Vec3::smallest_ball(&points), Some((Vec3::ZERO, 3.0)));
    /// ```
    pub fn smallest_ball(points: &[Vec3]) -> Option<(Vec3, f64)> {
        let mut group = vec![*points.first()?];
        let (mut centre, mut radius) = (group[0], 0.0);
        loop {
            let (mut farthest, mut reach) = (centre, 0.0);
            for &point in points {
                let distance = point.dist(centre);
                if distance > reach {
                    (farthest, reach) = (point, distance);
                }
            }
            if reach <= radius {
                return Some((centre, reach));
            }
            group.push(farthest);
            let (next, next_radius, carried_by) = Vec3::ball_around_few(&group);
            // Only rounding puts the farthest point outside a ball that does not grow for it.
            if next_radius <= radius {
                return Some((centre, reach));
            }
            (centre, radius, group) = (next, next_radius, carried_by);
        }
    }

    /// The smallest ball around `points` with those of them that carry it, at most four. It is the smallest one
    /// through two, three or four of them that holds all: every centre counts with its farthest point, so that one
    /// which rounding throws off is no nearer than another.
    ///
    /// # Preconditions
    /// There are at least two points.
    ///
    /// # Cost
    /// O(n⁵) distances for n points.
    fn ball_around_few(points: &[Vec3]) -> (Vec3, f64, Vec<Vec3>) {
        let mut best = (points[0], f64::INFINITY, Vec::new());
        let mut consider = |centre: Option<Vec3>, through: &[Vec3]| {
            let Some(centre) = centre.filter(|centre| centre.is_finite()) else {
                return;
            };
            let radius = points.iter().map(|p| p.dist(centre)).fold(0.0, f64::max);
            if radius < best.1 {
                best = (centre, radius, through.to_vec());
            }
        };
        for (i, &a) in points.iter().enumerate() {
            for (j, &b) in points[..i].iter().enumerate() {
                consider(Some((a + b) * 0.5), &[a, b]);
                for (k, &c) in points[..j].iter().enumerate() {
                    consider(Vec3::circumcentre(a, b, c), &[a, b, c]);
                    for &d in &points[..k] {
                        consider(Vec3::circumsphere_centre(a, b, c, d), &[a, b, c, d]);
                    }
                }
            }
        }
        best
    }

    /// The centroid of points, each of the same weight: their sum in the order given, divided by their number.
    ///
    /// # Parameters
    /// - `points`: the points, in model units.
    ///
    /// # Preconditions
    /// At least one point; the points are finite.
    ///
    /// # Cost
    /// O(n), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// let centre = Vec3::centroid([Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0), Vec3::new(2.0, 3.0, 0.0)]);
    /// assert_eq!(centre, Vec3::new(2.0, 1.0, 0.0));
    /// ```
    pub fn centroid(points: impl IntoIterator<Item = Vec3>) -> Vec3 {
        let (mut sum, mut count) = (Vec3::ZERO, 0_usize);
        for point in points {
            sum = sum + point;
            count += 1;
        }
        assert!(count > 0, "the centroid of no point is undefined");
        sum * (1.0 / count as f64)
    }

    /// The parameter s ∈ [0, 1] of the point a + s·(b − a) of the segment from `a` to `b` nearest to `self`: the foot
    /// on its line, clamped to the segment where it lies beyond an end; 0 if the segment has no length.
    ///
    /// # Cost
    /// O(1).
    pub fn segment_parameter(self, a: Vec3, b: Vec3) -> f64 {
        let d = b - a;
        let len2 = d.dot(d);
        if len2 == 0.0 {
            return 0.0;
        }
        ((self - a).dot(d) / len2).clamp(0.0, 1.0)
    }

    /// Distance to the segment from `a` to `b`: to its nearest point ([`Vec3::segment_parameter`]), an end where the
    /// foot on its line lies beyond it; to `a` if the segment has no length.
    ///
    /// # Cost
    /// O(1).
    pub fn dist_to_segment(self, a: Vec3, b: Vec3) -> f64 {
        self.dist(a + (b - a) * self.segment_parameter(a, b))
    }

    /// The vector scaled to length 1. Empty if the length is 0.
    #[inline]
    pub fn normalized(self) -> Option<Vec3> {
        let length = self.length();
        (length > 0.0).then(|| self * (1.0 / length))
    }

    /// True if the length is 1 within [`ANGULAR_RESOLUTION`]: a direction, e.g. an axis of a frame or of a cone.
    /// Relative deviations of a unit vector after normalizing and rigid motions are a few ulps, far below it; the
    /// squared length is compared, which deviates twice as much as the length near 1.
    #[inline]
    pub fn is_unit(self) -> bool {
        (self.dot(self) - 1.0).abs() <= ANGULAR_RESOLUTION
    }

    /// True if all three coordinates are finite.
    #[inline]
    pub fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }

    /// The part of the vector perpendicular to the direction `unit`: v − u·(v·u).
    ///
    /// # Preconditions
    /// `unit` has length 1 ([`Vec3::is_unit`]).
    #[inline]
    pub fn perpendicular_to(self, unit: Vec3) -> Vec3 {
        assert!(unit.is_unit(), "a vector is split along a unit vector, got {unit:?}");
        self - unit * self.dot(unit)
    }

    /// The centre of the circular arc that leaves `from` in the direction `along` and ends at `to`, and the point in
    /// the middle of the arc. The arc lies in the plane of the three; it covers more than a half turn where `to` lies
    /// behind `from`. Empty where `to` lies on the line along which the arc would leave: no arc comes back to it.
    ///
    /// The centre lies across `along`, equally far from both points: r = |c|² / (2 h) for the chord c and its height h
    /// over the line. The middle lies on the bisector of the chord, on the side to which the arc leaves.
    ///
    /// # Preconditions
    /// `along` has length 1 ([`Vec3::is_unit`]).
    ///
    /// # Cost
    /// O(1), two square roots.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // A quarter of a turn to the left.
    /// let (centre, middle) = Vec3::arc_leaving(Vec3::ZERO, Vec3::X, Vec3::new(5.0, 5.0, 0.0)).unwrap();
    /// assert!(centre.dist(Vec3::new(0.0, 5.0, 0.0)) < 1e-12);
    /// assert!((middle.dist(centre) - 5.0).abs() < 1e-12 && middle.x > middle.y);
    /// // Straight on there is no arc.
    /// assert!(Vec3::arc_leaving(Vec3::ZERO, Vec3::X, Vec3::X * 3.0).is_none());
    /// ```
    pub fn arc_leaving(from: Vec3, along: Vec3, to: Vec3) -> Option<(Vec3, Vec3)> {
        let chord = to - from;
        let across = chord.perpendicular_to(along);
        let height = across.length();
        if height == 0.0 {
            return None;
        }
        let across = across * (1.0 / height);
        let length = chord.length();
        let radius = length * length / (2.0 * height);
        let centre = from + across * radius;
        let away = (along * height - across * chord.dot(along)) * (1.0 / length);
        Some((centre, centre + away * radius))
    }

    /// True if the directions `self` and `other` are parallel (or opposite) within the tolerance `tol` over the extent
    /// `size`: |self × other| · size ≤ tol, the sine of the angle between them times the extent over which the
    /// deviation shows. The rule of the tolerance model for directions: two directions are the same if what they
    /// differ by over the size that matters (e.g. the diagonal of a search region or of a face) stays within the
    /// tolerance, not by an angle alone.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec3::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn is_parallel_within(self, other: Vec3, size: f64, tol: f64) -> bool {
        assert!(
            self.is_unit() && other.is_unit(),
            "directions are compared as unit vectors, got {self:?} and {other:?}"
        );
        classify(self.cross(other).length() * size, tol) == Comparison::Within
    }

    /// True if the directions `self` and `other` are perpendicular within the tolerance `tol` over the extent `size`:
    /// |self · other| · size ≤ tol, the sine of the angle by which they miss the right angle times the extent, by the
    /// same rule as [`Vec3::is_parallel_within`], e.g. a line that lies in a plane with this normal. Exactly where
    /// [`Vec3::side_within`] is `Within`.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec3::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn is_perpendicular_within(self, other: Vec3, size: f64, tol: f64) -> bool {
        self.side_within(other, size, tol) == Comparison::Within
    }

    /// The side of the direction `self` against the plane perpendicular to the direction `other`, within the tolerance
    /// `tol` over the extent `size`: the sign of self · other, `Within` where |self · other| · size ≤ tol (they are
    /// perpendicular by [`Vec3::is_perpendicular_within`], and the measurement does not tell the sides apart).
    /// `Greater` where `self` points to the side of `other`, e.g. a tangent leaving a face to the side of its normal.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec3::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn side_within(self, other: Vec3, size: f64, tol: f64) -> Comparison {
        assert!(
            self.is_unit() && other.is_unit(),
            "directions are compared as unit vectors, got {self:?} and {other:?}"
        );
        classify(self.dot(other) * size, tol)
    }

    /// True if the directions `self` and `other` point the same way within the tolerance `tol` over the extent `size`:
    /// parallel ([`Vec3::is_parallel_within`]) and self · other > 0, e.g. a tangent that continues along another one.
    /// For the opposite direction ask with `-other`.
    ///
    /// Over an extent greater than √2 · `tol`, parallel directions have |self · other| ≥ √(1 − (tol / size)²) > 1/√2,
    /// so the sign is far from the rounding and the answer is decided. Over an extent of at most √2 · `tol`, every two
    /// directions are parallel by the rule of the tolerance model, and the answer is the sign of self · other alone:
    /// the lever is shorter than the tolerance, and no direction differs from another over it. A caller that compares
    /// directions there has no extent to decide by; that is its precondition to keep, not a third answer.
    ///
    /// # Preconditions
    /// `self` and `other` have length 1 ([`Vec3::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(1), one square root.
    pub fn is_same_direction_within(self, other: Vec3, size: f64, tol: f64) -> bool {
        // The sign of the dot product of parallel directions: ±1 within the angle the parallel test leaves open.
        self.is_parallel_within(other, size, tol) && self.dot(other) > 0.0
    }

    /// The parameters (s, t) of the points `pa` + s · `da` and `pb` + t · `db` of two straight lines that lie nearest to
    /// each other: of their crossing where they meet, as in the plane.
    ///
    /// # Preconditions
    /// The directions are not parallel: da × db is not zero (whoever calls decides parallel with a tolerance first).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // The x axis and the line along y at z = 2 through x = 3 are nearest at x = 3 on both.
    /// let (s, t) = Vec3::nearest_on_lines(Vec3::ZERO, Vec3::X, Vec3::new(3.0, -1.0, 2.0), Vec3::Y);
    /// assert_eq!((s, t), (3.0, 1.0));
    /// ```
    pub fn nearest_on_lines(pa: Vec3, da: Vec3, pb: Vec3, db: Vec3) -> (f64, f64) {
        // The offset between the points is perpendicular to both directions: (w + s·da − t·db) · da = 0 and · db = 0.
        let w = pa - pb;
        let (a, b, c) = (da.dot(da), da.dot(db), db.dot(db));
        let (d, e) = (da.dot(w), db.dot(w));
        let determinant = a * c - b * b;
        assert!(
            determinant.is_finite() && determinant.abs() > 0.0,
            "the nearest points of two lines need directions that are not parallel, got {da:?} and {db:?}"
        );
        ((b * e - c * d) / determinant, (a * e - b * d) / determinant)
    }

    /// The point of the straight line through `origin` along `direction` that lies nearest to `self`: the foot of the
    /// perpendicular from `self`, e.g. where a ray of the pointer passes a point.
    ///
    /// # Preconditions
    /// `direction` has length 1 ([`Vec3::is_unit`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// let foot = Vec3::new(3.0, 4.0, 5.0).nearest_on_line(Vec3::new(0.0, 0.0, 1.0), Vec3::X);
    /// assert_eq!(foot, Vec3::new(3.0, 0.0, 1.0));
    /// ```
    pub fn nearest_on_line(self, origin: Vec3, direction: Vec3) -> Vec3 {
        assert!(
            direction.is_unit(),
            "the direction of a line is a unit vector, got {direction:?}"
        );
        origin + direction * (self - origin).dot(direction)
    }

    /// A unit vector perpendicular to the direction `self`, e.g. the first axis of a basis of the plane with normal
    /// `self`: `self` × the coordinate axis along which `self` is smallest (the first of equals), normalized. That axis
    /// makes an angle of at least about 55° with `self`, so the cross product never comes close to zero. Deterministic,
    /// but otherwise arbitrary: callers that need a particular direction choose it themselves.
    ///
    /// # Preconditions
    /// `self` has length 1 ([`Vec3::is_unit`]).
    ///
    /// # Cost
    /// O(1).
    pub fn any_perpendicular(self) -> Vec3 {
        assert!(
            self.is_unit(),
            "a perpendicular is found to a unit vector, got {self:?}"
        );
        let (x, y, z) = (self.x.abs(), self.y.abs(), self.z.abs());
        let axis = if x <= y && x <= z {
            Vec3::X
        } else if y <= z {
            Vec3::Y
        } else {
            Vec3::Z
        };
        self.cross(axis)
            .normalized()
            .expect("a unit vector is not parallel to the axis along which it is smallest")
    }

    /// A direction that none of the half-spaces with the outer unit normals `outward` ends, within the tolerance `tol`
    /// over the extent `size`: a unit vector d with n · d · size ≤ `tol` for every n of `outward`
    /// ([`Vec3::side_within`], `Less` or `Within`). What the half-spaces hold in common is unbounded along it. Where
    /// there is none, the half-spaces end every direction: their normals span the space with positive weights, as
    /// those of the faces of a box do.
    ///
    /// The directions that no half-space ends are a cone. A cone that holds more than its tip holds a direction along
    /// two of the planes, n × m or m × n for two normals n and m that are not parallel; where all normals lie along
    /// one line, it holds every direction across that line, and without a normal every direction. Those are the
    /// candidates, tried in the order of `outward`.
    ///
    /// # Returns
    /// The first candidate that no half-space ends; none where each is ended by one.
    ///
    /// # Preconditions
    /// Every vector of `outward` has length 1 ([`Vec3::is_unit`]); `size` ≥ 0.
    ///
    /// # Cost
    /// O(n³) dot products for n normals, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // The faces of a box end every direction; without its top it is open upwards.
    /// let box_faces = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z];
    /// assert_eq!(Vec3::open_direction(&box_faces, 100.0, 1e-6), None);
    /// assert_eq!(Vec3::open_direction(&box_faces[..5], 100.0, 1e-6), Some(-Vec3::Z));
    /// ```
    pub fn open_direction(outward: &[Vec3], size: f64, tol: f64) -> Option<Vec3> {
        let is_open = |direction: Vec3| {
            outward
                .iter()
                .all(|normal| match normal.side_within(direction, size, tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                })
        };
        let mut across_each_other = false;
        for (i, normal) in outward.iter().enumerate() {
            for other in &outward[i + 1..] {
                if normal.is_parallel_within(*other, size, tol) {
                    continue;
                }
                let Some(along) = normal.cross(*other).normalized() else {
                    continue;
                };
                across_each_other = true;
                if let Some(open) = [along, -along].into_iter().find(|&direction| is_open(direction)) {
                    return Some(open);
                }
            }
        }
        if across_each_other {
            return None;
        }
        // Every normal lies along one line: nothing ends a direction across it.
        Some(outward.first().map_or(Vec3::Z, |normal| normal.any_perpendicular()))
    }

    /// The angle between the directions of `self` and `other`, in [0, π]; 0 if one of them is zero. As
    /// atan2(|self × other|, self · other): accurate also for small angles, where the arccosine of the dot product
    /// loses half the digits, and without normalizing.
    #[inline]
    pub fn angle(self, other: Vec3) -> f64 {
        atan2(self.cross(other).length(), self.dot(other))
    }

    /// The angle by which `self` turns about `axis` into `other`, right-handed about `axis`, in (−π, π]: atan2(axis ·
    /// (self × other), self · other). For `self` and `other` across a unit `axis` it is the signed angle between them;
    /// otherwise it is that of their parts across the axis, scaled as the dot product scales them, which keeps its sign
    /// and its zero. 0 if one of them is zero. Accurate also for small angles and passes a half turn without a jump of
    /// the axis, as the unsigned [`Vec3::angle`] cannot.
    ///
    /// # Preconditions
    /// `axis` has the length 1 where the result is to be the angle between parts across it that are not perpendicular
    /// to each other; its sign alone matters where they are.
    #[inline]
    pub fn angle_about(self, other: Vec3, axis: Vec3) -> f64 {
        atan2(axis.dot(self.cross(other)), self.dot(other))
    }

    /// The length of the closed polygon through `corners`: the sum of the lengths of its sides, the last joined to the
    /// first.
    ///
    /// # Parameters
    /// - `corners`: the corners of the polygon in order.
    ///
    /// # Returns
    /// The perimeter; zero for fewer than two corners.
    ///
    /// # Cost
    /// O(corners), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// let square = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
    /// assert_eq!(Vec3::perimeter(&square), 4.0);
    /// ```
    pub fn perimeter(corners: &[Vec3]) -> f64 {
        if corners.len() < 2 {
            return 0.0;
        }
        (0..corners.len())
            .map(|k| corners[k].dist(corners[(k + 1) % corners.len()]))
            .sum()
    }

    /// The area vector of the closed polygon through `corners`: half the sum of p × q over its sides p → q. Its
    /// direction is the normal of the polygon (the one the corners run counter-clockwise about), its length the area;
    /// for a polygon that is not planar it is the area of the polygon's projection onto the best-fitting direction
    /// (the method of Newell), so it is defined for every closed polyline and independent of where the sum starts.
    ///
    /// # Parameters
    /// - `corners`: the corners of the polygon in order; the last is joined to the first.
    ///
    /// # Returns
    /// The area vector; zero for fewer than three corners and for a polygon that is folded flat.
    ///
    /// # Cost
    /// O(corners), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // The unit square in the plane z = 1 has area 1 and its normal is +z when it is run counter-clockwise.
    /// let square = [
    ///     Vec3::new(0.0, 0.0, 1.0),
    ///     Vec3::new(1.0, 0.0, 1.0),
    ///     Vec3::new(1.0, 1.0, 1.0),
    ///     Vec3::new(0.0, 1.0, 1.0),
    /// ];
    /// assert_eq!(Vec3::area_vector(square), Vec3::new(0.0, 0.0, 1.0));
    /// ```
    pub fn area_vector(corners: impl IntoIterator<Item = Vec3>) -> Vec3 {
        let mut corners = corners.into_iter();
        let Some(first) = corners.next() else {
            return Vec3::ZERO;
        };
        let mut sum = Vec3::ZERO;
        let mut previous = first;
        for corner in corners {
            sum = sum + previous.cross(corner);
            previous = corner;
        }
        sum = sum + previous.cross(first);
        sum * HALF
    }

    /// The longest side of the triangle `corners` and the width of the triangle across that side: its height over it,
    /// twice its area over the side. E.g. to tell a triangle too narrow to matter at a tolerance, whichever way it
    /// faces.
    ///
    /// # Returns
    /// The length of the longest side and the height over it: a height of 0 for corners on a line, both 0 for three
    /// corners at one point.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Vec3;
    ///
    /// // A right triangle with the legs 3 and 4: its longest side is 5 and the height over it 12 / 5.
    /// let corners = [Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
    /// let (longest, width) = Vec3::longest_side_and_width(corners);
    /// assert_eq!(longest, 5.0);
    /// assert!((width - 2.4).abs() < 1e-15);
    /// ```
    pub fn longest_side_and_width(corners: [Vec3; 3]) -> (f64, f64) {
        let longest = crate::compare::largest_exact(
            (0..3).map(|i| corners[i].dist(corners[(i + 1) % 3])),
            0.0,
            "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
        );
        match compare_exact(
            longest,
            0.0,
            "a length, exactly 0 where the corners of a triangle are one point",
        ) {
            Ordering::Greater => (longest, 2.0 * Vec3::area_vector(corners).length() / longest),
            Ordering::Less | Ordering::Equal => (0.0, 0.0),
        }
    }

    /// The angle of (x, y) from the x axis, counterclockwise about z, in (−π, π]; 0 for a vector along z. Applied
    /// to the local coordinates of a frame, the angle about its axis: the inverse of `Frame::radial`. The
    /// [`Vec2::azimuth`] of [`Vec3::xy`].
    #[inline]
    pub fn azimuth(self) -> f64 {
        self.xy().azimuth()
    }

    /// The largest absolute coordinate (the maximum norm), e.g. how far two points lie apart in the coordinate that
    /// differs most. NaN if a coordinate is NaN.
    #[inline]
    pub fn max_norm(self) -> f64 {
        crate::linalg::max_abs(&[self.x, self.y, self.z])
    }

    /// The coordinates x and y, z dropped: the one place where a point in space becomes a point of the plane, e.g. the
    /// local coordinates of a point in the plane of a frame, or a point of a sketch.
    #[inline]
    pub fn xy(self) -> Vec2 {
        Vec2::new(self.x, self.y)
    }

    /// The length of (x, y): the distance from the z axis. Applied to the local coordinates of a frame, the distance
    /// from its axis, e.g. the radius of the circle about the axis of a surface of revolution through the point.
    #[inline]
    pub fn radial_distance(self) -> f64 {
        self.xy().length()
    }

    /// The coordinates x, y, z of every point in order: the flat lists that drawings take, e.g. the trace and the
    /// buffers of the protocol.
    ///
    /// # Cost
    /// One allocation of three numbers per point.
    pub fn flatten(points: impl IntoIterator<Item = Vec3>) -> Vec<f64> {
        points.into_iter().flat_map(<[f64; 3]>::from).collect()
    }

    /// The lexicographic order by x, then y, then z, each compared exactly with `f64::total_cmp` (−0 before +0, NaN
    /// last): a total order, so that sorting points is deterministic.
    pub fn total_cmp(&self, other: &Vec3) -> Ordering {
        self.x
            .total_cmp(&other.x)
            .then(self.y.total_cmp(&other.y))
            .then(self.z.total_cmp(&other.z))
    }

    /// The coordinate with index 0 (x), 1 (y) or 2 (z).
    ///
    /// # Preconditions
    /// `axis` < 3.
    #[inline]
    pub fn component(self, axis: usize) -> f64 {
        match axis {
            0 => self.x,
            1 => self.y,
            2 => self.z,
            _ => panic!("a vector in space has the axes 0, 1 and 2, not {axis}"),
        }
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    #[inline]
    fn add(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }
}

impl Sub for Vec3 {
    type Output = Vec3;
    #[inline]
    fn sub(self, other: Vec3) -> Vec3 {
        Vec3::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Vec3;
    #[inline]
    fn mul(self, factor: f64) -> Vec3 {
        Vec3::new(self.x * factor, self.y * factor, self.z * factor)
    }
}

/// Coordinate `axis` (0, 1, 2), as [`Vec3::component`].
impl Index<usize> for Vec3 {
    type Output = f64;
    #[inline]
    fn index(&self, axis: usize) -> &f64 {
        match axis {
            0 => &self.x,
            1 => &self.y,
            2 => &self.z,
            _ => panic!("a vector in space has the axes 0, 1 and 2, not {axis}"),
        }
    }
}

impl Neg for Vec3 {
    type Output = Vec3;
    #[inline]
    fn neg(self) -> Vec3 {
        Vec3::new(-self.x, -self.y, -self.z)
    }
}

/// The coordinates (x, y, z): the only conversion between `Vec3` and arrays, e.g. for files, the protocol and the
/// trace.
impl From<[f64; 3]> for Vec3 {
    #[inline]
    fn from([x, y, z]: [f64; 3]) -> Vec3 {
        Vec3::new(x, y, z)
    }
}

/// The vector from its coordinates [x, y, z].
impl From<Vec3> for [f64; 3] {
    #[inline]
    fn from(v: Vec3) -> [f64; 3] {
        [v.x, v.y, v.z]
    }
}

/// The factor of the area of a triangle: half the cross product of two of its sides.
const HALF: f64 = 0.5;

#[cfg(test)]
mod tests {
    use super::*;

    /// The outer normals of the faces of a box along the axes.
    const BOX_FACES: [Vec3; 6] = [
        Vec3::X,
        Vec3 {
            x: -1.0,
            y: 0.0,
            z: 0.0,
        },
        Vec3::Y,
        Vec3 {
            x: 0.0,
            y: -1.0,
            z: 0.0,
        },
        Vec3::Z,
        Vec3 {
            x: 0.0,
            y: 0.0,
            z: -1.0,
        },
    ];

    /// Whether no half-space of `outward` ends the direction `direction`, by the dot products themselves.
    fn ends_nowhere(outward: &[Vec3], direction: Vec3) -> bool {
        outward.iter().all(|normal| normal.dot(direction) <= 1e-12)
    }

    #[test]
    fn the_faces_of_a_box_end_every_direction_and_without_one_face_it_is_open_towards_it() {
        assert_eq!(Vec3::open_direction(&BOX_FACES, 100.0, 1e-6), None);
        for missing in 0..6 {
            let rest: Vec<Vec3> = (0..6).filter(|&k| k != missing).map(|k| BOX_FACES[k]).collect();
            let open = Vec3::open_direction(&rest, 100.0, 1e-6).expect("open towards the missing face");
            assert!(open.dist(BOX_FACES[missing]) < 1e-12, "{open:?} for {missing}");
        }
    }

    #[test]
    fn four_faces_whose_normals_span_the_space_with_positive_weights_end_every_direction() {
        // The faces of a tetrahedron: three walls leaning in over a floor. Any three of them leave a direction open.
        let wall = |turn: f64| {
            let (sin, cos) = crate::math::sin_cos(turn);
            Vec3::new(cos, sin, 0.5).normalized().expect("not zero")
        };
        let third = std::f64::consts::TAU / 3.0;
        let faces = [wall(0.0), wall(third), wall(2.0 * third), -Vec3::Z];
        assert_eq!(Vec3::open_direction(&faces, 100.0, 1e-6), None);
        for missing in 0..4 {
            let rest: Vec<Vec3> = (0..4).filter(|&k| k != missing).map(|k| faces[k]).collect();
            let open = Vec3::open_direction(&rest, 100.0, 1e-6).expect("three faces bound nothing");
            assert!(open.is_unit() && ends_nowhere(&rest, open), "{open:?} for {missing}");
            assert!(faces[missing].dot(open) > 0.0, "the missing face would end it");
        }
    }

    #[test]
    fn normals_in_one_plane_leave_the_direction_across_it_open_and_normals_along_one_line_every_direction_across() {
        // The four walls of a shaft along z: open along z, whichever way.
        let shaft = &BOX_FACES[..4];
        let open = Vec3::open_direction(shaft, 100.0, 1e-6).expect("a shaft is open along its axis");
        assert!(open.dist(Vec3::Z) < 1e-12 || open.dist(-Vec3::Z) < 1e-12, "{open:?}");
        // A slab between two parallel planes, one half-space and no half-space at all.
        for normals in [&[Vec3::Z, -Vec3::Z][..], &[Vec3::Z][..], &[][..]] {
            let open = Vec3::open_direction(normals, 100.0, 1e-6).expect("open");
            assert!(
                open.is_unit() && ends_nowhere(normals, open),
                "{open:?} for {normals:?}"
            );
        }
    }

    #[test]
    fn a_face_that_ends_a_direction_by_less_than_the_tolerance_over_the_extent_leaves_it_open() {
        // A box whose top leans by 1e-9: over an extent of 100 it closes the shaft below it by 1e-7 across, less than
        // the tolerance 1e-6, so the direction along the lean stays open; over an extent of 1e5 it ends it.
        let lean = 1e-9;
        let top = Vec3::new(lean, 0.0, 1.0).normalized().expect("not zero");
        let faces = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, -Vec3::Z, top];
        assert_eq!(Vec3::open_direction(&faces, 1e5, 1e-6), None);
        let without_a_wall = [-Vec3::X, Vec3::Y, -Vec3::Y, -Vec3::Z, top];
        let open = Vec3::open_direction(&without_a_wall, 100.0, 1e-6).expect("open towards the missing wall");
        assert!(open.dot(Vec3::X) > 0.99, "{open:?}");
        // The exact direction along the top and the floor is ended by neither; the top ends +x by `lean` only.
        assert!(top.dot(Vec3::X) > 0.0);
    }

    #[test]
    fn the_centroid_of_one_point_is_that_point_and_of_several_their_mean() {
        let p = Vec3::new(0.1, -2.5, 7.0);
        assert_eq!(Vec3::centroid([p]), p);
        let square = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        assert_eq!(Vec3::centroid(square), Vec3::new(0.5, 0.5, 0.0));
    }

    #[test]
    #[should_panic(expected = "the centroid of no point")]
    fn the_centroid_of_no_point_is_a_precondition_violation() {
        let _ = Vec3::centroid(std::iter::empty());
    }

    #[test]
    fn the_area_vector_of_a_polygon_is_its_normal_times_its_area() {
        let square = [
            Vec3::ZERO,
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 3.0, 0.0),
            Vec3::new(0.0, 3.0, 0.0),
        ];
        assert_eq!(Vec3::area_vector(square), Vec3::new(0.0, 0.0, 6.0));
        // The other way round it faces the other way.
        assert_eq!(Vec3::area_vector(square.into_iter().rev()), Vec3::new(0.0, 0.0, -6.0));
        // The start of the sum does not matter, nor does the position of the plane.
        let moved = [square[2], square[3], square[0], square[1]].map(|p| p + Vec3::new(5.0, -1.0, 4.0));
        assert_eq!(Vec3::area_vector(moved), Vec3::new(0.0, 0.0, 6.0));
        // A triangle is half the cross product of two of its sides.
        let triangle = [Vec3::ZERO, Vec3::X, Vec3::Y];
        assert_eq!(Vec3::area_vector(triangle), Vec3::new(0.0, 0.0, 0.5));
    }

    #[test]
    fn the_longest_side_and_the_width_of_a_triangle_are_its_base_and_its_height() {
        // Wherever the triangle lies and whichever corner comes first.
        let corners = [Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
        for first in 0..3 {
            let turned = [0, 1, 2].map(|k| corners[(first + k) % 3] + Vec3::new(1.0, -2.0, 7.0));
            let (longest, width) = Vec3::longest_side_and_width(turned);
            assert!((longest - 5.0).abs() < 1e-14);
            assert!((width - 2.4).abs() < 1e-14);
        }
        // Corners on a line have a longest side and no width; corners at one point have neither.
        assert_eq!(
            Vec3::longest_side_and_width([Vec3::ZERO, Vec3::X, Vec3::X * 3.0]),
            (3.0, 0.0)
        );
        assert_eq!(Vec3::longest_side_and_width([Vec3::Y; 3]), (0.0, 0.0));
    }

    #[test]
    fn the_perimeter_of_a_polygon_closes_it() {
        assert_eq!(Vec3::perimeter(&[]), 0.0);
        assert_eq!(Vec3::perimeter(&[Vec3::X]), 0.0);
        // Two corners are a segment run there and back.
        assert_eq!(Vec3::perimeter(&[Vec3::ZERO, Vec3::new(3.0, 4.0, 0.0)]), 10.0);
        let triangle = [Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(3.0, 4.0, 0.0)];
        assert_eq!(Vec3::perimeter(&triangle), 12.0);
    }

    #[test]
    fn the_area_vector_of_less_than_three_corners_or_a_flat_fold_is_zero() {
        assert_eq!(Vec3::area_vector([]), Vec3::ZERO);
        assert_eq!(Vec3::area_vector([Vec3::X]), Vec3::ZERO);
        assert_eq!(Vec3::area_vector([Vec3::X, Vec3::Y]), Vec3::ZERO);
        assert_eq!(Vec3::area_vector([Vec3::ZERO, Vec3::X, Vec3::X * 2.0]), Vec3::ZERO);
    }

    #[test]
    fn the_area_vector_of_a_skew_quadrilateral_is_half_the_cross_of_its_diagonals() {
        let (a, b, c, d) = (
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.5),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.5),
        );
        let expected = (c - a).cross(d - b) * 0.5;
        assert!((Vec3::area_vector([a, b, c, d]) - expected).length() < 1e-15);
    }

    #[test]
    fn the_nearest_points_of_skew_lines_are_joined_across_both_and_crossing_lines_meet() {
        let (pa, da) = (Vec3::new(1.0, 2.0, 0.0), Vec3::new(2.0, 1.0, 0.5));
        let (pb, db) = (Vec3::new(-1.0, 4.0, 3.0), Vec3::new(0.0, -1.0, 2.0));
        let (s, t) = Vec3::nearest_on_lines(pa, da, pb, db);
        let join = (pb + db * t) - (pa + da * s);
        assert!(join.dot(da).abs() < 1e-12 && join.dot(db).abs() < 1e-12, "{join:?}");
        // Lines in a plane meet: the nearest points are their crossing.
        let (s, t) = Vec3::nearest_on_lines(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0), Vec3::new(4.0, 0.0, 0.0), -Vec3::X);
        assert_eq!((s, t), (0.0, 4.0));
    }

    #[test]
    fn the_nearest_point_of_a_line_is_the_foot_of_the_perpendicular_and_a_point_on_it_its_own() {
        let (origin, direction) = (Vec3::new(1.0, -2.0, 0.5), Vec3::new(2.0, 1.0, -2.0) * (1.0 / 3.0));
        let p = Vec3::new(4.0, 0.0, 7.0);
        let foot = p.nearest_on_line(origin, direction);
        assert!((p - foot).dot(direction).abs() < 1e-12);
        assert!(
            (foot - origin).cross(direction).length() < 1e-12,
            "the foot lies on the line"
        );
        let on = origin + direction * 2.5;
        assert!(on.nearest_on_line(origin, direction).dist(on) < 1e-12);
    }

    #[test]
    #[should_panic(expected = "unit vector")]
    fn the_nearest_point_of_a_line_needs_a_unit_direction() {
        Vec3::ZERO.nearest_on_line(Vec3::ZERO, Vec3::X * 2.0);
    }

    #[test]
    #[should_panic(expected = "not parallel")]
    fn parallel_lines_have_no_nearest_points() {
        Vec3::nearest_on_lines(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X * 2.0);
    }

    #[test]
    fn indexing_is_the_component() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!([a[0], a[1], a[2]], [a.component(0), a.component(1), a.component(2)]);
    }

    #[test]
    #[should_panic(expected = "axes 0, 1 and 2")]
    fn indexing_beyond_the_third_axis_is_a_bug() {
        let _ = Vec3::X[3];
    }

    #[test]
    fn the_nearest_of_places_is_one_place_a_tie_or_none() {
        let places = [Vec2::new(4.0, 0.0), Vec2::new(0.0, 1.0), Vec2::new(0.0, -2.0)];
        assert_eq!(Vec2::ZERO.nearest_of(&places, 1e-6), Some(NearestPlace::At(1)));
        assert_eq!(
            Vec2::new(0.0, -0.5).nearest_of(&places, 1e-6),
            Some(NearestPlace::Tied(1, 2))
        );
        // Off the bisector by more than the tolerance there is a nearer one, by less there is none.
        assert_eq!(
            Vec2::new(0.0, -0.5 - 1e-6).nearest_of(&places, 1e-6),
            Some(NearestPlace::At(2))
        );
        assert_eq!(
            Vec2::new(0.0, -0.5 - 1e-7).nearest_of(&places, 1e-6),
            Some(NearestPlace::Tied(1, 2))
        );
        assert_eq!(Vec2::ZERO.nearest_of(&[], 1e-6), None);
        assert_eq!(Vec2::ZERO.nearest_of(&places[..1], 1e-6), Some(NearestPlace::At(0)));
    }

    #[test]
    fn places_that_coincide_are_one_of_which_the_first_is_nearest() {
        let places = [Vec2::new(9.0, 9.0), Vec2::new(1.0, 1e-9), Vec2::new(1.0, 0.0)];
        assert_eq!(Vec2::ZERO.nearest_of(&places, 1e-6), Some(NearestPlace::At(1)));
    }

    #[test]
    fn an_arc_in_space_gets_its_centre_in_its_plane_at_equal_distances() {
        // A quarter circle of radius 1 about the origin in a tilted plane, its end lifted off that plane along its
        // normal: the plane of the arc tilts about the chord, and the centre moves by the lift times radius over half
        // chord (√2).
        let (u, v) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, sqrt(0.5), sqrt(0.5)));
        let half = sqrt(0.5);
        let (s, e) = (u, v + Vec3::new(0.0, -5e-6, 5e-6));
        let middle = u * half + v * half;
        let (center, through) = Vec3::arc_through_ends(Vec3::ZERO, middle, s, e).expect("moved");
        let (rs, re, rm) = (
            (s - center).length(),
            (e - center).length(),
            (through - center).length(),
        );
        assert!((rs - re).abs() < 1e-12 && (rs - rm).abs() < 1e-12, "{rs} {re} {rm}");
        let normal = (through - s).cross(e - s).normalized().expect("an arc");
        assert!(
            (center - s).dot(normal).abs() < 1e-12,
            "the centre in the plane of the arc"
        );
        assert!(center.length() < 2e-5, "moved by the order of the lift: {center:?}");
        // On the circle and in its plane, the arc stays as it is.
        assert_eq!(Vec3::arc_through_ends(Vec3::ZERO, middle, u, v), None);
    }

    #[test]
    fn an_arc_with_its_ends_on_its_circle_stays_as_it_is() {
        let (s, e) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
        let half = sqrt(0.5);
        assert_eq!(Vec2::arc_through_ends(Vec2::ZERO, Vec2::new(half, half), s, e), None);
    }

    #[test]
    fn an_arc_with_an_end_off_its_circle_gets_equal_distances() {
        let (s, e) = (Vec2::new(1.0 + 5e-6, 0.0), Vec2::new(0.0, 1.0));
        let half = sqrt(0.5);
        let (center, through) = Vec2::arc_through_ends(Vec2::ZERO, Vec2::new(half, half), s, e).expect("moved");
        let (rs, re, rm) = (
            (s - center).length(),
            (e - center).length(),
            (through - center).length(),
        );
        assert!((rs - re).abs() < 1e-12 && (rs - rm).abs() < 1e-12, "{rs} {re} {rm}");
        assert!((through - s).length() - (through - e).length() < 1e-12);
        assert!(
            center.length() < 1e-5,
            "the centre moves by no more than the end lies off: {center:?}"
        );
        assert!(
            through.x > 0.0 && through.y > 0.0,
            "on the side of the edge: {through:?}"
        );
    }
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn two_lines_meet_in_one_point_unless_parallel() {
        let (n1, n2) = (Vec2::new(1.0, 0.0), Vec2::new(0.6, 0.8));
        let p = Vec2::lines_meet(n1, 2.0, n2, 3.0).expect("not parallel");
        assert!((n1.dot(p) - 2.0).abs() < 1e-15 && (n2.dot(p) - 3.0).abs() < 1e-15);
        assert_eq!(Vec2::lines_meet(n1, 2.0, n1 * -1.0, 1.0), None);
    }

    #[test]
    fn a_line_meets_a_circle_twice_touches_it_or_misses_it() {
        let (n, centre) = (Vec2::new(0.0, 1.0), Vec2::new(1.0, 2.0));
        let [a, b] = Vec2::line_meets_circle(n, 2.5, centre, 1.0).expect("crosses");
        for p in [a, b] {
            assert!((n.dot(p) - 2.5).abs() < 1e-15 && ((p - centre).length() - 1.0).abs() < 1e-15);
        }
        assert!(a.x > b.x, "first against n turned by +90°, which points along −x");
        let [t, u] = Vec2::line_meets_circle(n, 3.0, centre, 1.0).expect("touches");
        assert_eq!((t, u), (Vec2::new(1.0, 3.0), Vec2::new(1.0, 3.0)));
        assert_eq!(Vec2::line_meets_circle(n, 3.5, centre, 1.0), None);
    }

    #[test]
    fn two_circles_meet_twice_touch_or_miss_each_other() {
        let (c1, c2) = (Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0));
        let [a, b] = Vec2::circles_meet(c1, 3.0, c2, 2.0).expect("cross");
        for p in [a, b] {
            assert!(((p - c1).length() - 3.0).abs() < 1e-14 && ((p - c2).length() - 2.0).abs() < 1e-14);
        }
        assert!(a.y < 0.0 && b.y > 0.0, "first to the right of the line of the centres");
        let [t, _] = Vec2::circles_meet(c1, 2.0, c2, 2.0).expect("touch");
        assert_eq!(t, Vec2::new(2.0, 0.0));
        assert_eq!(Vec2::circles_meet(c1, 1.0, c2, 2.0), None);
        assert_eq!(Vec2::circles_meet(c1, 1.0, c1, 2.0), None);
    }

    #[test]
    fn the_double_area_of_a_triangle_tells_its_sense() {
        let (s, e) = (Vec2::new(1.0, 0.0), Vec2::new(-1.0, 0.0));
        assert!(Vec2::double_area(s, Vec2::new(0.0, 1.0), e) > 0.0);
        assert!(Vec2::double_area(s, Vec2::new(0.0, -1.0), e) < 0.0);
        assert_eq!(Vec2::double_area(s, Vec2::ZERO, e), 0.0);
    }

    #[test]
    fn the_double_area_is_that_of_the_polygon_of_three_corners() {
        let (a, b, c) = (Vec2::new(1.0, 2.0), Vec2::new(4.0, 3.0), Vec2::new(2.0, 7.0));
        assert_eq!(Vec2::double_area(a, b, c), Vec2::signed_area([a, b, c]) * 2.0);
        assert_eq!(Vec2::double_area(a, c, b), -Vec2::double_area(a, b, c));
        let shift = Vec2::new(-8.0, 16.0);
        assert_eq!(
            Vec2::double_area(a + shift, b + shift, c + shift),
            Vec2::double_area(a, b, c)
        );
    }

    #[test]
    fn an_arc_leaves_in_its_direction_and_ends_at_the_other_point() {
        let from = Vec3::new(1.0, -2.0, 3.0);
        let along = Vec3::new(2.0, 1.0, -2.0) * (1.0 / 3.0);
        for to in [
            Vec3::new(4.0, 6.0, 1.0),
            Vec3::new(-5.0, -2.0, 4.0),
            Vec3::new(1.0, -2.0, 9.0),
        ] {
            let (centre, middle) = Vec3::arc_leaving(from, along, to).expect("not straight on");
            let radius = centre.dist(from);
            assert!((centre.dist(to) - radius).abs() < 1e-12 && (centre.dist(middle) - radius).abs() < 1e-12);
            assert!(
                (centre - from).dot(along).abs() < 1e-12,
                "the radius stands on the direction"
            );
            assert!((middle.dist(from) - middle.dist(to)).abs() < 1e-12, "in the middle");
            assert!(
                (middle - from).dot(along) > 0.0,
                "it leaves in the direction, not against it"
            );
            // The end lies behind the start exactly where the arc is more than a half circle.
            let is_behind = (to - from).dot(along) < 0.0;
            assert_eq!((middle - (from + to) * 0.5).length() > radius, is_behind);
        }
        for straight in [from + along * 2.0, from - along * 2.0, from] {
            let arc = Vec3::arc_leaving(from, along, straight);
            assert!(
                arc.is_none_or(|(centre, _)| centre.dist(from) > 1e12),
                "{arc:?} to {straight:?}"
            );
        }
        assert_eq!(Vec3::arc_leaving(Vec3::ZERO, Vec3::X, Vec3::X * -2.0), None);
    }

    #[test]
    fn the_circumcentre_lies_as_far_from_all_three_points() {
        let (a, b, c) = (Vec2::new(1.0, -2.0), Vec2::new(5.0, 1.0), Vec2::new(-1.0, 3.0));
        let centre = Vec2::circumcentre(a, b, c).expect("not on a line");
        let dist = |p: Vec2| (p - centre).length();
        assert!((dist(a) - dist(b)).abs() < 1e-12 && (dist(a) - dist(c)).abs() < 1e-12);
        // The same circle whichever way round the corners go.
        assert_eq!(Vec2::circumcentre(a, c, b), Some(centre));
        // On the middle of the hypotenuse of a right triangle.
        assert_eq!(
            Vec2::circumcentre(Vec2::ZERO, Vec2::new(4.0, 0.0), Vec2::new(0.0, 2.0)),
            Some(Vec2::new(2.0, 1.0))
        );
        assert_eq!(Vec2::circumcentre(a, b, a + (b - a) * 2.0), None);
    }

    #[test]
    fn the_circumcentres_in_space_lie_as_far_from_every_point() {
        let points = [
            Vec3::new(1.0, -2.0, 0.5),
            Vec3::new(5.0, 1.0, -1.0),
            Vec3::new(-1.0, 3.0, 2.0),
            Vec3::new(0.0, 1.0, 6.0),
        ];
        let [a, b, c, d] = points;
        let alike = |centre: Vec3, points: &[Vec3]| {
            let first = points[0].dist(centre);
            points.iter().all(|p| (p.dist(centre) - first).abs() < 1e-12)
        };
        let circle = Vec3::circumcentre(a, b, c).expect("not on a line");
        assert!(alike(circle, &points[..3]));
        let normal = (b - a).cross(c - a).normalized().expect("a triangle");
        assert!((circle - a).dot(normal).abs() < 1e-12, "in the plane of the points");
        let sphere = Vec3::circumsphere_centre(a, b, c, d).expect("not in a plane");
        assert!(alike(sphere, &points));
        assert_eq!(Vec3::circumcentre(Vec3::ZERO, Vec3::X, Vec3::X * 3.0), None);
        let flat = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::X + Vec3::Y];
        assert_eq!(Vec3::circumsphere_centre(flat[0], flat[1], flat[2], flat[3]), None);
    }

    #[test]
    fn the_smallest_ball_holds_every_point_and_no_smaller_one_does() {
        assert_eq!(Vec3::smallest_ball(&[]), None);
        assert_eq!(Vec3::smallest_ball(&[Vec3::Y]), Some((Vec3::Y, 0.0)));
        assert_eq!(Vec3::smallest_ball(&[Vec3::Y; 3]), Some((Vec3::Y, 0.0)));
        // On a line the two ends decide, whatever their order.
        let line = [1.0, 4.0, -2.0, 0.0].map(|x| Vec3::X * x);
        assert_eq!(Vec3::smallest_ball(&line), Some((Vec3::X, 3.0)));
        // A regular triangle of side 1: its centre, 1/√3 from the corners, nearer than any middle of a side.
        let height = crate::sqrt(0.75);
        let triangle = [Vec3::ZERO, Vec3::X, Vec3::new(0.5, height, 0.0)];
        let (centre, radius) = Vec3::smallest_ball(&triangle).expect("points");
        assert!(centre.dist(Vec3::new(0.5, height / 3.0, 0.0)) < 1e-15);
        assert!((radius - 1.0 / crate::sqrt(3.0)).abs() < 1e-15);
        // Every second corner of a cube and points within: the centre of the cube.
        let corners = [
            (1.0, 1.0, 1.0),
            (1.0, -1.0, -1.0),
            (-1.0, 1.0, -1.0),
            (-1.0, -1.0, 1.0),
            (0.3, 0.1, 0.9),
        ];
        let corners = corners.map(|(x, y, z)| Vec3::new(x, y, z));
        let (centre, radius) = Vec3::smallest_ball(&corners).expect("points");
        assert!(centre.length() < 1e-15 && (radius - crate::sqrt(3.0)).abs() < 1e-15);
        // From any other place the farthest of many points is farther.
        let scattered: Vec<Vec3> = (0..500u32)
            .map(|k| {
                let part = |step: u32| f64::from(k * step % 1009) / 1009.0;
                Vec3::new(part(389), part(577), part(733))
            })
            .collect();
        let (centre, radius) = Vec3::smallest_ball(&scattered).expect("points");
        assert!(scattered.iter().all(|p| p.dist(centre) <= radius));
        for off in [Vec3::X, Vec3::Y, Vec3::Z, -Vec3::X, -Vec3::Y, -Vec3::Z] {
            let farthest = scattered
                .iter()
                .map(|p| p.dist(centre + off * 1e-3))
                .fold(0.0, f64::max);
            assert!(farthest > radius, "{off:?}: {farthest} against {radius}");
        }
    }

    #[test]
    fn vec2_arithmetic() {
        let a = Vec2::new(1.0, 2.0);
        let b = Vec2::new(3.0, -1.0);
        assert_eq!(a + b, Vec2::new(4.0, 1.0));
        assert_eq!(a - b, Vec2::new(-2.0, 3.0));
        assert_eq!(a * 2.0, Vec2::new(2.0, 4.0));
        assert_eq!(-a, Vec2::new(-1.0, -2.0));
        assert_eq!(a.dot(b), 1.0);
        assert_eq!(Vec2::new(3.0, 4.0).length(), 5.0);
    }

    #[test]
    fn the_signed_area_of_a_polygon_is_positive_counterclockwise() {
        let square = [
            Vec2::ZERO,
            Vec2::new(2.0, 0.0),
            Vec2::new(2.0, 2.0),
            Vec2::new(0.0, 2.0),
        ];
        assert_eq!(Vec2::signed_area(square), 4.0);
        assert_eq!(Vec2::signed_area(square.into_iter().rev()), -4.0);
        // Moved away from the origin, the area stays.
        assert_eq!(Vec2::signed_area(square.map(|p| p + Vec2::new(5.0, -3.0))), 4.0);
        let triangle = [Vec2::new(1.0, 1.0), Vec2::new(4.0, 1.0), Vec2::new(1.0, 5.0)];
        assert_eq!(Vec2::signed_area(triangle), 6.0);
        assert_eq!(Vec2::signed_area([]), 0.0);
        assert_eq!(Vec2::signed_area([Vec2::X]), 0.0);
        assert_eq!(Vec2::signed_area([Vec2::X, Vec2::Y]), 0.0);
    }

    #[test]
    fn vec2_cross_is_positive_to_the_left() {
        let x = Vec2::new(1.0, 0.0);
        assert!(x.cross(Vec2::new(0.0, 1.0)) > 0.0);
        assert!(x.cross(Vec2::new(0.0, -1.0)) < 0.0);
        assert_eq!(x.cross(x), 0.0);
    }

    #[test]
    fn the_axes_of_the_plane_are_units_turned_by_a_quarter() {
        assert_eq!((Vec2::X, Vec2::Y), (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
        assert!(Vec2::X.is_unit() && Vec2::Y.is_unit());
        assert_eq!(Vec2::X.perpendicular(), Vec2::Y);
        assert_eq!(Vec2::X.cross(Vec2::Y), 1.0);
        assert_eq!((Vec2::X.with_z(0.0), Vec2::Y.with_z(0.0)), (Vec3::X, Vec3::Y));
    }

    #[test]
    fn the_distance_to_a_segment_is_to_its_nearest_point() {
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0));
        // Beside the segment, to the foot; beyond an end, to the end; a segment without length is its point.
        assert_eq!(Vec3::new(1.0, 3.0, 0.0).dist_to_segment(a, b), 3.0);
        assert_eq!(Vec3::new(7.0, 4.0, 0.0).dist_to_segment(a, b), 5.0);
        assert_eq!(Vec3::new(-3.0, 0.0, 4.0).dist_to_segment(a, b), 5.0);
        assert_eq!(Vec3::new(0.0, 3.0, 4.0).dist_to_segment(a, a), 5.0);
    }

    #[test]
    fn the_segment_parameter_is_the_clamped_foot() {
        let (a, b) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0));
        assert_eq!(Vec3::new(2.0, 7.0, 0.0).segment_parameter(a, b), 0.25);
        assert_eq!(Vec3::new(-3.0, 1.0, 0.0).segment_parameter(a, b), 0.0);
        assert_eq!(Vec3::new(9.0, 0.0, 1.0).segment_parameter(a, b), 1.0);
        assert_eq!(Vec3::new(3.0, 3.0, 3.0).segment_parameter(a, a), 0.0);
        // The distance to the segment is the distance to the point at the parameter.
        for p in [
            Vec3::new(2.0, 7.0, 0.0),
            Vec3::new(-3.0, 1.0, 0.0),
            Vec3::new(9.0, 0.0, 1.0),
        ] {
            let s = p.segment_parameter(a, b);
            assert_eq!(p.dist_to_segment(a, b), p.dist(a + (b - a) * s));
        }
    }

    #[test]
    fn normalized_is_empty_for_zero() {
        assert_eq!(Vec2::ZERO.normalized(), None);
        assert_eq!(Vec3::ZERO.normalized(), None);
        assert_eq!(Vec2::new(0.0, 2.0).normalized(), Some(Vec2::new(0.0, 1.0)));
        let n = Vec3::new(1.0, 2.0, 2.0).normalized().expect("not zero");
        assert!((n.length() - 1.0).abs() <= f64::EPSILON);
    }

    #[test]
    fn vec3_arithmetic() {
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(-1.0, 0.5, 2.0);
        assert_eq!(a + b, Vec3::new(0.0, 2.5, 5.0));
        assert_eq!(a - b, Vec3::new(2.0, 1.5, 1.0));
        assert_eq!(a * -1.0, -a);
        assert_eq!(a.dot(b), 6.0);
        assert_eq!(Vec3::new(2.0, 3.0, 6.0).length(), 7.0);
        assert_eq!(Vec3::new(1.0, 1.0, 1.0).dist(Vec3::new(1.0, 4.0, 5.0)), 5.0);
        assert_eq!(a.component(2), 3.0);
    }

    #[test]
    fn cross_follows_the_right_hand_rule() {
        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        assert_eq!(Vec3::Y.cross(Vec3::Z), Vec3::X);
        assert_eq!(Vec3::Z.cross(Vec3::X), Vec3::Y);
        let a = Vec3::new(1.0, 2.0, 3.0);
        let b = Vec3::new(-4.0, 0.5, 2.0);
        let c = a.cross(b);
        assert_eq!(c.dot(a), 0.0);
        assert_eq!(c.dot(b), 0.0);
    }

    /// With a = 1 + 2⁻³⁰ and b = 1 − 2⁻³⁰, a·b = 1 − 2⁻⁶⁰ rounds to 1, so a·b − 1 is 0 with two roundings. A fused
    /// multiply-add would give −2⁻⁶⁰. The kernels must round twice on every platform.
    #[test]
    fn dot_products_never_fuse() {
        let tiny = 1.0 / f64::from(1u32 << 30);
        let a = 1.0 + tiny;
        let b = 1.0 - tiny;
        assert_eq!(Vec2::new(a, 1.0).dot(Vec2::new(b, -1.0)), 0.0);
        assert_eq!(Vec3::new(a, 1.0, 0.0).dot(Vec3::new(b, -1.0, 0.0)), 0.0);
        assert_eq!(Vec2::new(a, 1.0).cross(Vec2::new(1.0, b)), 0.0);
    }

    #[test]
    fn vec2_angle_is_signed_counterclockwise() {
        let x = Vec2::new(2.0, 0.0);
        assert!((x.angle(Vec2::new(0.0, 3.0)) - std::f64::consts::FRAC_PI_2).abs() <= f64::EPSILON);
        assert!((x.angle(Vec2::new(0.0, -3.0)) + std::f64::consts::FRAC_PI_2).abs() <= f64::EPSILON);
        assert_eq!(x.angle(Vec2::new(-1.0, 0.0)), std::f64::consts::PI);
        assert_eq!(x.angle(x), 0.0);
        assert_eq!(x.angle(Vec2::ZERO), 0.0);
    }

    #[test]
    fn vec3_angle_is_unsigned_and_accurate_for_small_angles() {
        let a = Vec3::new(1.0, 0.0, 0.0);
        assert!((a.angle(Vec3::new(1.0, 1.0, 0.0)) - std::f64::consts::FRAC_PI_4).abs() <= f64::EPSILON);
        assert!((a.angle(Vec3::new(1.0, -1.0, 0.0)) - std::f64::consts::FRAC_PI_4).abs() <= f64::EPSILON);
        assert_eq!(a.angle(-a), std::f64::consts::PI);
        assert_eq!(a.angle(Vec3::ZERO), 0.0);
        // 1e-9 rad: the arccosine of the dot product would give 0 or about 1.5e-8.
        let tiny = 1e-9;
        assert!((a.angle(Vec3::new(1.0, tiny, 0.0)) - tiny).abs() <= tiny * f64::EPSILON * 4.0);
    }

    #[test]
    fn the_angle_about_an_axis_is_signed_by_the_axis_and_passes_a_half_turn() {
        let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
        assert!((x.angle_about(y, z) - FRAC_PI_2).abs() <= f64::EPSILON);
        assert!((x.angle_about(y, -z) + FRAC_PI_2).abs() <= f64::EPSILON);
        assert_eq!(x.angle_about(-x, z), PI);
        assert_eq!(x.angle_about(Vec3::ZERO, z), 0.0);
        // Across the axis it is the unsigned angle with the sign of the turn: the general case.
        for k in 1..12 {
            let turn = PI * f64::from(k) / 6.0 - PI;
            let other = Vec3::new(crate::math::cos(turn), crate::math::sin(turn), 0.0) * 3.0;
            assert!((x.angle_about(other, z) - turn).abs() <= 4.0 * f64::EPSILON, "{turn}");
            assert!(
                (x.angle_about(other, z).abs() - x.angle(other)).abs() <= 4.0 * f64::EPSILON,
                "{turn}"
            );
        }
    }

    #[test]
    fn the_azimuth_in_the_plane_is_the_angle_from_x() {
        assert_eq!(Vec2::X.azimuth(), 0.0);
        assert!((Vec2::new(0.0, 3.0).azimuth() - std::f64::consts::FRAC_PI_2).abs() <= f64::EPSILON);
        assert!((Vec2::new(1.0, -1.0).azimuth() + std::f64::consts::FRAC_PI_4).abs() <= f64::EPSILON);
        assert_eq!(Vec2::new(-2.0, 0.0).azimuth(), std::f64::consts::PI);
        assert_eq!(Vec2::ZERO.azimuth(), 0.0);
        // The angle from the x axis is the azimuth.
        let v = Vec2::new(-0.3, 0.7);
        assert_eq!(Vec2::X.angle(v), v.azimuth());
    }

    #[test]
    fn azimuth_is_the_angle_about_z() {
        assert_eq!(Vec3::new(1.0, 0.0, 5.0).azimuth(), 0.0);
        assert!((Vec3::new(0.0, 2.0, -1.0).azimuth() - std::f64::consts::FRAC_PI_2).abs() <= f64::EPSILON);
        assert_eq!(Vec3::new(-1.0, 0.0, 0.0).azimuth(), std::f64::consts::PI);
        assert_eq!(Vec3::Z.azimuth(), 0.0);
        let p = Vec3::new(-0.3, 0.7, 4.0);
        assert_eq!(p.azimuth(), p.xy().azimuth());
    }

    #[test]
    fn the_maximum_norm_is_the_largest_absolute_coordinate() {
        assert_eq!(Vec3::new(1.0, -4.0, 2.5).max_norm(), 4.0);
        assert_eq!(Vec3::ZERO.max_norm(), 0.0);
        assert!(Vec3::new(1.0, f64::NAN, 0.0).max_norm().is_nan());
    }

    #[test]
    fn perpendicular_turns_counterclockwise() {
        let v = Vec2::new(3.0, 1.0);
        assert_eq!(v.perpendicular(), Vec2::new(-1.0, 3.0));
        assert_eq!(v.perpendicular().dot(v), 0.0);
        assert!(v.cross(v.perpendicular()) > 0.0);
        assert_eq!(v.perpendicular().perpendicular(), -v);
    }

    #[test]
    fn points_move_between_the_plane_and_space_by_their_coordinates() {
        let p = Vec3::new(1.5, -2.0, 7.0);
        assert_eq!(p.xy(), Vec2::new(1.5, -2.0));
        assert_eq!(p.xy().with_z(0.0), Vec3::new(1.5, -2.0, 0.0));
        assert_eq!(Vec2::new(3.0, 4.0).with_z(-1.0), Vec3::new(3.0, 4.0, -1.0));
        assert_eq!(Vec2::new(3.0, 4.0).with_z(9.0).xy(), Vec2::new(3.0, 4.0));
    }

    #[test]
    fn radial_distance_ignores_z() {
        assert_eq!(Vec3::new(3.0, 4.0, 7.0).radial_distance(), 5.0);
        assert_eq!(Vec3::new(0.0, 0.0, -2.0).radial_distance(), 0.0);
        let p = Vec3::new(-1.5, 0.25, 9.0);
        assert_eq!(p.radial_distance(), Vec2::new(p.x, p.y).length());
    }

    #[test]
    fn unit_vectors_within_the_angular_resolution() {
        assert!(Vec3::X.is_unit() && Vec2::new(0.6, 0.8).is_unit());
        assert!(Vec3::new(1.0, 2.0, 3.0).normalized().is_some_and(Vec3::is_unit));
        assert!(Vec3::new(1.0 + 0.1 * ANGULAR_RESOLUTION, 0.0, 0.0).is_unit());
        assert!(!Vec3::new(1.0 + ANGULAR_RESOLUTION, 0.0, 0.0).is_unit());
        assert!(!Vec2::ZERO.is_unit() && !Vec2::new(0.5, 0.0).is_unit());
    }

    #[test]
    fn finite_vectors_have_no_infinite_or_nan_coordinate() {
        assert!(Vec2::new(1.0, -2.0).is_finite() && Vec3::new(1.0, -2.0, 3.0).is_finite());
        assert!(!Vec2::new(f64::INFINITY, 0.0).is_finite() && !Vec2::new(0.0, f64::NAN).is_finite());
        assert!(!Vec3::new(0.0, 0.0, f64::NEG_INFINITY).is_finite() && !Vec3::new(f64::NAN, 0.0, 0.0).is_finite());
    }

    #[test]
    fn directions_are_parallel_or_perpendicular_within_a_tolerance_over_a_size() {
        let tilt = 1e-6;
        let d = Vec3::new(1.0, tilt, 0.0).normalized().expect("not zero");
        // Over 1 mm the tilt deviates by about 1e-6 mm, over 100 mm by about 1e-4 mm.
        assert!(Vec3::X.is_parallel_within(d, 1.0, 2e-6) && !Vec3::X.is_parallel_within(d, 100.0, 2e-6));
        assert!(
            Vec3::X.is_parallel_within(-d, 1.0, 2e-6),
            "opposite directions are parallel"
        );
        assert!(Vec3::Y.is_perpendicular_within(d, 1.0, 2e-6) && !Vec3::Y.is_perpendicular_within(d, 100.0, 2e-6));
        assert!(
            Vec3::X.is_parallel_within(Vec3::Y, 0.0, 0.0),
            "over no extent everything is parallel"
        );
        assert!(!Vec3::X.is_parallel_within(Vec3::Y, 1.0, 0.5) && Vec3::X.is_perpendicular_within(Vec3::Y, 1.0, 0.0));
        // The deviation over the size is the sine of the angle times the size.
        let (size, tol) = (50.0, 1e-3);
        for angle in [0.0, 1e-6, 1.9e-5, 2.1e-5, 1e-3] {
            let (sine, cosine) = crate::math::sin_cos(angle);
            let e = Vec3::new(cosine, sine, 0.0);
            assert_eq!(Vec3::X.is_parallel_within(e, size, tol), sine * size <= tol, "{angle}");
        }
    }

    #[test]
    #[should_panic(expected = "unit vectors")]
    fn comparing_directions_that_are_no_units_is_a_bug() {
        let _ = Vec3::X.is_parallel_within(Vec3::new(2.0, 0.0, 0.0), 1.0, 1e-5);
    }

    #[test]
    fn any_perpendicular_is_a_unit_perpendicular() {
        let directions = [
            Vec3::X,
            -Vec3::Y,
            Vec3::Z,
            Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero"),
            Vec3::new(-0.3, 0.9, 0.1).normalized().expect("not zero"),
        ];
        for d in directions {
            let p = d.any_perpendicular();
            assert!(p.is_unit() && p.dot(d).abs() <= 4.0 * f64::EPSILON, "{d:?}");
        }
        // Along an axis: the cross product with the first other axis.
        assert_eq!(Vec3::Z.any_perpendicular(), Vec3::Z.cross(Vec3::X));
        assert_eq!(Vec3::X.any_perpendicular(), Vec3::X.cross(Vec3::Y));
    }

    #[test]
    #[should_panic(expected = "unit vector")]
    fn a_perpendicular_to_a_vector_that_is_no_unit_is_a_bug() {
        let _ = Vec3::new(0.0, 0.0, 3.0).any_perpendicular();
    }

    #[test]
    fn the_perpendicular_part_has_no_component_along_the_unit() {
        let v = Vec3::new(3.0, -2.0, 5.0);
        let u = Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero");
        let p = v.perpendicular_to(u);
        assert!(p.dot(u).abs() <= 4.0 * f64::EPSILON * v.length());
        assert!((p + u * v.dot(u)).dist(v) <= 4.0 * f64::EPSILON * v.length());
        assert_eq!(Vec3::Z.perpendicular_to(Vec3::Z), Vec3::ZERO);
        assert_eq!(Vec3::X.perpendicular_to(Vec3::Z), Vec3::X);
    }

    #[test]
    #[should_panic(expected = "unit vector")]
    fn perpendicular_to_a_vector_that_is_no_unit_is_a_bug() {
        let _ = Vec3::X.perpendicular_to(Vec3::new(0.0, 2.0, 0.0));
    }

    #[test]
    fn total_cmp_is_lexicographic() {
        let a = Vec3::new(1.0, 5.0, 9.0);
        assert_eq!(a.total_cmp(&Vec3::new(2.0, 0.0, 0.0)), Ordering::Less);
        assert_eq!(a.total_cmp(&Vec3::new(1.0, 4.0, 10.0)), Ordering::Greater);
        assert_eq!(a.total_cmp(&Vec3::new(1.0, 5.0, 10.0)), Ordering::Less);
        assert_eq!(a.total_cmp(&a), Ordering::Equal);
    }

    #[test]
    fn flatten_lists_the_coordinates_in_order() {
        let points = [Vec3::new(1.0, 2.0, 3.0), Vec3::new(-4.0, 5.0, -6.0)];
        assert_eq!(Vec3::flatten(points), vec![1.0, 2.0, 3.0, -4.0, 5.0, -6.0]);
        assert!(Vec3::flatten([]).is_empty());
        let points = [Vec2::new(1.0, 2.0), Vec2::new(-4.0, 5.0)];
        assert_eq!(Vec2::flatten(points), vec![1.0, 2.0, -4.0, 5.0]);
        assert!(Vec2::flatten([]).is_empty());
    }

    #[test]
    fn arrays_convert_both_ways() {
        assert_eq!(Vec2::from([1.0, -2.0]), Vec2::new(1.0, -2.0));
        assert_eq!(<[f64; 2]>::from(Vec2::new(1.0, -2.0)), [1.0, -2.0]);
        assert_eq!(Vec3::from([1.0, -2.0, 3.5]), Vec3::new(1.0, -2.0, 3.5));
        assert_eq!(<[f64; 3]>::from(Vec3::new(1.0, -2.0, 3.5)), [1.0, -2.0, 3.5]);
    }

    #[test]
    fn vec2_components_by_index() {
        let v = Vec2::new(3.0, -4.0);
        assert_eq!((v.component(0), v.component(1)), (3.0, -4.0));
        assert_eq!(v.with_component(0, 7.0), Vec2::new(7.0, -4.0));
        assert_eq!(v.with_component(1, 7.0), Vec2::new(3.0, 7.0));
    }

    #[test]
    #[should_panic(expected = "axes 0 and 1")]
    fn vec2_component_out_of_range_is_a_bug() {
        Vec2::ZERO.component(2);
    }

    #[test]
    #[should_panic(expected = "axes 0, 1 and 2")]
    fn component_out_of_range_is_a_bug() {
        Vec3::ZERO.component(3);
    }

    #[test]
    fn points_coincide_within_the_tolerance_and_its_bound_is_within() {
        let p = Vec3::new(1.0, 2.0, 3.0);
        // 0.25 is exact in binary, and so is the distance along an axis.
        assert!(p.coincides(p + Vec3::X * 0.25, 0.25), "the bound is within");
        assert!(p.coincides(p + Vec3::Y * 0.125, 0.25));
        assert!(!p.coincides(p + Vec3::Z * 0.5, 0.25));
        assert!(p.coincides(p, 0.0));
        let q = Vec2::new(-1.0, 4.0);
        assert!(q.coincides(q + Vec2::X * 0.25, 0.25) && !q.coincides(q + Vec2::Y * 0.5, 0.25));
        // The special case (coincidence) against the general one (the distance classified against zero).
        for offset in [
            Vec3::ZERO,
            Vec3::new(3e-6, 4e-6, 0.0),
            Vec3::new(6e-6, 8e-6, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ] {
            let tol = 1e-5;
            let (p1, q1) = (p + offset, q + offset.xy());
            assert_eq!(
                p.coincides(p1, tol),
                classify((p1 - p).length(), tol) == Comparison::Within
            );
            assert_eq!(
                q.coincides(q1, tol),
                classify((q1 - q).length(), tol) == Comparison::Within
            );
        }
    }

    /// Unit directions in the plane z = 0 at the angles of the test, from x.
    fn turned(angle: f64) -> (Vec3, Vec2) {
        let (sine, cosine) = crate::math::sin_cos(angle);
        (Vec3::new(cosine, sine, 0.0), Vec2::new(cosine, sine))
    }

    #[test]
    fn the_side_of_a_direction_is_the_sign_of_the_dot_product_with_within() {
        let (size, tol) = (50.0, 1e-3);
        for angle in [
            0.0,
            1.0,
            FRAC_PI_2 - 3e-5,
            FRAC_PI_2 - 1e-5,
            FRAC_PI_2,
            FRAC_PI_2 + 3e-5,
            3.0,
            -FRAC_PI_2,
            -3.0,
        ] {
            let (d3, d2) = turned(angle);
            let dot = d3.dot(Vec3::X);
            let expected = classify(dot * size, tol);
            assert_eq!(Vec3::X.side_within(d3, size, tol), expected, "{angle}");
            assert_eq!(Vec2::X.side_within(d2, size, tol), expected, "{angle}");
            // Perpendicular exactly where the side is within.
            assert_eq!(
                Vec3::X.is_perpendicular_within(d3, size, tol),
                expected == Comparison::Within
            );
            assert_eq!(
                Vec2::X.is_perpendicular_within(d2, size, tol),
                expected == Comparison::Within
            );
        }
        assert_eq!(Vec3::X.side_within(Vec3::Y, 1.0, 0.0), Comparison::Within);
        assert_eq!(Vec3::X.side_within(-Vec3::X, 1.0, 0.5), Comparison::Less);
        assert_eq!(Vec2::X.side_within(Vec2::X, 1.0, 0.5), Comparison::Greater);
        // Over no extent every side is within.
        assert_eq!(Vec2::X.side_within(-Vec2::X, 0.0, 0.0), Comparison::Within);
    }

    #[test]
    fn directions_in_the_plane_are_parallel_by_the_same_rule_as_in_space() {
        let (size, tol) = (50.0, 1e-3);
        for angle in [0.0, 1e-6, 1.9e-5, 2.1e-5, 1e-3, PI - 1e-5, -1.9e-5] {
            let (d3, d2) = turned(angle);
            assert_eq!(
                Vec2::X.is_parallel_within(d2, size, tol),
                Vec3::X.is_parallel_within(d3, size, tol),
                "{angle}"
            );
        }
        assert!(
            Vec2::X.is_parallel_within(-Vec2::X, 1.0, 0.0),
            "opposite directions are parallel"
        );
        assert!(!Vec2::X.is_parallel_within(Vec2::Y, 1.0, 0.5) && Vec2::X.is_perpendicular_within(Vec2::Y, 1.0, 0.0));
    }

    #[test]
    fn the_same_direction_is_parallel_and_on_the_side_of_the_other() {
        let (size, tol) = (50.0, 1e-3);
        for angle in [0.0, 1.9e-5, 2.1e-5, 1.0, FRAC_PI_2, 3.0, PI - 1e-5, -1.9e-5] {
            let (d3, d2) = turned(angle);
            // The special case against the general one: parallel, and on the side of the other.
            let expected =
                Vec3::X.is_parallel_within(d3, size, tol) && Vec3::X.side_within(d3, size, tol) == Comparison::Greater;
            assert_eq!(Vec3::X.is_same_direction_within(d3, size, tol), expected, "{angle}");
            assert_eq!(Vec2::X.is_same_direction_within(d2, size, tol), expected, "{angle}");
        }
        assert!(Vec3::X.is_same_direction_within(Vec3::X, size, tol));
        assert!(!Vec3::X.is_same_direction_within(-Vec3::X, size, tol), "opposite");
        assert!(!Vec3::X.is_same_direction_within(Vec3::Y, size, tol), "across");
        assert!(!Vec2::X.is_same_direction_within(-Vec2::X, size, tol), "opposite");
        // Over an extent of at most √2 · tol every two directions are parallel, and only the sign of the dot product
        // is left: a direction 60° off is the same, a perpendicular one is not, an opposite one is not.
        let (d3, d2) = turned(PI / 3.0);
        assert!(Vec3::X.is_parallel_within(Vec3::Y, tol, tol));
        assert!(Vec3::X.is_same_direction_within(d3, tol, tol) && Vec2::X.is_same_direction_within(d2, tol, tol));
        assert!(!Vec3::X.is_same_direction_within(Vec3::Y, tol, tol));
        assert!(!Vec2::X.is_same_direction_within(-Vec2::X, 0.0, tol));
    }

    #[test]
    #[should_panic(expected = "unit vectors")]
    fn the_side_of_a_direction_that_is_no_unit_is_a_bug() {
        let _ = Vec2::X.side_within(Vec2::new(0.0, 2.0), 1.0, 1e-5);
    }
}
