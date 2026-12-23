//! Cones of directions: mostly the normals of a surface over a region, for `tangent_cone` the tangents of a curve.
//! The start points of the intersections rest on them: two pieces whose cones are separated have no closed branch.
//!
//! Every cone a type gives is grown by [`ANGULAR_RESOLUTION`] beyond the half angle its formula yields
//! ([`NormalCone::rounded`]): the directions it must contain are evaluated with rounding, and so are its axis and
//! half angle. [`NormalCone::contains`] and [`NormalCone::is_separated`] then decide without a tolerance of their own.
//! The growth stays beside the bounds rounded outward ([`pm_numerics::UpperBound`]): it is the tolerance of the
//! directions a caller evaluates and asks about, which no rounding of the cone itself covers, and it covers the
//! rounding of the closed forms of the types (a few units of an angle, far below it) at once.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, LowerBound, Range, UpperBound, Vec3, asin, compare_exact,
    compare_with_tolerance, cos, larger_exact, largest_exact, sin, sin_cos, smaller_exact,
};

use crate::analytic_box::{box3, plus3, ranges3, times3};

/// The roundings of the parts of a vector along and across the axis of a cone in [`NormalCone::dot_bound`], in units
/// u = 2⁻⁵³ of the sums of the magnitudes of their terms: the scalar product of three products and two sums errs by at
/// most γ₃ Σ |qₖ âₖ| ≤ 3u |q| |â| to the first order, a coordinate of q − t â by the rounding of the product and of the
/// difference, 2u (|qₖ| + |t| |âₖ|); four holds both with their second order. Follows from the formulas.
const DOT_ROUNDINGS: f64 = 4.0;

/// A cone of directions around a unit axis.
///
/// Invariant: `axis` is a unit vector; 0 ≤ `half_angle` ≤ π, where π means "no statement" (every direction).
/// Established by [`NormalCone::new`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NormalCone {
    axis: Vec3,
    half_angle: f64,
}

impl NormalCone {
    /// The cone around `axis` with `half_angle`; a half angle above π is cut to π.
    ///
    /// # Preconditions
    /// `axis` is a unit vector (within the angular resolution); `half_angle` ≥ 0.
    pub fn new(axis: Vec3, half_angle: f64) -> NormalCone {
        assert!(axis.is_unit(), "the axis of a cone is a unit vector, got {axis:?}");
        assert!(
            compare_exact(half_angle, 0.0, "an angle as given, checked as the precondition") != Ordering::Less,
            "the half angle of a cone is not negative, got {half_angle}"
        );
        NormalCone {
            axis,
            half_angle: smaller_exact(
                half_angle,
                PI,
                "a half angle cut to that of every direction; a tie changes nothing",
            ),
        }
    }

    /// The cone around `axis` with `half_angle` grown by [`ANGULAR_RESOLUTION`]: the cone of a type, whose axis and
    /// half angle are computed with rounding and must contain directions evaluated with rounding (see the module).
    ///
    /// # Preconditions
    /// As for [`NormalCone::new`].
    pub fn rounded(axis: Vec3, half_angle: f64) -> NormalCone {
        NormalCone::new(axis, half_angle + ANGULAR_RESOLUTION)
    }

    /// The cone of every direction: no statement.
    pub fn all() -> NormalCone {
        NormalCone {
            axis: Vec3::Z,
            half_angle: PI,
        }
    }

    /// The axis, a unit vector.
    pub fn axis(&self) -> Vec3 {
        self.axis
    }

    /// The half opening angle, from 0 to π.
    pub fn half_angle(&self) -> f64 {
        self.half_angle
    }

    /// True if the cone makes no statement (half angle π).
    pub fn is_all(&self) -> bool {
        compare_exact(
            self.half_angle,
            PI,
            "a stored half angle, cut to π exactly where the cone makes no statement",
        ) != Ordering::Less
    }

    /// True if the half angle is at most `half_angle`: with `half_angle` below a right angle, a direction across the
    /// axis leans on no direction of the cone by more than it. A tie holds, the growth of the cone by the angular
    /// resolution being its tolerance.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::Vec3;
    ///
    /// assert!(NormalCone::new(Vec3::Z, 1.2).is_within(1.4));
    /// assert!(!NormalCone::new(Vec3::Z, 1.5).is_within(1.4));
    /// ```
    pub fn is_within(&self, half_angle: f64) -> bool {
        compare_exact(
            self.half_angle,
            half_angle,
            "a half angle grown by the angular resolution against a bound of it: the growth is the tolerance",
        ) != Ordering::Greater
    }

    /// True if the unit vector `direction` lies in the cone (on its boundary included).
    pub fn contains(&self, direction: Vec3) -> bool {
        compare_exact(
            self.axis.angle(direction),
            self.half_angle,
            "an angle against a cone grown by the angular resolution: the growth is the tolerance, the boundary in \
             the cone",
        ) != Ordering::Greater
    }

    /// True if neither a direction of `self` nor its opposite lies in `other`: the angle between the axes and the
    /// angle between `axis` and −`other.axis` are both larger than the sum of the half angles. For the start points of
    /// the geometric algorithms.
    pub fn is_separated(&self, other: &NormalCone) -> bool {
        let sum = self.half_angle + other.half_angle;
        let gamma = self.axis.angle(other.axis);
        let beyond = |angle: f64| {
            compare_exact(
                angle,
                sum,
                "an angle against cones grown by the angular resolution: the growth is the tolerance, and a tie \
                 separates nothing",
            ) == Ordering::Greater
        };
        beyond(gamma) && beyond(PI - gamma)
    }

    /// The least and the largest angle between a direction of the cone and one of `other`: the angle between the axes
    /// less and plus the sum of the half angles, cut to [0, π]. A direction within its half angle of one axis and one
    /// within its half angle of the other lie no closer and no farther apart (the triangle inequality of angles on the
    /// sphere). A least angle of 0 says that the cones may share a direction, a largest of π that they may hold
    /// opposite ones.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::Vec3;
    ///
    /// // Cones of 0.1 about x and of 0.2 about y lie between π/2 − 0.3 and π/2 + 0.3 apart.
    /// let (least, largest) = NormalCone::new(Vec3::X, 0.1).angles_to(&NormalCone::new(Vec3::Y, 0.2));
    /// assert!((least - (FRAC_PI_2 - 0.3)).abs() < 1e-15);
    /// assert!((largest - (FRAC_PI_2 + 0.3)).abs() < 1e-15);
    /// ```
    ///
    /// # Cost
    /// The angle between the axes.
    pub fn angles_to(&self, other: &NormalCone) -> (f64, f64) {
        let gamma = self.axis.angle(other.axis);
        let sum = self.half_angle + other.half_angle;
        (
            larger_exact(
                gamma - sum,
                0.0,
                "an angle cut to the least an angle is; a tie changes nothing",
            ),
            smaller_exact(
                gamma + sum,
                PI,
                "an angle cut to the largest an angle is; a tie changes nothing",
            ),
        )
    }

    /// A bound of the largest q · e over the unit directions e of the cone and the vectors q of `qs`: with q∥ the part
    /// of q along the axis and q⊥ the part across it, e = cos ψ · axis + sin ψ · w for some ψ up to the half angle γ and
    /// a unit w across the axis, so q · e ≤ max(q∥, q∥ · cos γ) + |q⊥| · sin(min(γ, π/2)). Exact for a cone of one
    /// direction (q · axis) and for q outside the cone; at most |q| + |q∥| for every direction. −∞ for no vector.
    ///
    /// # Cost
    /// A sine and a cosine, and O(1) per vector.
    pub fn largest_dot(&self, qs: impl IntoIterator<Item = Vec3>) -> f64 {
        largest_exact(
            qs.into_iter().map(self.dot_bound()),
            f64::NEG_INFINITY,
            "bounds of the vectors, the largest of which bounds them; a tie changes nothing",
        )
    }

    /// The bound of [`NormalCone::largest_dot`] for one vector q, the upper end of its [`NormalCone::dot_range`], for a
    /// caller that takes the largest over vectors it visits itself (e.g. to stop as soon as the bound is too large).
    ///
    /// # Cost
    /// As [`NormalCone::dot_range`].
    pub fn dot_bound(&self) -> impl Fn(Vec3) -> f64 + use<> {
        let range = self.dot_range();
        move |q| range(q).hi()
    }

    /// A range that holds q · e for a vector q and every unit direction e of the cone: with the notation of
    /// [`NormalCone::largest_dot`] the range of q∥ and q∥ · cos γ, grown on both sides by |q⊥| · sin(min(γ, π/2)); that
    /// of −q is its negative. The sine and the cosine are found once, for all vectors. Rounded outward, for q as it
    /// stands and every direction of the cone of the stored axis â and half angle: the unit axis a = â / |â| lies
    /// within e = ||â| − 1| of â; q∥ = q · a within |q| (e + [`DOT_ROUNDINGS`] u |â|) of the computed t = q · â, and
    /// |q⊥| = |q − (q · a) a| ≤ |q − t a| (the projection is the nearest point of the line) ≤ |q − t â| + |t| e, the
    /// computed difference within [`DOT_ROUNDINGS`] u (|q| + |t| |â|) of the exact one; the cosine and the sine within
    /// their error bound ([`Range::sine_cosine`]).
    ///
    /// # Cost
    /// A sine and a cosine; per vector some twenty operations.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::Vec3;
    ///
    /// // The heights of a point over the plane of one normal: a single number, within its rounding.
    /// let height = NormalCone::new(Vec3::Z, 0.0).dot_range()(Vec3::new(5.0, 0.0, 2.0));
    /// assert!(height.lo() <= 2.0 && height.hi() >= 2.0 && height.hi() - height.lo() < 1e-13);
    /// ```
    pub fn dot_range(&self) -> impl Fn(Vec3) -> Range + use<> {
        let (_, c) = Range::sine_cosine(self.half_angle);
        let s = match compare_exact(
            self.half_angle,
            FRAC_PI_2,
            "a stored half angle against the number below the right angle, beyond which the sine of the turn across \
             the axis is at most 1",
        ) {
            Ordering::Less => Range::sine_cosine(self.half_angle).0.hi(),
            Ordering::Equal | Ordering::Greater => 1.0,
        };
        let s = UpperBound::new(s);
        let axis = self.axis;
        let length = Range::point(UpperBound::length(axis).value()).union(Range::point(
            LowerBound::length_over(Range::coordinates_of(axis)).value(),
        ));
        let off = UpperBound::new(length.minus(Range::point(1.0)).largest_magnitude());
        let size = UpperBound::new(length.hi());
        let unit = UpperBound::new(DOT_ROUNDINGS * f64::EPSILON / 2.0);
        let stray = off + unit * size;
        move |q: Vec3| {
            let t = q.dot(axis);
            // |q| for the errors from its coordinates, |x| + |y| + |z| ≥ |q|, cheaper than a length.
            let magnitude = UpperBound::new(q.x.abs()) + UpperBound::new(q.y.abs()) + UpperBound::new(q.z.abs());
            let reach = UpperBound::new(t.abs());
            let along = Range::around(t, (magnitude * stray).value());
            let across = UpperBound::length(q - axis * t) + unit * (magnitude + reach * size) + reach * off;
            let turned = (across * s).value();
            along.union(along.times(c)).plus(Range::new(-turned, turned))
        }
    }

    /// The box of points from `base` moved along any direction of the cone by any signed distance in `distances`.
    ///
    /// # Parameters
    /// - `base`: a box enclosing the points to move.
    /// - `distances`: the interval of signed displacements in model units.
    ///
    /// # Returns
    /// A box enclosing the entire displaced set.
    ///
    /// # Preconditions
    /// `base` is nonempty and `distances` is finite.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One set of [`Self::coordinate_ranges`] and three interval products and sums. No allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::{Box3, Range, Vec3};
    ///
    /// let normal = NormalCone::new(Vec3::Z, 0.0);
    /// let moved = normal.offset_box(Box3::from_point(Vec3::X), Range::new(-1.0, 2.0));
    /// assert!(moved.contains(Vec3::X - Vec3::Z));
    /// assert!(moved.contains(Vec3::X + Vec3::Z * 2.0));
    /// ```
    pub fn offset_box(&self, base: Box3, distances: Range) -> Box3 {
        box3(plus3(ranges3(&base), times3(distances, self.coordinate_ranges())))
    }

    /// Enclose the projection of a family of offsets onto successive axes. Given an axis a and the range of
    /// a·S on a base patch, return an enclosure of a·(S + d n) for normals n in this cone and d in `distances`.
    ///
    /// # Parameters
    /// - `distances`: signed displacements along the normals, in model units.
    ///
    /// # Returns
    /// A function of the projection axis and the base interval along it, giving the interval after displacement.
    ///
    /// # Preconditions
    /// The distances and axes are finite. The axes need not be unit vectors.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One [`Self::dot_range`] shared by all axes, an evaluation and an interval product and sum per axis.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let project = NormalCone::new(Vec3::Z, 0.0).offset_extents(Range::new(-1.0, 2.0));
    /// let heights = project(Vec3::Z, Range::point(5.0));
    /// assert!(heights.lo() <= 4.0 && heights.hi() >= 7.0);
    /// ```
    pub fn offset_extents(&self, distances: Range) -> impl Fn(Vec3, Range) -> Range + use<> {
        let project = self.dot_range();
        move |axis, base| base.plus(project(axis).times(distances))
    }

    /// The ranges of the coordinates x, y, z of the unit directions of the cone: the angle of a direction to axis k
    /// lies within the half angle of the angle γ_k of the axis of the cone to it, and the cosine falls over [0, π].
    /// E.g. the directions of a tangent as a box, to be multiplied by the range of a speed by interval arithmetic.
    ///
    /// # Returns
    /// Per coordinate [cos(min(π, γ_k + h)), cos(max(0, γ_k − h))] with h the half angle: [−1, 1] for a cone of every
    /// direction, the coordinates of the axis for a cone of no width (grown by the rounding of the angles).
    ///
    /// # Cost
    /// Three angles and six cosines.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalCone;
    /// use pm_numerics::Vec3;
    ///
    /// // A cone of a right angle about z holds every direction with z ≥ 0, and any x and y.
    /// let r = NormalCone::new(Vec3::Z, std::f64::consts::FRAC_PI_2).coordinate_ranges();
    /// assert!(r[2].lo().abs() < 1e-15 && r[2].hi() == 1.0);
    /// assert!(r[0].lo() == -1.0 && r[0].hi() == 1.0);
    /// ```
    pub fn coordinate_ranges(&self) -> [Range; 3] {
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        std::array::from_fn(|k| {
            let gamma = self.axis.angle(axes[k]);
            let lo = larger_exact(
                gamma - self.half_angle,
                0.0,
                "an angle cut to [0, π]; a tie changes nothing",
            );
            let hi = larger_exact(
                PI - (gamma + self.half_angle),
                0.0,
                "an angle cut to [0, π]; a tie changes nothing",
            );
            Range::new(-cos(hi), cos(lo))
        })
    }

    /// The smallest cone containing both. With γ the angle between the axes: if `other` lies in `self` (γ +
    /// other.half_angle ≤ half_angle), `self`; conversely `other`. Otherwise the half angle is h = (γ + half_angle +
    /// other.half_angle) / 2, and the axis is turned from `axis` by h − half_angle in the plane of both axes towards
    /// `other.axis`. If h is at least π, one of them makes no statement, or the axes are opposite (γ = π within the
    /// angular resolution), no statement. For types whose cone is assembled from pieces.
    pub fn merged(&self, other: &NormalCone) -> NormalCone {
        let gamma = self.axis.angle(other.axis);
        // At a tie the merged half angle h equals that of the containing cone, about the same axis: either answer is
        // that cone.
        let holds = |reach: f64, half_angle: f64| {
            compare_exact(
                reach,
                half_angle,
                "the reach of one cone against the other, where at a tie the merged cone is the containing one",
            ) != Ordering::Greater
        };
        if holds(gamma + other.half_angle, self.half_angle) {
            return *self;
        }
        if holds(gamma + self.half_angle, other.half_angle) {
            return *other;
        }
        let h = (gamma + self.half_angle + other.half_angle) / 2.0;
        let whole = compare_exact(
            h,
            PI,
            "a half angle against that of every direction: from π on the cone is all of them, and a tie changes nothing",
        ) != Ordering::Less;
        // Axes opposite within the angular resolution have no plane in which to turn one towards the other.
        let opposite = match compare_with_tolerance(gamma, PI, ANGULAR_RESOLUTION) {
            Comparison::Within | Comparison::Greater => true,
            Comparison::Less => false,
        };
        if whole || self.is_all() || other.is_all() || opposite {
            return NormalCone::all();
        }
        let towards = other.axis.perpendicular_to(self.axis);
        let Some(w) = towards.normalized() else {
            return NormalCone::all();
        };
        let (s, c) = sin_cos(h - self.half_angle);
        let axis = (self.axis * c + w * s).normalized().unwrap_or(self.axis);
        NormalCone { axis, half_angle: h }
    }

    /// The cone of the directions that the directions of `self` take when projected onto the plane perpendicular to
    /// the unit vector `d`. With γ the angle between `axis` and `d`: if `self` contains `d` or −`d`, no statement.
    /// Otherwise the axis is the projection of `axis`, normalized, and the half angle δ with sin δ = sin(half_angle) /
    /// sin γ, grown by the angular resolution: seen from `d` the cone appears under this angle (the right spherical
    /// triangle of `d`, `axis` and the point where the great circle through `d` touches the cone). For extrusion and
    /// revolution.
    ///
    /// # Preconditions
    /// `d` is a unit vector.
    pub fn projected(&self, d: Vec3) -> NormalCone {
        assert!(d.is_unit(), "a cone is projected along a unit vector, got {d:?}");
        let gamma = self.axis.angle(d);
        let holds = |angle: f64| {
            compare_exact(
                self.half_angle,
                angle,
                "a cone grown by the angular resolution against an angle: the growth is the tolerance, the boundary in \
                 the cone",
            ) != Ordering::Less
        };
        if holds(gamma) || holds(PI - gamma) {
            return NormalCone::all();
        }
        let Some(axis) = self.axis.perpendicular_to(d).normalized() else {
            return NormalCone::all();
        };
        let ratio = smaller_exact(
            sin(self.half_angle) / sin(gamma),
            1.0,
            "a sine a rounding above 1 is 1, the domain of asin; a tie changes nothing",
        );
        NormalCone {
            axis,
            half_angle: smaller_exact(
                asin(ratio) + ANGULAR_RESOLUTION,
                PI,
                "a half angle cut to that of every direction; a tie changes nothing",
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_4, TAU};

    use pm_numerics::{cos, sqrt};

    use super::*;

    fn unit(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z).normalized().expect("not zero")
    }

    #[test]
    fn a_cone_is_within_a_half_angle_up_to_a_tie() {
        assert!(NormalCone::new(Vec3::Z, 0.0).is_within(FRAC_PI_2));
        assert!(NormalCone::new(Vec3::Z, FRAC_PI_2 - 1e-9).is_within(FRAC_PI_2));
        assert!(NormalCone::new(Vec3::Z, FRAC_PI_2).is_within(FRAC_PI_2), "a tie holds");
        assert!(!NormalCone::new(Vec3::Z, FRAC_PI_2 + 1e-9).is_within(FRAC_PI_2));
        assert!(!NormalCone::all().is_within(FRAC_PI_2));
    }

    #[test]
    fn the_coordinate_ranges_hold_every_direction_of_the_cone() {
        for cone in [
            NormalCone::new(unit(1.0, -2.0, 0.5), 0.3),
            NormalCone::new(Vec3::Z, 0.0),
            NormalCone::new(unit(0.0, 1.0, 1.0), 2.0),
            NormalCone::all(),
        ] {
            let r = cone.coordinate_ranges();
            let side = cone.axis().any_perpendicular().normalized().expect("not zero");
            let other = cone.axis().cross(side);
            for k in 0..=8 {
                let tilt = cone.half_angle() * k as f64 / 8.0;
                for l in 0..16 {
                    let (s, c) = sin_cos(l as f64 * TAU / 16.0);
                    let (st, ct) = sin_cos(tilt);
                    let d = cone.axis() * ct + (side * c + other * s) * st;
                    for (range, x) in r.iter().zip([d.x, d.y, d.z]) {
                        assert!(
                            range.lo() - 1e-15 <= x && x <= range.hi() + 1e-15,
                            "{x} outside {range:?}"
                        );
                    }
                }
            }
        }
        // A cone of one direction gives that direction.
        let axis = unit(0.6, 0.0, 0.8);
        let r = NormalCone::new(axis, 0.0).coordinate_ranges();
        assert!((r[0].lo() - 0.6).abs() < 1e-15 && (r[0].hi() - 0.6).abs() < 1e-15);
    }

    #[test]
    fn signed_offsets_enclose_the_whole_distance_interval_along_space_and_oblique_axes() {
        let start = Vec3::new(2.0, -1.0, 0.5);
        let base = Box3::new(start, start + Vec3::X);
        let axis = Vec3::new(2.0, -1.0, -3.0);
        let along = Range::spanning(axis.dot(base.min), axis.dot(base.max));
        for cone in [NormalCone::new(Vec3::Z, FRAC_PI_4), NormalCone::all()] {
            for distances in [Range::point(-1.0), Range::point(0.0), Range::new(-2.0, 3.0)] {
                let space = cone.offset_box(base, distances);
                let extent = cone.offset_extents(distances)(axis, along);
                for n in [Vec3::Z, unit(1.0, 0.0, 1.0), -Vec3::X, -Vec3::Z] {
                    if !cone.contains(n) {
                        continue;
                    }
                    for d in [distances.lo(), distances.middle(), distances.hi()] {
                        for p in [base.min, base.max] {
                            let q = p + n * d;
                            assert!(space.expanded(1e-14).contains(q));
                            assert!(extent.distance_to(axis.dot(q)) < 1e-14);
                        }
                    }
                }
            }
        }
        let cone = NormalCone::new(Vec3::Z, 0.0);
        let backwards = Range::new(-3.0, -1.0);
        assert!(cone.offset_box(base, backwards).max.z < 0.0);
        assert!(cone.offset_extents(backwards)(axis, along).lo() > along.hi());
    }

    #[test]
    fn separated_needs_both_angles_large() {
        let a = NormalCone::new(Vec3::Z, 0.1);
        assert!(a.is_separated(&NormalCone::new(Vec3::X, 0.1)));
        assert!(!a.is_separated(&NormalCone::new(-Vec3::Z, 0.1)));
        assert!(!a.is_separated(&NormalCone::new(unit(1.0, 0.0, 1.0), 0.7)));
        assert!(!NormalCone::all().is_separated(&a));
    }

    #[test]
    fn the_angles_between_two_cones_bound_those_of_their_directions_and_are_cut_to_0_and_pi() {
        // The rim of a cone at 16 places and its axis.
        let directions = |cone: NormalCone| {
            let side = cone.axis().any_perpendicular().normalized().expect("not zero");
            let up = cone.axis().cross(side);
            let (sh, ch) = sin_cos(cone.half_angle());
            (0..16)
                .map(move |k| {
                    let (s, c) = sin_cos(k as f64 * TAU / 16.0);
                    cone.axis() * ch + (side * c + up * s) * sh
                })
                .chain([cone.axis()])
        };
        let a = NormalCone::new(unit(1.0, 0.2, 0.0), 0.3);
        for b in [
            NormalCone::new(unit(0.0, 1.0, 0.5), 0.2),
            NormalCone::new(unit(-1.0, 0.1, 0.1), 0.4),
            NormalCone::new(unit(1.0, 0.0, 0.1), 0.05),
        ] {
            let (least, largest) = a.angles_to(&b);
            assert!(least <= largest);
            let mut seen = (PI, 0.0_f64);
            for d in directions(a) {
                for e in directions(b) {
                    let angle = d.angle(e);
                    assert!(
                        least - 1e-12 <= angle && angle <= largest + 1e-12,
                        "{angle} outside [{least}, {largest}]"
                    );
                    seen = (seen.0.min(angle), seen.1.max(angle));
                }
            }
            // The rims of two round cones in one plane through both axes reach both bounds where they are not cut.
            if least > 0.0 {
                assert!(
                    (seen.0 - least).abs() < 0.05,
                    "the least angle {least} is not reached: {seen:?}"
                );
            }
        }
        // Overlapping cones may share a direction, cones about opposite axes hold opposite ones.
        assert_eq!(a.angles_to(&NormalCone::new(Vec3::X, 0.2)).0, 0.0);
        assert_eq!(a.angles_to(&NormalCone::new(-a.axis(), 0.2)).1, PI);
        assert_eq!(NormalCone::all().angles_to(&a), (0.0, PI));
    }

    #[test]
    fn merged_contains_both_cones() {
        let a = NormalCone::new(Vec3::Z, 0.2);
        let b = NormalCone::new(unit(1.0, 0.0, 1.0), 0.1);
        let m = a.merged(&b);
        for cone in [a, b] {
            for k in 0..16 {
                let phi = k as f64 * std::f64::consts::TAU / 16.0;
                let (s, c) = sin_cos(phi);
                let side = (cone.axis().cross(Vec3::Y)).normalized().expect("not parallel");
                let up = cone.axis().cross(side);
                let rim = cone.axis() * cos(cone.half_angle()) + (side * c + up * s) * sin(cone.half_angle());
                assert!(m.axis().angle(rim) <= m.half_angle() + 1e-12);
            }
        }
        assert!((m.half_angle() - (FRAC_PI_4 + 0.3) / 2.0).abs() < 1e-12);
    }

    #[test]
    fn merged_keeps_a_contained_cone_out() {
        let big = NormalCone::new(Vec3::Z, 1.0);
        let small = NormalCone::new(unit(0.1, 0.0, 1.0), 0.1);
        assert_eq!(big.merged(&small), big);
        assert_eq!(small.merged(&big), big);
        assert!(
            NormalCone::new(Vec3::Z, 0.1)
                .merged(&NormalCone::new(-Vec3::Z, 0.1))
                .is_all()
        );
    }

    #[test]
    fn projected_follows_the_spherical_triangle() {
        let cone = NormalCone::new(Vec3::X, 0.3);
        let p = cone.projected(Vec3::Z);
        assert!((p.axis() - Vec3::X).length() < 1e-15);
        assert!((p.half_angle() - 0.3).abs() < 1e-10);
        let oblique = NormalCone::new(unit(1.0, 0.0, 1.0), 0.2).projected(Vec3::Z);
        let expected = asin(sin(0.2) * sqrt(2.0));
        assert!((oblique.half_angle() - expected).abs() < 1e-10);
        assert!(NormalCone::new(Vec3::Z, 0.1).projected(Vec3::Z).is_all());
        assert!(NormalCone::new(Vec3::X, FRAC_PI_2).projected(Vec3::Z).is_all());
    }

    #[test]
    fn a_rounded_cone_is_grown_by_the_angular_resolution() {
        let exact = NormalCone::new(Vec3::Z, 0.3);
        let rounded = NormalCone::rounded(Vec3::Z, 0.3);
        assert_eq!(rounded.axis(), exact.axis());
        assert_eq!(rounded.half_angle(), 0.3 + ANGULAR_RESOLUTION);
        // A direction a few units of rounding outside the exact cone lies in the rounded one.
        let (s, c) = sin_cos(0.3 + 1e-14);
        let beyond = Vec3::new(s, 0.0, c);
        assert!(!exact.contains(beyond) && rounded.contains(beyond));
        assert_eq!(NormalCone::rounded(Vec3::Z, PI).half_angle(), PI);
    }

    #[test]
    fn the_largest_scalar_product_over_a_cone_bounds_that_of_every_direction_in_it() {
        let q = Vec3::new(0.3, -2.0, 0.8);
        // The special case of a cone of one direction: the scalar product with the axis.
        let axis = unit(0.2, 0.5, 1.0);
        // Rounded up by a few units in the last place.
        let along = NormalCone::new(axis, 0.0).largest_dot([q]);
        assert!(along >= q.dot(axis) && along - q.dot(axis) < 1e-14);
        assert_eq!(NormalCone::new(axis, 0.3).largest_dot([]), f64::NEG_INFINITY);
        use crate::test_support::same_value;
        let both = NormalCone::new(axis, 0.3).largest_dot([q, -q]);
        let each = NormalCone::new(axis, 0.3)
            .largest_dot([q])
            .max(NormalCone::new(axis, 0.3).largest_dot([-q]));
        assert!(same_value(both, each), "{both} against {each}");
        // The bound of one vector is the largest of one vector, the same values within the accuracy of a measurement.
        let bound = NormalCone::new(axis, 0.3).dot_bound();
        assert!(
            same_value(bound(q).max(bound(-q)), both),
            "{} against {both}",
            bound(q).max(bound(-q))
        );
        // Every direction of a grid over the cone, narrow and wide, stays below the bound; the bound is reached by the
        // direction of the cone nearest to q where q lies outside it.
        for half in [0.1, 0.7, 1.4, 2.5, PI] {
            let cone = NormalCone::new(axis, half);
            let bound = cone.largest_dot([q]);
            let mut best = f64::NEG_INFINITY;
            for i in 0..=40 {
                for j in 0..40 {
                    let psi = half * f64::from(i) / 40.0;
                    let phi = TAU * f64::from(j) / 40.0;
                    let w = axis.any_perpendicular();
                    let w = w * cos(phi) + axis.cross(w) * sin(phi);
                    let e = axis * cos(psi) + w * sin(psi);
                    assert!(e.dot(q) <= bound + 1e-12, "{e:?} beyond {bound} at {half}");
                    best = best.max(e.dot(q));
                }
            }
            if !cone.contains(q.normalized().expect("not zero")) {
                assert!(
                    bound - best < 0.02 * q.length(),
                    "tight outside the cone: {bound} against {best} at {half}"
                );
            }
            assert!(bound <= q.length() + q.dot(axis).abs() + 1e-12);
        }
    }

    #[test]
    fn the_range_of_a_scalar_product_over_a_cone_ends_at_the_bounds_of_the_vector_and_its_opposite() {
        let axis = unit(0.2, 0.5, 1.0);
        for half in [0.0, 0.1, 0.7, 1.4, 2.5, PI] {
            let cone = NormalCone::new(axis, half);
            let (range, bound) = (cone.dot_range(), cone.dot_bound());
            for q in [
                Vec3::new(0.3, -2.0, 0.8),
                axis,
                -axis,
                axis.any_perpendicular() * 7.0,
                Vec3::ZERO,
            ] {
                assert_eq!(range(q), Range::new(-bound(-q), bound(q)), "{q:?} at {half}");
                let along = q.dot(axis);
                assert!(range(q).lo() <= along && along <= range(q).hi(), "{q:?} at {half}");
            }
        }
    }

    #[test]
    fn contains_includes_the_rim() {
        let cone = NormalCone::new(Vec3::Z, FRAC_PI_4);
        assert!(cone.contains(unit(1.0, 0.0, 1.0 + 1e-9)));
        assert!(!cone.contains(unit(1.0, 0.0, 0.9)));
        assert!(NormalCone::all().contains(-Vec3::Z));
    }
}
