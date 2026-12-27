//! The levels of geometric continuity where two curves or two surfaces meet: of position, tangent, curvature and the
//! change of curvature. The analysis judges them along edges, a fill asks them of its boundary, and a sketch holds them
//! between curves.
//!
//! Where two surfaces meet, [`JointSide`] is what each has at one place, [`JointSide::mismatch`] by how much they part in
//! a level, and [`ContinuityTolerances`] how much they may. [`JOINT_LIMITS`] are the tolerances of every surface that is
//! fitted to a level and accepted with a remainder.

use std::cmp::Ordering;

use pm_numerics::{MAX_LOCAL_TOL, Vec3, compare_exact, largest_exact};

/// The curvature below which the relative difference of G2 is taken against this instead of the curvatures
/// themselves, in 1/mm: a radius of a metre. Two nearly flat faces differ relatively by much in curvatures nobody sees;
/// beside this floor their difference counts as a share of a curvature that bends a part visibly.
pub const CONTINUITY_CURVATURE_FLOOR: f64 = 1e-3;

/// The rate of curvature below which the relative difference of G3 is taken against this instead, in 1/mm²: a
/// curvature that changes by [`CONTINUITY_CURVATURE_FLOOR`] over a step of 100 mm.
pub const CONTINUITY_RATE_FLOOR: f64 = 1e-5;

/// How far two faces may miss the level a surface between them was fitted to for the surface to be accepted: a tenth of
/// the tolerances at which a check of continuity usually starts (0.1° between the normals, a twentieth of the
/// curvature, a tenth of its rate), so that a joint accepted here shows in no reflection and passes also a much sharper
/// check. The gap is that of every edge.
pub const JOINT_LIMITS: ContinuityTolerances = ContinuityTolerances {
    gap: MAX_LOCAL_TOL,
    angle: std::f64::consts::PI / 18_000.0,
    curvature: 0.005,
    rate: 0.01,
};

/// A level of geometric continuity; each holds the ones below it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub enum Continuity {
    /// Position: they meet, without a gap.
    #[default]
    G0,
    /// Tangent: no kink.
    G1,
    /// Curvature: the curvatures agree.
    G2,
    /// The change of curvature: the rates of the curvatures agree.
    G3,
}

impl Continuity {
    /// The levels from G0 to G3.
    pub const ALL: [Continuity; 4] = [Continuity::G0, Continuity::G1, Continuity::G2, Continuity::G3];

    /// The order of the derivatives the level holds, 0 to 3, its place among the levels.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Continuity;
    ///
    /// assert_eq!(Continuity::G2.order(), 2);
    /// assert!(Continuity::ALL.iter().enumerate().all(|(k, level)| level.order() == k));
    /// ```
    pub const fn order(self) -> usize {
        match self {
            Continuity::G0 => 0,
            Continuity::G1 => 1,
            Continuity::G2 => 2,
            Continuity::G3 => 3,
        }
    }
}

/// The tolerances of the levels.
///
/// Invariant (checked by whoever takes them from a user, a precondition here): every tolerance is above 0 and finite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContinuityTolerances {
    /// The largest gap of G0, in mm.
    pub gap: f64,
    /// The largest angle between the normals of G1, in rad.
    pub angle: f64,
    /// The largest relative difference of the curvatures of G2.
    pub curvature: f64,
    /// The largest relative difference of the rates of G3.
    pub rate: f64,
}

impl ContinuityTolerances {
    /// The tolerance of `level`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Continuity, JOINT_LIMITS};
    ///
    /// assert!((JOINT_LIMITS.of(Continuity::G1).to_degrees() - 0.01).abs() < 1e-12);
    /// assert_eq!(JOINT_LIMITS.of(Continuity::G2), 0.005);
    /// ```
    pub fn of(&self, level: Continuity) -> f64 {
        match level {
            Continuity::G0 => self.gap,
            Continuity::G1 => self.angle,
            Continuity::G2 => self.curvature,
            Continuity::G3 => self.rate,
        }
    }

    /// Whether `value`, a mismatch of `level` as [`JointSide::mismatch`] measures it, is at most its tolerance: the
    /// tolerance is the bound of the judgement, and a value on it holds.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Continuity, JOINT_LIMITS};
    ///
    /// assert!(JOINT_LIMITS.holds(Continuity::G2, 0.005));
    /// assert!(!JOINT_LIMITS.holds(Continuity::G2, 0.006));
    /// ```
    pub fn holds(&self, level: Continuity, value: f64) -> bool {
        compare_exact(
            value,
            self.of(level),
            "a measured value against the tolerance chosen for it, the bound of the judgement: a value on it holds",
        ) != Ordering::Greater
    }

    /// The lowest level up to `required` in which `a` and `b` part by more than its tolerance; none where they agree in
    /// all. A level in which they cannot be compared ([`JointSide::mismatch`]) is missed.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Continuity, JOINT_LIMITS, JointSide};
    /// use pm_numerics::Vec3;
    ///
    /// // Seen across their joint, a plane beside a cylinder of radius 20 that it touches.
    /// let plane = JointSide { point: Vec3::ZERO, normal: Vec3::Z, bend: Some((0.0, 0.0)) };
    /// let cylinder = JointSide { bend: Some((-0.05, 0.0)), ..plane };
    /// assert_eq!(JOINT_LIMITS.first_missed(Continuity::G1, &plane, &cylinder), None);
    /// assert_eq!(JOINT_LIMITS.first_missed(Continuity::G3, &plane, &cylinder), Some(Continuity::G2));
    /// ```
    pub fn first_missed(&self, required: Continuity, a: &JointSide, b: &JointSide) -> Option<Continuity> {
        let mut asked = Continuity::ALL.into_iter().filter(|level| *level <= required);
        asked.find(|&level| !a.mismatch(b, level).is_some_and(|value| self.holds(level, value)))
    }
}

/// What a surface has at one place of a joint with another, seen across the joint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointSide {
    /// The point.
    pub point: Vec3,
    /// The unit normal; those of both sides point to the same side of the joint.
    pub normal: Vec3,
    /// The normal curvature across the joint in 1/mm, signed by `normal`, and its rate stepping away from the joint into
    /// the surface, in 1/mm² ([`crate::SurfaceDerivatives::normal_curvature_rate`]); none where there is none (a pole)
    /// or where it was not computed.
    pub bend: Option<(f64, f64)>,
}

impl JointSide {
    /// By how much the two sides part in `level`, as [`ContinuityTolerances`] judge it; the same with both exchanged.
    ///
    /// | Level | Value |
    /// |---|---|
    /// | G0 | the distance of the points, in mm |
    /// | G1 | the angle between the normals, in rad |
    /// | G2 | the difference of the curvatures relative to the larger, at least [`CONTINUITY_CURVATURE_FLOOR`] |
    /// | G3 | the sum of the rates relative to the larger, at least [`CONTINUITY_RATE_FLOOR`]: a path across the joint runs out of one surface into the other, so the rates of a joint that holds G3 add to 0 |
    ///
    /// # Returns
    /// None for G2 and G3 where a side has no curvature.
    ///
    /// # Preconditions
    /// The normals are unit vectors.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Continuity, JointSide};
    /// use pm_numerics::Vec3;
    ///
    /// // A cylinder of radius 20 that goes on into one of radius 25.
    /// let narrow = JointSide { point: Vec3::ZERO, normal: Vec3::Z, bend: Some((-0.05, 0.0)) };
    /// let wide = JointSide { bend: Some((-0.04, 0.0)), ..narrow };
    /// assert_eq!(narrow.mismatch(&wide, Continuity::G1), Some(0.0));
    /// assert!((narrow.mismatch(&wide, Continuity::G2).expect("curved") - 0.2).abs() < 1e-12);
    /// ```
    pub fn mismatch(&self, other: &JointSide, level: Continuity) -> Option<f64> {
        let bends = || self.bend.zip(other.bend);
        match level {
            Continuity::G0 => Some(self.point.dist(other.point)),
            Continuity::G1 => Some(self.normal.angle(other.normal)),
            Continuity::G2 => bends().map(|((a, _), (b, _))| relative_curvature(a, b)),
            Continuity::G3 => bends().map(|((_, a), (_, b))| relative(a + b, a, b, CONTINUITY_RATE_FLOOR)),
        }
    }

    /// The same side seen from behind: the normal turned over, and the curvature and its rate, which it signs.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Continuity, JointSide};
    /// use pm_numerics::Vec3;
    ///
    /// // Two sheets that continue each other and face opposite ways.
    /// let front = JointSide { point: Vec3::ZERO, normal: Vec3::Z, bend: Some((-0.05, 0.0)) };
    /// let back = JointSide { normal: -Vec3::Z, bend: Some((0.05, 0.0)), ..front };
    /// assert_eq!(front.mismatch(&back.turned_over(), Continuity::G2), Some(0.0));
    /// ```
    pub fn turned_over(self) -> JointSide {
        JointSide {
            normal: -self.normal,
            bend: self.bend.map(|(curvature, rate)| (-curvature, -rate)),
            ..self
        }
    }
}

/// How far the normal curvatures `a` and `b` in 1/mm, signed by one normal, differ relative to the larger of their
/// magnitudes, at least [`CONTINUITY_CURVATURE_FLOOR`]: the mismatch of G2 ([`JointSide::mismatch`]).
///
/// # Preconditions
/// The curvatures are finite.
///
/// # Cost
/// O(1).
///
/// # Examples
/// ```
/// use pm_geometry::relative_curvature;
///
/// // Radius 20 against radius 25, and a radius of ten metres against a plane.
/// assert!((relative_curvature(0.05, 0.04) - 0.2).abs() < 1e-12);
/// assert!((relative_curvature(1e-4, 0.0) - 0.1).abs() < 1e-12);
/// ```
pub fn relative_curvature(a: f64, b: f64) -> f64 {
    relative(a - b, a, b, CONTINUITY_CURVATURE_FLOOR)
}

/// |`difference`| relative to the larger magnitude of `a` and `b`, at least `floor`.
fn relative(difference: f64, a: f64, b: f64, floor: f64) -> f64 {
    let scale = largest_exact(
        [a.abs(), b.abs()],
        floor,
        "magnitudes and their floor, the largest of which scales a difference; a tie changes nothing",
    );
    difference.abs() / scale
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A side at the origin with the normal z, the curvature `bend` and its rate.
    fn side(curvature: f64, rate: f64) -> JointSide {
        JointSide {
            point: Vec3::ZERO,
            normal: Vec3::Z,
            bend: Some((curvature, rate)),
        }
    }

    #[test]
    fn a_mismatch_is_relative_to_the_larger_curvature_and_to_the_floor_on_flat_faces() {
        let g2 = |a: f64, b: f64| side(a, 0.0).mismatch(&side(b, 0.0), Continuity::G2).expect("curved");
        assert!((g2(0.1, 0.099) - 0.01).abs() < 1e-12);
        assert!((g2(0.099, 0.1) - 0.01).abs() < 1e-12, "either way");
        assert!((g2(0.1, -0.1) - 2.0).abs() < 1e-12, "an inflection");
        // Below a radius of a metre against the floor of 0.001 per mm.
        assert!((g2(1e-5, 0.0) - 0.01).abs() < 1e-12);
        assert_eq!(g2(0.0, 0.0), 0.0);
    }

    #[test]
    fn the_rates_of_a_joint_that_goes_on_add_to_zero() {
        let g3 = |a: f64, b: f64| side(0.0, a).mismatch(&side(0.0, b), Continuity::G3).expect("curved");
        assert_eq!(g3(1e-3, -1e-3), 0.0);
        assert!((g3(1e-3, 1e-3) - 2.0).abs() < 1e-12, "a kink of the curvature");
        assert!((g3(1e-7, 0.0) - 0.01).abs() < 1e-12, "against the floor");
    }

    #[test]
    fn a_side_seen_from_behind_turns_its_normal_and_its_bend_and_twice_is_itself() {
        let front = side(0.1, 1e-3);
        let back = front.turned_over();
        assert_eq!(
            (back.point, back.normal, back.bend),
            (Vec3::ZERO, -Vec3::Z, Some((-0.1, -1e-3)))
        );
        assert_eq!(back.turned_over(), front);
        let pole = JointSide { bend: None, ..front };
        assert_eq!(pole.turned_over().bend, None, "a pole has no bend from behind either");
    }

    #[test]
    fn the_first_level_beyond_its_tolerance_is_told_and_a_value_on_it_holds() {
        let flat = side(0.0, 0.0);
        let beside = JointSide {
            point: Vec3::X * (2.0 * MAX_LOCAL_TOL),
            ..flat
        };
        let on = JointSide {
            point: Vec3::X * MAX_LOCAL_TOL,
            ..flat
        };
        assert_eq!(JOINT_LIMITS.first_missed(Continuity::G3, &flat, &on), None);
        assert_eq!(
            JOINT_LIMITS.first_missed(Continuity::G3, &flat, &beside),
            Some(Continuity::G0)
        );
        let turned = |degrees: f64| JointSide {
            normal: (Vec3::Z + Vec3::X * degrees.to_radians())
                .normalized()
                .expect("not zero"),
            ..flat
        };
        assert_eq!(JOINT_LIMITS.first_missed(Continuity::G3, &flat, &turned(0.009)), None);
        assert_eq!(
            JOINT_LIMITS.first_missed(Continuity::G3, &flat, &turned(0.011)),
            Some(Continuity::G1)
        );
        assert_eq!(
            JOINT_LIMITS.first_missed(Continuity::G0, &flat, &turned(0.011)),
            None,
            "not asked"
        );
        let rate = side(0.0, 1e-6);
        assert_eq!(JOINT_LIMITS.first_missed(Continuity::G2, &flat, &rate), None);
        assert_eq!(
            JOINT_LIMITS.first_missed(Continuity::G3, &flat, &rate),
            Some(Continuity::G3)
        );
    }

    #[test]
    fn a_pole_has_no_curvature_to_compare_and_misses_g2() {
        let pole = JointSide {
            bend: None,
            ..side(0.0, 0.0)
        };
        for level in [Continuity::G2, Continuity::G3] {
            assert_eq!(pole.mismatch(&side(0.0, 0.0), level), None);
        }
        assert_eq!(JOINT_LIMITS.first_missed(Continuity::G1, &pole, &side(0.0, 0.0)), None);
        assert_eq!(
            JOINT_LIMITS.first_missed(Continuity::G3, &pole, &side(0.0, 0.0)),
            Some(Continuity::G2)
        );
    }
}
