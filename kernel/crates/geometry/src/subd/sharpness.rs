//! The sharpness of an edge of a cage and the limits of a cage: how the surface behaves across the edge, and the
//! largest valence, face and sharpness the cage accepts.

use pm_numerics::compare_exact;
use std::cmp::Ordering;

/// The largest sharpness of a semi-sharp edge, in refinement steps.
///
/// Each unit of sharpness halves the radius of the rounded crease and doubles the number of knot lines a cell beside it
/// needs in each direction; at 4 the radius is a sixteenth of the face width and a cell has 16 × 16 pieces. Beyond that
/// the crease is sharp to the eye and costs four times more per unit.
pub const SHARPNESS_MAX: f32 = 4.0;

/// The most edges a vertex of a cage has.
///
/// A cap table has about (12 n)² entries for valence n and its solve costs O(n³); 32 covers the poles of spheres with
/// 32 faces around, and a higher valence has no use the surface survives (the curvature at the vertex degrades with n).
pub const VALENCE_MAX: usize = 32;

/// The most sides a face of a cage has: the same bound as the valence, since the face point of a face with n sides is
/// a vertex of valence n of the refined mesh.
pub const FACE_SIDES_MAX: usize = 32;

/// The sharpness of an edge: how the surface runs across it.
///
/// Invariant: `Semi(s)` has a finite s with 0 < s ≤ [`SHARPNESS_MAX`]. Established by [`Sharpness::semi`], kept by
/// every method; the checks of a cage report an edge whose tag violates it.
///
/// # Cost
/// 8 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Sharpness {
    /// The surface is smooth across the edge.
    Smooth,
    /// Sharp for the first s refinement steps, smooth after: a rounded crease, tighter with larger s.
    Semi(f32),
    /// The surface has a sharp edge along it.
    Crease,
}

/// How the point on an edge is placed by one refinement step, as a function of the sharpness of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgePointRule {
    /// The smooth rule: the average of the two ends and the two face points.
    Smooth,
    /// The blend of the smooth rule and the crease rule with the given weight of the crease rule, in (0, 1).
    Blend(f64),
    /// The crease rule: the middle of the edge.
    Sharp,
}

impl Sharpness {
    /// The semi-sharp tag of `steps` refinement steps.
    ///
    /// # Parameters
    /// - `steps`: the number of steps the edge stays sharp, in (0, [`SHARPNESS_MAX`]].
    ///
    /// # Returns
    /// The tag; empty for a value that is not finite or lies outside (0, [`SHARPNESS_MAX`]].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::subd::sharpness::{SHARPNESS_MAX, Sharpness};
    ///
    /// assert_eq!(Sharpness::semi(1.5), Some(Sharpness::Semi(1.5)));
    /// assert_eq!(Sharpness::semi(0.0), None);
    /// assert_eq!(Sharpness::semi(SHARPNESS_MAX + 1.0), None);
    /// ```
    pub fn semi(steps: f32) -> Option<Sharpness> {
        let tag = Sharpness::Semi(steps);
        tag.is_valid().then_some(tag)
    }

    /// True if the tag meets its invariant: `Smooth` and `Crease` always, `Semi(s)` if s is finite and in
    /// (0, [`SHARPNESS_MAX`]].
    pub fn is_valid(self) -> bool {
        match self {
            Sharpness::Smooth | Sharpness::Crease => true,
            Sharpness::Semi(s) => {
                s.is_finite()
                    && compare_exact(
                        f64::from(s),
                        0.0,
                        "a sharpness is a stored tag, and the bound of its range is part of its definition",
                    ) == Ordering::Greater
                    && compare_exact(
                        f64::from(s),
                        f64::from(SHARPNESS_MAX),
                        "a sharpness is a stored tag, and the bound of its range is part of its definition",
                    ) != Ordering::Greater
            }
        }
    }

    /// The sharpness as a number of steps: 0 for `Smooth`, s for `Semi(s)`, infinity for `Crease`.
    pub fn steps(self) -> f64 {
        match self {
            Sharpness::Smooth => 0.0,
            Sharpness::Semi(s) => f64::from(s),
            Sharpness::Crease => f64::INFINITY,
        }
    }

    /// True if the edge is sharp at the level it is looked at: `Semi` or `Crease`.
    pub fn is_sharp(self) -> bool {
        !matches!(self, Sharpness::Smooth)
    }

    /// The sharpness the two halves of the edge inherit from one refinement step: max(s − 1, 0), infinity staying
    /// infinity.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::subd::sharpness::Sharpness;
    ///
    /// assert_eq!(Sharpness::Semi(2.5).after_step(), Sharpness::Semi(1.5));
    /// assert_eq!(Sharpness::Semi(1.0).after_step(), Sharpness::Smooth);
    /// assert_eq!(Sharpness::Crease.after_step(), Sharpness::Crease);
    /// ```
    pub fn after_step(self) -> Sharpness {
        match self {
            Sharpness::Smooth | Sharpness::Crease => self,
            Sharpness::Semi(s) => match compare_exact(
                f64::from(s),
                1.0,
                "a sharpness is a stored tag, and one step is the unit of its decay",
            ) {
                Ordering::Greater => Sharpness::Semi(s - 1.0),
                Ordering::Equal | Ordering::Less => Sharpness::Smooth,
            },
        }
    }

    /// The rule that places the point on an edge of this sharpness: smooth for s = 0, the blend of both rules for
    /// 0 < s < 1, the crease rule for s ≥ 1.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::subd::sharpness::{EdgePointRule, Sharpness};
    ///
    /// assert_eq!(Sharpness::Smooth.edge_point_rule(), EdgePointRule::Smooth);
    /// assert_eq!(Sharpness::Semi(0.25).edge_point_rule(), EdgePointRule::Blend(0.25));
    /// assert_eq!(Sharpness::Semi(1.0).edge_point_rule(), EdgePointRule::Sharp);
    /// assert_eq!(Sharpness::Crease.edge_point_rule(), EdgePointRule::Sharp);
    /// ```
    pub fn edge_point_rule(self) -> EdgePointRule {
        match self {
            Sharpness::Smooth => EdgePointRule::Smooth,
            Sharpness::Crease => EdgePointRule::Sharp,
            Sharpness::Semi(s) => match compare_exact(
                f64::from(s),
                1.0,
                "a sharpness is a stored tag, and one step is the unit of its decay",
            ) {
                Ordering::Less => EdgePointRule::Blend(f64::from(s)),
                Ordering::Equal | Ordering::Greater => EdgePointRule::Sharp,
            },
        }
    }

    /// The sharper of two tags: `Crease` before `Semi` before `Smooth`, the larger of two `Semi` values. Where two
    /// edges become one, the edge keeps the sharpness of the sharper.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::subd::sharpness::Sharpness;
    ///
    /// assert_eq!(Sharpness::Smooth.sharper(Sharpness::Semi(1.5)), Sharpness::Semi(1.5));
    /// assert_eq!(Sharpness::Semi(2.0).sharper(Sharpness::Semi(1.5)), Sharpness::Semi(2.0));
    /// assert_eq!(Sharpness::Semi(4.0).sharper(Sharpness::Crease), Sharpness::Crease);
    /// ```
    pub fn sharper(self, other: Sharpness) -> Sharpness {
        match (self, other) {
            (Sharpness::Crease, _) | (_, Sharpness::Crease) => Sharpness::Crease,
            (Sharpness::Smooth, tag) | (tag, Sharpness::Smooth) => tag,
            (Sharpness::Semi(a), Sharpness::Semi(b)) => match compare_exact(
                f64::from(a),
                f64::from(b),
                "sharpnesses are stored tags: the larger number is the sharper edge",
            ) {
                Ordering::Less => Sharpness::Semi(b),
                Ordering::Equal | Ordering::Greater => Sharpness::Semi(a),
            },
        }
    }

    /// The weight by which the edge enters the blend of a vertex rule, if it is sharp at this level and smooth at the
    /// next: s for 0 < s ≤ 1; empty for every other sharpness.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::subd::sharpness::Sharpness;
    ///
    /// assert_eq!(Sharpness::Semi(0.5).fading(), Some(0.5));
    /// assert_eq!(Sharpness::Semi(1.0).fading(), Some(1.0));
    /// assert_eq!(Sharpness::Semi(1.5).fading(), None);
    /// assert_eq!(Sharpness::Crease.fading(), None);
    /// ```
    pub fn fading(self) -> Option<f64> {
        match self {
            Sharpness::Smooth | Sharpness::Crease => None,
            Sharpness::Semi(s) => match compare_exact(
                f64::from(s),
                1.0,
                "a sharpness is a stored tag, and one step is the unit of its decay",
            ) {
                Ordering::Less | Ordering::Equal => Some(f64::from(s)),
                Ordering::Greater => None,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_semi_sharp_tag_is_valid_inside_its_range_only() {
        assert!(Sharpness::semi(0.1).is_some());
        assert!(Sharpness::semi(SHARPNESS_MAX).is_some());
        for bad in [0.0, -1.0, SHARPNESS_MAX + 0.5, f32::NAN, f32::INFINITY] {
            assert_eq!(Sharpness::semi(bad), None, "{bad}");
            assert!(!Sharpness::Semi(bad).is_valid());
        }
        assert!(Sharpness::Smooth.is_valid() && Sharpness::Crease.is_valid());
    }

    #[test]
    fn the_sharper_of_two_tags_is_the_one_with_more_steps_and_does_not_depend_on_the_order() {
        let tags = [
            Sharpness::Smooth,
            Sharpness::Semi(0.5),
            Sharpness::Semi(2.0),
            Sharpness::Semi(SHARPNESS_MAX),
            Sharpness::Crease,
        ];
        for (i, &a) in tags.iter().enumerate() {
            for (j, &b) in tags.iter().enumerate() {
                let expected = tags[i.max(j)];
                assert_eq!(a.sharper(b), expected, "{a:?} {b:?}");
            }
        }
    }

    #[test]
    fn the_steps_of_a_sharpness_are_its_number() {
        assert_eq!(Sharpness::Smooth.steps(), 0.0);
        assert_eq!(Sharpness::Semi(2.5).steps(), 2.5);
        assert_eq!(Sharpness::Crease.steps(), f64::INFINITY);
        assert!(!Sharpness::Smooth.is_sharp());
        assert!(Sharpness::Semi(0.1).is_sharp() && Sharpness::Crease.is_sharp());
    }

    #[test]
    fn a_semi_sharp_edge_is_smooth_after_ceil_s_steps() {
        for s in [0.25_f32, 1.0, 1.5, 2.0, 3.75, 4.0] {
            let mut tag = Sharpness::Semi(s);
            let mut steps = 0;
            while tag.is_sharp() {
                tag = tag.after_step();
                steps += 1;
            }
            assert_eq!(f64::from(steps), f64::from(s).ceil(), "{s}");
        }
    }

    #[test]
    fn the_edge_rule_follows_the_value_of_the_sharpness() {
        assert_eq!(
            Sharpness::Semi(0.999).edge_point_rule(),
            EdgePointRule::Blend(f64::from(0.999_f32))
        );
        assert_eq!(Sharpness::Semi(1.001).edge_point_rule(), EdgePointRule::Sharp);
        assert_eq!(Sharpness::Semi(4.0).fading(), None);
        assert_eq!(Sharpness::Smooth.fading(), None);
    }
}
