//! The quantity c + p·cos t + q·sin t of a parameter t: one coordinate of a conic arc, the height of a conic above a
//! plane, the rate of a rim. The one place of its amplitude and phase, of its range over an interval of t and of the
//! decision where it is zero.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_numerics::{Comparison, Range, Vec2, acos, atan2, compare_exact, compare_with_tolerance, sin_cos};

use crate::periodic::{contains_angle, covers_period};

/// A value c + p·cos t + q·sin t = c + R·cos(t − φ) of a parameter t, with R = √(p² + q²) ≥ 0 and φ = atan2(q, p).
///
/// Decision: named `Wave`, not `Sinusoid`, because the suffix `2` means the planar counterpart of a type of space
/// (`Line`, `Line2`), and [`crate::Sinusoid2`] is a curve in the plane whose v coordinate is one of these. Rejected:
/// taking the type from it, whose invariant (a rate along u that is not 0) a value of no u cannot have.
///
/// # Invariants
/// None; every three numbers are a wave.
///
/// # Cost
/// 24 bytes, `Copy`. The amplitude and the phase are computed where they are asked for: a square root and an `atan2`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wave {
    center: f64,
    cos: f64,
    sin: f64,
}

/// Where a [`Wave`] is zero within a period.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WaveZeros {
    /// The extreme nearer to zero stays beyond the tolerance.
    None,
    /// The extreme nearer to zero lies within the tolerance of it, here: one touch.
    Touch(f64),
    /// It crosses zero twice, at these parameters, the first φ − ψ and the second φ + ψ for ψ in (0, π).
    Two(f64, f64),
}

impl Wave {
    /// The wave c + p·cos t + q·sin t.
    ///
    /// # Cost
    /// O(1).
    #[inline]
    pub fn new(center: f64, cos: f64, sin: f64) -> Wave {
        Wave { center, cos, sin }
    }

    /// The value c about which it oscillates.
    #[inline]
    pub fn center(self) -> f64 {
        self.center
    }

    /// R = √(p² + q²), not negative.
    ///
    /// # Cost
    /// O(1): one square root.
    pub fn amplitude(self) -> f64 {
        Vec2::new(self.cos, self.sin).length()
    }

    /// φ = atan2(q, p), where the wave is highest.
    ///
    /// # Cost
    /// O(1): one `atan2`.
    pub fn phase(self) -> f64 {
        atan2(self.sin, self.cos)
    }

    /// The value at `t`.
    ///
    /// # Preconditions
    /// `t` is finite.
    ///
    /// # Cost
    /// O(1): one evaluation of sine and cosine.
    pub fn at(self, t: f64) -> f64 {
        let (s, c) = sin_cos(t);
        self.center + self.cos * c + self.sin * s
    }

    /// The values for t in [t0, t1], exact up to rounding: the ends and, where the range contains them, the extremes
    /// c ± R at t = φ and t = φ + π; the range contains the rounded values of both. A range that covers a period
    /// ([`covers_period`], within the parameter resolution), also an unbounded one, gives both extremes.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1): two evaluations of sine and cosine and one `atan2`.
    pub fn range(self, t0: f64, t1: f64) -> Range {
        let amplitude = self.amplitude();
        if compare_exact(
            amplitude,
            0.0,
            "a length as computed: only 0 leaves the wave a constant, any other has its extremes",
        ) == Ordering::Equal
        {
            return Range::point(self.center);
        }
        if covers_period(t0, t1, TAU) {
            return Range::new(self.center - amplitude, self.center + amplitude);
        }
        let mut range = Range::spanning(self.at(t0), self.at(t1));
        let top = self.phase();
        // The extremes widen the range of the ends, never narrow it: near an extreme the rounded value at an end may lie
        // an ulp beyond the rounded extreme, and the range must contain both.
        if contains_angle(t0, t1, top) {
            range = range.union(Range::point(self.center + amplitude));
        }
        if contains_angle(t0, t1, top + PI) {
            range = range.union(Range::point(self.center - amplitude));
        }
        range
    }

    /// Where the wave is zero within a period, decided by |c| against R with the tolerance `tol`, because |c| − R is how
    /// far the extreme nearer to zero lies from it, a length: beyond `tol` the wave does not reach zero; within it, it
    /// touches zero at that extreme (φ where c ≤ 0, φ + π otherwise), as the two crossings of a wave that reaches zero
    /// by less than the tolerance are one touch; inside it, it crosses twice, at φ ± acos(−c / R), at least
    /// √(2 · tol / R) apart in angle, far from the parameter resolution. The parameters are the closed form's, not
    /// reduced to any range. A constant wave of R = 0 is a touch at φ = 0 or nothing.
    ///
    /// # Preconditions
    /// `tol` ≥ 0 and finite.
    ///
    /// # Cost
    /// O(1): one square root, one `atan2`, and one `acos` for two crossings.
    pub fn zeros(self, tol: f64) -> WaveZeros {
        let amplitude = self.amplitude();
        match compare_with_tolerance(self.center.abs(), amplitude, tol) {
            Comparison::Greater => WaveZeros::None,
            Comparison::Within => {
                let below = compare_exact(
                    self.center,
                    0.0,
                    "the side of the centre, of which the nearer extreme is taken; a tie, a wave within the tolerance \
                     of its centre, touches at either",
                ) != Ordering::Greater;
                WaveZeros::Touch(if below { self.phase() } else { self.phase() + PI })
            }
            // |c| < R, so R > 0 and the ratio lies in the domain of the arc cosine.
            Comparison::Less => {
                let (phase, spread) = (self.phase(), acos(-self.center / amplitude));
                WaveZeros::Two(phase - spread, phase + spread)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_numerics::sqrt;

    use super::*;

    /// How many steps the tests sample a range with.
    const SAMPLES: u32 = 100;

    #[test]
    fn a_wave_has_its_amplitude_phase_and_values() {
        let wave = Wave::new(1.0, 3.0, 4.0);
        assert_eq!(wave.center(), 1.0);
        assert_eq!(wave.amplitude(), 5.0);
        assert_eq!(wave.phase(), atan2(4.0, 3.0));
        for t in [-2.0, 0.0, 0.7, 5.0] {
            let polar = 1.0 + 5.0 * pm_numerics::cos(t - wave.phase());
            assert!((wave.at(t) - polar).abs() < 1e-14, "{t}");
        }
        assert_eq!(wave.at(wave.phase()), 6.0);
    }

    #[test]
    fn range_finds_the_extremes_inside_the_range() {
        let full = Wave::new(1.0, 2.0, 0.0).range(0.0, TAU);
        assert_eq!(full, Range::new(-1.0, 3.0));
        let quarter = Wave::new(0.0, 1.0, 0.0).range(0.0, FRAC_PI_2);
        assert!((quarter.lo() - 0.0).abs() < 1e-15 && quarter.hi() == 1.0);
        let around = Wave::new(0.0, 0.0, 1.0).range(1.0, 2.0);
        assert_eq!(around.hi(), 1.0);
        let unbounded = Wave::new(0.0, 1.0, 1.0).range(f64::NEG_INFINITY, f64::INFINITY);
        assert!((unbounded.hi() - std::f64::consts::SQRT_2).abs() < 1e-15);
        assert_eq!(Wave::new(2.0, 0.0, 0.0).range(0.0, 1.0), Range::point(2.0));
    }

    #[test]
    fn range_contains_sampled_values() {
        let (wave, t0, t1) = (Wave::new(0.3, -1.5, 0.7), -2.0, 1.1);
        let range = wave.range(t0, t1);
        for i in 0..=SAMPLES {
            let value = wave.at(t0 + (t1 - t0) * f64::from(i) / f64::from(SAMPLES));
            assert!(range.lo() <= value + 1e-15 && value <= range.hi() + 1e-15);
        }
    }

    /// A short arc around an extreme: its ends, rounded, may lie beyond the extreme c ± √(p² + q²), rounded the other
    /// way. The range still contains them, so `Range::new` never sees it inverted.
    #[test]
    fn range_around_an_extreme_contains_its_rounded_ends() {
        /// The half width of the arcs around the extremes: so short that the ends round to the extreme itself.
        const HALF_WIDTH: f64 = 1e-9;
        /// How many directions (p, q) the test tries around the circle.
        const DIRECTIONS: u32 = 2000;
        let mut beyond = 0;
        for i in 0..DIRECTIONS {
            let (s, co) = sin_cos(TAU * f64::from(i) / f64::from(DIRECTIONS));
            // The centre of an arc of a part of the library whose box came out inverted.
            let wave = Wave::new(62.49878635493967, 3.1 * co, 3.1 * s);
            let top = wave.phase();
            for t in [top, top + PI] {
                let range = wave.range(t - HALF_WIDTH, t + HALF_WIDTH);
                for end in [t - HALF_WIDTH, t + HALF_WIDTH] {
                    let value = wave.at(end);
                    assert!(range.lo() <= value && value <= range.hi(), "{value} outside {range:?}");
                    beyond += usize::from(value > wave.center() + wave.amplitude());
                }
            }
        }
        assert!(
            beyond > 0,
            "an end rounds beyond the extreme, the case the test is about"
        );
    }

    #[test]
    fn a_wave_that_stays_off_zero_has_no_zeros() {
        assert_eq!(Wave::new(2.0, 1.0, 0.0).zeros(1e-3), WaveZeros::None);
        assert_eq!(Wave::new(-2.0, 0.0, 1.0).zeros(1e-3), WaveZeros::None);
        assert_eq!(Wave::new(1.0, 0.0, 0.0).zeros(1e-3), WaveZeros::None);
    }

    #[test]
    fn a_wave_that_crosses_zero_is_zero_at_both_parameters() {
        for wave in [
            Wave::new(0.5, 1.0, 0.0),
            Wave::new(-0.3, 1.0, 2.0),
            Wave::new(0.0, -1.0, 0.5),
        ] {
            let WaveZeros::Two(a, b) = wave.zeros(1e-6) else {
                panic!("{wave:?} crosses twice");
            };
            assert!(a < b && b - a < TAU, "{a} and {b}");
            assert!(wave.at(a).abs() < 1e-14 && wave.at(b).abs() < 1e-14, "{wave:?}");
        }
    }

    #[test]
    fn the_nearer_extreme_within_the_tolerance_is_a_touch() {
        let tol = 1e-3;
        let reach = |h: f64| Wave::new(h, 3.0, 4.0);
        let phase = reach(0.0).phase();
        // Short of the plane, exactly at it and past it by less than the tolerance, from above and from below.
        for gap in [0.5 * tol, 0.0, -0.5 * tol] {
            assert_eq!(reach(5.0 + gap).zeros(tol), WaveZeros::Touch(phase + PI), "{gap}");
            assert_eq!(reach(-5.0 - gap).zeros(tol), WaveZeros::Touch(phase), "{gap}");
        }
        // The boundary of the tolerance, on both sides of it.
        assert_eq!(reach(5.0 + 2.0 * tol).zeros(tol), WaveZeros::None);
        assert!(matches!(reach(5.0 - 2.0 * tol).zeros(tol), WaveZeros::Two(..)));
    }

    #[test]
    fn a_wave_within_the_tolerance_of_zero_touches_at_its_low_point() {
        let tol = 1e-3;
        assert_eq!(Wave::new(0.0, 0.5 * tol, 0.0).zeros(tol), WaveZeros::Touch(0.0));
        assert_eq!(Wave::new(0.0, 0.0, 0.0).zeros(tol), WaveZeros::Touch(0.0));
    }

    #[test]
    fn two_crossings_a_little_inside_are_as_far_apart_as_the_tolerance_says() {
        // The lower bound of the spread: the depth tol below the extreme of amplitude R gives ψ ≥ √(2·tol / R).
        let (tol, amplitude) = (1e-6, 2.0);
        let WaveZeros::Two(a, b) = Wave::new(amplitude - 2.0 * tol, amplitude, 0.0).zeros(tol) else {
            panic!("a depth beyond the tolerance crosses twice");
        };
        assert!(b - a >= 2.0 * sqrt(2.0 * tol / amplitude));
    }
}
