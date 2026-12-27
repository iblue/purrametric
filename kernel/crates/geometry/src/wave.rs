//! The quantity c + p·cos t + q·sin t of a parameter t: one coordinate of a conic arc, the height of a conic above a
//! plane, the rate of a rim. The one place of its amplitude and phase, of its range over an interval of t and of the
//! decision where it is zero.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_numerics::{
    Comparison, Range, UpperBound, Vec2, acos, atan2, compare_exact, compare_with_tolerance, cos_sin_derivative_of,
    sin_cos,
};

use crate::periodic::{covers_period, representative_from};

/// A value c + p·cos t + q·sin t = c + R·cos(t − φ) of a parameter t, with R = √(p² + q²) ≥ 0 and φ = atan2(q, p).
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

/// The error of a value c + p cos t + q sin t of a [`Wave`] as computed, in units of u (|p| + |q| + |c|) for u =
/// 2⁻⁵³, and of its slope q cos t − p sin t in units of u (|p| + |q|): the sine and the cosine err by at most
/// [`pm_numerics::SIN_COS_ERROR_ULPS`] = 3 units in the last place, at most 6u in a value of magnitude up to 1; each
/// product rounds by u of itself and each of the two sums by u of its result, below u (|p| + |q| + |c|): 6 + 1 + 1 + 2
/// = 10 to the first order; 12 holds the second order and the subtraction of the centre from a value. Follows from
/// the formulas and the error bound of the sine and the cosine.
const WAVE_ROUNDINGS: f64 = 12.0;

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

    /// The values for t in [t0, t1], exact up to rounding: the ends and, where the range may contain them, the
    /// extremes c ± R at t = φ and t = φ + π ([`Wave::extremes`]); the range contains the rounded values of both. A
    /// range that covers a period ([`covers_period`], within the parameter resolution), also an unbounded one, gives
    /// both extremes. The box of a conic arc and its kin, which their callers compare with their tolerances; a bound
    /// that must hold after the rounding takes [`Wave::enclosure`].
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1): two evaluations of sine and cosine and some fifty steps.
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
        let (top, bottom) = (self.center + amplitude, self.center - amplitude);
        if covers_period(t0, t1, TAU) {
            return Range::new(bottom, top);
        }
        // The extremes widen the range of the ends, never narrow it: near an extreme the rounded value at an end may lie
        // an ulp beyond the rounded extreme, and the range must contain both.
        let (holds_top, holds_bottom, _, [first, last]) = self.extremes(t0, t1);
        let mut range = Range::spanning(first, last);
        if holds_top {
            range = range.union(Range::point(top));
        }
        if holds_bottom {
            range = range.union(Range::point(bottom));
        }
        range
    }

    /// The parameters in [t0, t1] at which the wave is lowest and highest: an end, or an extreme between the ends; the
    /// first in the order start, end, φ, φ + π where several are equally far. Both t0 for a wave without amplitude.
    /// E.g. the places where a circle seen edge-on reaches farthest.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// O(1): one `atan2` and up to four evaluations of sine and cosine.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, PI, TAU};
    /// use pm_geometry::Wave;
    ///
    /// // 3 sin t is lowest at 3π/2 and highest at π/2; over [0, 1] it rises from the start to the end.
    /// let wave = Wave::new(0.0, 0.0, 3.0);
    /// let [lowest, highest] = wave.outermost(0.0, TAU);
    /// assert!((lowest - 1.5 * PI).abs() < 1e-15 && (highest - FRAC_PI_2).abs() < 1e-15);
    /// assert_eq!(wave.outermost(0.0, 1.0), [0.0, 1.0]);
    /// ```
    pub fn outermost(self, t0: f64, t1: f64) -> [f64; 2] {
        let phase = self.phase();
        let extremes = [phase, phase + PI].map(|t| representative_from(t, t0, TAU));
        let within = extremes.into_iter().filter(|&t| {
            let to_end = compare_exact(
                t,
                t1,
                "an extreme against the end of the range, beyond which it is no place of it",
            );
            to_end != Ordering::Greater
        });
        let mut found = [(t0, self.at(t0)); 2];
        for t in [t1].into_iter().chain(within) {
            let value = self.at(t);
            for (farthest, side) in found.iter_mut().zip([Ordering::Less, Ordering::Greater]) {
                let order = compare_exact(
                    value,
                    farthest.1,
                    "values of one wave, the outermost of which is taken; on a tie both places are as far",
                );
                if order == side {
                    *farthest = (t, value);
                }
            }
        }
        found.map(|(t, _)| t)
    }

    /// Ranges of cos⁽ʲ⁾ t and sin⁽ʲ⁾ t for every t in [t0, t1], j = 0 … 4 (entry j, cosine first): the enclosures of
    /// the cosine and the sine ([`Wave::enclosure`]) and their exact sign changes ([`cos_sin_derivative_of`]). For
    /// the derivatives of the analytic surfaces in their angle of latitude.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// Two enclosures, four sines and cosines.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Wave;
    ///
    /// // Over [0, 0.1] the cosine lies near 1, its second derivative −cos near −1, the sine's first derivative near 1.
    /// let d = Wave::cosine_sine_enclosures(0.0, 0.1);
    /// assert!(d[0][0].hi() >= 1.0 && d[2][0].lo() <= -1.0 && d[1][1].hi() >= 1.0);
    /// ```
    pub fn cosine_sine_enclosures(t0: f64, t1: f64) -> [[Range; 2]; 5] {
        let c = Wave::new(0.0, 1.0, 0.0).enclosure(t0, t1);
        let s = Wave::new(0.0, 0.0, 1.0).enclosure(t0, t1);
        std::array::from_fn(|j| {
            let (cosine, sine) = cos_sin_derivative_of((s, c), j);
            [cosine, sine]
        })
    }

    /// The derivative by t, −p·sin t + q·cos t: the wave (0, q, −p), exact.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Wave;
    ///
    /// // 2 + 3 cos t + 4 sin t has the derivative 4 cos t − 3 sin t.
    /// let d = Wave::new(2.0, 3.0, 4.0).derivative();
    /// assert_eq!(d, Wave::new(0.0, 4.0, -3.0));
    /// assert!((d.at(0.3) - (4.0 * 0.3_f64.cos() - 3.0 * 0.3_f64.sin())).abs() < 1e-15);
    /// ```
    #[inline]
    pub fn derivative(self) -> Wave {
        Wave::new(0.0, self.sin, -self.cos)
    }

    /// A range that holds the values for t in [t0, t1] of the wave of the numbers as they stand, rounded outward: the
    /// values at the ends ([`Range::sine_cosine`], within the error bound of the sine and the cosine) and, where the
    /// range may contain them ([`Wave::extremes`]), the extremes c ± R with R = √(p² + q²) rounded up, cut to c ± R,
    /// within which every value lies. A range that covers a period ([`covers_period`], within the parameter
    /// resolution), also an unbounded one, gives both extremes. E.g. a bound of the radius of the parallels of a
    /// torus over a region, for the bounds of its higher derivatives.
    ///
    /// # Preconditions
    /// t0 ≤ t1.
    ///
    /// # Cost
    /// O(1): two evaluations of sine and cosine and some fifty steps.
    pub fn enclosure(self, t0: f64, t1: f64) -> Range {
        let point = Range::point;
        if compare_exact(self.cos, 0.0, "a coefficient as given: only 0 leaves no term") == Ordering::Equal
            && compare_exact(self.sin, 0.0, "a coefficient as given: only 0 leaves no term") == Ordering::Equal
        {
            return Range::point(self.center);
        }
        let amplitude = point(UpperBound::length_over([point(self.cos), point(self.sin)]).value());
        let (top, bottom) = (point(self.center).plus(amplitude), point(self.center).minus(amplitude));
        if covers_period(t0, t1, TAU) {
            return top.union(bottom);
        }
        let (holds_top, holds_bottom, [first, last], _) = self.extremes(t0, t1);
        let mut range = first.union(last);
        if holds_top {
            range = range.union(top);
        }
        if holds_bottom {
            range = range.union(bottom);
        }
        range.meet_exact(bottom.union(top)).unwrap_or(range)
    }

    /// Whether [t0, t1], less than a period, may hold the top c + R and the bottom c − R, with the enclosures of the
    /// values at both ends and the values as [`Wave::at`] computes them: from the slope
    /// g(t) = q cos t − p sin t = R sin(φ − t) at the ends, without the phase. Its zeros, the extremes, lie π apart and
    /// alternate, the top where g falls through 0. Over less than π the range holds at most one of them: the top where
    /// g starts at or above 0 and ends at or below it, the bottom the other way, and neither where both ends lie surely
    /// on the other side of the centre (the half period about an extreme lies on its side, and over less than π the
    /// range cannot cross the other half to reach it). Over π or more it holds one or both: the top unless g starts
    /// below 0 and ends above it, the bottom alike. A slope whose enclosure holds 0 is taken either way, so that an
    /// undecided extreme is included. The values and the slopes at the ends from one sine and cosine each, with their
    /// errors counted at the formula ([`WAVE_ROUNDINGS`]); the enclosures of the values are the computed ones within
    /// that error.
    fn extremes(self, t0: f64, t1: f64) -> (bool, bool, [Range; 2], [f64; 2]) {
        // The errors of a value and of a slope at an end ([`WAVE_ROUNDINGS`]), rounded up.
        let unit = UpperBound::new(WAVE_ROUNDINGS * f64::EPSILON / 2.0);
        let size = UpperBound::new(self.cos.abs()) + UpperBound::new(self.sin.abs());
        let slope_error = (unit * size).value();
        let value_error = (unit * (size + UpperBound::new(self.center.abs()))).value();
        let ends = [t0, t1].map(|t| {
            let (sine, cosine) = sin_cos(t);
            // The value as [`Wave::at`] computes it, from the same sine and cosine, and the slope.
            let at = self.center + self.cos * cosine + self.sin * sine;
            (at, self.sin * cosine - self.cos * sine)
        });
        let [(first_at, rise), (last_at, fall)] = ends;
        // A slope that may lie at or above 0, or at or below it, within its error.
        let against = |g: f64, bound: f64| compare_exact(g, bound, "a slope against its bound of error");
        let at_or_above = |g: f64| against(g, -slope_error) != Ordering::Less;
        let at_or_below = |g: f64| against(g, slope_error) != Ordering::Greater;
        // Over less than π: the width rounded up below the number below π.
        let short = compare_exact(
            Range::point(t1).minus(Range::point(t0)).hi(),
            PI,
            "a width rounded up against the number below π",
        ) == Ordering::Less;
        // A value surely beyond the centre on the side `towards`.
        let beyond = |x: f64, towards: Ordering| {
            let margin = if towards == Ordering::Greater {
                value_error
            } else {
                -value_error
            };
            compare_exact(
                x - self.center,
                margin,
                "a value off the centre against its bound of error",
            ) == towards
        };
        let both = |towards: Ordering| beyond(first_at, towards) && beyond(last_at, towards);
        let (top, bottom) = if short {
            (
                at_or_above(rise) && at_or_below(fall) && !both(Ordering::Less),
                at_or_below(rise) && at_or_above(fall) && !both(Ordering::Greater),
            )
        } else {
            (
                at_or_above(rise) || at_or_below(fall),
                at_or_below(rise) || at_or_above(fall),
            )
        };
        let enclose = |at: f64| Range::around(at, value_error);
        (top, bottom, [enclose(first_at), enclose(last_at)], [first_at, last_at])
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
    fn a_wave_is_outermost_at_an_extreme_within_the_range_and_else_at_an_end() {
        /// How far a place found may lie from the extreme, whose angle is computed.
        const NEAR: f64 = 1e-14;
        // Highest at atan2(4, 3), lowest half a turn on; a range elsewhere on the circle finds them one turn on.
        let wave = Wave::new(-2.0, 3.0, 4.0);
        for start in [0.0, 10.0, -7.0] {
            let [lowest, highest] = wave.outermost(start, start + TAU);
            assert!((wave.at(lowest) + 7.0).abs() < NEAR && (wave.at(highest) - 3.0).abs() < NEAR);
            assert!([lowest, highest].iter().all(|t| (start..=start + TAU).contains(t)));
        }
        // Between the two it falls from one end to the other, and around the top alone the lower end is the lowest.
        let top = wave.phase();
        assert_eq!(wave.outermost(top + 0.5, top + 2.5), [top + 2.5, top + 0.5]);
        let [lowest, highest] = wave.outermost(top - 0.2, top + 1.0);
        assert_eq!(lowest, top + 1.0);
        assert!((highest - top).abs() < NEAR);
        // A constant is outermost everywhere, a point only there.
        assert_eq!(Wave::new(1.0, 0.0, 0.0).outermost(0.5, 2.0), [0.5; 2]);
        assert_eq!(wave.outermost(0.7, 0.7), [0.7; 2]);
    }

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
