//! The integral of a smooth function from the start of an interval to any place in it, kept as polynomials: for a
//! function whose integral is asked at many places, where a quadrature per place ([`crate::Quadrature`]) would evaluate
//! it anew each time. E.g. the arc length along a span of a spine.

use std::f64::consts::PI;

use crate::math::cos;
use crate::quadrature::QUADRATURE_MAX_INTERVALS;
use crate::solve::SolveError;

/// The number of places at which the function is sampled per piece, the Chebyshev points of that number, and of the
/// coefficients of the polynomial through the samples: 16, about the 15 of the Gauss-Kronrod rule of
/// [`crate::Quadrature`], so that a piece here reaches what a subinterval there does. Depends on nothing else.
const SAMPLES: usize = 16;

/// The integral F(t) = ∫ f from `lo` to t over [lo, hi], a polynomial per piece (see the module).
///
/// Invariant: the pieces cover [lo, hi] without gap or overlap in ascending order, at least one. Established by
/// [`Antiderivative::of_known`].
///
/// # Cost
/// 160 bytes per piece; a place costs a binary search of the pieces and 17 multiplications.
#[derive(Clone, Debug, PartialEq)]
pub struct Antiderivative {
    pieces: Vec<Piece>,
}

/// The integral over a piece: `before` up to its start, and from there the Chebyshev series `series` in x ∈ [−1, 1]
/// along it, whose value at x = −1 is 0 but for the rounding.
#[derive(Clone, Debug, PartialEq)]
struct Piece {
    lo: f64,
    hi: f64,
    before: f64,
    series: [f64; SAMPLES + 1],
}

impl Piece {
    /// The integral from the start of the piece to `t`: the series by the recurrence of Clenshaw.
    fn value(&self, t: f64) -> f64 {
        let x = ((t - self.lo) - (self.hi - t)) / (self.hi - self.lo);
        let (mut b1, mut b2) = (0.0, 0.0);
        for &c in self.series[1..].iter().rev() {
            (b1, b2) = (2.0 * x * b1 - b2 + c, b1);
        }
        x * b1 - b2 + self.series[0]
    }
}

impl Antiderivative {
    /// The integral of `f` over [lo, hi], to within `target` at every place of it. Per piece the polynomial through
    /// its samples at the Chebyshev points, integrated; a piece whose last two coefficients, the size of what the
    /// polynomial leaves out, times its width exceed its share of the target by width is halved.
    ///
    /// # Parameters
    /// - `f`: the function; smooth but at finitely many places.
    /// - `lo`: the lower end of the interval.
    /// - `hi`: the upper end of the interval.
    /// - `target`: the error allowed of the integral at any place, in its units.
    ///
    /// # Returns
    /// The integral.
    ///
    /// # Preconditions
    /// lo < hi, both finite; `target` > 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] if more than [`QUADRATURE_MAX_INTERVALS`] pieces would be needed, or where `f` is
    /// not finite.
    ///
    /// # Cost
    /// 16 evaluations of `f` per piece, those that are halved included, and 256 multiplications per piece.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Antiderivative, exp};
    ///
    /// // The integral of eᵗ from 0 to t is eᵗ − 1.
    /// let f = Antiderivative::of(exp, 0.0, 2.0, 1e-12).expect("smooth");
    /// assert!((f.value(1.5) - (exp(1.5) - 1.0)).abs() < 1e-12);
    /// ```
    pub fn of(f: impl Fn(f64) -> f64, lo: f64, hi: f64, target: f64) -> Result<Antiderivative, SolveError> {
        Antiderivative::of_known(|t| (f(t), 0.0), lo, hi, target)
    }

    /// [`Antiderivative::of`] for a function that is known only to a rounding, which may be coarser than the target
    /// asks: a piece is also taken where what its polynomial leaves out is no more than the mean rounding of its
    /// samples times its width. Halving it would find nothing but the rounding again.
    ///
    /// # Parameters
    /// - `f`: per place the function and how far its value may lie from the exact one by rounding, not negative.
    /// - `lo`: the lower end of the interval.
    /// - `hi`: the upper end of the interval.
    /// - `target`: the error allowed of the integral at any place, in its units, beside that of the rounding.
    ///
    /// # Returns
    /// The integral; the same as [`Antiderivative::of`] where no rounding is coarser than the target.
    ///
    /// # Preconditions
    /// Those of [`Antiderivative::of`].
    ///
    /// # Errors
    /// Those of [`Antiderivative::of`].
    ///
    /// # Cost
    /// That of [`Antiderivative::of`].
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Antiderivative;
    ///
    /// // 1 / t² beside 0, computed from a t that is known to 1e-16: 1e6 at the start, and known to 2e-4 there.
    /// let f = Antiderivative::of_known(|t| (1.0 / (t * t), 2e-16 / (t * t * t)), 1e-3, 1.0, 1e-12).expect("smooth");
    /// assert!((f.value(1.0) - 999.0).abs() < 1e-9);
    /// ```
    pub fn of_known(
        f: impl Fn(f64) -> (f64, f64),
        lo: f64,
        hi: f64,
        target: f64,
    ) -> Result<Antiderivative, SolveError> {
        assert!(
            lo < hi && lo.is_finite() && hi.is_finite() && target > 0.0,
            "the integral over a finite interval lo < hi to a positive target"
        );
        let angles: [f64; SAMPLES] = std::array::from_fn(|k| PI * (k as f64 + 0.5) / SAMPLES as f64);
        // Entry (j, k): T_j at the Chebyshev point k.
        let basis: [[f64; SAMPLES]; SAMPLES] =
            std::array::from_fn(|j| std::array::from_fn(|k| cos(j as f64 * angles[k])));
        let mut pieces: Vec<Piece> = Vec::new();
        let mut pending = vec![(lo, hi)];
        let mut made = 1;
        while let Some((a, b)) = pending.pop() {
            let (middle, half) = (a + (b - a) / 2.0, (b - a) / 2.0);
            let known: [(f64, f64); SAMPLES] = std::array::from_fn(|k| f(middle + half * basis[1][k]));
            let samples = known.map(|(value, _)| value);
            let rounding = known.iter().map(|(_, rounding)| rounding).sum::<f64>() / SAMPLES as f64;
            let mut c = [0.0; SAMPLES + 2];
            for (j, row) in basis.iter().enumerate() {
                let sum: f64 = row.iter().zip(&samples).map(|(t, v)| t * v).sum();
                c[j] = sum * (if j == 0 { 1.0 } else { 2.0 }) / SAMPLES as f64;
            }
            let left_out = (c[SAMPLES - 2].abs() + c[SAMPLES - 1].abs()) * (b - a);
            let allowed = target * ((b - a) / (hi - lo));
            // A function that is not finite makes a NaN or an infinity here, which accepts no piece.
            let accepted = left_out <= allowed || left_out <= rounding * (b - a);
            let divisible = a < middle && middle < b;
            if !accepted {
                if made >= QUADRATURE_MAX_INTERVALS || !divisible {
                    return Err(SolveError::NotConverged);
                }
                made += 1;
                pending.push((middle, b));
                pending.push((a, middle));
                continue;
            }
            let mut series = [0.0; SAMPLES + 1];
            series[1] = (c[0] - c[2] / 2.0) * half;
            for j in 2..=SAMPLES {
                series[j] = (c[j - 1] - c[j + 1]) / (2.0 * j as f64) * half;
            }
            // The value at x = −1, where T_j = (−1)ʲ, is 0.
            series[0] = series
                .iter()
                .enumerate()
                .skip(1)
                .map(|(j, s)| if j % 2 == 0 { -s } else { *s })
                .sum();
            let before = pieces.last().map_or(0.0, |p| p.before + p.value(p.hi));
            pieces.push(Piece {
                lo: a,
                hi: b,
                before,
                series,
            });
        }
        Ok(Antiderivative { pieces })
    }

    /// The integral from the start of the interval to `t`.
    ///
    /// # Preconditions
    /// `t` lies in the interval.
    ///
    /// # Cost
    /// O(log pieces) and 17 multiplications.
    pub fn value(&self, t: f64) -> f64 {
        let last = self.pieces.len() - 1;
        assert!(
            self.pieces[0].lo <= t && t <= self.pieces[last].hi,
            "an integral is asked within its interval, got {t}"
        );
        let at = self.pieces.partition_point(|p| p.hi < t).min(last);
        let piece = &self.pieces[at];
        piece.before + piece.value(t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{exp, sin, sqrt};
    use crate::quadrature::Quadrature;

    #[test]
    fn the_integral_is_that_of_the_quadrature_at_every_place() {
        let speed = |t: f64| sqrt(1.0 + 9.0 * t * t + 4.0 * sin(3.0 * t) * sin(3.0 * t));
        let f = Antiderivative::of(speed, -1.0, 3.0, 1e-11).expect("smooth");
        for k in 0..=100 {
            let t = -1.0 + 4.0 * k as f64 / 100.0;
            let direct = Quadrature::integrate(speed, -1.0, t, 1e-12).expect("converges");
            assert!((f.value(t) - direct).abs() < 2e-11, "{t}");
        }
    }

    #[test]
    fn a_smooth_function_takes_one_piece_and_a_kink_is_enclosed_by_small_ones() {
        assert_eq!(
            Antiderivative::of(exp, 0.0, 1.0, 1e-12).expect("smooth").pieces.len(),
            1
        );
        let kinked = Antiderivative::of(|t| (t - 0.3).abs(), 0.0, 1.0, 1e-9).expect("finitely many kinks");
        assert!(kinked.pieces.len() > 1);
        assert!((kinked.value(1.0) - (0.045 + 0.245)).abs() < 1e-9);
    }

    #[test]
    fn the_integral_starts_at_zero_and_is_continuous_at_the_joins_of_the_pieces() {
        let f = Antiderivative::of(|t| exp(8.0 * t), 0.0, 2.0, 1e-6).expect("smooth");
        assert!(f.pieces.len() > 1 && f.value(0.0).abs() < 1e-9);
        for w in f.pieces.windows(2) {
            assert!((w[0].before + w[0].value(w[0].hi) - f.value(w[1].lo)).abs() < 1e-6);
        }
    }

    #[test]
    fn a_function_known_to_a_rounding_is_integrated_as_far_as_it_is_known() {
        // A sine with an error that changes its sign from one number to the next.
        let rounding = 1e-9;
        let noisy = |t: f64| {
            let sign = if t.to_bits().is_multiple_of(2) { 1.0 } else { -1.0 };
            sin(t) + sign * rounding
        };
        assert_eq!(
            Antiderivative::of(noisy, 0.0, 3.0, 1e-12),
            Err(SolveError::NotConverged)
        );
        // The last two coefficients of the rounding are at most four times its mean.
        let f = Antiderivative::of_known(|t| (noisy(t), 4.0 * rounding), 0.0, 3.0, 1e-12).expect("known well enough");
        assert!((f.value(3.0) - (1.0 - cos(3.0))).abs() < 3.0 * rounding);
        // Without a rounding it is the integral of the function to its target, to the last bit.
        let smooth = |t: f64| exp(8.0 * t);
        assert_eq!(
            Antiderivative::of_known(|t| (smooth(t), 1e-16), 0.0, 2.0, 1e-6),
            Antiderivative::of(smooth, 0.0, 2.0, 1e-6)
        );
    }

    #[test]
    fn a_function_that_is_not_finite_does_not_converge() {
        let result = Antiderivative::of(|t| 1.0 / t, 0.0, 1.0, 1e-9);
        assert_eq!(result, Err(SolveError::NotConverged));
    }

    #[test]
    #[should_panic(expected = "within its interval")]
    fn a_place_beyond_the_interval_is_a_bug() {
        Antiderivative::of(exp, 0.0, 1.0, 1e-9).expect("smooth").value(1.5);
    }
}
