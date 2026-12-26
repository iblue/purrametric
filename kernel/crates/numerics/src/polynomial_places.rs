//! The polynomial through values at a few places of a range, by the share each value has in it at any other place: for
//! a function that is a polynomial there and costly to evaluate, or one that is integrated against others. E.g. how a
//! span of a spline changes with each of its points, against its tangent.

use crate::quadrature::gauss_legendre;

/// N places in every range, those of the Gauss–Legendre rule ([`gauss_legendre`]), and the polynomial of degree N − 1
/// through values there. The places lie inside, never at an end, and closer together towards the ends, so that the
/// polynomial follows a smooth function evenly over the range.
///
/// Invariant: the places in [−1, 1] ascend strictly, and `divisors` belong to them. Established by
/// [`PolynomialPlaces::new`].
///
/// # Cost
/// 2 N numbers.
///
/// # Examples
/// ```
/// use pm_numerics::PolynomialPlaces;
///
/// // A cubic from its values at four places in [1, 3].
/// let cubic = |t: f64| 2.0 * t * t * t - t + 1.0;
/// let four = PolynomialPlaces::<4>::new();
/// let values = four.places(1.0, 3.0).map(cubic);
/// let shares = four.shares(1.0, 3.0, 2.6);
/// let through: f64 = values.iter().zip(shares).map(|(value, share)| value * share).sum();
/// assert!((through - cubic(2.6)).abs() < 1e-13);
/// ```
#[derive(Clone, Debug)]
pub struct PolynomialPlaces<const N: usize> {
    /// The places in [−1, 1].
    places: [f64; N],
    /// Per place the product of its distances from the others, signed.
    divisors: [f64; N],
}

impl<const N: usize> PolynomialPlaces<N> {
    /// The N places.
    ///
    /// # Preconditions
    /// N > 0.
    ///
    /// # Cost
    /// That of [`gauss_legendre`] and O(N²).
    #[expect(
        clippy::new_without_default,
        reason = "without a place there is no polynomial, so not every N has them"
    )]
    pub fn new() -> PolynomialPlaces<N> {
        let places: [f64; N] = gauss_legendre(N).0.try_into().expect("a rule of N points has N nodes");
        let divisors = std::array::from_fn(|m| {
            let others = (0..N).filter(|&k| k != m);
            others.fold(1.0, |product, k| product * (places[m] - places[k]))
        });
        PolynomialPlaces { places, divisors }
    }

    /// The places in [`lo`, `hi`], ascending.
    ///
    /// # Preconditions
    /// `lo` < `hi`, both finite.
    pub fn places(&self, lo: f64, hi: f64) -> [f64; N] {
        let half = (hi - lo) / 2.0;
        self.places.map(|x| lo + half * (1.0 + x))
    }

    /// The share of the value at each place of [`lo`, `hi`] in the polynomial through all of them at `t`: the values
    /// times their shares sum up to it. The shares sum up to 1.
    ///
    /// # Preconditions
    /// `lo` < `hi`, both finite. `t` may lie outside, where the shares grow as its distance to the power N − 1.
    ///
    /// # Cost
    /// O(N), no allocation.
    pub fn shares(&self, lo: f64, hi: f64, t: f64) -> [f64; N] {
        let x = ((t - lo) - (hi - t)) / (hi - lo);
        // Per place the product of the distances of x from the places before it, then from those after it.
        let mut shares = [1.0; N];
        let mut before = 1.0;
        for (share, place) in shares.iter_mut().zip(self.places) {
            *share = before;
            before *= x - place;
        }
        let mut after = 1.0;
        for ((share, place), divisor) in shares.iter_mut().zip(self.places).zip(self.divisors).rev() {
            *share *= after / divisor;
            after *= x - place;
        }
        shares
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 1 + t + … + tⁿ.
    fn sum_of_powers(n: usize, t: f64) -> f64 {
        (0..n).fold(1.0, |sum, _| sum * t + 1.0)
    }

    #[test]
    fn a_polynomial_of_a_degree_below_their_number_is_the_one_through_its_places() {
        let six = PolynomialPlaces::<6>::new();
        let (lo, hi) = (-0.5, 1.75);
        let values = six.places(lo, hi).map(|t| sum_of_powers(5, t));
        for k in -2..=12 {
            let t = lo + (hi - lo) * f64::from(k) / 10.0;
            let through: f64 = values.iter().zip(six.shares(lo, hi, t)).map(|(v, s)| v * s).sum();
            assert!((through - sum_of_powers(5, t)).abs() < 1e-11, "{through} at {t}");
        }
    }

    #[test]
    fn at_a_place_the_value_there_counts_alone() {
        let five = PolynomialPlaces::<5>::new();
        for (m, t) in five.places(2.0, 7.0).into_iter().enumerate() {
            assert!((t - 2.0) * (7.0 - t) > 0.0, "{t} lies inside");
            for (k, share) in five.shares(2.0, 7.0, t).into_iter().enumerate() {
                let alone = if k == m { 1.0 } else { 0.0 };
                assert!((share - alone).abs() < 1e-14, "{share} of {k} at {m}");
            }
        }
    }

    #[test]
    fn one_place_is_the_middle_with_all_of_the_share() {
        let one = PolynomialPlaces::<1>::new();
        assert_eq!(one.places(1.0, 4.0), [2.5]);
        assert_eq!(one.shares(1.0, 4.0, 3.7), [1.0]);
    }

    #[test]
    fn a_wave_is_followed_over_a_quarter_turn_by_eleven_places() {
        let eleven = PolynomialPlaces::<11>::new();
        let hi = std::f64::consts::FRAC_PI_2;
        let values = eleven.places(0.0, hi).map(crate::sin);
        for k in 0..=20 {
            let t = hi * f64::from(k) / 20.0;
            let through: f64 = values.iter().zip(eleven.shares(0.0, hi, t)).map(|(v, s)| v * s).sum();
            assert!((through - crate::sin(t)).abs() < 1e-11, "{through} at {t}");
        }
    }
}
