//! Trigonometric polynomials T(t) = a₀ + Σₖ (aₖ · cos kt + bₖ · sin kt), k = 1 … n: sums, products and derivatives
//! of them, and all their real roots over a period. What a polynomial in the coordinates of a circle or an ellipse
//! becomes along its parameter, e.g. the squared distance of a circle from an axis, of degree 2.
//!
//! Comparisons with operators: the exact zero of coefficients, which only the zero polynomial has everywhere.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::ops::{Add, Mul, Sub};

use crate::accuracy::same_parameter;
use crate::bernstein::BERNSTEIN_CAPACITY;
use crate::math::{atan, sin_cos};
use crate::roots::Polynomial;

/// A real trigonometric polynomial of degree n: T(t) = a₀ + Σₖ (aₖ · cos kt + bₖ · sin kt), k = 1 … n, with period
/// 2π.
///
/// Invariant: as many coefficients of the cosines as of the sines, at least one; b₀ = 0 (sin 0t vanishes). Established
/// by the constructors and kept by every operation.
///
/// # Cost
/// 48 bytes inline, 16 bytes per degree on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct TrigPolynomial {
    cos: Vec<f64>,
    sin: Vec<f64>,
}

impl TrigPolynomial {
    /// The constant `c`, degree 0.
    pub fn constant(c: f64) -> TrigPolynomial {
        TrigPolynomial {
            cos: vec![c],
            sin: vec![0.0],
        }
    }

    /// The sinusoid c + a · cos t + b · sin t, degree 1: a coordinate of a circle or an ellipse along its parameter.
    pub fn sinusoid(c: f64, a: f64, b: f64) -> TrigPolynomial {
        TrigPolynomial {
            cos: vec![c, a],
            sin: vec![0.0, b],
        }
    }

    /// The degree n of the representation (the highest k with a coefficient, zero or not).
    pub fn degree(&self) -> usize {
        self.cos.len() - 1
    }

    /// The coefficient aₖ of cos kt, 0 above the degree.
    pub fn cos_coefficient(&self, k: usize) -> f64 {
        self.cos.get(k).copied().unwrap_or(0.0)
    }

    /// The coefficient bₖ of sin kt, 0 above the degree and for k = 0.
    pub fn sin_coefficient(&self, k: usize) -> f64 {
        self.sin.get(k).copied().unwrap_or(0.0)
    }

    /// True if every coefficient is exactly zero: the polynomial that vanishes everywhere, which has no roots of its
    /// own.
    pub fn is_zero(&self) -> bool {
        self.cos.iter().chain(&self.sin).all(|&c| c == 0.0)
    }

    /// The value at t, with cos kt and sin kt from cos t and sin t by the recurrence of the angle sum.
    ///
    /// # Cost
    /// O(n), one `sin_cos`, no allocation.
    pub fn eval(&self, t: f64) -> f64 {
        let (s1, c1) = sin_cos(t);
        let (mut s, mut c) = (0.0, 1.0);
        let mut value = self.cos[0];
        for k in 1..=self.degree() {
            (s, c) = (s * c1 + c * s1, c * c1 - s * s1);
            value += self.cos[k] * c + self.sin[k] * s;
        }
        value
    }

    /// The derivative dT/dt: (aₖ cos kt + bₖ sin kt)′ = k · bₖ · cos kt − k · aₖ · sin kt. Same degree.
    ///
    /// # Cost
    /// O(n), two allocations.
    pub fn derivative(&self) -> TrigPolynomial {
        let n = self.degree();
        let mut cos = vec![0.0; n + 1];
        let mut sin = vec![0.0; n + 1];
        for k in 1..=n {
            cos[k] = k as f64 * self.sin[k];
            sin[k] = -(k as f64) * self.cos[k];
        }
        TrigPolynomial { cos, sin }
    }

    /// The polynomial times the scalar `factor`.
    ///
    /// # Cost
    /// O(n), two allocations.
    pub fn scaled(&self, factor: f64) -> TrigPolynomial {
        TrigPolynomial {
            cos: self.cos.iter().map(|&c| c * factor).collect(),
            sin: self.sin.iter().map(|&c| c * factor).collect(),
        }
    }

    /// All real roots in [0, 2π), ascending. A multiple root is returned once, and so are roots closer together than
    /// the parameter resolution (as [`Polynomial::real_roots`] has them).
    ///
    /// With the half angle x = tan(s / 2), cos ks + i · sin ks = (1 + i·x)^(2k) / (1 + x²)^k, so (1 + x²)ⁿ · T is a
    /// polynomial of degree 2n in x with the same roots and signs. Two charts cover the period with x ∈ [−1, 1] each,
    /// where the substitution is well conditioned: t = s for s ∈ [−π/2, π/2], and t = π + s, whose coefficients are
    /// (−1)ᵏ · aₖ and (−1)ᵏ · bₖ. Their roots come from the subdivision of the Bernstein form
    /// ([`Polynomial::real_roots`]), which finds every root in the interval; one found by both charts at their seam
    /// (t = ±π/2) is returned once. A root at the seam is found by at least one chart where both have the same sign of
    /// the value there; where the rounding gives them opposite signs (the value within the rounding of zero), each may
    /// place the root beyond its end, and the seam itself is the root.
    ///
    /// # Preconditions
    /// The polynomial is not the zero polynomial ([`TrigPolynomial::is_zero`]); 2n < [`BERNSTEIN_CAPACITY`].
    ///
    /// # Cost
    /// Two conversions of O(n²) and the roots of two polynomials of degree 2n ([`Polynomial::real_roots`]), a few
    /// allocations.
    pub fn roots(&self) -> Vec<f64> {
        self.roots_by(Polynomial::real_roots)
    }

    /// The roots in [0, 2π) at which the polynomial changes its sign, ascending, as [`TrigPolynomial::roots`] finds
    /// them but without the roots of even multiplicity ([`Polynomial::sign_changes`]): where a function whose
    /// derivative this is turns.
    ///
    /// # Preconditions
    /// As for [`TrigPolynomial::roots`].
    ///
    /// # Cost
    /// As for [`TrigPolynomial::roots`], without the roots of the derivatives that a touching root needs.
    pub fn sign_changes(&self) -> Vec<f64> {
        self.roots_by(Polynomial::sign_changes)
    }

    /// The roots of the polynomial over the period by `find` on both charts, see [`TrigPolynomial::roots`].
    fn roots_by(&self, find: impl Fn(&Polynomial) -> Vec<f64>) -> Vec<f64> {
        assert!(!self.is_zero(), "the roots of the zero polynomial are every point");
        let n = self.degree();
        assert!(
            2 * n < BERNSTEIN_CAPACITY,
            "a trigonometric polynomial of degree {n} has more than {BERNSTEIN_CAPACITY} coefficients in the half angle"
        );
        let mut roots = Vec::new();
        // The values of each chart at x = −1 and x = 1, the ends of its Bernstein form.
        let mut ends = [[0.0; 2]; 2];
        for (chart, (shift, sign)) in [(0.0, 1.0), (PI, -1.0)].into_iter().enumerate() {
            let power = self.half_angle_power(sign);
            if power.iter().all(|&c| c == 0.0) {
                continue;
            }
            let polynomial = Polynomial::new(&power, -1.0, 1.0);
            let c = polynomial.coefficients();
            ends[chart] = [c[0], c[c.len() - 1]];
            for x in find(&polynomial) {
                let t = shift + 2.0 * atan(x);
                roots.push(if t < 0.0 { t + TAU } else { t });
            }
        }
        // The seam π/2 is x = 1 of the first chart and x = −1 of the second, the seam 3π/2 the other way round.
        for (seam, first, second) in [
            (FRAC_PI_2, ends[0][1], ends[1][0]),
            (PI + FRAC_PI_2, ends[0][0], ends[1][1]),
        ] {
            if first * second < 0.0 {
                roots.push(seam);
            }
        }
        roots.sort_by(f64::total_cmp);
        let mut merged: Vec<f64> = Vec::with_capacity(roots.len());
        for r in roots {
            if merged.last().is_none_or(|&last| !same_parameter(last, r)) {
                merged.push(r);
            }
        }
        // The first and the last root are neighbours across the end of the period.
        if merged.len() > 1 && same_parameter(merged[0] + TAU, merged[merged.len() - 1]) {
            merged.pop();
        }
        merged
    }

    /// The coefficients in the power basis of x of (1 + x²)ⁿ · T(s) with x = tan(s / 2), the coefficients of the sines
    /// and cosines of kt taken with the factor `sign`ᵏ (−1 for the chart t = π + s, whose cos k(π + s) = (−1)ᵏ cos ks).
    ///
    /// # Cost
    /// O(n²) operations, a few allocations.
    fn half_angle_power(&self, sign: f64) -> Vec<f64> {
        let n = self.degree();
        let mut power = vec![0.0; 2 * n + 1];
        // (1 + x²)^(n − k) for k = n down to 0, and (1 + i·x)^(2k) = (re + i·im) for k = 0 up to n.
        let mut lift = vec![vec![1.0]; n + 1];
        for k in (0..n).rev() {
            lift[k] = multiplied(&lift[k + 1], &[1.0, 0.0, 1.0]);
        }
        let (mut re, mut im) = (vec![1.0], vec![0.0]);
        let mut factor = 1.0;
        for k in 0..=n {
            if k > 0 {
                // (re + i·im) · (1 + i·x)² = (re + i·im) · ((1 − x²) + i · 2x).
                let real = [1.0, 0.0, -1.0];
                let imaginary = [0.0, 2.0];
                let next_re = subtracted(&multiplied(&re, &real), &multiplied(&im, &imaginary));
                let next_im = added(&multiplied(&re, &imaginary), &multiplied(&im, &real));
                (re, im) = (next_re, next_im);
                factor *= sign;
            }
            let (a, b) = (self.cos[k] * factor, self.sin[k] * factor);
            let term = added(&scaled(&re, a), &scaled(&im, b));
            for (j, c) in multiplied(&term, &lift[k]).into_iter().enumerate() {
                power[j] += c;
            }
        }
        power
    }
}

/// The sum: the degree of the larger.
impl Add for TrigPolynomial {
    type Output = TrigPolynomial;

    fn add(self, other: TrigPolynomial) -> TrigPolynomial {
        combined(&self, &other, 1.0)
    }
}

/// The difference: the degree of the larger.
impl Sub for TrigPolynomial {
    type Output = TrigPolynomial;

    fn sub(self, other: TrigPolynomial) -> TrigPolynomial {
        combined(&self, &other, -1.0)
    }
}

/// The product, of degree m + n, by the products of sines and cosines as sums: cos j · cos k = ½ (cos(j − k) +
/// cos(j + k)), sin j · sin k = ½ (cos(j − k) − cos(j + k)), sin j · cos k = ½ (sin(j + k) + sin(j − k)).
///
/// Cost: O(m · n), two allocations.
impl Mul for TrigPolynomial {
    type Output = TrigPolynomial;

    fn mul(self, other: TrigPolynomial) -> TrigPolynomial {
        let (m, n) = (self.degree(), other.degree());
        let mut cos = vec![0.0; m + n + 1];
        let mut sin = vec![0.0; m + n + 1];
        // Adds c · cos((j ± k)t) or c · sin((j ± k)t) for a signed frequency, folded onto k ≥ 0.
        let mut add_cos = |frequency: isize, c: f64| cos[frequency.unsigned_abs()] += c;
        for j in 0..=m {
            for k in 0..=n {
                let (sum, difference) = ((j + k) as isize, j as isize - k as isize);
                let (aa, bb) = (self.cos[j] * other.cos[k], self.sin[j] * other.sin[k]);
                add_cos(difference, 0.5 * (aa + bb));
                add_cos(sum, 0.5 * (aa - bb));
            }
        }
        for j in 0..=m {
            for k in 0..=n {
                let (sum, difference) = (j + k, j as isize - k as isize);
                // sin j · cos k gives ½ (sin(j + k) + sin(j − k)); cos j · sin k gives ½ (sin(j + k) − sin(j − k)).
                let (ba, ab) = (self.sin[j] * other.cos[k], self.cos[j] * other.sin[k]);
                sin[sum] += 0.5 * (ba + ab);
                let odd = 0.5 * (ba - ab);
                if difference > 0 {
                    sin[difference.unsigned_abs()] += odd;
                } else if difference < 0 {
                    sin[difference.unsigned_abs()] -= odd;
                }
            }
        }
        sin[0] = 0.0;
        TrigPolynomial { cos, sin }
    }
}

/// a + `sign` · b, of the degree of the larger.
fn combined(a: &TrigPolynomial, b: &TrigPolynomial, sign: f64) -> TrigPolynomial {
    let n = a.degree().max(b.degree());
    TrigPolynomial {
        cos: (0..=n)
            .map(|k| a.cos_coefficient(k) + sign * b.cos_coefficient(k))
            .collect(),
        sin: (0..=n)
            .map(|k| a.sin_coefficient(k) + sign * b.sin_coefficient(k))
            .collect(),
    }
}

/// The product of two polynomials in the power basis.
fn multiplied(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

/// The sum of two polynomials in the power basis.
fn added(a: &[f64], b: &[f64]) -> Vec<f64> {
    (0..a.len().max(b.len()))
        .map(|i| a.get(i).copied().unwrap_or(0.0) + b.get(i).copied().unwrap_or(0.0))
        .collect()
}

/// The difference of two polynomials in the power basis.
fn subtracted(a: &[f64], b: &[f64]) -> Vec<f64> {
    added(a, &scaled(b, -1.0))
}

/// A polynomial in the power basis times a scalar.
fn scaled(a: &[f64], factor: f64) -> Vec<f64> {
    a.iter().map(|&c| c * factor).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{cos, sin};

    /// The product of the sinusoids sin(t − rᵢ), each with the roots rᵢ and rᵢ + π.
    fn with_roots(roots: &[f64]) -> TrigPolynomial {
        roots.iter().fold(TrigPolynomial::constant(1.0), |p, &r| {
            let (s, c) = sin_cos(r);
            // sin(t − r) = sin t · cos r − cos t · sin r.
            p * TrigPolynomial::sinusoid(0.0, -s, c)
        })
    }

    fn close(found: &[f64], expected: &[f64], tol: f64) -> bool {
        found.len() == expected.len() && found.iter().zip(expected).all(|(a, b)| (a - b).abs() <= tol)
    }

    #[test]
    fn the_value_is_the_sum_of_the_terms() {
        let p = TrigPolynomial {
            cos: vec![0.5, -1.0, 2.0],
            sin: vec![0.0, 0.25, -0.75],
        };
        for t in [0.0, 0.3, 2.0, -1.4, 5.9] {
            let expected = 0.5 - cos(t) + 2.0 * cos(2.0 * t) + 0.25 * sin(t) - 0.75 * sin(2.0 * t);
            assert!((p.eval(t) - expected).abs() < 1e-14, "at {t}");
        }
    }

    #[test]
    fn sums_products_and_derivatives_agree_with_the_values() {
        let p = TrigPolynomial::sinusoid(0.3, 1.2, -0.7);
        let q = TrigPolynomial {
            cos: vec![-0.1, 0.4, 0.9],
            sin: vec![0.0, -1.1, 0.2],
        };
        let (sum, difference, product) = (p.clone() + q.clone(), p.clone() - q.clone(), p.clone() * q.clone());
        let slope = q.derivative();
        assert_eq!(product.degree(), 3);
        for t in [0.0, 0.7, 2.5, 4.0, -3.0] {
            assert!((sum.eval(t) - (p.eval(t) + q.eval(t))).abs() < 1e-14);
            assert!((difference.eval(t) - (p.eval(t) - q.eval(t))).abs() < 1e-14);
            assert!((product.eval(t) - p.eval(t) * q.eval(t)).abs() < 1e-14, "at {t}");
            let h = 1e-6;
            let numeric = (q.eval(t + h) - q.eval(t - h)) / (2.0 * h);
            assert!((slope.eval(t) - numeric).abs() < 1e-8, "at {t}");
            assert!((q.scaled(-2.5).eval(t) + 2.5 * q.eval(t)).abs() < 1e-14);
        }
    }

    #[test]
    fn roots_of_a_product_of_sinusoids() {
        let p = with_roots(&[0.4, 1.0, 2.9]);
        let expected = [0.4, 1.0, 2.9, 0.4 + PI, 1.0 + PI, 2.9 + PI];
        let mut sorted = expected.to_vec();
        sorted.sort_by(f64::total_cmp);
        assert!(close(&p.roots(), &sorted, 1e-10), "{:?}", p.roots());
    }

    #[test]
    fn roots_at_the_seams_of_the_charts_and_of_the_period_are_returned_once() {
        // sin(t − π/2) · sin(t): roots 0, π/2, π, 3π/2, the seams of both charts and the start of the period.
        let p = with_roots(&[FRAC_PI_2, 0.0]);
        assert!(
            close(&p.roots(), &[0.0, FRAC_PI_2, PI, 3.0 * FRAC_PI_2], 1e-10),
            "{:?}",
            p.roots()
        );
    }

    #[test]
    fn a_double_root_is_returned_once_and_a_positive_polynomial_has_none() {
        // 1 − cos t touches zero at t = 0.
        let touching = TrigPolynomial::sinusoid(1.0, -1.0, 0.0);
        assert!(close(&touching.roots(), &[0.0], 1e-6), "{:?}", touching.roots());
        assert!(TrigPolynomial::sinusoid(2.0, 1.0, 0.5).roots().is_empty());
        assert!(TrigPolynomial::constant(3.0).roots().is_empty());
    }

    #[test]
    fn a_degree_four_polynomial_has_up_to_eight_roots() {
        let rs = [0.1, 0.5, 1.3, 2.2];
        let p = with_roots(&rs);
        assert_eq!(p.degree(), 4);
        assert_eq!(p.roots().len(), 8);
        for r in p.roots() {
            assert!(p.eval(r).abs() < 1e-10, "{r}");
        }
    }

    #[test]
    fn the_sign_changes_are_the_roots_without_the_touching_ones() {
        // (1 − cos(t − 0.3)) · sin(t − 2.0): a touching root at 0.3, simple ones at 2.0 and 2.0 + π. The touch is found
        // among the roots; as a sign change at most where the rounding takes the factor below zero, beside 0.3.
        let (s, c) = sin_cos(0.3);
        let p = TrigPolynomial::sinusoid(1.0, -c, -s) * with_roots(&[2.0]);
        assert!(p.roots().iter().any(|r| (r - 0.3).abs() < 1e-6), "{:?}", p.roots());
        let crossings: Vec<f64> = p
            .sign_changes()
            .into_iter()
            .filter(|r| (r - 0.3).abs() > 1e-6)
            .collect();
        assert!(close(&crossings, &[2.0, 2.0 + PI], 1e-10), "{:?}", p.sign_changes());
        // Simple roots are the same.
        let q = with_roots(&[0.3, 2.2]);
        assert_eq!(q.sign_changes(), q.roots());
    }

    #[test]
    #[should_panic(expected = "zero polynomial")]
    fn the_roots_of_the_zero_polynomial_are_a_bug() {
        TrigPolynomial::constant(0.0).roots();
    }
}
