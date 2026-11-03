//! Polynomials of fewer terms for the same accuracy, derived at compile time from Taylor series (Chebyshev
//! economization): the series, truncated far below the accuracy wanted, is expanded in the Chebyshev polynomials of
//! the interval it is evaluated over; the terms of high degree, whose sum bounds what dropping them changes anywhere in
//! the interval, are dropped as long as that sum stays below the accuracy; and the rest is expanded back into powers.
//! What remains is within a few percent of the best polynomial of its degree (the minimax polynomial) for a function as
//! smooth as these, without the exchange of reference points that finds the best one.
//!
//! In double-double arithmetic: the changes of basis multiply and cancel coefficients of up to 2²² against each other,
//! which `f64` alone would not survive.

use super::{add_double, mul_double};

/// The largest degree a polynomial may have while it is economized. Depends on nothing else.
const MAX_DEGREE: usize = 24;

/// The binomial coefficient C(n, k), exact up to n = 56.
const fn binomial(n: usize, k: usize) -> f64 {
    let mut c = 1.0;
    let mut i = 0;
    while i < k {
        c = c * (n - i) as f64 / (i + 1) as f64;
        i += 1;
    }
    c
}

/// xⁿ as a double-double.
const fn power_of(x: f64, n: usize) -> (f64, f64) {
    let mut p = (1.0, 0.0);
    let mut i = 0;
    while i < n {
        p = scaled(p, x);
        i += 1;
    }
    p
}

/// A double-double times an `f64`.
const fn scaled(a: (f64, f64), f: f64) -> (f64, f64) {
    mul_double(a, (f, 0.0))
}

/// The polynomial Σ cₖ zᵏ (k < N), evaluated over [lo, hi], as one of M coefficients whose values differ from it by at
/// most the returned bound anywhere in the interval (the sum of the magnitudes of the dropped Chebyshev coefficients,
/// to which the rounding of the result adds a unit of its last place).
///
/// # Preconditions
/// M ≤ N ≤ [`MAX_DEGREE`] + 1; lo < hi.
pub(super) const fn economized<const N: usize, const M: usize>(
    coefficients: &[(f64, f64); N],
    lo: f64,
    hi: f64,
) -> ([f64; M], f64) {
    assert!(M <= N && N <= MAX_DEGREE + 1, "the degrees of an economization");
    let middle = (lo + hi) / 2.0;
    let half = (hi - lo) / 2.0;
    // q(t) = p(middle + half · t): dⱼ = Σₖ cₖ C(k, j) middleᵏ⁻ʲ halfʲ.
    let mut d = [(0.0, 0.0); N];
    let mut k = 0;
    while k < N {
        let mut j = 0;
        while j <= k {
            let power = mul_double(power_of(middle, k - j), power_of(half, j));
            let term = scaled(mul_double(coefficients[k], power), binomial(k, j));
            d[j] = add_double(d[j], term);
            j += 1;
        }
        k += 1;
    }
    // tʲ = 2^(1−j) Σᵢ C(j, i) T_(j−2i), the term of T₀ halved: the Chebyshev coefficients e.
    let mut e = [(0.0, 0.0); N];
    let mut j = 0;
    while j < N {
        let factor = if j == 0 { 1.0 } else { 1.0 / (1u64 << (j - 1)) as f64 };
        let mut i = 0;
        while 2 * i <= j {
            let weight = if 2 * i == j && j > 0 {
                binomial(j, i) / 2.0
            } else {
                binomial(j, i)
            };
            e[j - 2 * i] = add_double(e[j - 2 * i], scaled(d[j], factor * weight));
            i += 1;
        }
        j += 1;
    }
    let mut bound = 0.0;
    let mut j = M;
    while j < N {
        bound += if e[j].0 < 0.0 { -e[j].0 } else { e[j].0 };
        j += 1;
    }
    // Back to powers of t: T_j in powers by T_(j+1) = 2t T_j − T_(j−1), all integer coefficients.
    let mut f = [(0.0, 0.0); N];
    let mut previous = [0.0; MAX_DEGREE + 1];
    let mut current = [0.0; MAX_DEGREE + 1];
    current[0] = 1.0;
    let mut j = 0;
    while j < M {
        let mut i = 0;
        while i <= j {
            f[i] = add_double(f[i], scaled(e[j], current[i]));
            i += 1;
        }
        let mut next = [0.0; MAX_DEGREE + 1];
        let mut i = 0;
        while i <= j + 1 && i <= MAX_DEGREE {
            let up = if i > 0 { 2.0 * current[i - 1] } else { 0.0 };
            let along = if j == 0 { 0.0 } else { previous[i] };
            next[i] = if j == 0 {
                if i == 1 { 1.0 } else { 0.0 }
            } else {
                up - along
            };
            i += 1;
        }
        previous = current;
        current = next;
        j += 1;
    }
    // Back to powers of z: t = (z − middle)/half, so tʲ = Σₖ C(j, k) zᵏ (−middle)^(j−k) / halfʲ.
    let mut g = [(0.0, 0.0); N];
    let mut j = 0;
    while j < M {
        let mut k = 0;
        while k <= j {
            let power = mul_double(power_of(-middle, j - k), power_of(1.0 / half, j));
            g[k] = add_double(g[k], scaled(mul_double(f[j], power), binomial(j, k)));
            k += 1;
        }
        j += 1;
    }
    let mut out = [0.0; M];
    let mut k = 0;
    while k < M {
        out[k] = g[k].0 + g[k].1;
        k += 1;
    }
    (out, bound)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_economized_polynomial_stays_within_its_bound_of_the_original() {
        // eᶻ to degree 14 on [−1/2, 1/2], economized to 9 terms, against the Taylor polynomial itself.
        let mut taylor = [(0.0, 0.0); 15];
        let mut factorial = 1.0;
        for (k, c) in taylor.iter_mut().enumerate() {
            if k > 0 {
                factorial *= k as f64;
            }
            *c = (1.0 / factorial, 0.0);
        }
        let (short, bound): ([f64; 9], f64) = economized(&taylor, -0.5, 0.5);
        // About (1/2)⁹ / 9! / 2⁸ = 2.1 · 10⁻¹¹, the first dropped Chebyshev term.
        assert!(bound < 3e-11 && bound > 0.0, "{bound}");
        for i in 0..=100 {
            let z = -0.5 + i as f64 / 100.0;
            let full: f64 = taylor.iter().rev().fold(0.0, |p, c| p * z + c.0);
            let economized: f64 = short.iter().rev().fold(0.0, |p, c| p * z + c);
            assert!((full - economized).abs() <= bound + 4.0 * f64::EPSILON, "at {z}");
        }
        // The plain truncation to 9 terms errs by about z⁹/9! ≈ 5 · 10⁻⁹: the economized one is far better.
        assert!(bound < 1e-9);
    }
}
