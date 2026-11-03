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

/// The quotient of two double-doubles as a double-double: the quotient of the leading parts corrected by the residual.
const fn divide_doubles(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let q = a.0 / b.0;
    let product = mul_double((q, 0.0), b);
    let rest = add_double(a, (-product.0, -product.1));
    crate::exact::fast_two_sum(q, rest.0 / b.0)
}

/// Σ cₖ zᵏ by Horner's scheme in double-doubles.
const fn evaluate_double<const N: usize>(coefficients: &[(f64, f64); N], z: f64) -> (f64, f64) {
    let mut p = (0.0, 0.0);
    let mut k = N;
    while k > 0 {
        k -= 1;
        p = add_double(mul_double(p, (z, 0.0)), coefficients[k]);
    }
    p
}

/// The magnitude of an `f64`.
const fn magnitude(x: f64) -> f64 {
    if x < 0.0 { -x } else { x }
}

/// The samples at which [`rational`] measures its quotient against the series: dense enough that the error between
/// two of them, which moves smoothly, exceeds the largest found by a few percent at most. Depends on nothing else.
const RATIONAL_SAMPLES: usize = 512;

/// The rational function P(z) / Q(z), P of `P` coefficients and Q of `Q` with Q(0) = 1, that interpolates the series Σ
/// cₖ zᵏ (`series`, far beyond the accuracy over [0, `hi`]) at the P + Q − 1 Chebyshev points of [0, `hi`]: near the best
/// rational function of these degrees for a function as smooth as these. Returns its coefficients (Q's from the first
/// power on) and the largest distance from the series over [`RATIONAL_SAMPLES`] points of the interval, against which
/// the caller checks its accuracy.
///
/// The interpolation conditions P(zᵢ) − f(zᵢ) Q(zᵢ) = f(zᵢ) − f(zᵢ) · 1 are linear in the coefficients; they are solved in
/// double-doubles by Gaussian elimination with the largest pivot, in t = z / hi, where the powers are of one size.
///
/// # Preconditions
/// P + Q − 1 ≤ [`MAX_DEGREE`] + 1; hi > 0; Q has no zero in [0, hi] (checked by the samples, where the quotient would
/// leave the series).
pub(super) const fn rational<const N: usize, const P: usize, const Q: usize>(
    series: &[(f64, f64); N],
    hi: f64,
) -> ([f64; P], [f64; Q], f64) {
    const SIZE: usize = MAX_DEGREE + 1;
    let n = P + Q - 1;
    assert!(n <= SIZE, "the degrees of a rational function");
    // The series in t = z / hi.
    let mut scaled = [(0.0, 0.0); N];
    let mut k = 0;
    let mut power = 1.0;
    while k < N {
        scaled[k] = scaled_pair(series[k], power);
        power *= hi;
        k += 1;
    }
    // The system: rows are the points, columns p₀ … p_(P−1), q₁ … q_(Q−1).
    let mut a = [[(0.0, 0.0); SIZE]; SIZE];
    let mut b = [(0.0, 0.0); SIZE];
    let mut i = 0;
    while i < n {
        // The Chebyshev points of [0, 1], from the cosine as the alternating sum of its own series.
        let angle = (2 * i + 1) as f64 / (2 * n) as f64 * core::f64::consts::PI;
        let t = (1.0 - cosine_at_compile_time(angle)) / 2.0;
        let f = evaluate_double(&scaled, t);
        let mut tk = 1.0;
        let mut k = 0;
        while k < P {
            a[i][k] = (tk, 0.0);
            tk *= t;
            k += 1;
        }
        let mut tk = t;
        let mut k = 1;
        while k < Q {
            let v = scaled_pair(f, tk);
            a[i][P + k - 1] = (-v.0, -v.1);
            tk *= t;
            k += 1;
        }
        b[i] = f;
        i += 1;
    }
    // Gaussian elimination with the largest pivot of each column.
    let mut col = 0;
    while col < n {
        let mut pivot = col;
        let mut r = col + 1;
        while r < n {
            if magnitude(a[r][col].0) > magnitude(a[pivot][col].0) {
                pivot = r;
            }
            r += 1;
        }
        let row = a[pivot];
        a[pivot] = a[col];
        a[col] = row;
        let rhs = b[pivot];
        b[pivot] = b[col];
        b[col] = rhs;
        let mut r = col + 1;
        while r < n {
            let factor = divide_doubles(a[r][col], a[col][col]);
            let mut c = col;
            while c < n {
                let v = mul_double(factor, a[col][c]);
                a[r][c] = add_double(a[r][c], (-v.0, -v.1));
                c += 1;
            }
            let v = mul_double(factor, b[col]);
            b[r] = add_double(b[r], (-v.0, -v.1));
            r += 1;
        }
        col += 1;
    }
    let mut x = [(0.0, 0.0); SIZE];
    let mut r = n;
    while r > 0 {
        r -= 1;
        let mut sum = b[r];
        let mut c = r + 1;
        while c < n {
            let v = mul_double(a[r][c], x[c]);
            sum = add_double(sum, (-v.0, -v.1));
            c += 1;
        }
        x[r] = divide_doubles(sum, a[r][r]);
    }
    // Back to z: the coefficient of tᵏ over hiᵏ.
    let mut p = [0.0; P];
    let mut q = [0.0; Q];
    q[0] = 1.0;
    let mut scale = 1.0;
    let mut k = 0;
    while k < P {
        p[k] = (x[k].0 + x[k].1) / scale;
        scale *= hi;
        k += 1;
    }
    let mut scale = hi;
    let mut k = 1;
    while k < Q {
        q[k] = (x[P + k - 1].0 + x[P + k - 1].1) / scale;
        scale *= hi;
        k += 1;
    }
    // The largest distance from the series over the samples, with the coefficients as rounded.
    let mut worst = 0.0;
    let mut s = 0;
    while s <= RATIONAL_SAMPLES {
        let z = hi * s as f64 / RATIONAL_SAMPLES as f64;
        let f = evaluate_double(series, z);
        // The quotient of the rounded coefficients in double-doubles: the distance of the approximation, not of the
        // rounding of its evaluation, which the caller's accuracy leaves room for.
        let mut num = (0.0, 0.0);
        let mut k = P;
        while k > 0 {
            k -= 1;
            num = add_double(mul_double(num, (z, 0.0)), (p[k], 0.0));
        }
        let mut den = (0.0, 0.0);
        let mut k = Q;
        while k > 0 {
            k -= 1;
            den = add_double(mul_double(den, (z, 0.0)), (q[k], 0.0));
        }
        let quotient = divide_doubles(num, den);
        let difference = add_double(quotient, (-f.0, -f.1));
        let distance = magnitude(difference.0);
        if distance > worst {
            worst = distance;
        }
        s += 1;
    }
    (p, q, worst)
}

/// A double-double times an `f64`.
const fn scaled_pair(a: (f64, f64), f: f64) -> (f64, f64) {
    mul_double(a, (f, 0.0))
}

/// The terms of the series of the cosine at compile time: enough for an angle up to π.
const COSINE_TERMS: usize = 30;

/// cos x for |x| ≤ π at compile time, by its Taylor series in `f64`: for the Chebyshev points, which need no more.
const fn cosine_at_compile_time(x: f64) -> f64 {
    let mut sum = 1.0;
    let mut term = 1.0;
    let mut k = 1;
    while k <= COSINE_TERMS {
        term = -term * x * x / ((2 * k - 1) * (2 * k)) as f64;
        sum += term;
        k += 1;
    }
    sum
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

    #[test]
    #[allow(
        clippy::disallowed_methods,
        reason = "the exponential of the platform as an independent reference"
    )]
    fn a_rational_function_interpolates_the_series_within_its_measured_distance() {
        // eᶻ on [0, 1/2] by numerator and denominator of degree 3: the Padé-like quotient is far closer than the
        // polynomial of the same seven coefficients would be, and within the distance it reports.
        let mut taylor = [(0.0, 0.0); 20];
        let mut factorial = 1.0;
        for (k, c) in taylor.iter_mut().enumerate() {
            if k > 0 {
                factorial *= k as f64;
            }
            *c = (1.0 / factorial, 0.0);
        }
        let (p, q, worst): ([f64; 4], [f64; 4], f64) = rational(&taylor, 0.5);
        assert_eq!(q[0], 1.0);
        // The Padé quotient of these degrees errs by about 3!² / (6! 7!) · (1/2)⁷ ≈ 8 · 10⁻¹¹ at the end, the
        // interpolating one less; an economized polynomial of seven coefficients by about 10⁻⁹.
        assert!(worst < 1e-10, "{worst}");
        for i in 0..=50 {
            let z = 0.5 * i as f64 / 50.0;
            let num = p.iter().rev().fold(0.0, |s, c| s * z + c);
            let den = q.iter().rev().fold(0.0, |s, c| s * z + c);
            assert!((num / den - z.exp()).abs() <= worst + 4.0 * f64::EPSILON, "at {z}");
        }
    }
}
