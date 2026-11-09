//! Roots of functions of one variable and of polynomials.
//!
//! Comparisons with operators: the signs and magnitudes of function values inside the search for a root. They steer the
//! bisection and the steps, whose result is bounded by the target of the search, not decided by one comparison.

use std::cmp::Ordering;
use std::ops::{Add, Mul, Sub};

use pm_trace::{Counter, Trace};

use crate::accuracy::{PARAMETER_RESOLUTION, parameter_resolution_at, same_parameter};
use crate::bernstein::{
    BERNSTEIN_CAPACITY, bernstein_product, bernstein_split_left, bernstein_split_right, bernstein_value_and_slope,
    power_to_bernstein,
};
use crate::compare::compare_exact;
use crate::linalg::max_abs;
use crate::math::sqrt;
use crate::solve::SolveError;

/// Most steps of [`Roots::find_in`]. At least every ([`NEWTON_STEPS_UNHALVED`] + 1)-th step halves the bracket (see
/// there), and about 60 halvings bring an interval as wide as the model space down to the parameter resolution; 256
/// steps cover that.
pub const ROOT_MAX_STEPS: usize = 256;

/// Factor by which the bracket of [`Roots::find_in`] shrinks for a halving. One half: bisection alone achieves it.
const BRACKET_SHRINK: f64 = 0.5;

/// How many Newton steps in a row [`Roots::find_in`] takes while the bracket does not halve: 3. Newton that approaches
/// the root from one side leaves the far end of the bracket where it is while it converges quadratically, from a
/// start a tenth of the bracket away to the last bits in three or four steps; where it has not halved the bracket by
/// then, it does not converge there, and the next step bisects.
const NEWTON_STEPS_UNHALVED: usize = 3;

/// Roots of a function of one variable.
pub enum Roots {}

impl Roots {
    /// The sign of the value of a function at an end of a bracket of a root search, exactly: the precondition of
    /// [`Roots::find_in`] is a strict change of sign, which a measurement against a tolerance would not decide.
    ///
    /// # Preconditions
    /// `value` is not NaN.
    pub fn sign(value: f64) -> Ordering {
        compare_exact(
            value,
            0.0,
            "a value at an end of a bracket, which the root search compares exactly",
        )
    }

    /// True if the values `a` and `b` of a function at two parameters bracket a root for [`Roots::find_in`]: they
    /// have strictly opposite signs, so a zero at an end brackets nothing (a zero at an end is a root of its own,
    /// which the callers take as a candidate). The signs are exact, as the root search needs them, not a measurement.
    ///
    /// # Preconditions
    /// Neither value is NaN.
    pub fn brackets(a: f64, b: f64) -> bool {
        matches!(
            (Self::sign(a), Self::sign(b)),
            (Ordering::Less, Ordering::Greater) | (Ordering::Greater, Ordering::Less)
        )
    }

    /// A root of `f` in [a, b], where f(a) and f(b) have different signs. `f` returns value and derivative.
    ///
    /// Newton, safeguarded by bisection: a Newton step that leaves the bracket, or one after
    /// [`NEWTON_STEPS_UNHALVED`] steps in a row that did not halve the bracket, is replaced by halving. Done when
    /// |f(x)| < `target` or when the bracket is within the parameter resolution; it thereby converges for every
    /// continuous `f`. The search starts at the end with the smaller |f|.
    ///
    /// Decision: a few Newton steps without a halving of the bracket, not one. Newton that approaches a root from one
    /// side leaves the far end of the bracket where it is, so the bracket shrinks by little while the steps converge
    /// quadratically; the rule that every step halve it bisected each other step and took the next Newton step from
    /// the middle, far from the root again: a crossing of a line with a twisted sweep took sixteen steps to the target
    /// of the projection, each a projection onto the sweep, and with the ends known the four crossings of the line
    /// took 31 million instructions instead of 57. The halving at least every ([`NEWTON_STEPS_UNHALVED`] + 1)-th step keeps the
    /// convergence of bisection where Newton does not converge. Rejected: a bracket halved over two steps, which
    /// bisects one step later in the same way; comparing each Newton step with the one before (the safeguard of
    /// the step alone), which may creep towards a point that is no root while the bracket stays wide.
    ///
    /// # Parameters
    /// - `f`: the function; returns f(t) and f'(t) at t. The derivative only proposes Newton steps, so a rough one
    ///   costs steps, not correctness.
    /// - `a`: the lower end of the bracket.
    /// - `b`: the upper end of the bracket, with a sign of f opposite to that at `a`.
    /// - `target`: the size of |f| that counts as zero, in the unit of f.
    ///
    /// # Returns
    /// The root, with |f(root)| < `target` or inside a bracket no wider than the parameter resolution.
    ///
    /// # Preconditions
    /// a < b, both finite; f(a) and f(b) are not NaN and have different signs, or one of them is 0; `target` ≥ 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] only if `f` returns NaN or the bracket is wider than the parameter resolution
    /// after [`ROOT_MAX_STEPS`] steps (an interval far wider than the model space).
    ///
    /// # Cost
    /// One evaluation of `f` per step, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Roots;
    ///
    /// // t² − 2 changes sign on [0, 2]: the root is √2.
    /// let f = |t: f64| (t * t - 2.0, 2.0 * t);
    /// let root = Roots::find_in(f, 0.0, 2.0, 1e-12).expect("f is finite");
    /// assert!((root - 1.414_213_562_373).abs() < 1e-9);
    /// ```
    pub fn find_in(mut f: impl FnMut(f64) -> (f64, f64), a: f64, b: f64, target: f64) -> Result<f64, SolveError> {
        let (fa, fb) = (f(a), f(b));
        Self::find_in_from(f, (a, fa), (b, fb), target)
    }

    /// [`Roots::find_in`] with the values and derivatives of `f` at the ends of the bracket known, `a` = (a, (f(a),
    /// f'(a))) and `b` alike: for a caller that has them from the values that showed the change of sign, which the
    /// search then does not evaluate again.
    ///
    /// # Preconditions
    /// As for [`Roots::find_in`]; the values at the ends are those of `f`.
    ///
    /// # Errors
    /// As for [`Roots::find_in`].
    ///
    /// # Cost
    /// One evaluation of `f` per step after the first, no allocation.
    pub fn find_in_from(
        mut f: impl FnMut(f64) -> (f64, f64),
        a: (f64, (f64, f64)),
        b: (f64, (f64, f64)),
        target: f64,
    ) -> Result<f64, SolveError> {
        if !Trace::in_detail() {
            return Self::find_in_quietly(f, a, b, target);
        }
        let mut log: Vec<(f64, f64)> = Vec::new();
        let result = Self::find_in_quietly(
            |t| {
                let v = f(t);
                log.push((t, v.0));
                v
            },
            a,
            b,
            target,
        );
        log.insert(0, (b.0, b.1.0));
        log.insert(0, (a.0, a.1.0));
        Trace::step(pm_trace::Module::Numerics, "num.find-in", || {
            let steps: Vec<String> = log
                .iter()
                .enumerate()
                .map(|(k, (t, v))| format!("{k}: t = {t:.8}, f = {v:.3e}"))
                .collect();
            let points = log.iter().map(|&(t, v)| crate::Vec3::new(t, v, 0.0)).collect();
            (
                steps.join("\n"),
                vec![pm_trace::Tagged::value(
                    "plot.iterate",
                    crate::TracedPoints::new(points),
                )],
            )
        });
        result
    }

    /// [`Roots::find_in_from`] without a step.
    fn find_in_quietly(
        mut f: impl FnMut(f64) -> (f64, f64),
        (a, (fa, dfa)): (f64, (f64, f64)),
        (b, (fb, dfb)): (f64, (f64, f64)),
        target: f64,
    ) -> Result<f64, SolveError> {
        assert!(
            a < b && a.is_finite() && b.is_finite(),
            "a root is sought in a finite interval a < b, got [{a}, {b}]"
        );
        assert!(
            target >= 0.0,
            "the target of a root search is not negative, got {target}"
        );
        if fa == 0.0 {
            return Ok(a);
        }
        if fb == 0.0 {
            return Ok(b);
        }
        assert!(
            Self::brackets(fa, fb),
            "a root search needs a sign change, got f({a}) = {fa} and f({b}) = {fb}"
        );
        let (mut lo, mut hi) = (a, b);
        let lo_negative = fa < 0.0;
        let (mut x, mut known) = if fa.abs() < fb.abs() {
            (a, Some((fa, dfa)))
        } else {
            (b, Some((fb, dfb)))
        };
        // The width of the bracket at its last halving, and the steps since.
        let (mut halved_width, mut unhalved) = (f64::INFINITY, 0);
        for _ in 0..ROOT_MAX_STEPS {
            Trace::count(Counter::RootSteps, 1);
            let (fx, dfx) = known.take().unwrap_or_else(|| f(x));
            if fx.is_nan() {
                break;
            }
            if fx.abs() < target || fx == 0.0 {
                return Ok(x);
            }
            if (fx < 0.0) == lo_negative {
                lo = x;
            } else {
                hi = x;
            }
            if same_parameter(lo, hi) {
                return Ok(x);
            }
            let width = (hi - lo).abs();
            let newton = x - fx / dfx;
            let inside = newton > lo.min(hi) && newton < lo.max(hi);
            if width <= BRACKET_SHRINK * halved_width {
                (halved_width, unhalved) = (width, 0);
            } else {
                unhalved += 1;
            }
            x = if inside && unhalved < NEWTON_STEPS_UNHALVED {
                newton
            } else {
                lo + (hi - lo) * 0.5
            };
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }
}

/// A polynomial over [a, b] in Bernstein form, for intersections in closed form (e.g. a line and a torus give a
/// polynomial of degree 4).
///
/// Why the Bernstein basis instead of closed formulas (Cardano, Ferrari): the closed formulas cancel digits for roots
/// close together and lose roots or invent some. Subdivision in the Bernstein basis finds every root in the interval
/// and is numerically stable. Only degree 2 is solved directly, with the stable form of the quadratic formula.
///
/// Invariant: at least one coefficient; a < b, both finite. Established by [`Polynomial::new`].
///
/// # Cost
/// 40 bytes inline, 8 bytes per coefficient on the heap.
#[derive(Clone, Debug, PartialEq)]
pub struct Polynomial {
    coefficients: Vec<f64>,
    a: f64,
    b: f64,
}

impl Polynomial {
    /// Converts coefficients in the power basis (`power[i]` belongs to xⁱ) into the Bernstein basis over [a, b].
    ///
    /// # Preconditions
    /// `power` has 1 to [`BERNSTEIN_CAPACITY`] coefficients; a < b, both finite.
    ///
    /// # Cost
    /// O(n²) for degree n, two allocations.
    pub fn new(power: &[f64], a: f64, b: f64) -> Polynomial {
        assert!(
            !power.is_empty() && power.len() <= BERNSTEIN_CAPACITY,
            "a polynomial has 1 to {BERNSTEIN_CAPACITY} coefficients, got {}",
            power.len()
        );
        assert!(
            a < b && a.is_finite() && b.is_finite(),
            "a polynomial lives on a finite interval a < b"
        );
        let n = power.len() - 1;
        let h = b - a;
        // q(t) = p(a + h·t) in the power basis of t, by Horner's scheme on polynomials in t.
        let mut q = vec![0.0; n + 1];
        for (degree, &p) in power.iter().enumerate().rev() {
            let used = n - degree;
            for k in (1..=used).rev() {
                q[k] = q[k] * a + q[k - 1] * h;
            }
            q[0] = q[0] * a + p;
        }
        let mut coefficients = vec![0.0; n + 1];
        power_to_bernstein(&q, &mut coefficients);
        Polynomial { coefficients, a, b }
    }

    /// The polynomial with the Bernstein coefficients `bernstein` over [a, b], as they are: for a polynomial formed in
    /// the Bernstein basis (e.g. from the control points of a curve), which the power basis would round twice.
    ///
    /// # Preconditions
    /// `bernstein` has 1 to [`BERNSTEIN_CAPACITY`] coefficients; a < b, both finite.
    ///
    /// # Cost
    /// O(n), one allocation.
    pub fn from_bernstein(bernstein: &[f64], a: f64, b: f64) -> Polynomial {
        assert!(
            !bernstein.is_empty() && bernstein.len() <= BERNSTEIN_CAPACITY,
            "a polynomial has 1 to {BERNSTEIN_CAPACITY} coefficients, got {}",
            bernstein.len()
        );
        assert!(
            a < b && a.is_finite() && b.is_finite(),
            "a polynomial lives on a finite interval a < b"
        );
        Polynomial {
            coefficients: bernstein.to_vec(),
            a,
            b,
        }
    }

    /// The Bernstein coefficients over [a, b].
    pub fn coefficients(&self) -> &[f64] {
        &self.coefficients
    }

    /// The degree of the representation (number of coefficients − 1).
    pub fn degree(&self) -> usize {
        self.coefficients.len() - 1
    }

    /// The start of the interval.
    pub fn a(&self) -> f64 {
        self.a
    }

    /// The end of the interval.
    pub fn b(&self) -> f64 {
        self.b
    }

    /// The roots in [a, b] at which the polynomial changes its sign (and exact zeros at the points of the subdivision),
    /// ascending, as [`Polynomial::real_roots`] finds them but without the touching roots of even multiplicity, which
    /// it finds among the roots of the derivative: where a function whose derivative this is turns.
    ///
    /// # Preconditions
    /// The polynomial is not identically zero.
    ///
    /// # Cost
    /// O(n² · (roots · depth)), without the roots of the derivatives; allocations per subdivision.
    pub fn sign_changes(&self) -> Vec<f64> {
        assert!(
            self.coefficients.iter().any(|&c| c != 0.0),
            "the roots of the zero polynomial are every point"
        );
        merge_close(
            sign_change_roots(&self.coefficients, self.t_resolution())
                .into_iter()
                .map(|t| self.at(t))
                .collect(),
        )
    }

    /// The value at x, by de Casteljau's algorithm. Outside [a, b] the same polynomial, extrapolated.
    ///
    /// # Cost
    /// O(n²), no allocation.
    pub fn eval(&self, x: f64) -> f64 {
        bernstein_value_and_slope(&self.coefficients, (x - self.a) / (self.b - self.a)).0
    }

    /// All real roots in [a, b], ascending. A multiple root is returned once, and so are roots closer together than
    /// the parameter resolution.
    ///
    /// Subdivides recursively at the middle while the Bernstein coefficients change sign more than once and polishes
    /// every interval with exactly one sign change with [`Roots::find_in`]. An interval with several sign changes that
    /// has shrunk to the parameter resolution holds one root of higher multiplicity or a cluster, returned as its
    /// middle. Degree 2 is solved directly (a special case that yields the same as the subdivision within the
    /// parameter resolution).
    ///
    /// # Preconditions
    /// The polynomial is not identically zero.
    ///
    /// # Cost
    /// O(n² · (roots · depth)) with depth up to about 40 halvings near multiple roots; allocations per subdivision.
    pub fn real_roots(&self) -> Vec<f64> {
        assert!(
            self.coefficients.iter().any(|&c| c != 0.0),
            "the roots of the zero polynomial are every point"
        );
        let roots = if self.degree() == 2 {
            self.quadratic_roots()
        } else {
            self.subdivision_roots()
        };
        merge_close(roots)
    }

    /// The parameter on [a, b] of t on [0, 1].
    fn at(&self, t: f64) -> f64 {
        if t == 1.0 {
            self.b
        } else {
            self.a + (self.b - self.a) * t
        }
    }

    /// The width in t of the parameter resolution at the ends of [a, b].
    fn t_resolution(&self) -> f64 {
        parameter_resolution_at(self.a.abs().max(self.b.abs())) / (self.b - self.a)
    }

    /// Degree 2 with the stable quadratic formula on t ∈ [0, 1]. Without real roots, the vertex is a touching root if
    /// the value there is within the rounding of the Bernstein form, as in the general case.
    fn quadratic_roots(&self) -> Vec<f64> {
        let c = &self.coefficients;
        let (qa, qb, qc) = (c[0] - 2.0 * c[1] + c[2], 2.0 * (c[1] - c[0]), c[0]);
        let mut ts = Vec::new();
        if qa == 0.0 {
            if qb != 0.0 {
                ts.push(-qc / qb);
            }
        } else {
            let discriminant = qb * qb - 4.0 * qa * qc;
            if discriminant > 0.0 {
                let root = sqrt(discriminant);
                let q = -0.5 * (qb + if qb >= 0.0 { root } else { -root });
                ts.push(q / qa);
                if q != 0.0 {
                    ts.push(qc / q);
                }
            } else {
                let vertex = -qb / (2.0 * qa);
                if bernstein_value_and_slope(c, vertex).0.abs() <= touch_tolerance(c) {
                    ts.push(vertex);
                }
            }
        }
        ts.into_iter()
            .filter_map(|t| clamp_unit(t).map(|t| self.at(t)))
            .collect()
    }

    /// The general case: subdivision of the Bernstein form on t ∈ [0, 1].
    fn subdivision_roots(&self) -> Vec<f64> {
        bernstein_roots(&self.coefficients, self.t_resolution())
            .into_iter()
            .map(|t| self.at(t))
            .collect()
    }

    /// True if every coefficient is exactly zero: the polynomial that vanishes everywhere, which has no roots of its
    /// own ([`Polynomial::real_roots`]).
    pub fn is_zero(&self) -> bool {
        self.coefficients.iter().all(|&c| c == 0.0)
    }

    /// The polynomial times the scalar `factor`, over the same interval.
    ///
    /// # Cost
    /// O(n), one allocation.
    pub fn scaled(&self, factor: f64) -> Polynomial {
        Polynomial {
            coefficients: self.coefficients.iter().map(|&c| c * factor).collect(),
            ..*self
        }
    }

    /// The derivative in x over the same interval, of degree n − 1 (degree 0 stays the zero constant): the forward
    /// differences of the Bernstein coefficients times n / (b − a).
    ///
    /// # Cost
    /// O(n), one allocation.
    pub fn derivative(&self) -> Polynomial {
        let n = self.degree();
        let coefficients = if n == 0 {
            vec![0.0]
        } else {
            let factor = n as f64 / (self.b - self.a);
            (0..n)
                .map(|i| (self.coefficients[i + 1] - self.coefficients[i]) * factor)
                .collect()
        };
        Polynomial { coefficients, ..*self }
    }

    /// The Bernstein coefficients of the same polynomial raised to the degree `degree`, by repeated elevation:
    /// c′ᵢ = i / (n + 1) · cᵢ₋₁ + (1 − i / (n + 1)) · cᵢ.
    ///
    /// # Preconditions
    /// `degree` ≥ the degree of the polynomial.
    fn elevated(&self, degree: usize) -> Vec<f64> {
        assert!(
            degree >= self.degree(),
            "a polynomial of degree {} is not lowered to {degree} by elevation",
            self.degree()
        );
        let mut c = self.coefficients.clone();
        while c.len() <= degree {
            let n1 = c.len() as f64;
            let mut next = Vec::with_capacity(c.len() + 1);
            next.push(c[0]);
            for i in 1..c.len() {
                let w = i as f64 / n1;
                next.push(c[i - 1] * w + c[i] * (1.0 - w));
            }
            next.push(c[c.len() - 1]);
            c = next;
        }
        c
    }

    /// a + `sign` · b over their common interval, of the degree of the larger.
    ///
    /// # Preconditions
    /// Both live on the same interval.
    fn combined(&self, other: &Polynomial, sign: f64) -> Polynomial {
        assert!(
            self.a == other.a && self.b == other.b,
            "polynomials in Bernstein form are added over the same interval, got [{}, {}] and [{}, {}]",
            self.a,
            self.b,
            other.a,
            other.b
        );
        let degree = self.degree().max(other.degree());
        let (x, y) = (self.elevated(degree), other.elevated(degree));
        Polynomial {
            coefficients: x.iter().zip(&y).map(|(p, q)| p + sign * q).collect(),
            ..*self
        }
    }
}

/// The sum over the common interval, of the degree of the larger: the Bernstein coefficients after raising the lower
/// degree to the higher.
///
/// Preconditions: both live on the same interval. Cost: O(n²) for the elevation, a few allocations.
impl Add for Polynomial {
    type Output = Polynomial;

    fn add(self, other: Polynomial) -> Polynomial {
        self.combined(&other, 1.0)
    }
}

/// The difference over the common interval, as for the sum.
impl Sub for Polynomial {
    type Output = Polynomial;

    fn sub(self, other: Polynomial) -> Polynomial {
        self.combined(&other, -1.0)
    }
}

/// The product over the common interval, of degree m + n ([`bernstein_product`]).
///
/// Preconditions: both live on the same interval; m + n < [`BERNSTEIN_CAPACITY`]. Cost: O(m · n), one allocation.
impl Mul for Polynomial {
    type Output = Polynomial;

    fn mul(self, other: Polynomial) -> Polynomial {
        assert!(
            self.a == other.a && self.b == other.b,
            "polynomials in Bernstein form are multiplied over the same interval, got [{}, {}] and [{}, {}]",
            self.a,
            self.b,
            other.a,
            other.b
        );
        let degree = self.degree() + other.degree();
        assert!(
            degree < BERNSTEIN_CAPACITY,
            "a product of degree {degree} has more than {BERNSTEIN_CAPACITY} coefficients"
        );
        let mut coefficients = vec![0.0; degree + 1];
        bernstein_product(&self.coefficients, &other.coefficients, &mut coefficients);
        Polynomial { coefficients, ..self }
    }
}

/// Units of the rounding of `f64` per level of de Casteljau's algorithm. Each level forms convex combinations of the
/// coefficients, which round by at most about two units of the largest coefficient; four leave a margin.
const BERNSTEIN_ROUNDING: f64 = 4.0;

/// The largest |p| at which a critical point of the Bernstein form `c` counts as a touching root: the rounding error
/// of evaluating it, degree · [`BERNSTEIN_ROUNDING`] · ε · max |cᵢ|. Below it, whether the polynomial touches zero or
/// passes just above is not decided by the bits.
fn touch_tolerance(c: &[f64]) -> f64 {
    (c.len() - 1) as f64 * BERNSTEIN_ROUNDING * f64::EPSILON * max_abs(c)
}

/// The roots in t ∈ [0, 1] of the Bernstein form `c`: those with a sign change by subdivision, and touching roots
/// (even multiplicity, no sign change) as the critical points, found as roots of the derivative, where the value is
/// within [`touch_tolerance`]. Unsorted, possibly with duplicates.
fn bernstein_roots(c: &[f64], resolution: f64) -> Vec<f64> {
    let n = c.len() - 1;
    let mut roots = sign_change_roots(c, resolution);
    if n >= 2 {
        let derivative: Vec<f64> = (0..n).map(|i| n as f64 * (c[i + 1] - c[i])).collect();
        if derivative.iter().any(|&d| d != 0.0) {
            let tolerance = touch_tolerance(c);
            for t in bernstein_roots(&derivative, resolution) {
                if bernstein_value_and_slope(c, t).0.abs() <= tolerance {
                    roots.push(t);
                }
            }
        }
    }
    roots
}

/// The roots in t ∈ [0, 1] of the Bernstein form `c` at which it changes sign, and exact zeros at subdivision points.
/// Subdivides while the coefficients change sign more than once; an interval narrower than `resolution` with several
/// changes yields its middle once.
fn sign_change_roots(c: &[f64], resolution: f64) -> Vec<f64> {
    let n = c.len() - 1;
    let mut roots = Vec::new();
    if c[0] == 0.0 {
        roots.push(0.0);
    }
    if c[n] == 0.0 {
        roots.push(1.0);
    }
    let mut stack = vec![(c.to_vec(), 0.0, 1.0)];
    while let Some((c, t0, t1)) = stack.pop() {
        let changes = sign_changes(&c);
        if changes == 0 {
            continue;
        }
        let open_ends = c[0] != 0.0 && c[n] != 0.0;
        if changes == 1 && open_ends {
            if let Ok(s) = Roots::find_in(|s| bernstein_value_and_slope(&c, s), 0.0, 1.0, 0.0) {
                roots.push(t0 + (t1 - t0) * s);
            }
            continue;
        }
        if t1 - t0 <= resolution {
            if open_ends {
                roots.push(t0 + (t1 - t0) * 0.5);
            }
            continue;
        }
        let (left, right) = split_half(&c);
        let tm = t0 + (t1 - t0) * 0.5;
        if right[0] == 0.0 {
            roots.push(tm);
        }
        stack.push((right, tm, t1));
        stack.push((left, t0, tm));
    }
    roots
}

/// t on [0, 1], with values within the parameter resolution outside moved onto the end; empty if farther outside.
fn clamp_unit(t: f64) -> Option<f64> {
    if (-PARAMETER_RESOLUTION..=1.0 + PARAMETER_RESOLUTION).contains(&t) {
        Some(t.clamp(0.0, 1.0))
    } else {
        None
    }
}

/// Sorts and returns each group of roots within the parameter resolution of its first member once.
fn merge_close(mut roots: Vec<f64>) -> Vec<f64> {
    roots.sort_by(f64::total_cmp);
    let mut merged: Vec<f64> = Vec::with_capacity(roots.len());
    for r in roots {
        if merged.last().is_none_or(|&last| !same_parameter(last, r)) {
            merged.push(r);
        }
    }
    merged
}

/// The number of sign changes of the coefficients, ignoring zeros. An upper bound of the roots in the open interval
/// (with multiplicity), exact for 0 and 1.
fn sign_changes(c: &[f64]) -> usize {
    let mut changes = 0;
    let mut last = 0.0;
    for &v in c {
        if v != 0.0 {
            if last != 0.0 && (v < 0.0) != (last < 0.0) {
                changes += 1;
            }
            last = v;
        }
    }
    changes
}

/// The Bernstein forms of the halves [0, ½] and [½, 1], by de Casteljau at ½.
fn split_half(c: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let (mut left, mut right) = (c.to_vec(), c.to_vec());
    bernstein_split_left(&mut left, 0.5);
    bernstein_split_right(&mut right, 0.5);
    (left, right)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::{cos, sin};

    fn close(a: &[f64], b: &[f64], tol: f64) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() <= tol)
    }

    #[test]
    fn a_polynomial_from_its_bernstein_coefficients_is_that_from_its_power_form() {
        // (x − 1)(x − 3) over [0, 4]: the Bernstein form of the power form, given back as Bernstein coefficients.
        let p = Polynomial::new(&[3.0, -4.0, 1.0], 0.0, 4.0);
        let q = Polynomial::from_bernstein(p.coefficients(), 0.0, 4.0);
        assert_eq!(q, p);
        assert!(close(&q.sign_changes(), &[1.0, 3.0], 1e-12));
    }

    #[test]
    fn find_in_finds_the_root_of_cosine() {
        let x = Roots::find_in(|x| (cos(x), -sin(x)), 1.0, 2.0, 1e-15).expect("converges");
        assert!((x - std::f64::consts::FRAC_PI_2).abs() <= 1e-15);
    }

    #[test]
    fn find_in_survives_a_useless_derivative() {
        // The derivative 0 makes every Newton step leave the bracket; bisection alone converges.
        let x = Roots::find_in(|x| (x * x * x - 0.001, 0.0), -1.0, 1.0, 0.0).expect("converges");
        assert!((x - 0.1).abs() <= 1e-11);
    }

    #[test]
    fn newton_approaching_a_root_from_one_side_is_not_bisected_away() {
        // A convex function over a wide bracket whose root lies near one end: Newton from that end approaches the root
        // from one side, and the far end of the bracket stays. Each step evaluates f once; three to four Newton steps
        // reach the target where bisecting every second step took a dozen.
        let calls = std::cell::Cell::new(0);
        let f = |x: f64| {
            calls.set(calls.get() + 1);
            (x * x + x - 2.0, 2.0 * x + 1.0)
        };
        let x = Roots::find_in(f, 0.9, 10.0, 1e-12).expect("converges");
        assert!((x - 1.0).abs() <= 1e-12);
        assert!(calls.get() <= 8, "{} evaluations", calls.get());
    }

    #[test]
    fn find_in_from_known_ends_finds_the_root_of_find_in_without_evaluating_the_ends_again() {
        let calls = std::cell::Cell::new(0);
        let f = |x: f64| {
            calls.set(calls.get() + 1);
            (cos(x), -sin(x))
        };
        let x = Roots::find_in(f, 1.0, 2.0, 1e-15).expect("converges");
        let all = calls.replace(0);
        let ends = ((1.0, (cos(1.0), -sin(1.0))), (2.0, (cos(2.0), -sin(2.0))));
        let y = Roots::find_in_from(f, ends.0, ends.1, 1e-15).expect("converges");
        assert_eq!(x, y, "the same steps");
        assert_eq!(calls.get() + 2, all, "the two ends known");
    }

    #[test]
    fn find_in_returns_a_root_at_an_end() {
        assert_eq!(Roots::find_in(|x| (x - 1.0, 1.0), 1.0, 2.0, 0.0), Ok(1.0));
        assert_eq!(Roots::find_in(|x| (x - 2.0, 1.0), 1.0, 2.0, 0.0), Ok(2.0));
    }

    #[test]
    fn find_in_reports_nan() {
        let result = Roots::find_in(
            |x| {
                if x == -1.0 || x == 1.0 {
                    (x, 1.0)
                } else {
                    (f64::NAN, 1.0)
                }
            },
            -1.0,
            1.0,
            0.0,
        );
        assert_eq!(result, Err(SolveError::NotConverged));
    }

    #[test]
    fn a_bracket_needs_strictly_opposite_signs() {
        assert!(Roots::brackets(-1.0, 2.0));
        assert!(Roots::brackets(3.0, -0.5));
        assert!(!Roots::brackets(1.0, 2.0));
        assert!(!Roots::brackets(-1.0, -2.0));
        assert!(!Roots::brackets(0.0, 1.0));
        assert!(!Roots::brackets(-1.0, 0.0));
        assert!(!Roots::brackets(0.0, 0.0));
    }

    #[test]
    fn the_sign_of_a_value_is_exact() {
        assert_eq!(Roots::sign(-f64::MIN_POSITIVE), Ordering::Less);
        assert_eq!(Roots::sign(0.0), Ordering::Equal);
        assert_eq!(Roots::sign(f64::MIN_POSITIVE), Ordering::Greater);
    }

    #[test]
    fn a_found_root_lies_in_every_bracket() {
        let (a, b) = (-1.0, 3.0);
        assert!(Roots::brackets(a * a * a + 0.5, b * b * b + 0.5));
        let root = Roots::find_in(|x| (x * x * x + 0.5, 3.0 * x * x), a, b, 0.0).unwrap();
        assert!((root * root * root + 0.5).abs() < 1e-12);
    }

    #[test]
    #[should_panic(expected = "sign change")]
    fn find_in_without_a_sign_change_is_a_bug() {
        let _ = Roots::find_in(|x| (x * x + 1.0, 2.0 * x), -1.0, 1.0, 0.0);
    }

    #[test]
    fn power_to_bernstein_preserves_values() {
        let p = Polynomial::new(&[1.0, -2.0, 0.5, 3.0], -1.0, 2.0);
        for x in [-1.0, -0.3, 0.0, 0.7, 2.0] {
            let expected = 1.0 - 2.0 * x + 0.5 * x * x + 3.0 * x * x * x;
            assert!((p.eval(x) - expected).abs() <= 1e-13);
        }
        assert_eq!(p.degree(), 3);
    }

    #[test]
    fn roots_of_a_product() {
        let roots = [0.1, 0.3, 0.7, -2.0];
        let mut power = vec![1.0];
        for r in roots {
            let mut next = vec![0.0; power.len() + 1];
            for (i, &c) in power.iter().enumerate() {
                next[i] -= r * c;
                next[i + 1] += c;
            }
            power = next;
        }
        let p = Polynomial::new(&power, 0.0, 1.0);
        assert!(
            close(&p.real_roots(), &[0.1, 0.3, 0.7], 1e-12),
            "found {:?}",
            p.real_roots()
        );
    }

    #[test]
    fn a_double_root_is_returned_once() {
        // (x − 0.5)² (x − 0.25) on [0, 1].
        let p = Polynomial::new(&[-0.0625, 0.5, -1.25, 1.0], 0.0, 1.0);
        let found = p.real_roots();
        assert_eq!(found.len(), 2, "found {found:?}");
        assert!((found[0] - 0.25).abs() <= 1e-12);
        assert!((found[1] - 0.5).abs() <= 1e-6);
    }

    #[test]
    fn roots_at_the_ends_and_at_the_middle() {
        // x (x − 0.5) (x − 1) on [0, 1]: all three lie on subdivision points.
        let p = Polynomial::new(&[0.0, 0.5, -1.5, 1.0], 0.0, 1.0);
        assert!(
            close(&p.real_roots(), &[0.0, 0.5, 1.0], 1e-14),
            "found {:?}",
            p.real_roots()
        );
    }

    #[test]
    fn no_roots_without_a_sign_change() {
        assert!(
            Polynomial::new(&[1.0, 0.0, 1.0, 0.0, 1.0], -3.0, 3.0)
                .real_roots()
                .is_empty()
        );
        assert!(Polynomial::new(&[2.0], 0.0, 1.0).real_roots().is_empty());
    }

    #[test]
    fn linear_root() {
        assert!(close(
            &Polynomial::new(&[-1.0, 4.0], 0.0, 1.0).real_roots(),
            &[0.25],
            1e-15
        ));
    }

    /// The quadratic special case against the general subdivision.
    #[test]
    fn quadratic_matches_the_subdivision() {
        let cases: [[f64; 3]; 6] = [
            [0.06, -0.5, 1.0],
            [-0.25, 0.0, 1.0],
            [0.25, -1.0, 1.0],
            [1.0, 1.0, 1.0],
            [-3.0, 2.0, 0.0],
            [0.0, -1.0, 1.0],
        ];
        for power in cases {
            for (a, b) in [(0.0, 1.0), (-2.0, 3.0), (0.4, 0.6)] {
                let p = Polynomial::new(&power, a, b);
                let special = merge_close(p.quadratic_roots());
                let general = merge_close(p.subdivision_roots());
                assert!(
                    close(&special, &general, 1e-9),
                    "{power:?} on [{a}, {b}]: {special:?} vs {general:?}"
                );
            }
        }
    }

    /// A touching root where both forms are exact: (x − 0.5)² on [−2, 3].
    #[test]
    fn quadratic_double_root_matches_the_subdivision() {
        let p = Polynomial::new(&[0.25, -1.0, 1.0], -2.0, 3.0);
        assert_eq!(merge_close(p.quadratic_roots()), vec![0.5]);
        assert_eq!(merge_close(p.subdivision_roots()), vec![0.5]);
    }

    #[test]
    fn sums_products_and_derivatives_agree_with_the_values() {
        let p = Polynomial::new(&[0.5, -1.0, 2.0], -1.0, 3.0);
        let q = Polynomial::new(&[1.0, 0.25, -0.5, 0.1], -1.0, 3.0);
        let (sum, difference, product) = (p.clone() + q.clone(), p.clone() - q.clone(), p.clone() * q.clone());
        let slope = q.derivative();
        assert_eq!((sum.degree(), product.degree(), slope.degree()), (3, 5, 2));
        for x in [-1.0, -0.2, 0.0, 1.3, 3.0] {
            assert!((sum.eval(x) - (p.eval(x) + q.eval(x))).abs() < 1e-12);
            assert!((difference.eval(x) - (p.eval(x) - q.eval(x))).abs() < 1e-12);
            assert!((product.eval(x) - p.eval(x) * q.eval(x)).abs() < 1e-12);
            assert!((slope.eval(x) - (0.25 - x + 0.3 * x * x)).abs() < 1e-12, "at {x}");
            assert!((p.scaled(3.0).eval(x) - 3.0 * p.eval(x)).abs() < 1e-12);
        }
        let constant = Polynomial::new(&[2.0], -1.0, 3.0);
        assert!(constant.derivative().is_zero() && !constant.is_zero());
    }

    #[test]
    fn the_sign_changes_leave_out_the_touching_roots() {
        // (x − 0.5)² (x − 0.25) on [0, 1]: the double root touches.
        let p = Polynomial::new(&[-0.0625, 0.5, -1.25, 1.0], 0.0, 1.0);
        assert_eq!(p.real_roots().len(), 2);
        assert!(close(&p.sign_changes(), &[0.25], 1e-12), "{:?}", p.sign_changes());
        let simple = Polynomial::new(&[0.0, 0.5, -1.5, 1.0], 0.0, 1.0);
        assert_eq!(simple.sign_changes(), simple.real_roots());
    }

    #[test]
    #[should_panic(expected = "same interval")]
    fn a_sum_over_different_intervals_is_a_bug() {
        let _ = Polynomial::new(&[1.0], 0.0, 1.0) + Polynomial::new(&[1.0], 0.0, 2.0);
    }

    #[test]
    #[should_panic(expected = "zero polynomial")]
    fn the_zero_polynomial_is_a_bug() {
        Polynomial::new(&[0.0, 0.0], 0.0, 1.0).real_roots();
    }
}
