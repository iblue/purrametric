//! Roots of functions of one variable and of polynomials.
//!
//! Comparisons with operators: the signs and magnitudes of function values inside the search for a root. They steer the
//! bisection and the steps, whose result is bounded by the target of the search, not decided by one comparison.

use std::cmp::Ordering;
use std::ops::{Add, Mul, Sub};

use pm_trace::{Counter, Trace};

use crate::accuracy::{PARAMETER_RESOLUTION, parameter_resolution_at, same_parameter};
use crate::bernstein::{
    BERNSTEIN_CAPACITY, InnerProductSpace, bernstein_elevate, bernstein_pair_weight, bernstein_product,
    bernstein_split_left, bernstein_split_right, bernstein_value_and_slope, power_to_bernstein,
};
use crate::compare::{Comparison, compare_exact, compare_with_tolerance};
use crate::linalg::max_abs;
use crate::math::sqrt;
use crate::solve::SolveError;

/// Most steps of [`Roots::find_in`]: 256. At least every ([`NEWTON_STEPS_UNHALVED`] + 1)-th step halves the bracket,
/// so h halvings down to the parameter resolution take at most 1 + 4h steps (`# Cost` there), and 256 steps cover
/// h ≤ 63: a bracket up to 2⁶³ times the parameter resolution at its point nearest 0, for a bracket about 0 up to
/// 2⁶³ · [`PARAMETER_RESOLUTION`] ≈ 9.2 · 10⁶, about nine times the width 2 · [`MODEL_EXTENT`](crate::MODEL_EXTENT)
/// of the model space (which takes 60 halvings, 241 steps). Beyond, a derivative that sends every Newton step to a
/// probe may use up the steps before the bracket reaches the resolution, and the search fails; bisection alone still
/// converges there.
pub const ROOT_MAX_STEPS: usize = 256;

/// Factor by which the bracket of [`Roots::find_in`] shrinks for a halving. One half: bisection alone achieves it.
const BRACKET_SHRINK: f64 = 0.5;

/// How many steps in a row [`Roots::find_in`] takes from an end of the bracket (Newton steps and probes) while the
/// bracket does not halve: 3. Newton that approaches the root from one side leaves the far end of the bracket where it
/// is while it converges quadratically, from a start a tenth of the bracket away to the last bits in three or four
/// steps; where it has not halved the bracket by then, it does not converge there, and the next step bisects. The
/// halving costs one step where Newton does converge: the next step starts again from the better end.
const NEWTON_STEPS_UNHALVED: usize = 3;

/// Share of the parameter resolution at an end of the bracket within which [`Roots::find_in`] moves a Newton step that
/// lands that near the end to a probe as far inside from it: one half. Newton then puts the root within the
/// resolution of the end; the probe brackets it against the end, and the half leaves room for the rounding of the
/// probe, so that [`same_parameter`] decides the bracket of end and probe as within the resolution, and for the probes
/// at both ends to lie apart in a bracket wider than the resolution.
const PROBE_SHARE: f64 = 0.5;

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
    /// Newton from the ends of the bracket, safeguarded by bisection. Each end keeps the value and the derivative of
    /// f there, and the next step is the Newton step from the end that it puts nearer the root (the shorter step
    /// |f / f′|) or, where that step leaves the bracket, the one from the other end. A Newton step that lands within
    /// [`PROBE_SHARE`] times the parameter resolution of an end of the bracket, on either side of it (a step shorter
    /// than that from its end, or one onto or just beyond the other end), goes to that distance inside from that end
    /// instead, a probe: where f changes its sign there, the bracket of end and probe is within the resolution;
    /// otherwise the probe is the new end, nearer the root. Not a probe, and no step from that end, is the step that
    /// repeats the last one: from the end the last evaluation did not move onto the end it did move. Where no step
    /// lands in the bracket, or after [`NEWTON_STEPS_UNHALVED`] steps in a row that did not halve it, the bracket is
    /// halved. Done when |f(x)| < `target`, f(x) = 0, or the bracket is within the parameter resolution
    /// ([`same_parameter`]); it thereby converges for every `f` without NaN, within [`ROOT_MAX_STEPS`] up to the
    /// width given there. The search starts at the end with the smaller |f|.
    ///
    /// The root is a change of sign of f as evaluated, not of the exact f: where f vanishes over an interval up to
    /// its rounding (a distance that stays zero beyond a rim, say), the signs of its values there are rounding, and
    /// the change of sign found may lie anywhere in that interval where the computed sign changes.
    ///
    /// # Parameters
    /// - `f`: the function; returns f(t) and f'(t) at t. The derivative only proposes Newton steps: an approximation,
    ///   or one that is off, 0, of the wrong sign or NaN, costs steps up to the bound under `# Cost`, never
    ///   correctness.
    /// - `a`: the lower end of the bracket.
    /// - `b`: the upper end of the bracket, with a sign of f opposite to that at `a`.
    /// - `target`: the size of |f| that counts as zero, in the unit of f.
    ///
    /// # Returns
    /// The root in [a, b]: a parameter with |f| < `target` or f = 0; otherwise a point of a bracket no wider than the
    /// parameter resolution over which f changes its sign, so within the resolution of that change of sign: the
    /// Newton estimate from its better end (the one with the shorter Newton step |f / f′|) where it lies in the
    /// bracket, else that end. It may be `a` or `b` where the root lies within the resolution of it; where [a, b] is
    /// within the resolution already, it is that estimate from the better of `a` and `b`, without an evaluation.
    ///
    /// # Preconditions
    /// a < b, both finite; f(a) and f(b) are not NaN and have different signs, or one of them is 0; `target` ≥ 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] only if `f` returns NaN as a value, or if the bracket is still wider than the
    /// parameter resolution after [`ROOT_MAX_STEPS`] steps, which the bound under `# Cost` excludes for h ≤ 63: up to
    /// about 9.2 · 10⁶ for a bracket about 0, nine times the width of the model space (see [`ROOT_MAX_STEPS`]).
    ///
    /// # Cost
    /// One evaluation of `f` per step after the first, no allocation. At most 1 + ([`NEWTON_STEPS_UNHALVED`] + 1) · h
    /// steps, whatever f and its derivative, where h = ⌈log₂((b − a) / R)⌉ is the number of halvings that take [a, b]
    /// down to R, the parameter resolution at the point of [a, b] nearest 0: at least every
    /// ([`NEWTON_STEPS_UNHALVED`] + 1)-th step halves the bracket. The bound is against the halvings, not against
    /// bisection run on the same f: bisection that meets f = 0 or |f| < `target` by chance ends there, so (t − 0.5)³ on
    /// [0, 1] costs it one step and Newton with the exact derivative 90. Where Newton converges to the root from the
    /// start, the steps until its step is shorter than the resolution, one halving per [`NEWTON_STEPS_UNHALVED`] of
    /// them that did not halve the bracket, and one probe, whatever the rounding of f at the root.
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
        // The ends of the bracket: `lower` at the smaller parameter, with the sign of f at a.
        let (mut lower, mut upper) = (
            BracketEnd {
                t: a,
                value: fa,
                slope: dfa,
            },
            BracketEnd {
                t: b,
                value: fb,
                slope: dfb,
            },
        );
        let lower_negative = fa < 0.0;
        let start = if lower.nearer_zero(upper) { lower } else { upper };
        let (mut x, mut known) = (start.t, Some((start.value, start.slope)));
        // The width of the bracket at its last halving, and the steps since.
        let (mut halved_width, mut unhalved) = (f64::INFINITY, 0);
        for _ in 0..ROOT_MAX_STEPS {
            Trace::count(Counter::RootSteps, 1);
            let (value, slope) = known.take().unwrap_or_else(|| f(x));
            if value.is_nan() {
                break;
            }
            if value.abs() < target || value == 0.0 {
                return Ok(x);
            }
            let here = BracketEnd { t: x, value, slope };
            if (value < 0.0) == lower_negative {
                lower = here;
            } else {
                upper = here;
            }
            let (better, other) = if lower.nearer_root(upper) {
                (lower, upper)
            } else {
                (upper, lower)
            };
            if same_parameter(lower.t, upper.t) {
                return Ok(better.estimate_in(lower.t, upper.t));
            }
            let width = upper.t - lower.t;
            if width <= BRACKET_SHRINK * halved_width {
                (halved_width, unhalved) = (width, 0);
            } else {
                unhalved += 1;
            }
            let step = if unhalved < NEWTON_STEPS_UNHALVED {
                better
                    .step(lower.t, upper.t, x)
                    .or_else(|| other.step(lower.t, upper.t, x))
            } else {
                None
            };
            x = step.unwrap_or(lower.t + width * 0.5);
        }
        Trace::count(Counter::NotConverged, 1);
        Err(SolveError::NotConverged)
    }
}

/// An end of the bracket of [`Roots::find_in`]: a parameter with the value and the derivative of f there.
///
/// Invariant: `value` is neither 0 nor NaN, and its sign is that of f at the end of the starting bracket on the same
/// side; established by [`Roots::find_in`], which ends the search at a zero and fails at NaN.
#[derive(Clone, Copy)]
struct BracketEnd {
    t: f64,
    value: f64,
    slope: f64,
}

impl BracketEnd {
    /// True if |f| is smaller here than at `other`: the end at which the search starts, where |f| below the target
    /// ends it at once. False on a tie.
    fn nearer_zero(self, other: BracketEnd) -> bool {
        self.value.abs() < other.value.abs()
    }

    /// The length of the Newton step from here, |f / f′|: how far Newton puts the root from this end; ∞ where the
    /// step is not a number (a derivative of 0 or NaN).
    fn newton_reach(self) -> f64 {
        let reach = (self.value / self.slope).abs();
        if reach.is_nan() { f64::INFINITY } else { reach }
    }

    /// True if Newton puts the root nearer to this end than `other` puts it to that one: the better estimate of the
    /// root of the two ends, from which the next Newton step starts and from which the search returns its root. False
    /// on a tie.
    fn nearer_root(self, other: BracketEnd) -> bool {
        self.newton_reach() < other.newton_reach()
    }

    /// Where Newton puts the root from this end: t − f / f′; NaN or infinite for a derivative of 0 or NaN.
    fn newton(self) -> f64 {
        self.t - self.value / self.slope
    }

    /// The root that [`Roots::find_in`] returns from the bracket [`lower`, `upper`] within the parameter resolution,
    /// from this, its better end: the Newton estimate where it lies in the bracket, the best one there at no cost (at
    /// a simple root its error is of the square of that of the end), else this end. Either lies in the bracket, so
    /// within the resolution of its change of sign.
    ///
    /// # Preconditions
    /// This end is `lower` or `upper`.
    fn estimate_in(self, lower: f64, upper: f64) -> f64 {
        let newton = self.newton();
        if newton >= lower && newton <= upper {
            newton
        } else {
            self.t
        }
    }

    /// The Newton step of [`Roots::find_in`] from this end of the bracket [`lower`, `upper`], kept a probe inside it:
    /// where it lands within [`PROBE_SHARE`] times the parameter resolution of an end of the bracket (this one, for a
    /// step shorter than that, or the other one), on either side of it, the step goes to that distance inside from
    /// that end, a probe that brackets the root against the end or moves the end by it; otherwise the Newton step
    /// where it lands inside the bracket. Empty where it lands farther outside, where it is not a number (a derivative
    /// of 0 or NaN), and where it repeats the last step: from an end that the last evaluation, at `moved`, did not
    /// move, onto the end it did move, the step that moved it, whose estimate is evaluated already.
    ///
    /// # Preconditions
    /// The bracket is wider than the parameter resolution ([`same_parameter`] is false), so the probes at both ends
    /// lie strictly inside it and apart; `moved` is `lower` or `upper`.
    fn step(self, lower: f64, upper: f64, moved: f64) -> Option<f64> {
        let newton = self.newton();
        if newton.is_nan() {
            return None;
        }
        let (above_lower, below_upper) = (
            lower + PROBE_SHARE * parameter_resolution_at(lower),
            upper - PROBE_SHARE * parameter_resolution_at(upper),
        );
        // The ends compared as the values they hold: `moved` is one of them, exactly.
        let repeats = |end: f64| end == moved && self.t != moved;
        match (
            compare_with_tolerance(newton, lower, above_lower - lower),
            compare_with_tolerance(newton, upper, upper - below_upper),
        ) {
            (Comparison::Within, _) => (!repeats(lower)).then_some(above_lower),
            (_, Comparison::Within) => (!repeats(upper)).then_some(below_upper),
            (Comparison::Greater, Comparison::Less) => Some(newton),
            (Comparison::Less, _) | (_, Comparison::Greater) => None,
        }
    }
}

/// A polynomial over [a, b] in Bernstein form, for intersections in closed form (e.g. a line and a torus give a
/// polynomial of degree 4).
///
/// The roots are found by subdivision in the Bernstein basis, which finds every root in the interval and is
/// numerically stable, also for roots close together. Only degree 2 is solved directly, with the stable form of the
/// quadratic formula.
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

    /// The slope of the distance of `q` from a rational curve along it, up to positive factors, as a polynomial of its
    /// parameter over [0, 1]: its sign changes ([`Polynomial::sign_changes`]) are the places where the distance turns,
    /// the feet of `q` where it changes from negative to positive and the farthest places where from positive to
    /// negative.
    ///
    /// With H the polynomial of the homogeneous control points and D that of the weights the curve is H / D, seen from
    /// `q` it is X / D with X = H − D q, and half the derivative of (X / D)² is X · (X′ D − X D′) / D³. The numerator is
    /// the polynomial returned, divided by the degree of the curve. Where a weight is negative and D with it, D³ turns
    /// the sign, but no place where the distance turns.
    ///
    /// # Parameters
    /// - `points`: the homogeneous control points wᵢ Pᵢ of the curve.
    /// - `weights`: their weights wᵢ, all 1 for a polynomial curve.
    /// - `q`: the point.
    ///
    /// # Returns
    /// The polynomial of the degree 3p − 1 for a curve of the degree p. It is zero ([`Polynomial::is_zero`]) where
    /// every place is as far from `q`.
    ///
    /// # Preconditions
    /// As many weights as points, at least two, 3p ≤ [`BERNSTEIN_CAPACITY`].
    ///
    /// # Cost
    /// O(p²), one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Polynomial, Vec2};
    ///
    /// // The parabola from (−1, 1) over (0, −1) to (1, 1), y = x²: seen from (0, 1) its two feet lie at x = ∓√0.5 and
    /// // the farthest place between them in its vertex.
    /// let parabola = [Vec2::new(-1.0, 1.0), Vec2::new(0.0, -1.0), Vec2::new(1.0, 1.0)];
    /// let turns = Polynomial::distance_slope(&parabola, &[1.0; 3], Vec2::new(0.0, 1.0)).sign_changes();
    /// assert_eq!(turns.len(), 3);
    /// for (t, x) in turns.into_iter().zip([-(0.5_f64.sqrt()), 0.0, 0.5_f64.sqrt()]) {
    ///     assert!((2.0 * t - 1.0 - x).abs() < 1e-12);
    /// }
    /// ```
    pub fn distance_slope<P: InnerProductSpace>(points: &[P], weights: &[f64], q: P) -> Polynomial {
        let count = points.len();
        assert!(
            count == weights.len() && count >= 2 && 3 * (count - 1) <= BERNSTEIN_CAPACITY,
            "the distance from a rational curve needs a weight per control point and at least two of them, got {count} \
             points and {} weights",
            weights.len()
        );
        let p = count - 1;
        let x = |i: usize| points[i] - q * weights[i];
        // X′ D − X D′ over the degree p, of the degree 2p − 1.
        let mut along = [P::ZERO; BERNSTEIN_CAPACITY];
        for i in 0..p {
            let (by_x, by_d) = (x(i + 1) - x(i), weights[i + 1] - weights[i]);
            for j in 0..=p {
                let share = bernstein_pair_weight((p - 1, i), (p, j));
                along[i + j] = along[i + j] + (by_x * weights[j] - x(j) * by_d) * share;
            }
        }
        let mut slope = vec![0.0; 3 * p];
        for i in 0..2 * p {
            for j in 0..=p {
                slope[i + j] += along[i].dot(x(j)) * bernstein_pair_weight((2 * p - 1, i), (p, j));
            }
        }
        Polynomial {
            coefficients: slope,
            a: 0.0,
            b: 1.0,
        }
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

    /// The Bernstein coefficients of the same polynomial raised to the degree `degree` ([`bernstein_elevate`]).
    ///
    /// # Preconditions
    /// `degree` ≥ the degree of the polynomial.
    fn elevated(&self, degree: usize) -> Vec<f64> {
        assert!(
            degree >= self.degree(),
            "a polynomial of degree {} is not lowered to {degree} by elevation",
            self.degree()
        );
        let mut raised = vec![0.0; degree + 1];
        bernstein_elevate(&self.coefficients, &mut raised);
        raised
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
    use crate::{MODEL_EXTENT, Vec2};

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
    fn the_slope_of_the_distance_changes_its_sign_where_the_distance_turns() {
        // Rational curves of the degrees 1 to 4 with weights from 0.02 to 49, one also negative: the slope is that of
        // the difference quotient of the distance, times the cube of the weight.
        let weights = [1.0, 0.02, 49.0, 3.0, 1.0];
        let points = [(0.0, 0.0), (6.0, 1.0), (3.0, -4.0), (-2.0, 5.0), (4.0, 4.0)].map(|(x, y)| Vec2::new(x, y));
        for p in 1..=4 {
            for sign in [1.0, -1.0] {
                let mut weights = weights[..=p].to_vec();
                weights[1] *= sign;
                let homogeneous: Vec<Vec2> = points.iter().zip(&weights).map(|(&point, &w)| point * w).collect();
                let q = Vec2::new(1.5, -0.7);
                let slope = Polynomial::distance_slope(&homogeneous, &weights, q);
                assert_eq!(slope.degree(), 3 * p - 1);
                let weight = |t: f64| bernstein_value_and_slope(&weights, t).0;
                let half = |t: f64| {
                    let way = bernstein_value_and_slope(&homogeneous, t).0 * (1.0 / weight(t)) - q;
                    0.5 * way.dot(way)
                };
                for t in [0.1, 0.35, 0.6, 0.9] {
                    let quotient = (half(t + 1e-6) - half(t - 1e-6)) / 2e-6;
                    let expected = quotient * weight(t) * weight(t) * weight(t) / p as f64;
                    let found = slope.eval(t);
                    assert!(
                        (found - expected).abs() <= 1e-4 * (1.0 + expected.abs()),
                        "{p} {t}: {found} {expected}"
                    );
                }
            }
        }
        // Every place of an arc is as far from its centre.
        let w = 0.6;
        let arc = [Vec2::new(-0.8, 0.6), Vec2::new(0.0, 1.0), Vec2::new(0.8, 0.6)];
        let slope = Polynomial::distance_slope(&arc, &[1.0, w, 1.0], Vec2::ZERO);
        assert!(slope.coefficients().iter().all(|c| c.abs() < 1e-15), "{slope:?}");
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

    /// Relative change between neighbouring members of a family of functions whose roots Newton approaches from one
    /// side: 10⁻⁷, the relative difference of the values of identical calls whose steps differ only by the rounding of
    /// f at the root.
    const FAMILY_SPREAD: f64 = 1e-7;

    /// Members of such a family per kind of spread: enough differently rounded values at the root that some of the
    /// searches that waited for f = 0 miss it.
    const FAMILY_MEMBERS: usize = 64;

    /// Evaluations of f inside the bracket that a root of t² − c, c in [2, 5], costs on [1.3, 10] with target 0: the
    /// first Newton step from 1.3 lands above √c at most 0.34 from it, and the error then squares over 2√c per step,
    /// 0.34, 2.6·10⁻², 1.5·10⁻⁴, 5·10⁻⁹, 6·10⁻¹⁸: five Newton steps to below the parameter resolution; one halving
    /// where the fourth step is the third without one; the probe beyond the root. 7, whatever the rounding.
    const ONE_SIDED_EVALUATIONS: usize = 7;

    /// A function of one variable with its derivative, as [`Roots::find_in`] takes it.
    type Function<'a> = &'a dyn Fn(f64) -> (f64, f64);

    /// The number of evaluations of `f` by [`Roots::find_in`] on [a, b] with target 0 beside the two ends, and the
    /// root.
    fn evaluations(f: impl Fn(f64) -> (f64, f64), a: f64, b: f64) -> (usize, f64) {
        let calls = std::cell::Cell::new(0);
        let root = Roots::find_in(
            |t| {
                calls.set(calls.get() + 1);
                f(t)
            },
            a,
            b,
            0.0,
        )
        .expect("converges");
        (calls.get() - 2, root)
    }

    /// The halvings that take [a, b] down to the parameter resolution at its point nearest 0: ⌈log₂((b − a) / R)⌉.
    fn halvings(a: f64, b: f64) -> usize {
        let nearest = if a <= 0.0 && b >= 0.0 {
            0.0
        } else {
            a.abs().min(b.abs())
        };
        let resolution = parameter_resolution_at(nearest);
        let (mut width, mut halvings) = (b - a, 0);
        while width > resolution {
            width *= BRACKET_SHRINK;
            halvings += 1;
        }
        halvings
    }

    /// The most evaluations of f inside [a, b] that the contract of [`Roots::find_in`] allows, whatever f and its
    /// derivative: ([`NEWTON_STEPS_UNHALVED`] + 1) per halving of the bracket down to the resolution.
    fn bound_of_the_halvings(a: f64, b: f64) -> usize {
        (NEWTON_STEPS_UNHALVED + 1) * halvings(a, b)
    }

    #[test]
    fn a_root_newton_approaches_from_one_side_costs_at_most_a_few_evaluations_whatever_its_rounding() {
        // t² − c with c 10⁻⁷ apart and a few ulp apart, with the same bracket: the same iterates up to the rounding,
        // which decides whether f at the root is exactly 0. Newton from the lower end jumps beyond the root and
        // approaches it from above, the convex side, leaving the lower end of the bracket where it is.
        let mut over = Vec::new();
        for c in [2.0, 3.0, 5.0] {
            for k in 0..FAMILY_MEMBERS {
                for c in [
                    c * (1.0 + k as f64 * FAMILY_SPREAD),
                    c * (1.0 + k as f64 * f64::EPSILON),
                ] {
                    let (n, found) = evaluations(|t| (t * t - c, 2.0 * t), 1.3, 10.0);
                    assert!(same_parameter(found, sqrt(c)), "{found} for √{c}");
                    if n > ONE_SIDED_EVALUATIONS {
                        over.push((c, n));
                    }
                }
            }
        }
        assert!(over.is_empty(), "over {ONE_SIDED_EVALUATIONS} evaluations: {over:?}");
    }

    #[test]
    fn the_root_lies_within_the_parameter_resolution_of_the_one_returned() {
        // Simple roots, roots of multiplicity three and five whose values vanish to that order (Newton converges only
        // linearly to them), and a root at a magnitude where the resolution is relative; each against its closed form.
        let c = 0.3;
        let fourth = |t: f64| (t - c) * (t - c) * (t - c) * (t - c);
        let cases: [(Function, f64, f64, f64); 5] = [
            (&|t: f64| (t * t - 2.0, 2.0 * t), 0.0, 2.0, sqrt(2.0)),
            (&|t: f64| (cos(t), -sin(t)), 1.0, 2.0, std::f64::consts::FRAC_PI_2),
            (
                &|t: f64| ((t - c) * (t - c) * (t - c), 3.0 * (t - c) * (t - c)),
                -1.0,
                2.0,
                c,
            ),
            (&|t: f64| (fourth(t) * (t - c), 5.0 * fourth(t)), 0.0, 0.9, c),
            (&|t: f64| (t - 1234.5, 1.0), 1000.0, 2000.0, 1234.5),
        ];
        for (k, (f, a, b, exact)) in cases.into_iter().enumerate() {
            let (_, found) = evaluations(f, a, b);
            assert!(same_parameter(found, exact), "case {k}: {found} against {exact}");
        }
    }

    #[test]
    fn a_root_within_the_resolution_of_an_end_of_the_bracket_is_found_there() {
        // Roots a fraction of the resolution and a few resolutions inside either end: the short Newton step from that
        // end becomes the probe, which brackets the root against the end; the result may be the end itself.
        for share in [0.1, 0.4, 0.9, 3.0] {
            let inside = share * parameter_resolution_at(4.0);
            for (root, slope) in [(1.0 + inside, 1.0), (4.0 - inside, -2.0)] {
                let (_, found) = evaluations(|t| ((t - root) * slope, slope), 1.0, 4.0);
                assert!(
                    (1.0..=4.0).contains(&found) && same_parameter(found, root),
                    "{found} against {root}"
                );
            }
        }
    }

    /// The Newton steps with their probe against the general case without them: bisection alone, which a derivative
    /// of 0 forces (no Newton step lands in the bracket). Each lies within the resolution of the root, so the two
    /// within the sum of their resolutions. At these simple roots Newton takes no more steps; at a root of
    /// multiplicity m it converges only linearly, by (m − 1)/m per step, slower than bisection, and the halving at
    /// least every ([`NEWTON_STEPS_UNHALVED`] + 1)-th step bounds its steps by that many per halving down to the
    /// resolution.
    #[test]
    fn newton_with_its_probe_agrees_with_bisection_alone() {
        let functions: [(Function, f64, f64, bool); 5] = [
            (&|t: f64| (t * t - 2.0, 2.0 * t), 1.3, 10.0, true),
            (&|t: f64| (cos(t), -sin(t)), 1.0, 2.0, true),
            (&|t: f64| (t * t * t - 0.001, 3.0 * t * t), -1.0, 1.0, true),
            (
                &|t: f64| ((t - 0.3) * (t - 0.3) * (t - 0.3), 3.0 * (t - 0.3) * (t - 0.3)),
                -1.0,
                2.0,
                false,
            ),
            (&|t: f64| (t * t * t - 8.0, 3.0 * t * t), 0.0, 3.0, true),
        ];
        for (k, (f, a, b, simple)) in functions.into_iter().enumerate() {
            let (newton_steps, newton) = evaluations(f, a, b);
            let (bisection_steps, bisection) = evaluations(|t| (f(t).0, 0.0), a, b);
            let resolutions = parameter_resolution_at(newton) + parameter_resolution_at(bisection);
            assert!(
                compare_with_tolerance(newton, bisection, resolutions) == Comparison::Within,
                "case {k}: {newton} with Newton, {bisection} by bisection"
            );
            let bound = if simple {
                bisection_steps
            } else {
                bound_of_the_halvings(a, b)
            };
            assert!(
                newton_steps <= bound,
                "case {k}: {newton_steps} against {bisection_steps} by bisection"
            );
        }
    }

    /// Slope of D′ beyond the root in the part test whose separation of two curves meet and then run nearly along each
    /// other: 2·10⁻⁵, against 1 before it.
    const KINK_SLOPE: f64 = 2e-5;

    /// Bend of D′ beyond that root, D′ = s·x − c·x² at the distance x: c = 4·10⁻⁶, with which the Newton step from the
    /// upper end of the bracket of the part test lands 0.01 short of the root, on the steep side, as there.
    const KINK_BEND: f64 = 4e-6;

    /// Evaluations inside the bracket for the root at the kink of [`KINK_SLOPE`]: the Newton step from the end on the
    /// slope 1 lands on the root up to rounding, the probe beyond it, and one more where the rounding puts the first
    /// on the far side; the bracket of the part test halves 32 times down to the resolution.
    const KINK_EVALUATIONS: usize = 4;

    #[test]
    fn the_better_end_is_the_one_newton_puts_nearer_the_root_not_the_one_of_smaller_value() {
        // Slope 1 before the root, 2·10⁻⁵ beyond it: the upper end has the smaller |f| but lies 0.2 from the root, the
        // lower end 0.05; the step from the upper end lands short of the root, on the steep side, where it lands again
        // from the same end. The bracket and the root of the part test.
        let root = 70.47736957614045;
        let f = |t: f64| {
            let x = t - root;
            if x < 0.0 {
                (x, 1.0)
            } else {
                (KINK_SLOPE * x - KINK_BEND * x * x, KINK_SLOPE - 2.0 * KINK_BEND * x)
            }
        };
        let (n, found) = evaluations(f, 70.42132912129713, 70.6927779814581);
        assert!(same_parameter(found, root), "{found}");
        assert!(n <= KINK_EVALUATIONS, "{n} evaluations");
    }

    /// Ratios of the slope of f to the derivative that the caller gives: a tenth and a half (too steep), 1.79 (the
    /// worst ratio to bisection over random brackets of a linear f, 2.98 times), 2 and 3, where the Newton step
    /// overshoots the root by up to twice its distance, the farthest short of leaving a bracket about the root, 5.4,
    /// as in a part test (the slope of a distance along a curve, with an approximation of its own derivative), 10, and
    /// −3, a derivative of the wrong sign.
    const DERIVATIVE_SHORTFALLS: [f64; 8] = [0.1, 0.5, 1.792_876_370_575_679_4, 2.0, 3.0, 5.4, 10.0, -3.0];

    #[test]
    fn a_derivative_off_the_slope_costs_at_most_the_bound_of_the_halvings() {
        // The Newton steps land short of the root or overshoot it, onto the end the step before made; that step
        // repeated is no probe. The bracket and the root of the part test with the shortfall 5.4, and the bracket of
        // the worst ratio to bisection (119 against 40 evaluations at the shortfall 1.79), each with the slope of f
        // there.
        let cases = [
            (
                -0.371_747_437_690_908_5,
                -0.343_283_131_036_267_56,
                -0.357_539_037_882_189_05,
                8.9,
            ),
            (
                -0.472_162_910_055_605_73,
                0.855_249_028_811_072_3,
                0.270_389_368_031_601_3,
                1.0,
            ),
        ];
        for (a, b, root, slope) in cases {
            for shortfall in DERIVATIVE_SHORTFALLS {
                let f = |t: f64| (slope * (t - root), slope / shortfall);
                let (n, found) = evaluations(f, a, b);
                assert!(same_parameter(found, root), "{found} at {shortfall}");
                assert!(
                    n <= bound_of_the_halvings(a, b),
                    "{n} evaluations against {} at {shortfall}",
                    bound_of_the_halvings(a, b)
                );
            }
        }
    }

    /// A derivative so steep that every Newton step from an end lands within the resolution of it and becomes a
    /// probe: the most steps a derivative can cost, a probe for each, up to the halvings.
    const ADVERSE_DERIVATIVE: f64 = 1e300;

    #[test]
    fn an_adverse_derivative_costs_at_most_the_bound_of_the_halvings() {
        // Every probe moves an end by half the resolution; after three of them the bracket halves. On [0, 1] that
        // takes 153 evaluations, against 4 · 40 = 160 by the bound; over the whole model space 231 against 240.
        for (a, b, root) in [(0.0, 1.0, 0.3), (-MODEL_EXTENT, MODEL_EXTENT, 1e-3)] {
            let (n, found) = evaluations(|t| (t - root, ADVERSE_DERIVATIVE), a, b);
            assert!(same_parameter(found, root), "{found} for {root}");
            assert!(n <= bound_of_the_halvings(a, b), "{n} evaluations on [{a}, {b}]");
        }
    }

    #[test]
    fn the_most_steps_cover_a_bracket_up_to_two_to_the_sixty_third_resolutions() {
        // 1 + 4h steps for h halvings: 256 cover h = 63, not 64; the model space takes 60.
        let steps = |halvings: usize| 1 + (NEWTON_STEPS_UNHALVED + 1) * halvings;
        assert!(steps(halvings(-MODEL_EXTENT, MODEL_EXTENT)) <= ROOT_MAX_STEPS);
        let reach = (1_u64 << 63) as f64 * PARAMETER_RESOLUTION;
        assert_eq!(halvings(-reach / 2.0, reach / 2.0), 63);
        assert!(steps(63) <= ROOT_MAX_STEPS && steps(64) > ROOT_MAX_STEPS);
    }

    #[test]
    fn a_bracket_within_the_resolution_returns_its_estimate_without_an_evaluation() {
        // [1, 1 + 0.5 · 10⁻¹²] is within the resolution at 1: the Newton estimate from the better end, which lies in
        // it.
        let root = 1.0 + 0.2e-12;
        let calls = std::cell::Cell::new(0);
        let f = |t: f64| {
            calls.set(calls.get() + 1);
            (t - root, 1.0)
        };
        let (a, b) = (1.0, 1.0 + 0.5e-12);
        let found = Roots::find_in_from(f, (a, (a - root, 1.0)), (b, (b - root, 1.0)), 0.0).expect("converges");
        assert_eq!(calls.get(), 0, "no evaluation");
        assert!((a..=b).contains(&found) && same_parameter(found, root), "{found}");
    }

    #[test]
    fn a_derivative_that_is_nan_costs_what_a_derivative_of_zero_does() {
        // No Newton step is a number: bisection alone, the same evaluations and the same root as with f′ = 0; also
        // where only every other derivative is NaN, within the bound of the halvings.
        let (a, b, root) = (0.0, 1.0, 0.3);
        let (n, found) = evaluations(|t| (t - root, f64::NAN), a, b);
        assert_eq!((n, found), evaluations(|t| (t - root, 0.0), a, b));
        assert!(same_parameter(found, root), "{found}");
        let calls = std::cell::Cell::new(0);
        let (n, found) = evaluations(
            |t| {
                calls.set(calls.get() + 1);
                (t - root, if calls.get() % 2 == 0 { f64::NAN } else { 1.0 / 3.0 })
            },
            a,
            b,
        );
        assert!(
            same_parameter(found, root) && n <= bound_of_the_halvings(a, b),
            "{found} after {n}"
        );
    }

    /// Size of the values of rounding noise about 0 in the test of a change of sign as evaluated.
    const NOISE: f64 = 1e-30;

    /// The evaluations of f by [`Roots::find_in`] on [a, b] with target 0, the two ends first, and the root.
    fn evaluated(f: impl Fn(f64) -> (f64, f64), a: f64, b: f64) -> (Vec<(f64, f64)>, f64) {
        let log = std::cell::RefCell::new(Vec::new());
        let root = Roots::find_in(
            |t| {
                let v = f(t);
                log.borrow_mut().push((t, v.0));
                v
            },
            a,
            b,
            0.0,
        )
        .expect("converges");
        (log.into_inner(), root)
    }

    /// True if two evaluated places within the parameter resolution of each other, with values of opposite signs,
    /// enclose `found`: the change of sign of f as evaluated that [`Roots::find_in`] returns.
    fn at_an_evaluated_change_of_sign(log: &[(f64, f64)], found: f64) -> bool {
        log.iter().any(|&(l, fl)| {
            log.iter()
                .any(|&(u, fu)| l <= found && found <= u && same_parameter(l, u) && Roots::brackets(fl, fu))
        })
    }

    #[test]
    fn the_root_is_a_change_of_sign_of_f_as_evaluated_where_f_jumps_or_is_noise() {
        // A jump at 0.3 without a zero, with a derivative of 0 and with one that sends Newton out of the bracket; and
        // f that is noise of either sign over [0.2, 0.4], linear beyond: the root is some change of sign in the noise.
        let jump = |slope: f64| move |t: f64| (if t < 0.3 { -1.0 } else { 1.0 }, slope);
        for slope in [0.0, 1.0] {
            let (log, found) = evaluated(jump(slope), 0.0, 1.0);
            assert!(same_parameter(found, 0.3), "{found}");
            assert!(at_an_evaluated_change_of_sign(&log, found), "{found}: {log:?}");
        }
        let noisy = |t: f64| {
            let value = if t < 0.2 {
                t - 0.2
            } else if t > 0.4 {
                t - 0.4
            } else if t.to_bits().is_multiple_of(2) {
                NOISE
            } else {
                -NOISE
            };
            (value, 1.0)
        };
        let (log, found) = evaluated(noisy, 0.0, 1.0);
        assert!((0.2..=0.4).contains(&found), "{found}");
        assert!(at_an_evaluated_change_of_sign(&log, found), "{found}: {log:?}");
    }

    /// Evaluations inside the bracket where the Newton step from an end lands just beyond it: the probe inside, which
    /// brackets the root against the end.
    const OUTSIDE_PROBE_EVALUATIONS: usize = 1;

    #[test]
    fn a_newton_step_just_beyond_an_end_becomes_the_probe_inside_it() {
        // A root a fifth of the resolution inside an end and a derivative of the wrong sign: the step from that end
        // lands a fifth of the resolution beyond it, within the zone of the end but outside the bracket; the step
        // from the other end leaves the bracket far.
        let (a, b) = (1.0, 4.0);
        for root in [
            a + 0.2 * parameter_resolution_at(a),
            b - 0.2 * parameter_resolution_at(b),
        ] {
            let (n, found) = evaluations(|t| (t - root, -1.0), a, b);
            assert!(
                (a..=b).contains(&found) && same_parameter(found, root),
                "{found} for {root}"
            );
            assert!(n <= OUTSIDE_PROBE_EVALUATIONS, "{n} evaluations for {root}");
        }
    }

    #[test]
    fn roots_at_large_parameters_and_in_a_bracket_about_zero_lie_within_the_resolution() {
        // The resolution is relative at 10⁵ to 10⁶; a bracket as wide as the model space about 0 takes 60 halvings.
        // With the exact derivative and with bisection alone.
        let cases = [
            (1e5, 1e6, 123_456.789),
            (1e5, 1e6, 999_999.5),
            (1e5, 1e6, 100_000.25),
            (-MODEL_EXTENT, MODEL_EXTENT, 1e-3),
            (-MODEL_EXTENT, MODEL_EXTENT, -271_828.182_8),
        ];
        for (a, b, root) in cases {
            for slope in [1.0, 0.0] {
                let (n, found) = evaluations(|t| (t - root, slope), a, b);
                assert!(same_parameter(found, root), "{found} for {root} with f′ = {slope}");
                assert!(
                    n <= bound_of_the_halvings(a, b),
                    "{n} evaluations for {root} with f′ = {slope}"
                );
            }
        }
    }

    /// The value that the slope of the separation of two curves keeps where they run on each other in a part test:
    /// rounding, with a derivative of 0.
    const FLAT_ROUNDING: f64 = 7.6e-32;

    /// Evaluations inside the bracket for the root at the rim of [`FLAT_ROUNDING`]: the Newton steps from the end on
    /// the slope 1 land on the rim up to rounding, one, maybe two, with a halving when one lands beyond it, and the
    /// probe; a dozen leaves room, where bisection to the resolution takes over 40.
    const RIM_EVALUATIONS: usize = 12;

    #[test]
    fn a_root_at_the_rim_of_a_flat_zero_is_reached_from_the_end_with_a_slope() {
        // f = t below 0 and rounding with derivative 0 beyond: the end with the smaller |f| lies beyond the rim, where
        // no Newton step lands in the bracket, so the steps come from the other end. The bracket of the part test.
        let f = |t: f64| if t < 0.0 { (t, 1.0) } else { (FLAT_ROUNDING, 0.0) };
        let (n, found) = evaluations(f, -12.490755345668532, 19.149795906620184);
        assert!(same_parameter(found, 0.0), "{found}");
        assert!(n <= RIM_EVALUATIONS, "{n} evaluations");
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
