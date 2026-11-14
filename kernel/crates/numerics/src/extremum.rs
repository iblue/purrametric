//! The extremum of a function of one variable on an interval, by Brent's method: parabolic interpolation through the
//! three best points where it steps well inside the bracket, the golden section otherwise.

/// The share of the larger part of a bracket at which the golden section places its next point: (3 − √5) / 2, so
/// that the bracket shrinks by the same ratio at every step whichever side is dropped. Follows from the mathematics.
const GOLDEN_SECTION: f64 = 0.381_966_011_250_105_1;

/// How many steps Brent's method takes at most. Each step shrinks the bracket by at least the golden ratio every
/// second step, so a hundred reach the parameter resolution from any finite bracket of the model space.
pub const EXTREMUM_MAX_STEPS: usize = 100;

/// Searches of the extremum of a function of one variable.
pub enum Extremum {}

impl Extremum {
    /// A local maximum of `f` on [a, b] by Brent's method, the end of the bracket included: the point with the largest
    /// value found when the bracket is narrower than `tol` around it (or after [`EXTREMUM_MAX_STEPS`] steps), and that
    /// value. On a function with one maximum in [a, b] that maximum; with several, one of them.
    ///
    /// # Parameters
    /// - `f`: the function, evaluated only in [a, b].
    /// - `a`: the start of the bracket.
    /// - `b`: the end of the bracket, above `a`.
    /// - `tol`: the width of the bracket at which the search stops, in the unit of the variable; above 0.
    ///
    /// # Returns
    /// The place of the maximum and the value there, (x, f(x)).
    ///
    /// # Preconditions
    /// a < b, both finite; `tol` > 0; `f` returns no NaN.
    ///
    /// # Cost
    /// One evaluation of `f` per step, at most [`EXTREMUM_MAX_STEPS`] + 2 in all; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::Extremum;
    ///
    /// // −(x − 0.3)² + 2 has its maximum 2 at 0.3.
    /// let (x, value) = Extremum::maximize(|x| 2.0 - (x - 0.3) * (x - 0.3), 0.0, 1.0, 1e-10);
    /// assert!((x - 0.3).abs() < 1e-8 && (value - 2.0).abs() < 1e-15);
    /// // A rising function takes it at the end of the bracket.
    /// let (x, _) = Extremum::maximize(|x| x, 0.0, 1.0, 1e-10);
    /// assert!((x - 1.0).abs() < 1e-9);
    /// ```
    pub fn maximize(mut f: impl FnMut(f64) -> f64, a: f64, b: f64, tol: f64) -> (f64, f64) {
        assert!(
            a.is_finite() && b.is_finite() && a < b,
            "a bracket of rising ends, got [{a}, {b}]"
        );
        assert!(tol > 0.0 && tol.is_finite(), "a positive width, got {tol}");
        let mut g = |x: f64| {
            let value = f(x);
            assert!(
                !value.is_nan(),
                "the function of a search of its maximum is a number at {x}"
            );
            -value
        };
        let (mut lo, mut hi) = (a, b);
        // x the best point, w the second best, v the previous w.
        let mut x = lo + GOLDEN_SECTION * (hi - lo);
        let mut fx = g(x);
        let (mut w, mut fw, mut v, mut fv) = (x, fx, x, fx);
        let (mut step, mut last) = (0.0_f64, 0.0_f64);
        for _ in 0..EXTREMUM_MAX_STEPS {
            let middle = (lo + hi) / 2.0;
            let tol1 = tol / 2.0;
            if (x - middle).abs() <= 2.0 * tol1 - (hi - lo) / 2.0 {
                break;
            }
            let mut golden = true;
            if last.abs() > tol1 {
                // The vertex of the parabola through x, w and v.
                let r = (x - w) * (fx - fv);
                let mut q = (x - v) * (fx - fw);
                let mut p = (x - v) * q - (x - w) * r;
                q = 2.0 * (q - r);
                if q > 0.0 {
                    p = -p;
                }
                q = q.abs();
                let previous = last;
                last = step;
                if p.abs() < (q * previous / 2.0).abs() && p > q * (lo - x) && p < q * (hi - x) {
                    step = p / q;
                    let u = x + step;
                    if u - lo < 2.0 * tol1 || hi - u < 2.0 * tol1 {
                        step = if middle >= x { tol1 } else { -tol1 };
                    }
                    golden = false;
                }
            }
            if golden {
                last = if x >= middle { lo - x } else { hi - x };
                step = GOLDEN_SECTION * last;
            }
            let u = if step.abs() >= tol1 {
                x + step
            } else if step > 0.0 {
                x + tol1
            } else {
                x - tol1
            };
            let fu = g(u);
            if fu <= fx {
                if u >= x {
                    lo = x;
                } else {
                    hi = x;
                }
                (v, fv, w, fw, x, fx) = (w, fw, x, fx, u, fu);
            } else {
                if u < x {
                    lo = u;
                } else {
                    hi = u;
                }
                if fu <= fw || w == x {
                    (v, fv, w, fw) = (w, fw, u, fu);
                } else if fu <= fv || v == x || v == w {
                    (v, fv) = (u, fu);
                }
            }
        }
        // The ends of the bracket themselves, where the parabola never goes.
        let (fa, fb) = (g(a), g(b));
        if fa < fx && fa <= fb {
            (a, -fa)
        } else if fb < fx {
            (b, -fb)
        } else {
            (x, -fx)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_maximum_of_a_sine_on_a_half_period_is_at_its_middle() {
        let (x, value) = Extremum::maximize(crate::sin, 0.0, std::f64::consts::PI, 1e-12);
        assert!((x - std::f64::consts::FRAC_PI_2).abs() < 1e-7 && (value - 1.0).abs() < 1e-14);
    }

    #[test]
    fn a_falling_function_takes_its_maximum_at_the_start() {
        let (x, value) = Extremum::maximize(|x| -3.0 * x, 1.0, 2.0, 1e-12);
        assert_eq!((x, value), (1.0, -3.0));
    }

    #[test]
    #[should_panic(expected = "rising ends")]
    fn an_empty_bracket_is_a_bug() {
        Extremum::maximize(|x| x, 1.0, 1.0, 1e-12);
    }
}
