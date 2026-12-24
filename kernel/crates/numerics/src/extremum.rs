//! The extremum of a function of one variable on an interval, by Brent's method: parabolic interpolation through the
//! three best points where it steps well inside the bracket, the golden section otherwise. And the minimum of a
//! function of two variables over a rectangle, by Newton's method within the distance its quadratic model is trusted
//! over.

use crate::boxes::Box2;
use crate::linalg::SymmetricEigen2;
use crate::math::sqrt;
use crate::vector::Vec2;

/// The share of the larger part of a bracket at which the golden section places its next point: (3 − √5) / 2, so
/// that the bracket shrinks by the same ratio at every step whichever side is dropped. Follows from the mathematics.
const GOLDEN_SECTION: f64 = 0.381_966_011_250_105_1;

/// How many steps Brent's method takes at most. Each step shrinks the bracket by at least the golden ratio every
/// second step, so a hundred reach the parameter resolution from any finite bracket of the model space.
pub const EXTREMUM_MAX_STEPS: usize = 100;

/// The shares of the fall its quadratic model foresees that a step of [`Extremum::descend`] has to reach for the model
/// to be trusted twice as far, and below which it is trusted half as far. The usual choice: near a minimum every step
/// reaches the first, and a model that errs by three quarters is of no use at that distance.
const TRUSTED: (f64, f64) = (0.75, 0.25);

/// How many halvings place the length of a step of [`Extremum::descend`] at the distance the model is trusted over:
/// that distance is itself a guess, and 24 halvings meet it to a millionth.
const LENGTH_HALVINGS: usize = 24;

/// Searches of the extremum of a function of one or two variables.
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

    /// A local minimum of `f` over the rectangle `range`, from `start` downhill: a place where `f` is not larger than
    /// at `start`, and which no small step within the range leaves downwards. Each step goes to the minimum of the
    /// quadratic model of `f` at the place, within the distance the model is trusted over, so that it also leads down
    /// from where `f` is not convex, off a saddle, a maximum and a ridge, and along a narrow bent valley; where
    /// Newton's method converges, the steps are its own. A variable at the end of its range is held there while `f`
    /// falls beyond it.
    ///
    /// # Parameters
    /// - `f`: the value, the gradient and the Hessian at a place, `hessian[i][j]` = ∂²f/∂xᵢ∂xⱼ, evaluated only in
    ///   `range`.
    /// - `start`: where the search starts; held in `range`.
    /// - `range`: the rectangle searched.
    /// - `reach`: how far the first step may go in each variable, a length over which `f` changes its character; the
    ///   steps are measured in it. A variable with the reach 0 stays where it is.
    /// - `least`: the length of a step, as a share of the reach, at which the search ends.
    ///
    /// # Returns
    /// The place. Its error is about `least`² of the reach where Newton converges, `least` elsewhere.
    ///
    /// # Preconditions
    /// `range` is not empty; the components of `reach` are finite and not negative; `least` > 0; `f` returns no NaN.
    ///
    /// # Cost
    /// One evaluation of `f` per step, at most [`EXTREMUM_MAX_STEPS`] + 1, usually 3 to 10; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Box2, Extremum, Vec2};
    ///
    /// // (x² − 1)² + y² has its minima at (±1, 0) and a saddle in the origin, off which the search leads.
    /// let f = |p: Vec2| {
    ///     let a = p.x * p.x - 1.0;
    ///     let slope = Vec2::new(4.0 * p.x * a, 2.0 * p.y);
    ///     (a * a + p.y * p.y, slope, [[12.0 * p.x * p.x - 4.0, 0.0], [0.0, 2.0]])
    /// };
    /// let range = Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0));
    /// let low = Extremum::descend(f, Vec2::ZERO, range, Vec2::new(0.5, 0.5), 1e-6);
    /// assert!((low.x.abs() - 1.0).abs() < 1e-9 && low.y.abs() < 1e-9);
    /// // Over x ≤ 0.5 it ends on that side.
    /// let range = Box2::new(Vec2::new(0.1, -3.0), Vec2::new(0.5, 3.0));
    /// assert_eq!(Extremum::descend(f, Vec2::new(0.2, 1.0), range, Vec2::new(0.5, 0.5), 1e-6).x, 0.5);
    /// ```
    pub fn descend(
        mut f: impl FnMut(Vec2) -> (f64, Vec2, [[f64; 2]; 2]),
        start: Vec2,
        range: Box2,
        reach: Vec2,
        least: f64,
    ) -> Vec2 {
        assert!(!range.is_empty(), "a rectangle to search, got the empty box");
        assert!(
            reach.is_finite() && reach.x >= 0.0 && reach.y >= 0.0,
            "how far a first step may go, got {reach:?}"
        );
        assert!(least > 0.0, "a share of the reach above 0, got {least}");
        // The derivatives by the variables measured in the reach.
        let mut model = |at: Vec2| {
            let (value, slope, bend) = f(at);
            assert!(
                !value.is_nan(),
                "the function of a search of its minimum is a number at {at:?}"
            );
            let slope = Vec2::new(slope.x * reach.x, slope.y * reach.y);
            let across = bend[0][1] * reach.x * reach.y;
            let bend = [bend[0][0] * reach.x * reach.x, across, bend[1][1] * reach.y * reach.y];
            (value, slope, bend)
        };
        let mut at = range.held(start);
        let (mut value, mut slope, mut bend) = model(at);
        let mut trusted = 1.0;
        for _ in 0..EXTREMUM_MAX_STEPS {
            let is_held = |axis: usize| {
                let (x, along) = (at.component(axis), slope.component(axis));
                reach.component(axis) == 0.0
                    || (x <= range.min.component(axis) && along > 0.0)
                    || (x >= range.max.component(axis) && along < 0.0)
            };
            let step = match (is_held(0), is_held(1)) {
                (true, true) => break,
                (true, false) => Vec2::new(0.0, step_along(slope.y, bend[2], trusted)),
                (false, true) => Vec2::new(step_along(slope.x, bend[0], trusted), 0.0),
                (false, false) => step_within(slope, bend, trusted),
            };
            let next = range.held(at + Vec2::new(step.x * reach.x, step.y * reach.y));
            let moved = |axis: usize| match reach.component(axis) {
                0.0 => 0.0,
                reach => (next.component(axis) - at.component(axis)) / reach,
            };
            let moved = Vec2::new(moved(0), moved(1));
            let length = moved.length();
            if length <= least {
                break;
            }
            let there = model(next);
            if there.0 < value {
                let bent =
                    bend[0] * moved.x * moved.x + 2.0 * bend[1] * moved.x * moved.y + bend[2] * moved.y * moved.y;
                let foreseen = -(slope.dot(moved) + bent / 2.0);
                let fallen = value - there.0;
                if fallen >= TRUSTED.0 * foreseen {
                    trusted = trusted.max(2.0 * length);
                } else if fallen < TRUSTED.1 * foreseen {
                    trusted = length / 2.0;
                }
                at = next;
                (value, slope, bend) = there;
            } else {
                trusted = length / 4.0;
            }
        }
        at
    }
}

/// The step to the minimum of `slope` · s + `bend` · s² / 2 over |s| ≤ `trusted`; where the slope is 0 and the function
/// not convex, to one of the two ends.
fn step_along(slope: f64, bend: f64, trusted: f64) -> f64 {
    if bend > 0.0 && slope.abs() <= bend * trusted {
        -slope / bend
    } else if slope > 0.0 {
        -trusted
    } else {
        trusted
    }
}

/// The step to about the minimum of the quadratic model with the gradient `slope` and the Hessian [[a, b], [b, c]]
/// (`bend`) over the disc of the radius `trusted`: the minimum itself where the model is convex and it lies within;
/// else the place on the circle where the gradient of the model points inwards, −(H + λ)⁻¹ · slope for the λ that gives
/// this length, and where no λ does, as the slope has no part in the direction the model bends down in, that direction
/// besides.
///
/// # Cost
/// One arctangent, one sine and cosine, and where the step is cut to the circle [`LENGTH_HALVINGS`] halvings of a few
/// operations.
fn step_within(slope: Vec2, [a, b, c]: [f64; 3], trusted: f64) -> Vec2 {
    let eigen = SymmetricEigen2::new(a, b, c);
    let (stiff, soft) = (eigen.axis(), eigen.axis().perpendicular());
    let (along_stiff, along_soft) = (slope.dot(stiff), slope.dot(soft));
    // The step in the directions of the eigenvectors with λ added to the eigenvalues; none along a direction the model
    // does not bend up in with it, which only rounding leaves of the lower end of λ.
    let shifted = |shift: f64| {
        let part = |slope: f64, bend: f64| match bend + shift {
            bend if bend > 0.0 => -slope / bend,
            _ => 0.0,
        };
        Vec2::new(part(along_stiff, eigen.larger()), part(along_soft, eigen.smaller()))
    };
    let is_convex = eigen.smaller() > 0.0;
    let mut step = shifted(0.0);
    if !is_convex || step.length() > trusted {
        // The step gets shorter as λ grows; from |slope| / `trusted` above the lower end on it is within the disc.
        let mut low = (-eigen.smaller()).max(0.0);
        let mut high = low + slope.length() / trusted;
        for _ in 0..LENGTH_HALVINGS {
            let middle = (low + high) / 2.0;
            if shifted(middle).length() > trusted {
                low = middle;
            } else {
                high = middle;
            }
        }
        step = shifted(high);
        let left = trusted * trusted - step.dot(step);
        if eigen.smaller() < 0.0 && left > 0.0 {
            let rest = sqrt(left);
            step.y += if along_soft > 0.0 { -rest } else { rest };
        }
    }
    stiff * step.x + soft * step.y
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

    /// A rectangle that bounds nothing in the tests that do not ask for bounds.
    const WIDE: Box2 = Box2 {
        min: Vec2 { x: -50.0, y: -50.0 },
        max: Vec2 { x: 50.0, y: 50.0 },
    };

    /// The reach and the least step of the tests.
    const REACH: Vec2 = Vec2 { x: 0.5, y: 0.5 };
    const LEAST: f64 = 1e-6;

    /// The bent valley (1 − x)² + 100 (y − x²)², whose minimum is 0 at (1, 1).
    fn valley(p: Vec2) -> (f64, Vec2, [[f64; 2]; 2]) {
        let (a, b) = (1.0 - p.x, p.y - p.x * p.x);
        let across = -400.0 * p.x;
        (
            a * a + 100.0 * b * b,
            Vec2::new(-2.0 * a - 400.0 * p.x * b, 200.0 * b),
            [[2.0 - 400.0 * (p.y - 3.0 * p.x * p.x), across], [across, 200.0]],
        )
    }

    #[test]
    fn the_descent_follows_a_narrow_bent_valley_in_few_steps() {
        for start in [Vec2::new(-1.2, 1.0), Vec2::new(0.0, 3.0), Vec2::new(-2.0, -2.0)] {
            let mut evaluations = 0;
            let counted = |p: Vec2| {
                evaluations += 1;
                valley(p)
            };
            let low = Extremum::descend(counted, start, WIDE, REACH, LEAST);
            assert!(low.coincides(Vec2::new(1.0, 1.0), 1e-6), "from {start:?}: {low:?}");
            assert!(evaluations < 40, "{evaluations} evaluations from {start:?}");
        }
    }

    #[test]
    fn the_descent_leaves_a_maximum_and_a_saddle_where_the_slope_is_0() {
        // cos x + cos y falls from the origin to a minimum at (±π, ±π), with a saddle at (π, 0).
        let waves = |p: Vec2| {
            let (cx, cy) = (crate::cos(p.x), crate::cos(p.y));
            let slope = Vec2::new(-crate::sin(p.x), -crate::sin(p.y));
            (cx + cy, slope, [[-cx, 0.0], [0.0, -cy]])
        };
        for start in [Vec2::ZERO, Vec2::new(std::f64::consts::PI, 0.0), Vec2::new(0.3, 0.0)] {
            let low = Extremum::descend(waves, start, WIDE, REACH, LEAST);
            assert!((waves(low).0 + 2.0).abs() < 1e-11, "from {start:?}: {low:?}");
        }
    }

    #[test]
    fn the_descent_ends_on_a_side_beyond_which_the_function_falls() {
        // The valley over x ≤ 0.5: its lowest place there is (0.5, 0.25).
        let range = Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(0.5, 2.0));
        let low = Extremum::descend(valley, Vec2::new(-1.2, 1.0), range, REACH, LEAST);
        assert!(low.coincides(Vec2::new(0.5, 0.25), 1e-6), "{low:?}");
        // A plane falls into a corner, also from a start outside the range.
        let plane = |p: Vec2| (p.x + 2.0 * p.y, Vec2::new(1.0, 2.0), [[0.0; 2]; 2]);
        let corner = Extremum::descend(plane, Vec2::new(9.0, 9.0), range, REACH, LEAST);
        assert_eq!(corner, range.min);
    }

    #[test]
    fn a_variable_without_reach_or_without_effect_ends_the_descent_all_the_same() {
        // With no reach in x the place stays at its x and falls in y alone.
        let low = Extremum::descend(valley, Vec2::new(0.5, 2.0), WIDE, Vec2::new(0.0, 0.5), LEAST);
        assert!(low.x == 0.5 && (low.y - 0.25).abs() < 1e-6, "{low:?}");
        // A function of y alone, as a surface at a pole, whose direction around it goes nowhere.
        let pole = |p: Vec2| (p.y * p.y, Vec2::new(0.0, 2.0 * p.y), [[0.0, 0.0], [0.0, 2.0]]);
        let mut evaluations = 0;
        let counted = |p: Vec2| {
            evaluations += 1;
            pole(p)
        };
        let low = Extremum::descend(counted, Vec2::new(1.0, 3.0), WIDE, REACH, LEAST);
        assert!(low.y.abs() < 1e-6 && evaluations < 30, "{low:?} after {evaluations}");
    }

    #[test]
    fn the_descent_never_ends_above_its_start_and_ends_where_every_small_step_climbs() {
        // Sums of waves with random phases, which have maxima, saddles and minima everywhere.
        let mut random = crate::SplitMix64::new(23);
        for _ in 0..500 {
            let waves: [(Vec2, f64); 4] = std::array::from_fn(|_| {
                let way = Vec2::new(random.between(-3.0, 3.0), random.between(-3.0, 3.0));
                (way, random.between(0.0, 6.0))
            });
            let f = |p: Vec2| {
                let (mut value, mut slope, mut bend) = (0.0, Vec2::ZERO, [[0.0; 2]; 2]);
                for (way, phase) in waves {
                    let (sin, cos) = crate::sin_cos(way.dot(p) + phase);
                    value += sin;
                    slope = slope + way * cos;
                    bend[0][0] -= sin * way.x * way.x;
                    bend[0][1] -= sin * way.x * way.y;
                    bend[1][1] -= sin * way.y * way.y;
                }
                bend[1][0] = bend[0][1];
                (value, slope, bend)
            };
            let range = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
            let start = Vec2::new(random.between(-1.0, 1.0), random.between(-1.0, 1.0));
            let low = Extremum::descend(f, start, range, REACH, LEAST);
            let value = f(low).0;
            assert!(range.contains(low) && value <= f(start).0, "{low:?} from {start:?}");
            for k in 0..16 {
                let (sin, cos) = crate::sin_cos(f64::from(k) * std::f64::consts::TAU / 16.0);
                let beside = range.held(low + Vec2::new(cos, sin) * 1e-3);
                assert!(
                    f(beside).0 >= value - 1e-9,
                    "{low:?} from {start:?}, lower at {beside:?}"
                );
            }
        }
    }

    #[test]
    #[should_panic(expected = "how far a first step may go")]
    fn a_reach_below_0_is_a_bug() {
        Extremum::descend(valley, Vec2::ZERO, WIDE, Vec2::new(-1.0, 1.0), LEAST);
    }
}
