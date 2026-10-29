//! Zeros of a function isolated by a Lipschitz constant: a cell around a point p whose every point lies within the
//! distance h of p holds no zero of f if |f(p)| > L · h, for L a Lipschitz constant of f over the cell. In one variable
//! the cells are intervals, halved where they cannot be excluded; in more variables the caller subdivides and asks
//! [`Lipschitz::excludes`], the same rule.
//!
//! Proof of the rule: |f(x) − f(p)| ≤ L · |x − p| ≤ L · h for every x of the cell, so |f(x)| ≥ |f(p)| − L · h > 0.
//!
//! Unlike sampling, the isolation proves where no zero lies and refines only where one may lie; it finds a double zero
//! (a touch, no change of sign) as an interval it cannot exclude, where sampling sees two values of the same sign and
//! misses it.

use crate::accuracy::parameter_resolution_at;
use crate::roots::Roots;
use crate::solve::SolveError;

/// An interval [t0, t1] of the parameter with the values f0 = f(t0) and f1 = f(t1) of the function there, so that the
/// caller need not evaluate the ends again.
///
/// Invariant: t0 < t1. Established by [`Lipschitz::isolate`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Enclosure {
    /// The start of the interval.
    pub t0: f64,
    /// The end of the interval.
    pub t1: f64,
    /// f(t0).
    pub f0: f64,
    /// f(t1).
    pub f1: f64,
}

/// A place where a function may vanish, as [`Lipschitz::isolate`] leaves it: an interval that the Lipschitz constant
/// cannot exclude, made of leaves of the halving no wider than asked.
///
/// Decision: an enum of two variants, because the caller treats them differently: a root is a point (refined to the
/// target), where a curve crosses a surface; a touch is an interval in which f may vanish without a change of sign (a
/// double zero, or a minimum of |f| below L · h), where the caller has to decide with more than the values of f, e.g.
/// by the distance of the minimum. Both carry the values of f at the ends of their interval. Rejected: one type with a
/// flag and an optional root (the root would exist exactly for one value of the flag); a list of roots and a separate
/// list of touches (the caller would merge them again to walk the parameter in order).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Isolated {
    /// f changes sign over the enclosure; `t` is the root in it, refined to the target.
    Root {
        /// The root.
        t: f64,
        /// The interval with the change of sign.
        enclosure: Enclosure,
    },
    /// f does not change sign over the enclosure, but may vanish in it: neighbouring leaves of the halving that could
    /// not be excluded, without a change of sign among them.
    Touch(Enclosure),
}

impl Isolated {
    /// The interval of the place, with the values of f at its ends.
    pub fn enclosure(&self) -> &Enclosure {
        match self {
            Isolated::Root { enclosure, .. } | Isolated::Touch(enclosure) => enclosure,
        }
    }
}

/// Isolation of zeros by a Lipschitz constant.
pub enum Lipschitz {}

impl Lipschitz {
    /// True if a cell holds surely no zero of f: |f(p)| > L · h, where `value` is f(p) at a point p of the cell,
    /// `constant` L a Lipschitz constant of f over the cell and `reach` h the largest distance from p to a point of
    /// the cell (half the width of an interval about its middle, half the diagonal of a rectangle about its centre).
    /// Strict: a value of exactly L · h may belong to a zero on the rim of the cell.
    ///
    /// # Preconditions
    /// L is a Lipschitz constant of f over the cell (not checked: a violation is a bug of the caller); h ≥ 0.
    ///
    /// # Cost
    /// O(1).
    pub fn excludes(value: f64, constant: f64, reach: f64) -> bool {
        value.abs() > constant * reach
    }

    /// Every place in [a, b] where f may vanish, ascending: the interval is halved recursively, and a part [c, d]
    /// falls away where [`Lipschitz::excludes`] holds for f at its middle with the reach (d − c) / 2; a part that does
    /// not fall away is halved while it is wider than `width`. The leaves (parts not wider than `width` that are not
    /// excluded) that share an end form a run. Each change of sign within a run, between neighbouring values at the
    /// ends and the middles of its leaves, gives an [`Isolated::Root`], refined by [`Roots::find_in`] to |f| <
    /// `target`; a run without a change of sign gives one [`Isolated::Touch`]. A value of exactly 0 counts as
    /// positive, so that a root on the boundary of two leaves is found once. Deterministic: the parts are visited in a
    /// fixed order.
    ///
    /// Decision: a run is judged as a whole, not each leaf. Where L exceeds the slope s of f at a simple root, the
    /// leaves beside the leaf of the root cannot be excluded either (|f| stays below L · h over about L / s leaves);
    /// they belong to the root, not to touches of their own. So a touch beside a root within one run, closer than
    /// the run is wide, is not reported: below the resolution that L and `width` give, f is near zero over the whole
    /// run, and a root there says more than a touch. Rejected: a leaf without a change of sign as a touch of its own,
    /// which reported every simple root with a touch on either side.
    ///
    /// # Preconditions
    /// a < b, both finite; f is finite on [a, b] and returns its value and its derivative (the derivative only serves
    /// the refinement of roots); `constant` L ≥ 0 is a Lipschitz constant of f on [a, b] (not checked: a violation is
    /// a bug of the caller, and zeros may be lost); `width` is wider than the parameter resolution at a and b, so
    /// that every middle lies strictly inside its part; `target` ≥ 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the refinement of a root does not converge (see [`Roots::find_in`]), which
    /// needs f to return NaN.
    ///
    /// # Cost
    /// Two evaluations for the ends and one per part visited, plus those of the refinement per root, and one
    /// allocation each for the stack and the result. A part at depth j has the width w_j = (b − a) / 2^j and is
    /// visited only if its parent was not excluded, i.e. |f| ≤ L · w_j at the middle of the parent. Near a simple
    /// zero with slope s that holds for about L / s parents per level; near a double zero within a stretch that
    /// shrinks like the square root of w_j. So k places that cannot be excluded cost O(k · log₂((b − a) / `width`))
    /// evaluations, with a factor that grows with the overestimate L / s; a function that stays far from zero is
    /// excluded after a few levels.
    pub fn isolate(
        mut f: impl FnMut(f64) -> (f64, f64),
        a: f64,
        b: f64,
        constant: f64,
        width: f64,
        target: f64,
    ) -> Result<Vec<Isolated>, SolveError> {
        assert!(
            a < b && a.is_finite() && b.is_finite(),
            "zeros are isolated in a finite interval a < b, got [{a}, {b}]"
        );
        assert!(constant >= 0.0, "a Lipschitz constant is not negative, got {constant}");
        assert!(
            width > parameter_resolution_at(a.abs().max(b.abs())),
            "the width of the leaves of an isolation lies above the parameter resolution, got {width} on [{a}, {b}]"
        );
        assert!(
            target >= 0.0,
            "the target of the refinement of a root is not negative, got {target}"
        );
        let whole = Enclosure {
            t0: a,
            t1: b,
            f0: f(a).0,
            f1: f(b).0,
        };
        let mut found: Vec<Isolated> = Vec::new();
        let mut run: Option<Run> = None;
        // The parts still to judge, the leftmost on top, so that leaves are reached in ascending order.
        let mut stack = vec![whole];
        while let Some(part) = stack.pop() {
            let half = (part.t1 - part.t0) / 2.0;
            let tm = part.t0 + half;
            let fm = f(tm).0;
            assert!(
                part.f0.is_finite() && part.f1.is_finite() && fm.is_finite(),
                "the function of an isolation is finite, got f({tm}) = {fm} in {part:?}"
            );
            if Lipschitz::excludes(fm, constant, half) {
                continue;
            }
            let left = Enclosure {
                t0: part.t0,
                t1: tm,
                f0: part.f0,
                f1: fm,
            };
            let right = Enclosure {
                t0: tm,
                t1: part.t1,
                f0: fm,
                f1: part.f1,
            };
            if part.t1 - part.t0 > width {
                stack.push(right);
                stack.push(left);
                continue;
            }
            match &mut run {
                Some(r) if r.enclosure.t1 == part.t0 => {
                    r.enclosure.t1 = part.t1;
                    r.enclosure.f1 = part.f1;
                }
                _ => {
                    if let Some(r) = run.take() {
                        r.close(&mut found);
                    }
                    run = Some(Run {
                        enclosure: part,
                        crossed: false,
                    });
                }
            }
            for piece in [left, right] {
                if changes_sign(&piece) {
                    let t = Roots::find_in(&mut f, piece.t0, piece.t1, target)?;
                    found.push(Isolated::Root { t, enclosure: piece });
                    if let Some(r) = &mut run {
                        r.crossed = true;
                    }
                }
            }
        }
        if let Some(r) = run {
            r.close(&mut found);
        }
        Ok(found)
    }
}

/// Leaves of [`Lipschitz::isolate`] that share their ends, and whether f changes sign within them.
///
/// Invariant: `enclosure` spans the leaves, with the values at its ends. Established by [`Lipschitz::isolate`].
struct Run {
    enclosure: Enclosure,
    crossed: bool,
}

impl Run {
    /// Ends the run: its roots are found already; without one it is a touch.
    fn close(self, found: &mut Vec<Isolated>) {
        if !self.crossed {
            found.push(Isolated::Touch(self.enclosure));
        }
    }
}

/// True if f changes sign over the enclosure, a value of 0 counting as positive.
fn changes_sign(e: &Enclosure) -> bool {
    (e.f0 < 0.0) != (e.f1 < 0.0)
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::f64::consts::PI;

    use super::*;
    use crate::math::{cos, sin, sqrt};

    /// The polynomial with the power coefficients `c` (c[i] belongs to xⁱ) and its derivative at x, by Horner.
    fn horner(c: &[f64], x: f64) -> (f64, f64) {
        let (mut value, mut slope) = (0.0, 0.0);
        for &k in c.iter().rev() {
            slope = slope * x + value;
            value = value * x + k;
        }
        (value, slope)
    }

    /// A Lipschitz constant of the polynomial with the power coefficients `c` on [−r, r]: Σ i · |cᵢ| · r^(i−1), the
    /// bound of |p′| by the triangle inequality.
    fn lipschitz_of(c: &[f64], r: f64) -> f64 {
        let mut power = 1.0;
        let mut sum = 0.0;
        for (i, &k) in c.iter().enumerate().skip(1) {
            sum += i as f64 * k.abs() * power;
            power *= r;
        }
        sum
    }

    /// The power coefficients of the product of (x − r) over `roots`.
    fn with_roots(roots: &[f64]) -> Vec<f64> {
        let mut c = vec![1.0];
        for &r in roots {
            let mut next = vec![0.0; c.len() + 1];
            for (i, &k) in c.iter().enumerate() {
                next[i] -= r * k;
                next[i + 1] += k;
            }
            c = next;
        }
        c
    }

    fn roots_of(found: &[Isolated]) -> Vec<f64> {
        found
            .iter()
            .filter_map(|p| match p {
                Isolated::Root { t, .. } => Some(*t),
                Isolated::Touch(_) => None,
            })
            .collect()
    }

    fn touches_of(found: &[Isolated]) -> Vec<Enclosure> {
        found
            .iter()
            .filter_map(|p| match p {
                Isolated::Touch(e) => Some(*e),
                Isolated::Root { .. } => None,
            })
            .collect()
    }

    /// The general way the isolation replaces: f at `samples` + 1 equidistant points, every change of sign between
    /// neighbours refined with [`Roots::find_in`].
    fn sampled_roots(f: impl Fn(f64) -> (f64, f64), a: f64, b: f64, samples: usize, target: f64) -> Vec<f64> {
        let at = |i: usize| a + (b - a) * i as f64 / samples as f64;
        let mut roots = Vec::new();
        for i in 0..samples {
            let (x0, x1) = (at(i), at(i + 1));
            let (f0, f1) = (f(x0).0, f(x1).0);
            if (f0 < 0.0) != (f1 < 0.0) {
                roots.push(Roots::find_in(&f, x0, x1, target).expect("converges"));
            }
        }
        roots
    }

    #[test]
    fn excludes_a_cell_whose_value_exceeds_the_constant_times_the_reach() {
        assert!(Lipschitz::excludes(2.1, 1.0, 2.0));
        assert!(Lipschitz::excludes(-2.1, 1.0, 2.0));
        // On the boundary a zero may lie on the rim of the cell.
        assert!(!Lipschitz::excludes(2.0, 1.0, 2.0));
        assert!(!Lipschitz::excludes(0.0, 0.0, 1.0));
        // f(x, y) = x² + y² − 1 over the unit square about (3, 3): |∇f| = 2 · |(x, y)| ≤ 2 · |(3.5, 3.5)| on it, the
        // reach √2 / 2, so L · h = 7 < f(3, 3) = 17.
        let reach = sqrt(2.0) / 2.0;
        assert!(Lipschitz::excludes(17.0, 2.0 * sqrt(24.5), reach));
        // About (0.5, 0.5) the circle runs through the square: f = −0.5 there, L · h = 2 · √2 · √2 / 2 = 2.
        assert!(!Lipschitz::excludes(-0.5, 2.0 * sqrt(2.0), reach));
    }

    #[test]
    fn finds_every_simple_root_of_a_polynomial_and_nothing_else() {
        let roots = [0.1, 0.3, 0.7, -2.0];
        let c = with_roots(&roots);
        let found =
            Lipschitz::isolate(|x| horner(&c, x), 0.0, 1.0, lipschitz_of(&c, 1.0), 1e-3, 1e-15).expect("converges");
        let t = roots_of(&found);
        assert_eq!(t.len(), 3, "{found:?}");
        assert!(touches_of(&found).is_empty(), "{found:?}");
        for (t, r) in t.iter().zip([0.1, 0.3, 0.7]) {
            assert!((t - r).abs() < 1e-14, "{t} against {r}");
        }
        for p in &found {
            let e = p.enclosure();
            assert!(e.t1 - e.t0 <= 1e-3 && e.f0 == horner(&c, e.t0).0 && e.f1 == horner(&c, e.t1).0);
        }
    }

    #[test]
    fn a_double_root_is_one_touch_that_holds_it() {
        // (x − 0.5)² (x + 1), evaluated as the product: never negative on [0, 1], so no change of sign anywhere.
        let f = |x: f64| ((x - 0.5) * (x - 0.5) * (x + 1.0), (x - 0.5) * (3.0 * x + 1.5));
        let constant = 2.0;
        let found = Lipschitz::isolate(f, 0.0, 1.0, constant, 1e-6, 0.0).expect("converges");
        assert_eq!(found.len(), 1, "{found:?}");
        let Isolated::Touch(e) = found[0] else {
            panic!("a touch, got {found:?}");
        };
        assert!(e.t0 < 0.5 && 0.5 < e.t1, "{e:?}");
        // The leaves not excluded lie where (x − 0.5)² · 1.5 ≤ L · h, h at most half the width.
        let reach = sqrt(constant * 0.5e-6);
        assert!(e.t1 - e.t0 <= 4.0 * reach, "{e:?}");
    }

    #[test]
    fn a_minimum_above_zero_is_a_touch_only_below_the_constant_times_the_reach() {
        let width = 1e-4;
        let constant = 1.0;
        let f = |lift: f64| move |x: f64| ((x - 0.5) * (x - 0.5) + lift, 2.0 * (x - 0.5));
        // Every leaf is at most `width` wide, so its reach is at most width / 2: a minimum above L · width / 2 is
        // excluded at the latest at the leaves.
        let high =
            Lipschitz::isolate(f(1.01 * constant * width / 2.0), 0.0, 1.0, constant, width, 0.0).expect("converges");
        assert!(high.is_empty(), "{high:?}");
        // A minimum far below the reach of the smallest leaves cannot be excluded: a touch that holds it.
        let low = Lipschitz::isolate(f(constant * width / 1000.0), 0.0, 1.0, constant, width, 0.0).expect("converges");
        assert_eq!(low.len(), 1, "{low:?}");
        assert!(
            matches!(low[0], Isolated::Touch(e) if e.t0 < 0.5 && 0.5 < e.t1),
            "{low:?}"
        );
    }

    #[test]
    fn many_roots_cost_far_fewer_evaluations_than_sampling_at_the_same_resolution() {
        // sin over ten periods from 0.5: twenty simple roots with slope 1, L = 1.
        let (a, b) = (0.5, 0.5 + 20.0 * PI);
        let width = 1e-3;
        let count = Cell::new(0usize);
        let f = |x: f64| {
            count.set(count.get() + 1);
            (sin(x), cos(x))
        };
        let found = Lipschitz::isolate(f, a, b, 1.0, width, 1e-15).expect("converges");
        let t = roots_of(&found);
        assert_eq!(t.len(), 20, "{found:?}");
        // The refinement stops where its bracket reaches the parameter resolution.
        for (k, t) in t.iter().enumerate() {
            let root = (k + 1) as f64 * PI;
            assert!((t - root).abs() <= parameter_resolution_at(root), "{t} against {root}");
        }
        // Sampling at the resolution of the leaves needs (b − a) / width ≈ 63,000 evaluations. The isolation visits
        // about two parts per root and level below the first few levels (where all parts are visited), over
        // log₂((b − a) / width) ≈ 16 levels, plus a few steps of Newton per root: below a thousand (744 measured), a
        // fiftieth of the sampling with a margin for the levels near the top.
        let sampling = ((b - a) / width) as usize;
        assert!(count.get() * 50 < sampling, "{} evaluations", count.get());
    }

    #[test]
    fn a_constant_too_large_finds_the_same_roots_with_more_evaluations() {
        let (a, b) = (0.5, 0.5 + 6.0 * PI);
        let isolate = |constant: f64| {
            let count = Cell::new(0usize);
            let f = |x: f64| {
                count.set(count.get() + 1);
                (sin(x), cos(x))
            };
            let found = Lipschitz::isolate(f, a, b, constant, 1e-4, 1e-15).expect("converges");
            (roots_of(&found), count.get())
        };
        let (tight, tight_count) = isolate(1.0);
        let (loose, loose_count) = isolate(10.0);
        assert_eq!(tight.len(), 6);
        assert_eq!(tight, loose);
        assert!(loose_count > tight_count, "{loose_count} against {tight_count}");
    }

    /// The special case against the general one: the isolation finds the roots that dense sampling and refinement
    /// find, within the target.
    #[test]
    fn the_isolation_finds_the_roots_of_dense_sampling() {
        let c = with_roots(&[-0.9, -0.35, 0.05, 0.4, 0.42, 0.8]);
        let constant = lipschitz_of(&c, 1.0);
        let isolated = roots_of(&Lipschitz::isolate(|x| horner(&c, x), -1.0, 1.0, constant, 1e-3, 1e-15).expect("ok"));
        let sampled = sampled_roots(|x| horner(&c, x), -1.0, 1.0, 20_000, 1e-15);
        assert_eq!(isolated.len(), sampled.len(), "{isolated:?} against {sampled:?}");
        for (x, y) in isolated.iter().zip(&sampled) {
            assert!((x - y).abs() < 1e-12, "{x} against {y}");
        }
    }

    #[test]
    fn a_root_on_the_boundary_of_two_leaves_is_found_once() {
        // The middle of [0, 1] is a root: f is 0 there exactly, which counts as positive.
        let found = Lipschitz::isolate(|x| (x - 0.5, 1.0), 0.0, 1.0, 1.0, 0.01, 0.0).expect("converges");
        assert_eq!(roots_of(&found), vec![0.5]);
        assert!(touches_of(&found).is_empty());
    }

    #[test]
    fn touching_leaves_are_merged() {
        // f ≡ 0 is excluded nowhere: one touch over the whole interval.
        let found = Lipschitz::isolate(|_| (0.0, 0.0), -1.0, 3.0, 0.0, 0.1, 0.0).expect("converges");
        assert_eq!(
            found,
            vec![Isolated::Touch(Enclosure {
                t0: -1.0,
                t1: 3.0,
                f0: 0.0,
                f1: 0.0
            })]
        );
    }

    #[test]
    fn a_function_far_from_zero_is_excluded_at_once() {
        let count = Cell::new(0usize);
        let f = |x: f64| {
            count.set(count.get() + 1);
            (2.0 + sin(x), cos(x))
        };
        let found = Lipschitz::isolate(f, 0.0, 1.0, 1.0, 1e-6, 0.0).expect("converges");
        assert!(found.is_empty());
        assert_eq!(count.get(), 3, "the ends and the middle");
    }

    #[test]
    #[should_panic(expected = "finite")]
    fn a_function_that_is_not_finite_is_a_bug() {
        let _ = Lipschitz::isolate(|x| (1.0 / x, 0.0), 0.0, 1.0, 1.0, 0.1, 0.0);
    }
}
