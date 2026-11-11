//! Zeros of a function isolated by a Lipschitz constant: a cell around a point p whose every point lies within the
//! distance h of p holds no zero of f if |f(p)| > L · h + ε, for L a Lipschitz constant of f over the cell and ε the
//! accuracy to which the caller knows f (a zero is a value within ε). In one variable the cells are intervals, halved
//! where they cannot be excluded; in more variables the caller subdivides and asks [`Lipschitz::excludes`], the same
//! rule.
//!
//! Proof of the rule: |f(x) − f(p)| ≤ L · |x − p| ≤ L · h for every x of the cell, so |f(x)| ≥ |f(p)| − L · h > ε.
//! Without ε a zero on the rim of a cell, where |f(p)| = L · h exactly, is kept in exact arithmetic only: in floating
//! point the rounding of f(p) and of L · h decides, and a zero at a middle of the halving (a crossing at a quarter of
//! a period, say) is lost on both sides.
//!
//! Unlike sampling, the isolation proves where no zero lies and refines only where one may lie; it finds a double zero
//! (a touch, no change of sign) as an interval it cannot exclude, where sampling sees two values of the same sign and
//! misses it.
//!
//! The same rule on one side covers where f may be at most zero ([`Lipschitz::cover`]): a cell holds no point with
//! f ≤ 0 if f(p) > L · h, and every point of it has f < 0 if f(p) < −L · h.
//!
//! Comparisons with operators: lower bounds against the best value so far, in a search whose bounds are conservative. A
//! cell is dropped only where its bound proves it, so a tie changes the order of the work, not the result within the
//! target.

use crate::Vec3;
use crate::accuracy::parameter_resolution_at;
use crate::bound::UpperBound;
use crate::range::Range;
use crate::roots::Roots;
use crate::solve::SolveError;

/// The most parts one isolation visits ([`Lipschitz::isolate_curved`]) before it gives up: 65,536. An isolation costs
/// about log₂((b − a) / width) parts per place times the overestimate L / s of the slope at a simple zero; the largest
/// one the part tests need took 29,775 parts (a rim of a blend over 34 levels against a plane), and the limit leaves
/// twice that. More parts mean that f stays near zero, beyond the target, along a stretch of millions of leaves: the
/// parameter line of a surface along another one within the tolerance, which the leaves cannot tell from a zero and
/// which took a fillet minutes of evaluations of a procedural surface (bug report 2026-11-09-021225 at a radius of
/// 49). Then the isolation fails, and its caller takes the way that decides such a stretch as a whole. Depends on the
/// cost of an evaluation of f: at some 5 µs for a procedural surface, the limit bounds an isolation by about a third
/// of a second. Measured on that fillet: 16,384 parts took 4.0 s and failed a pocket of the part tests whose
/// isolation needs more, 131,072 took 6.6 s.
pub const ISOLATION_MAX_PARTS: usize = 65_536;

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

/// The steps of a walkthrough of an isolation: per depth of the halving the parts as (middle, f at the middle, reach),
/// by what became of them, then the places found.
/// What became of a part of an isolation.
#[derive(Clone, Copy, PartialEq, Eq)]
enum PartOutcome {
    /// It cannot hold a zero.
    Excluded,
    /// It is wider than the width and was halved.
    Halved,
    /// It is not wider than the width and may hold a zero.
    Leaf,
}

/// A part of an isolation as a step shows it.
struct JudgedPart {
    /// How often the interval was halved to reach it.
    depth: u32,
    outcome: PartOutcome,
    /// Its middle, the value of f there, and its reach.
    middle: Vec3,
}

/// The steps of an isolation: one per depth of the halving, and the places they lead to.
fn step_isolation(log: &[JudgedPart], constant: f64, width: f64, target: f64, found: &[Isolated]) {
    use pm_trace::{Module, Tagged, Trace};
    let Some(last) = log.iter().map(|e| e.depth).max() else {
        return;
    };
    for depth in 0..=last {
        Trace::step(Module::Numerics, "num.isolate", || {
            let of = |outcome: PartOutcome| -> Vec<Vec3> {
                log.iter()
                    .filter(|e| e.depth == depth && e.outcome == outcome)
                    .map(|e| e.middle)
                    .collect()
            };
            let (out, halved, leaves) = (
                of(PartOutcome::Excluded),
                of(PartOutcome::Halved),
                of(PartOutcome::Leaf),
            );
            let reach = log.iter().find(|e| e.depth == depth).map_or(0.0, |e| e.middle.z);
            (
                format!(
                    "depth {depth}: {} parts of reach h = {reach:.5}, L·h + ε = {:.5}: {} excluded, {} halved, {} leaves \
                     (width {width:.2e})",
                    out.len() + halved.len() + leaves.len(),
                    constant * reach + target,
                    out.len(),
                    halved.len(),
                    leaves.len()
                ),
                vec![
                    Tagged::value("plot.excluded", crate::TracedPoints::new(out)),
                    Tagged::value("plot.halved", crate::TracedPoints::new(halved)),
                    Tagged::value("plot.leaf", crate::TracedPoints::new(leaves)),
                ],
            )
        });
    }
    Trace::step(Module::Numerics, "num.places", || {
        let mut enclosures = Vec::new();
        let mut roots = Vec::new();
        let mut kinds = Vec::new();
        for place in found {
            let e = place.enclosure();
            enclosures.push([Vec3::new(e.t0, e.f0, 0.0), Vec3::new(e.t1, e.f1, 0.0)]);
            match place {
                Isolated::Root { t, .. } => {
                    roots.push(Vec3::new(*t, 0.0, 0.0));
                    kinds.push(format!("Root t = {t:.6} in [{:.6}, {:.6}]", e.t0, e.t1));
                }
                Isolated::Touch(_) => kinds.push(format!("Touch in [{:.6}, {:.6}]", e.t0, e.t1)),
            }
        }
        let text = if kinds.is_empty() {
            "no place: every part excluded".to_string()
        } else {
            kinds.join("; ")
        };
        (
            text,
            vec![
                Tagged::value("plot.run", crate::TracedSegments(enclosures)),
                Tagged::value("plot.root", crate::TracedPoints::new(roots)),
            ],
        )
    });
}

/// The reach of the middle `middle` of [t0, t1] as computed: the larger distance to an end, rounded up, which bounds the
/// distance to every point of the part although the middle is rounded.
fn reach_of(t0: f64, t1: f64, middle: f64) -> f64 {
    Range::new(t0, t1).reach_from(middle).value()
}

/// Isolation of zeros by a Lipschitz constant.
pub enum Lipschitz {}

impl Lipschitz {
    /// True if a cell holds surely no zero of f, a zero being a value within `accuracy`: |f(p)| > L · h + ε, where
    /// `value` is f(p) at a point p of the cell, `constant` L a Lipschitz constant of f over the cell, `reach` h the
    /// largest distance from p to a point of the cell (half the width of an interval about its middle, half the
    /// diagonal of a rectangle about its centre) and `accuracy` ε the accuracy to which the caller knows f: the target
    /// of its refinement of a zero, the tolerance of a distance. Strict: a value of exactly L · h + ε may belong to a
    /// zero on the rim of the cell. L · h + ε is rounded up ([`UpperBound`]), so that the rule holds for the numbers
    /// as given, not only in exact arithmetic.
    ///
    /// Decision: the accuracy is an argument, not a rounding margin of this function. Only the caller knows how
    /// accurately it evaluates f (a coordinate of a curve to the parameter resolution, a projected distance to its
    /// target); without it a zero on the rim of a cell, |f(p)| = L · h in exact arithmetic, is lost by rounding
    /// wherever f runs at its Lipschitz bound (a line, a sinusoid at its steepest). Rejected: a relative margin of a
    /// few units in the last place, which misses the cancellation in f = c − level near a zero.
    ///
    /// # Preconditions
    /// L is a Lipschitz constant of f over the cell (not checked: a violation is a bug of the caller); h ≥ 0; ε ≥ 0.
    ///
    /// # Cost
    /// O(1).
    pub fn excludes(value: f64, constant: f64, reach: f64, accuracy: f64) -> bool {
        value.abs() > (UpperBound::new(constant) * UpperBound::new(reach) + UpperBound::new(accuracy)).value()
    }

    /// Every place in [a, b] where f may vanish, ascending: the interval is halved recursively, and a part [c, d]
    /// falls away where [`Lipschitz::excludes`] holds for f at its middle with the reach (d − c) / 2 and `target` as
    /// the accuracy (a zero is a value below the target, so no part that may hold one falls away); a part that does
    /// not fall away is halved while it is wider than `width`. The leaves (parts not wider than `width` that are not
    /// excluded) that share an end form a run. Within a run the values of f at the ends and the middles of its leaves
    /// are sampled in the order of t; a value within the target (|f| ≤ `target`, a zero to the caller) has no side,
    /// and each passage from a sample below −`target` to one above it or the reverse is a crossing, which gives an
    /// [`Isolated::Root`] refined by [`Roots::find_in`] between those two samples to |f| < `target`; a run without a
    /// crossing gives one [`Isolated::Touch`]. So a root at a sample is found once, and the noise of f about zero
    /// within the target (a sinusoid at its extremum on the level of the extremum) is a touch, not a crossing per
    /// flip of its sign. Deterministic: the parts are visited in a fixed order.
    ///
    /// Decision: a run is judged as a whole, not each leaf. Where L exceeds the slope s of f at a simple root, the
    /// leaves beside the leaf of the root cannot be excluded either (|f| stays below L · h over about L / s leaves);
    /// they belong to the root, not to touches of their own. So a touch beside a root within one run, closer than
    /// the run is wide, is not reported: below the resolution that L and `width` give, f is near zero over the whole
    /// run, and a root there says more than a touch. Rejected: a leaf without a change of sign as a touch of its own,
    /// which reported every simple root with a touch on either side.
    ///
    /// # Parameters
    /// - `f`: the function; returns f(t) and f'(t) at t.
    /// - `a`: the lower end of the interval.
    /// - `b`: the upper end of the interval.
    /// - `constant`: L, a bound of |f'| on [a, b]. A larger L costs evaluations, a smaller one can lose zeros.
    /// - `width`: the width below which a part is no longer halved; it decides how close two places can lie and still
    ///   be told apart.
    /// - `target`: the size of |f| that counts as zero, in the unit of f; also how accurately `f` is evaluated.
    ///
    /// # Returns
    /// The places in ascending order: [`Isolated::Root`] where f changes sign, [`Isolated::Touch`] where it may vanish
    /// without changing sign.
    ///
    /// # Preconditions
    /// a < b, both finite; f is finite on [a, b] and returns its value and its derivative (the derivative only serves
    /// the refinement of roots); `constant` L ≥ 0 is a Lipschitz constant of f on [a, b] (not checked: a violation is
    /// a bug of the caller, and zeros may be lost); `width` is wider than the parameter resolution at a and b, so
    /// that every middle lies strictly inside its part; `target` ≥ 0.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] where the refinement of a root does not converge (see [`Roots::find_in`]), which
    /// needs f to return NaN; and where the isolation visits more than [`ISOLATION_MAX_PARTS`] parts: f stays near
    /// zero (within L · `width` but beyond `target`) over a stretch far longer than `width`, e.g. a curve that runs
    /// along a surface within the tolerance, which this search cannot resolve leaf by leaf. The caller decides that
    /// stretch by other means.
    ///
    /// # Cost
    /// Two evaluations for the ends and one per part visited, plus those of the refinement per root, and one
    /// allocation each for the stack and the result. A part at depth j has the width w_j = (b − a) / 2^j and is
    /// visited only if its parent was not excluded, i.e. |f| ≤ L · w_j at the middle of the parent. Near a simple
    /// zero with slope s that holds for about L / s parents per level; near a double zero within a stretch that
    /// shrinks like the square root of w_j. So k places that cannot be excluded cost O(k · log₂((b − a) / `width`))
    /// evaluations, with a factor that grows with the overestimate L / s; a function that stays far from zero is
    /// excluded after a few levels.
    ///
    /// # Examples
    /// ```
    /// use pm_numerics::{Isolated, Lipschitz};
    ///
    /// // t² − 2 on [0, 2]: |f'| = |2t| ≤ 4, so L = 4 is a Lipschitz constant, and √2 is the one place.
    /// let f = |t: f64| (t * t - 2.0, 2.0 * t);
    /// let places = Lipschitz::isolate(f, 0.0, 2.0, 4.0, 1e-3, 1e-9).expect("f is finite");
    /// assert_eq!(places.len(), 1);
    /// let Isolated::Root { t, .. } = places[0] else {
    ///     panic!("f changes sign at √2");
    /// };
    /// assert!((t - 1.414_213_562).abs() < 1e-6);
    ///
    /// // (t − 1)² touches zero at 1 without changing sign: a touch, not a root.
    /// let g = |t: f64| ((t - 1.0) * (t - 1.0), 2.0 * (t - 1.0));
    /// let places = Lipschitz::isolate(g, 0.0, 2.0, 2.0, 1e-3, 1e-9).expect("g is finite");
    /// assert!(matches!(places[..], [Isolated::Touch(_)]));
    /// ```
    pub fn isolate(
        f: impl FnMut(f64) -> (f64, f64),
        a: f64,
        b: f64,
        constant: f64,
        width: f64,
        target: f64,
    ) -> Result<Vec<Isolated>, SolveError> {
        Lipschitz::isolate_curved(f, a, b, (constant, f64::INFINITY), width, target)
    }

    /// [`Lipschitz::isolate`] with a bound of |f″| as well, `curvature` in (L, M): a part of half width h falls away by
    /// the smaller of L and |f′(m)| + M · h at its middle m, the bound of |f′| on the part by the mean value theorem.
    /// Near a double zero the first test visits a stretch that shrinks like the square root of the width of a part, and
    /// leaves as narrow as the resolution of a level stand in a row there (a sinusoid that touches a level has a stretch
    /// of 10⁶ leaves within the resolution of 10⁻¹³); the second excludes a part at a distance of a few widths from the
    /// zero, and a part on which f stays within `target` by the same bound is a leaf whatever its width, so that a
    /// touch costs a few parts per level like a root.
    ///
    /// # Preconditions
    /// As for [`Lipschitz::isolate`]; f returns the derivative as well; M ≥ 0 bounds |f″| on [a, b], or is infinite.
    ///
    /// # Errors
    /// As for [`Lipschitz::isolate`].
    ///
    /// # Cost
    /// As for [`Lipschitz::isolate`], without the stretch about a double zero.
    pub fn isolate_curved(
        f: impl FnMut(f64) -> (f64, f64),
        a: f64,
        b: f64,
        (constant, curvature): (f64, f64),
        width: f64,
        target: f64,
    ) -> Result<Vec<Isolated>, SolveError> {
        Lipschitz::isolate_parts(f, a, b, (constant, curvature), (width, target), |_, _| false)
    }

    /// [`Lipschitz::isolate`] with a proof of monotonicity: `monotone(c, d)` is true where f is proven strictly
    /// monotone over the part [c, d], so that it holds at most one zero. Such a part falls away where f lies beyond
    /// the target on one side at both its ends; otherwise it is halved down to the leaves as before, but of its halves
    /// only those whose ends do not lie beyond the target on one side, without a test of the Lipschitz rule or a
    /// further proof: one value of f per level, to the leaf that holds the zero, whose samples give its crossing as for
    /// every leaf. The proof is asked of a part that is neither excluded nor narrow enough to be a leaf.
    ///
    /// Near a simple zero the Lipschitz rule visits about L / s parts per level down to the leaves (s the slope of f
    /// there), where a proof of monotonicity holds as soon as a part is narrow enough for its bounds of the slope to
    /// keep their sign, a width that depends on the angle of the crossing, not on the leaves: e.g. a curve that crosses
    /// a surface at a shallow angle, where L / s is large, visits one part per level below that width.
    ///
    /// Decision: down to the leaves within a proven part, not a leaf of its own width. A root refined in a part far
    /// wider than a leaf lies anywhere where |f| is below the target, which along a flat crossing is a stretch far longer
    /// than a leaf; the start points of a search moved by that much, and a round beside a round of a revolved part
    /// ended in an edge too short. In a leaf the root lies where the plain isolation puts it, within a leaf.
    ///
    /// # Preconditions
    /// As for [`Lipschitz::isolate`]; `monotone` is true only where f is strictly monotone over the part.
    ///
    /// # Errors
    /// As for [`Lipschitz::isolate`].
    ///
    /// # Cost
    /// As for [`Lipschitz::isolate`] at most, with a call of `monotone` per part that is halved there; below a part
    /// proven monotone one value of f per level.
    pub fn isolate_monotone(
        f: impl FnMut(f64) -> (f64, f64),
        a: f64,
        b: f64,
        (constant, width, target): (f64, f64, f64),
        monotone: impl FnMut(f64, f64) -> bool,
    ) -> Result<Vec<Isolated>, SolveError> {
        Lipschitz::isolate_parts(f, a, b, (constant, f64::INFINITY), (width, target), monotone)
    }

    /// The isolation of [`Lipschitz::isolate_curved`] and [`Lipschitz::isolate_monotone`]: the bounds (L, M) of |f′|
    /// and |f″|, the width of the leaves and the target, and the proof of monotonicity of a part.
    fn isolate_parts(
        mut f: impl FnMut(f64) -> (f64, f64),
        a: f64,
        b: f64,
        (constant, curvature): (f64, f64),
        (width, target): (f64, f64),
        mut monotone: impl FnMut(f64, f64) -> bool,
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
        let recording = pm_trace::Trace::in_detail();
        let mut log: Vec<JudgedPart> = Vec::new();
        // A part over which f is monotone holds no zero where both ends lie beyond the target on one side.
        let beside = |e: &Enclosure| (e.f0 > target && e.f1 > target) || (e.f0 < -target && e.f1 < -target);
        // The parts still to judge, the leftmost on top, so that leaves are reached in ascending order; with whether
        // f is proven monotone over them.
        let mut stack = vec![(whole, false)];
        let mut visited = 0usize;
        while let Some((part, mut proven)) = stack.pop() {
            visited += 1;
            if visited > ISOLATION_MAX_PARTS {
                return Err(SolveError::NotConverged);
            }
            pm_trace::Trace::count(pm_trace::Counter::IsolationParts, 1);
            let half = (part.t1 - part.t0) / 2.0;
            let tm = part.t0 + half;
            let reach = reach_of(part.t0, part.t1, tm);
            let (fm, dm) = f(tm);
            assert!(
                part.f0.is_finite() && part.f1.is_finite() && fm.is_finite(),
                "the function of an isolation is finite, got f({tm}) = {fm} in {part:?}"
            );
            // The slope at the middle and the curvature over the reach bound the slope over the part as well.
            let local =
                constant.min((UpperBound::new(dm.abs()) + UpperBound::new(curvature) * UpperBound::new(reach)).value());
            let mut excluded = Lipschitz::excludes(fm, local, reach, target);
            // Within the target over the whole part, f has no side anywhere in it: halving it tells nothing.
            let halved = part.t1 - part.t0 > width && fm.abs() + local * half > target;
            if !excluded && halved && !proven && monotone(part.t0, part.t1) {
                proven = true;
                excluded = beside(&part);
            }
            if recording {
                let depth = crate::log2((b - a) / (part.t1 - part.t0)).round() as u32;
                let outcome = if excluded {
                    PartOutcome::Excluded
                } else if halved {
                    PartOutcome::Halved
                } else {
                    PartOutcome::Leaf
                };
                log.push(JudgedPart {
                    depth,
                    outcome,
                    middle: Vec3::new(tm, fm, half),
                });
            }
            if excluded {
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
            if halved {
                // Of a monotone part only the halves that may hold its zero, so that it costs one value per level.
                for child in [right, left] {
                    if !(proven && beside(&child)) {
                        stack.push((child, proven));
                    }
                }
                continue;
            }
            let r = match &mut run {
                Some(r) if r.enclosure.t1 == part.t0 => {
                    r.enclosure.t1 = part.t1;
                    r.enclosure.f1 = part.f1;
                    r
                }
                _ => {
                    if let Some(r) = run.take() {
                        r.close(&mut found);
                    }
                    let mut r = Run {
                        enclosure: part,
                        crossed: false,
                        decided: None,
                    };
                    r.sample(&mut f, part.t0, part.f0, target, &mut found)?;
                    run.insert(r)
                }
            };
            r.sample(&mut f, tm, fm, target, &mut found)?;
            r.sample(&mut f, part.t1, part.f1, target, &mut found)?;
        }
        if let Some(r) = run {
            r.close(&mut found);
        }
        step_isolation(&log, constant, width, target, &found);
        Ok(found)
    }

    /// The intervals of [a, b] where f may be at most zero, ascending and disjoint, each a union of parts of a halving
    /// of [a, b]: a part [c, d] falls away where f at its middle exceeds L · (d − c) / 2 + ε, with ε the `accuracy` to
    /// which the caller knows f (f > ε throughout, the rule of [`Lipschitz::excludes`] on one side); a part that does
    /// not fall away is kept whole where f at its middle lies below −L · (d − c) / 2 − ε (f < −ε throughout) or where
    /// it is not wider than `width`, and halved otherwise. Kept parts that share an end are joined. Every point of
    /// [a, b] with f ≤ ε lies in an interval of the cover; a point outside every interval has f > ε. Deterministic:
    /// the parts are visited in a fixed order.
    ///
    /// Decision: one side, and no refinement of the zeros, for a caller that searches the stretches where f ≤ 0 by
    /// other means and wants only the proof of where f > 0 (e.g. where a curve may come within a tolerance of another,
    /// f the distance minus the tolerance, the curve then scanned at its start values in the intervals). Where f stays
    /// slightly below zero over a stretch (two curves within the tolerance of each other, f ≈ −tolerance), the
    /// isolation of the zeros halves every part until its reach falls below |f| / L, a number of parts that grows with
    /// the length of the stretch over the tolerance; the cover keeps such a part as soon as it is not wider than
    /// `width`. And a stretch where f dips below zero and rises again within one leaf beside a zero is an interval of
    /// the cover, where the isolation reports the zero only and leaves the dip unreported. Rejected: the places of
    /// [`Lipschitz::isolate`] with the sign of f between them, which loses such a dip (a second crossing of two curves
    /// close beside the first) unless the leaves are as fine as the dip, and then refines every stretch below zero.
    ///
    /// # Preconditions
    /// a < b, both finite; f is finite on [a, b]; `constant` L ≥ 0 is a Lipschitz constant of f on [a, b] (not
    /// checked: a violation is a bug of the caller, and points with f ≤ 0 may be lost); `width` is wider than the
    /// parameter resolution at a and b, so that every middle lies strictly inside its part; `accuracy` ≥ 0.
    ///
    /// # Cost
    /// One evaluation per part visited, at its middle; none at a and b. A part at depth j is visited only if its
    /// parent was not excluded, so a function far above zero costs one evaluation, and k places where f comes near or
    /// below zero cost O(k · log₂((b − a) / `width`)) evaluations, with a factor that grows with the overestimate of
    /// L. One allocation each for the stack and the result.
    pub fn cover(
        mut f: impl FnMut(f64) -> f64,
        a: f64,
        b: f64,
        constant: f64,
        width: f64,
        accuracy: f64,
    ) -> Vec<(f64, f64)> {
        assert!(
            a < b && a.is_finite() && b.is_finite(),
            "a cover is sought in a finite interval a < b, got [{a}, {b}]"
        );
        assert!(constant >= 0.0, "a Lipschitz constant is not negative, got {constant}");
        assert!(accuracy >= 0.0, "an accuracy is not negative, got {accuracy}");
        assert!(
            width > parameter_resolution_at(a.abs().max(b.abs())),
            "the width of the leaves of a cover lies above the parameter resolution, got {width} on [{a}, {b}]"
        );
        let mut covered: Vec<(f64, f64)> = Vec::new();
        // The parts still to judge, the leftmost on top, so that the kept parts come in ascending order.
        let mut stack = vec![(a, b)];
        while let Some((lo, hi)) = stack.pop() {
            let middle = lo + (hi - lo) / 2.0;
            let value = f(middle);
            assert!(
                value.is_finite(),
                "the function of a cover is finite, got f({middle}) = {value} in [{lo}, {hi}]"
            );
            // Excluded, f keeps the sign of its value over the whole part: above zero it falls away, below it is kept.
            let excluded = Lipschitz::excludes(value, constant, reach_of(lo, hi, middle), accuracy);
            if excluded && value > 0.0 {
                continue;
            }
            if !excluded && hi - lo > width {
                stack.push((middle, hi));
                stack.push((lo, middle));
                continue;
            }
            match covered.last_mut() {
                Some(last) if last.1 == lo => last.1 = hi,
                _ => covered.push((lo, hi)),
            }
        }
        covered
    }
}

/// Leaves of [`Lipschitz::isolate`] that share their ends, whether f crosses zero within them, and the last sample of
/// f outside the band of the target, with its parameter.
///
/// Invariant: `enclosure` spans the leaves, with the values at its ends; `decided` is the last sample with
/// |f| > target, in the order of t. Established by [`Lipschitz::isolate`].
struct Run {
    enclosure: Enclosure,
    crossed: bool,
    decided: Option<(f64, f64)>,
}

impl Run {
    /// Takes the sample `value` = f(t), the samples coming in the order of t: a value within the target has no side;
    /// one outside it on the other side of zero than the last such sample is a crossing between the two, refined by
    /// [`Roots::find_in`] to |f| < `target` and pushed to `found`.
    ///
    /// # Errors
    /// Those of [`Roots::find_in`].
    fn sample(
        &mut self,
        f: &mut impl FnMut(f64) -> (f64, f64),
        t: f64,
        value: f64,
        target: f64,
        found: &mut Vec<Isolated>,
    ) -> Result<(), SolveError> {
        // Within the target the value is a zero to the caller and takes no side.
        if value.abs() <= target {
            return Ok(());
        }
        if let Some((t0, f0)) = self.decided
            && Roots::brackets(f0, value)
        {
            let root = Roots::find_in(&mut *f, t0, t, target)?;
            found.push(Isolated::Root {
                t: root,
                enclosure: Enclosure {
                    t0,
                    t1: t,
                    f0,
                    f1: value,
                },
            });
            self.crossed = true;
        }
        self.decided = Some((t, value));
        Ok(())
    }

    /// Ends the run: its roots are found already; without one it is a touch.
    fn close(self, found: &mut Vec<Isolated>) {
        if !self.crossed {
            found.push(Isolated::Touch(self.enclosure));
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::f64::consts::PI;

    use super::*;
    use crate::math::{cos, sin, sqrt};

    #[test]
    fn a_zero_at_a_middle_of_the_halving_is_found_where_f_runs_at_its_lipschitz_bound() {
        // f = x − 1/2 on [0, 1] with L = 1 exactly: the zero is the first middle, and every cell beside it has
        // |f(middle)| = L · h up to rounding. With an accuracy the cells are kept and the root found; without one it
        // may be lost on both sides, which this test does not assert (rounding decides).
        let f = |x: f64| (x - 0.5, 1.0);
        let found = Lipschitz::isolate(f, 0.0, 1.0, 1.0, 1e-3, 1e-12).expect("converges");
        let roots: Vec<f64> = found
            .iter()
            .filter_map(|p| match p {
                Isolated::Root { t, .. } => Some(*t),
                Isolated::Touch(_) => None,
            })
            .collect();
        assert_eq!(roots.len(), 1, "{found:?}");
        assert!((roots[0] - 0.5).abs() < 1e-12, "{found:?}");
        // The same with a quarter of a period of a sinusoid at its steepest: sin x on [0, 2π] against the level 0 at
        // π, the middle of the halving, with L = 1.
        let found = Lipschitz::isolate(|x| (sin(x), cos(x)), 0.0, 2.0 * PI, 1.0, 1e-3, 1e-12).expect("converges");
        let roots: Vec<f64> = found
            .iter()
            .filter_map(|p| match p {
                Isolated::Root { t, .. } => Some(*t),
                Isolated::Touch(_) => None,
            })
            .collect();
        assert_eq!(roots.len(), 1, "{found:?}");
        assert!((roots[0] - PI).abs() < 1e-12, "{found:?}");
    }

    #[test]
    fn noise_within_the_target_is_a_touch_and_a_crossing_through_it_one_root() {
        // |f| ≤ 1e-14 everywhere, flipping its sign a thousand times: a zero to a target of 1e-12, one touch.
        let noise = |x: f64| (1e-14 * sin(1000.0 * x), 1e-11 * cos(1000.0 * x));
        let found = Lipschitz::isolate(noise, 0.0, 1.0, 1e-11, 1e-3, 1e-12).expect("converges");
        assert!(found.len() == 1 && matches!(found[0], Isolated::Touch(_)), "{found:?}");
        // A line through the noise crosses once.
        let crossing = |x: f64| (x - 0.5 + 1e-14 * sin(1000.0 * x), 1.0 + 1e-11 * cos(1000.0 * x));
        let found = Lipschitz::isolate(crossing, 0.0, 1.0, 1.0 + 1e-11, 1e-3, 1e-12).expect("converges");
        let roots: Vec<f64> = found
            .iter()
            .filter_map(|p| match p {
                Isolated::Root { t, .. } => Some(*t),
                Isolated::Touch(_) => None,
            })
            .collect();
        assert_eq!(roots.len(), 1, "{found:?}");
        assert!((roots[0] - 0.5).abs() < 1e-9, "{found:?}");
    }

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

    /// The double zero of 1 − cos t at 0 through the second test, with the parts it visits.
    fn parts_about_a_touch(curvature: f64) -> (usize, Result<Vec<Isolated>, SolveError>) {
        let mut visits = 0;
        let f = |t: f64| {
            visits += 1;
            (1.0 - cos(t), sin(t))
        };
        let found = Lipschitz::isolate_curved(f, -1.0, 2.0, (1.0, curvature), 1e-9, 1e-13);
        (visits, found)
    }

    #[test]
    fn a_bound_of_the_second_derivative_makes_a_touch_cheap_and_finds_the_same() {
        let (plain, touch) = parts_about_a_touch(f64::INFINITY);
        let (curved, same) = parts_about_a_touch(1.0);
        // The stretch within the target about the touch is a few leaves, not as many as fit in a row: without the
        // bound the isolation visits so many that it gives up at its limit.
        assert_eq!(touch, Err(SolveError::NotConverged));
        assert!(matches!(same.expect("converges")[..], [Isolated::Touch(_)]));
        assert!(plain > 50 * curved, "{plain} against {curved} parts");
    }

    /// The roots and the number of touches of an isolation.
    fn places(found: &[Isolated]) -> (Vec<f64>, usize) {
        let roots = found
            .iter()
            .filter_map(|p| match p {
                Isolated::Root { t, .. } => Some(*t),
                Isolated::Touch(_) => None,
            })
            .collect();
        (roots, found.iter().filter(|p| matches!(p, Isolated::Touch(_))).count())
    }

    #[test]
    fn a_proof_of_monotonicity_ends_the_halving_at_a_shallow_crossing_and_finds_the_same_places() {
        // A shallow crossing, slope 0.01 against the bound 1: the plain isolation visits about a hundred parts per
        // level, the monotone one ends at the first level.
        let visits = Cell::new(0);
        let shallow = |x: f64| {
            visits.set(visits.get() + 1);
            (0.01 * (x - 0.3), 0.01)
        };
        let plain = Lipschitz::isolate(shallow, 0.0, 1.0, 1.0, 1e-6, 1e-12).expect("converges");
        let plain_visits = visits.replace(0);
        let proven =
            Lipschitz::isolate_monotone(shallow, 0.0, 1.0, (1.0, 1e-6, 1e-12), |_, _| true).expect("converges");
        let (a, b) = (places(&plain), places(&proven));
        assert_eq!(
            (a.0.len(), a.1, b.0.len(), b.1),
            (1, 0, 1, 0),
            "{plain:?} against {proven:?}"
        );
        assert!((a.0[0] - 0.3).abs() < 1e-9 && (b.0[0] - 0.3).abs() < 1e-9);
        assert!(
            plain_visits > 100 * visits.get(),
            "{plain_visits} against {}",
            visits.get()
        );
        // The special case against the general one: two crossings of a parabola, f monotone on the parts that leave
        // out its vertex at 0.5, the same roots either way.
        let parabola = |x: f64| ((x - 0.5) * (x - 0.5) - 0.01, 2.0 * (x - 0.5));
        let beside = |c: f64, d: f64| d <= 0.5 || c >= 0.5;
        let plain = Lipschitz::isolate(parabola, 0.0, 1.0, 1.0, 1e-6, 1e-12).expect("converges");
        let proven = Lipschitz::isolate_monotone(parabola, 0.0, 1.0, (1.0, 1e-6, 1e-12), beside).expect("converges");
        let (a, b) = (places(&plain), places(&proven));
        assert_eq!(
            (a.0.len(), a.1, b.0.len(), b.1),
            (2, 0, 2, 0),
            "{plain:?} against {proven:?}"
        );
        for (x, y) in a.0.iter().zip(&b.0) {
            assert!((x - y).abs() < 1e-9, "{plain:?} against {proven:?}");
        }
        // A touch of zero at 0.5, (x − 0.5)², monotone on either side: a touch either way.
        let touch = |x: f64| ((x - 0.5) * (x - 0.5), 2.0 * (x - 0.5));
        let plain = Lipschitz::isolate_curved(touch, 0.0, 1.0, (1.0, 2.0), 1e-6, 1e-12).expect("converges");
        let proven = Lipschitz::isolate_monotone(touch, 0.0, 1.0, (1.0, 1e-6, 1e-12), |c, d| d <= 0.5 || c >= 0.5);
        assert_eq!(places(&plain).1, 1);
        assert_eq!(places(&proven.expect("converges")), (Vec::new(), 1));
    }

    #[test]
    fn an_isolation_along_a_stretch_near_zero_gives_up_at_its_limit() {
        // f stays a little above zero over the whole interval, beyond the target but within the reach of the leaves:
        // every part is halved down to the width, 2²⁰ leaves, and the isolation stops at its limit.
        let mut visits = 0;
        let f = |_: f64| {
            visits += 1;
            (1e-7, 0.0)
        };
        let (result, record) = pm_trace::Trace::record(
            pm_trace::TraceLevel::Spans,
            "isolation".to_string(),
            pm_trace::monotonic_clock,
            || Lipschitz::isolate(f, 0.0, 1.0, 1.0, 1e-6, 1e-13),
        );
        assert_eq!(result, Err(SolveError::NotConverged));
        assert!(visits <= ISOLATION_MAX_PARTS + 2, "{visits}");
        // Every part visited is counted, up to the limit.
        let parts = record
            .expect("recorded")
            .counters
            .get(pm_trace::Counter::IsolationParts);
        assert_eq!(parts, ISOLATION_MAX_PARTS as u64);
    }

    #[test]
    fn a_bound_of_the_second_derivative_finds_the_same_roots() {
        let f = |t: f64| (sin(t), cos(t));
        let plain = Lipschitz::isolate(f, 0.5, 7.0, 1.0, 1e-3, 1e-12).expect("converges");
        let curved = Lipschitz::isolate_curved(f, 0.5, 7.0, (1.0, 1.0), 1e-3, 1e-12).expect("converges");
        assert_eq!(roots_of(&plain), roots_of(&curved));
    }

    #[test]
    fn excludes_a_cell_whose_value_exceeds_the_constant_times_the_reach() {
        assert!(Lipschitz::excludes(2.1, 1.0, 2.0, 0.0));
        assert!(Lipschitz::excludes(-2.1, 1.0, 2.0, 0.0));
        // On the boundary a zero may lie on the rim of the cell.
        assert!(!Lipschitz::excludes(2.0, 1.0, 2.0, 0.0));
        assert!(!Lipschitz::excludes(0.0, 0.0, 1.0, 0.0));
        // f(x, y) = x² + y² − 1 over the unit square about (3, 3): |∇f| = 2 · |(x, y)| ≤ 2 · |(3.5, 3.5)| on it, the
        // reach √2 / 2, so L · h = 7 < f(3, 3) = 17.
        let reach = sqrt(2.0) / 2.0;
        assert!(Lipschitz::excludes(17.0, 2.0 * sqrt(24.5), reach, 0.0));
        // About (0.5, 0.5) the circle runs through the square: f = −0.5 there, L · h = 2 · √2 · √2 / 2 = 2.
        assert!(!Lipschitz::excludes(-0.5, 2.0 * sqrt(2.0), reach, 0.0));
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

    /// True if `t` lies in an interval of `cover`.
    fn covered(cover: &[(f64, f64)], t: f64) -> bool {
        cover.iter().any(|&(lo, hi)| lo <= t && t <= hi)
    }

    #[test]
    fn a_cover_holds_every_point_at_most_zero_and_leaves_out_only_points_above() {
        // (x − 0.1)(x − 0.3)(x − 0.7)(x + 2): at most zero on [0.1, 0.3] and [0.7, 1].
        let c = with_roots(&[0.1, 0.3, 0.7, -2.0]);
        let cover = Lipschitz::cover(|x| horner(&c, x).0, 0.0, 1.0, lipschitz_of(&c, 1.0), 1e-3, 0.0);
        for w in cover.windows(2) {
            assert!(w[0].1 < w[1].0, "ascending and disjoint: {cover:?}");
        }
        // The special case against the general one: every point of a dense sampling at most zero is covered.
        for i in 0..=20_000 {
            let x = i as f64 / 20_000.0;
            if horner(&c, x).0 <= 0.0 {
                assert!(covered(&cover, x), "{x} with f ≤ 0 lies in no interval of {cover:?}");
            }
        }
        // f ≤ 0 on [0, 0.1] and [0.3, 0.7]: two intervals, each a little wider, as the leaves where f lies within
        // L · width / 2 above zero cannot be excluded, with the bound L of the triangle inequality, which is loose.
        assert_eq!(cover.len(), 2, "{cover:?}");
        assert!(
            cover[0].0 == 0.0 && cover[0].1 >= 0.1 && cover[1].0 <= 0.3 && cover[1].1 >= 0.7,
            "{cover:?}"
        );
        assert!(cover[0].1 < 0.15 && cover[1].0 > 0.25 && cover[1].1 < 0.75, "{cover:?}");
    }

    #[test]
    fn a_dip_below_zero_beside_a_zero_within_one_leaf_is_covered() {
        // f(x) = x · (x − 0.5) · (x − 0.7) rises through zero at 0 and dips below it on [0.5, 0.7], within the leaf
        // of width 1 beside the zero: the isolation, which judges a run of leaves as a whole, reports fewer than the
        // three zeros and no touch.
        let c = with_roots(&[0.0, 0.5, 0.7]);
        let width = 1.0;
        let isolated =
            Lipschitz::isolate(|x| horner(&c, x), -0.25, 1.75, lipschitz_of(&c, 2.0), width, 1e-15).expect("ok");
        assert!(
            touches_of(&isolated).is_empty() && roots_of(&isolated).len() < 3,
            "the isolation leaves a zero out: {isolated:?}"
        );
        let cover = Lipschitz::cover(|x| horner(&c, x).0, -0.25, 1.75, lipschitz_of(&c, 2.0), width, 0.0);
        for x in [-0.1, 0.55, 0.6, 0.65] {
            assert!(covered(&cover, x), "{x} in {cover:?}");
        }
    }

    #[test]
    fn a_part_below_zero_throughout_is_kept_whole() {
        let count = Cell::new(0usize);
        let f = |x: f64| {
            count.set(count.get() + 1);
            sin(x) - 2.0
        };
        assert_eq!(Lipschitz::cover(f, 0.0, 1.0, 1.0, 1e-6, 0.0), vec![(0.0, 1.0)]);
        assert_eq!(count.get(), 1, "the middle only");
        // Slightly below zero, a part is halved down to the width, but no further, and the leaves are joined.
        let near = Lipschitz::cover(|_| -1e-9, 0.0, 1.0, 1.0, 0.25, 0.0);
        assert_eq!(near, vec![(0.0, 1.0)]);
    }

    #[test]
    fn a_function_above_zero_is_covered_nowhere_after_one_evaluation() {
        let count = Cell::new(0usize);
        let f = |x: f64| {
            count.set(count.get() + 1);
            2.0 + sin(x)
        };
        assert!(Lipschitz::cover(f, 0.0, 1.0, 1.0, 1e-6, 0.0).is_empty());
        assert_eq!(count.get(), 1);
    }

    #[test]
    #[should_panic(expected = "finite")]
    fn a_function_that_is_not_finite_is_a_bug() {
        let _ = Lipschitz::isolate(|x| (1.0 / x, 0.0), 0.0, 1.0, 1.0, 0.1, 0.0);
    }
}
