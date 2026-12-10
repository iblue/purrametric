//! The course of a value of a cross section along a run of edges, as a blend is given it: control places at shares of
//! the arc length of the run, each with its value, and how the value goes from one to the next.
//!
//! A blend builds every edge of the run with the part of the course over it, one polynomial between the two control
//! places around the edge ([`Law::Stretch`]), and the face of the edge records that part: the course of its run as
//! given and the shares at the ends of the edge. From the record the course is built again on another run at the same
//! shares of its length, which the law of one edge alone does not tell.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{compare_exact, equal_exact, larger_exact, largest_exact, smaller_exact};

use crate::blend::{Law, Sample};
use crate::periodic::periods_from;

/// How a course goes from the value of one control place to that of the next along the run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Transition {
    /// Linearly in the share of the arc length between them.
    #[default]
    Straight,
    /// By the cubic 3t² − 2t³ of that share, stationary at both.
    Smooth,
}

/// The course of a value along a run of edges: control places at shares of the arc length of the run, each with its
/// value. Between two control places that follow each other along the run the value goes from the one to the other,
/// straight or smooth by the share of the arc length between them ([`Transition`]); beyond the outermost control places
/// of an open run it holds their values; around a closed run the last goes on to the first. The stretch between two
/// control places is one polynomial; the course of the run is a polynomial only per stretch.
///
/// Invariant: at least one sample; the shares ascend strictly and lie in [0, 1], on a closed run in [0, 1). On a closed
/// run a share and the same share plus or minus one run are one place, the share 1 the share 0. Established by
/// [`RunCourse::new`].
///
/// # Cost
/// 24 bytes and 16 bytes per control place on the heap; shared by the faces of its run ([`Law::Stretch`]).
#[derive(Clone, Debug, PartialEq)]
pub struct RunCourse {
    samples: Vec<Sample>,
    transition: Transition,
    closed: bool,
}

impl RunCourse {
    /// The course of the control places `samples`, each a share of the arc length of the run from its start with the
    /// value there, by `transition`, on a closed run with `closed`.
    ///
    /// # Preconditions
    /// At least one sample; the shares ascend strictly and lie in [0, 1], on a closed run in [0, 1).
    ///
    /// # Cost
    /// O(samples).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{RunCourse, Sample, Transition};
    ///
    /// let course = RunCourse::new(
    ///     vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 0.5, value: 2.0 }, Sample { at: 1.0, value: 6.0 }],
    ///     Transition::Smooth,
    ///     false,
    /// );
    /// assert_eq!(course.largest(), 6.0);
    /// ```
    pub fn new(samples: Vec<Sample>, transition: Transition, closed: bool) -> RunCourse {
        let within = |s: &Sample| {
            !s.at.is_nan()
                && compare_exact(
                    s.at,
                    0.0,
                    "a share of a control place as given, checked against its range",
                ) != Ordering::Less
                && match compare_exact(
                    s.at,
                    1.0,
                    "a share of a control place as given, checked against its range",
                ) {
                    Ordering::Less => true,
                    Ordering::Equal => !closed,
                    Ordering::Greater => false,
                }
        };
        assert!(
            !samples.is_empty()
                && samples.iter().all(within)
                && samples.windows(2).all(|w| {
                    compare_exact(
                        w[0].at,
                        w[1].at,
                        "shares of control places as given, ascending by the precondition",
                    ) == Ordering::Less
                }),
            "a course of a run has control places at shares that ascend strictly in [0, 1], in [0, 1) on a closed \
             run, got {samples:?} (closed: {closed})"
        );
        RunCourse {
            samples,
            transition,
            closed,
        }
    }

    /// The control places, ascending in their share of the run.
    pub fn samples(&self) -> &[Sample] {
        &self.samples
    }

    /// How the course goes from one control place to the next.
    pub fn transition(&self) -> Transition {
        self.transition
    }

    /// Whether the run closes: the last control place goes on to the first.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The largest value of the course: the largest value of a control place, since every stretch lies between the
    /// values of its ends.
    ///
    /// # Cost
    /// O(samples).
    pub fn largest(&self) -> f64 {
        largest_exact(
            self.samples.iter().map(|s| s.value),
            f64::NEG_INFINITY,
            "values of control places as given, the largest of which; a tie is one",
        )
    }

    /// The part of `course` over an edge of the run from the share `f0` at its start to the share `f1` at its end
    /// ([`Law::Stretch`]): along the run where f1 > f0, against it where f1 < f0. On an open run both lie in [0, 1]. On
    /// a closed run the part is an arc of the run: f0 lies in [0, 1] and f1 within one run of it, beyond [0, 1] where the
    /// edge crosses the place where the run closes (the end a run further there), and f1 = f0 ± 1 for the whole run
    /// of a course with one control place.
    ///
    /// # Preconditions
    /// f0 ≠ f1, both finite; open run: both in [0, 1]; closed run: f0 in [0, 1], |f1 − f0| ≤ 1. No control place lies
    /// strictly inside the part, on a closed run at none of its places around the run (the blend splits its edges at
    /// the control places).
    ///
    /// # Cost
    /// O(control places) to check the precondition; a shared reference to the course.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{RunCourse, Sample, Transition};
    ///
    /// let course = Arc::new(RunCourse::new(
    ///     vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 0.5, value: 3.0 }],
    ///     Transition::Straight,
    ///     false,
    /// ));
    /// let first = RunCourse::part(&course, 0.0, 0.25);
    /// assert_eq!((first.at(0.0), first.at(1.0)), (1.0, 2.0));
    /// let held = RunCourse::part(&course, 1.0, 0.5);
    /// assert!(held.is_constant());
    ///
    /// // Around a closed run the part from the last control place to the first ends a run further.
    /// let ring = Arc::new(RunCourse::new(
    ///     vec![Sample { at: 0.25, value: 1.0 }, Sample { at: 0.5, value: 3.0 }, Sample { at: 0.75, value: 2.0 }],
    ///     Transition::Straight,
    ///     true,
    /// ));
    /// let over = RunCourse::part(&ring, 0.75, 1.25);
    /// assert_eq!((over.at(0.0), over.at(0.5), over.at(1.0)), (2.0, 1.5, 1.0));
    /// ```
    pub fn part(course: &Arc<RunCourse>, f0: f64, f1: f64) -> Law {
        let within = |f: f64, lo: f64, hi: f64| {
            !f.is_nan()
                && compare_exact(f, lo, "a share of a part as given, checked against its range") != Ordering::Less
                && compare_exact(f, hi, "a share of a part as given, checked against its range") != Ordering::Greater
        };
        let range = match course.closed {
            false => within(f0, 0.0, 1.0) && within(f1, 0.0, 1.0),
            true => within(f0, 0.0, 1.0) && within(f1, f0 - 1.0, f0 + 1.0),
        };
        assert!(
            range
                && compare_exact(f0, f1, "the ends of a part as given, which differ by the precondition")
                    != Ordering::Equal,
            "a part of a course of a run has f0 ≠ f1 in [0, 1], on a closed run f1 within one run of f0, got {f0} and \
             {f1} (closed: {})",
            course.closed
        );
        let (lo, hi) = (
            smaller_exact(f0, f1, "the ends of a part as given, apart"),
            larger_exact(f0, f1, "the ends of a part as given, apart"),
        );
        let inside = |at: f64| {
            compare_exact(
                lo,
                at,
                "a control place against a part, split there by the precondition",
            ) == Ordering::Less
                && compare_exact(
                    at,
                    hi,
                    "a control place against a part, split there by the precondition",
                ) == Ordering::Less
        };
        let crossed = course
            .samples
            .iter()
            .find(|s| inside(s.at) || (course.closed && (inside(s.at - 1.0) || inside(s.at + 1.0))));
        assert!(
            crossed.is_none(),
            "a part of a course of a run holds no control place, got {crossed:?} inside [{f0}, {f1}]"
        );
        Law::Stretch(course.clone(), f0, f1)
    }

    /// The same course with every value multiplied by `factor`, the shares kept.
    ///
    /// # Cost
    /// O(samples).
    pub(crate) fn scaled(&self, factor: f64) -> RunCourse {
        RunCourse {
            samples: self
                .samples
                .iter()
                .map(|s| Sample {
                    at: s.at,
                    value: s.value * factor,
                })
                .collect(),
            ..*self
        }
    }

    /// The stretch of the course that holds the part [f0, f1] of the run ([`RunCourse::part`]): its polynomial over the
    /// share of the way between its two control places, from 0 at the one before the part to 1 at the one after it,
    /// and the shares of f0 and f1 on that way. The stretch is the one around the middle of the part; on a closed run
    /// that middle is taken around the run, at its place in [0, 1). Beyond the outermost control places of an open run,
    /// and between two control places of the same value, it is the constant (with the part [0, 1]); around the end of
    /// a closed run the way goes on from the last control place to the first one a whole run further, and the part is
    /// moved by whole runs onto that way, so that a place gives the same share whichever of its shares names it.
    ///
    /// # Cost
    /// O(samples), no allocation.
    pub(crate) fn stretch(&self, f0: f64, f1: f64) -> (Law, f64, f64) {
        let samples = &self.samples;
        let n = samples.len();
        let constant = |value: f64| (Law::Constant(value), 0.0, 1.0);
        if n == 1 {
            return constant(samples[0].value);
        }
        let middle = (f0 + f1) / 2.0;
        // The whole runs that bring the middle to its place in [0, 1) on a closed run.
        let turns = if self.closed {
            periods_from(middle, 0.0, 1.0)
        } else {
            0.0
        };
        let place = middle + turns;
        let after = samples
            .iter()
            .filter(|s| {
                compare_exact(
                    s.at,
                    place,
                    "the share of a control place against the middle of a part apart from it",
                ) == Ordering::Less
            })
            .count();
        let wrap = self.closed && (after == 0 || after == n);
        let (from, to) = match after {
            0 if !self.closed => return constant(samples[0].value),
            k if k == n && !self.closed => return constant(samples[n - 1].value),
            _ if wrap => (samples[n - 1], samples[0]),
            k => (samples[k - 1], samples[k]),
        };
        if equal_exact(
            &from.value,
            &to.value,
            "values of control places as given, which a constant stretch repeats exactly",
        ) {
            return constant(from.value);
        }
        let ends = (
            Sample {
                at: 0.0,
                value: from.value,
            },
            Sample {
                at: 1.0,
                value: to.value,
            },
        );
        let polynomial = match self.transition {
            Transition::Straight => Law::Linear(ends.0, ends.1),
            Transition::Smooth => Law::Smooth(ends.0, ends.1),
        };
        // The way of a stretch over the end of a closed run runs from the last control place to the first one a run
        // further; a middle before the first control place lies a run further on it.
        let end = if wrap { to.at + 1.0 } else { to.at };
        let shift = if wrap && after == 0 { turns + 1.0 } else { turns };
        let share = |f: f64| (f + shift - from.at) / (end - from.at);
        (polynomial, share(f0), share(f1))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tolerance of values computed from a few products of exact inputs.
    const TOL: f64 = 1e-12;

    fn course(samples: &[(f64, f64)], transition: Transition, closed: bool) -> Arc<RunCourse> {
        let samples = samples.iter().map(|&(at, value)| Sample { at, value }).collect();
        Arc::new(RunCourse::new(samples, transition, closed))
    }

    #[test]
    fn a_part_takes_the_stretch_between_the_control_places_around_its_middle() {
        // 1 at the start, 3 at the middle, 2 at the end, straight: the part from a quarter to the middle lies on the
        // first stretch, from 2 to 3, and the same part read the other way from 3 to 2.
        let c = course(&[(0.0, 1.0), (0.5, 3.0), (1.0, 2.0)], Transition::Straight, false);
        let part = RunCourse::part(&c, 0.25, 0.5);
        assert!((part.at(0.0) - 2.0).abs() < TOL && (part.at(1.0) - 3.0).abs() < TOL);
        assert!((part.at(0.5) - 2.5).abs() < TOL);
        let back = RunCourse::part(&c, 0.5, 0.25);
        assert!((back.at(0.0) - 3.0).abs() < TOL && (back.at(1.0) - 2.0).abs() < TOL);
        let second = RunCourse::part(&c, 0.5, 1.0);
        assert!((second.at(0.0) - 3.0).abs() < TOL && (second.at(1.0) - 2.0).abs() < TOL);
        let recorded = part.of_run().map(|(r, f0, f1)| (Arc::ptr_eq(r, &c), f0, f1));
        assert_eq!(recorded, Some((true, 0.25, 0.5)));
    }

    #[test]
    fn a_smooth_course_has_no_slope_at_its_control_places() {
        let c = course(&[(0.0, 1.0), (0.5, 3.0), (1.0, 2.0)], Transition::Smooth, false);
        let part = RunCourse::part(&c, 0.0, 0.5);
        assert!(part.derivative(0.0).abs() < TOL && part.derivative(1.0).abs() < TOL);
        assert!((part.at(0.5) - 2.0).abs() < TOL, "halfway between 1 and 3");
    }

    #[test]
    fn an_open_course_holds_its_outer_values_beyond_its_outer_control_places() {
        let c = course(&[(0.25, 1.0), (0.75, 3.0)], Transition::Straight, false);
        assert_eq!(RunCourse::part(&c, 0.0, 0.25).polynomial(), Law::Constant(1.0));
        assert_eq!(RunCourse::part(&c, 1.0, 0.75).polynomial(), Law::Constant(3.0));
        assert!(RunCourse::part(&c, 0.0, 0.25).is_constant());
        let between = RunCourse::part(&c, 0.25, 0.75);
        assert!((between.at(0.5) - 2.0).abs() < TOL);
    }

    #[test]
    fn a_closed_course_goes_on_over_the_end_of_its_run() {
        // 1 at a quarter, 3 at three quarters: from the last control place the way goes on to the first one a whole
        // run further, so the end of the run and its start give the same value, 2.
        let c = course(&[(0.25, 1.0), (0.75, 3.0)], Transition::Straight, true);
        let before_end = RunCourse::part(&c, 0.9, 1.0);
        assert!((before_end.at(0.0) - 2.4).abs() < TOL && (before_end.at(1.0) - 2.0).abs() < TOL);
        let after_start = RunCourse::part(&c, 0.0, 0.1);
        assert!((after_start.at(0.0) - 2.0).abs() < TOL && (after_start.at(1.0) - 1.6).abs() < TOL);
        // The same part of the open course holds the outer value.
        let open = course(&[(0.25, 1.0), (0.75, 3.0)], Transition::Straight, false);
        assert_eq!(RunCourse::part(&open, 0.9, 1.0).polynomial(), Law::Constant(3.0));
    }

    #[test]
    fn a_part_of_a_closed_course_over_the_place_where_the_run_closes_ends_a_run_further() {
        // 1 at 0.2, 2 at 0.5, 1.5 at 0.8, straight: the piece from 0.8 over the place where the run closes to 0.2 a run
        // further runs from 1.5 to 1, through 1.25 at the place where the run closes; read against the run from 0.2
        // back to 0.8 a run before, the same values the other way.
        let c = course(&[(0.2, 1.0), (0.5, 2.0), (0.8, 1.5)], Transition::Straight, true);
        let over = RunCourse::part(&c, 0.8, 1.2);
        assert_eq!((over.at(0.0), over.at(1.0)), (1.5, 1.0));
        assert!((over.at(0.5) - 1.25).abs() < TOL);
        // A share a run before is the share less one run, as the blend computes it from the control place.
        let back = RunCourse::part(&c, 0.2, 0.8 - 1.0);
        assert!((back.at(0.0) - 1.0).abs() < TOL && (back.at(1.0) - 1.5).abs() < TOL);
        assert!((back.at(0.5) - 1.25).abs() < TOL);
        // The two pieces that meet where the run closes give its value there, whichever share names it.
        let before = RunCourse::part(&c, 0.8, 1.0);
        let after = RunCourse::part(&c, 0.0, 0.2);
        assert!((before.at(1.0) - 1.25).abs() < TOL && (after.at(0.0) - 1.25).abs() < TOL);
        // A stretch inside the run is that of an open course.
        let inner = RunCourse::part(&c, 0.5, 0.8);
        assert_eq!((inner.at(0.0), inner.at(1.0)), (2.0, 1.5));
        let open = course(&[(0.2, 1.0), (0.5, 2.0), (0.8, 1.5)], Transition::Straight, false);
        assert_eq!(inner, Law::Stretch(c.clone(), 0.5, 0.8));
        assert_eq!(RunCourse::part(&open, 0.5, 0.8).at(0.5), inner.at(0.5));
    }

    #[test]
    fn one_control_place_and_equal_values_are_constant() {
        let one = course(&[(0.5, 4.0)], Transition::Smooth, false);
        assert_eq!(RunCourse::part(&one, 0.0, 0.3).polynomial(), Law::Constant(4.0));
        // Around a closed run of one control place the piece is the whole run, from the place back to it.
        let ring = course(&[(0.4, 4.0)], Transition::Smooth, true);
        assert_eq!(RunCourse::part(&ring, 0.4, 1.4).polynomial(), Law::Constant(4.0));
        let flat = course(&[(0.0, 2.0), (0.5, 2.0), (1.0, 5.0)], Transition::Straight, false);
        assert_eq!(RunCourse::part(&flat, 0.1, 0.4).polynomial(), Law::Constant(2.0));
        assert!(!RunCourse::part(&flat, 0.6, 0.9).is_constant());
    }

    #[test]
    fn the_largest_value_is_that_of_a_control_place() {
        let c = course(&[(0.0, 1.0), (0.5, 3.0), (1.0, 2.0)], Transition::Smooth, false);
        assert_eq!(c.largest(), 3.0);
        assert_eq!(c.scaled(2.0).largest(), 6.0);
        assert_eq!(c.scaled(2.0).samples()[1].at, 0.5);
        assert_eq!((c.transition(), c.is_closed()), (Transition::Smooth, false));
    }

    #[test]
    #[should_panic(expected = "ascend strictly")]
    fn shares_that_do_not_ascend_are_a_bug() {
        course(&[(0.5, 1.0), (0.25, 2.0)], Transition::Straight, false);
    }

    #[test]
    #[should_panic(expected = "ascend strictly")]
    fn a_closed_course_has_no_control_place_at_the_share_one() {
        course(&[(0.0, 1.0), (1.0, 2.0)], Transition::Straight, true);
    }

    #[test]
    #[should_panic(expected = "f0 ≠ f1")]
    fn a_part_of_no_length_is_a_bug() {
        let c = course(&[(0.0, 1.0), (1.0, 2.0)], Transition::Straight, false);
        RunCourse::part(&c, 0.5, 0.5);
    }

    #[test]
    #[should_panic(expected = "f0 ≠ f1")]
    fn a_part_of_a_ring_of_one_control_place_with_no_length_is_a_bug() {
        // What the blend gave the piece of a ring split at its one control place before it ended a run further.
        let c = course(&[(0.4, 4.0)], Transition::Straight, true);
        RunCourse::part(&c, 0.4, 0.4);
    }

    #[test]
    #[should_panic(expected = "within one run")]
    fn a_part_longer_than_its_closed_run_is_a_bug() {
        let c = course(&[(0.2, 1.0), (0.8, 2.0)], Transition::Straight, true);
        RunCourse::part(&c, 0.9, 2.0);
    }

    #[test]
    #[should_panic(expected = "in [0, 1]")]
    fn a_part_of_an_open_course_beyond_its_run_is_a_bug() {
        let c = course(&[(0.2, 1.0), (0.8, 2.0)], Transition::Straight, false);
        RunCourse::part(&c, 0.9, 1.2);
    }

    #[test]
    #[should_panic(expected = "holds no control place")]
    fn a_part_over_a_control_place_is_a_bug() {
        let c = course(&[(0.2, 1.0), (0.5, 3.0), (0.8, 2.0)], Transition::Straight, false);
        RunCourse::part(&c, 0.3, 0.6);
    }

    #[test]
    #[should_panic(expected = "holds no control place")]
    fn a_part_over_a_control_place_a_run_further_is_a_bug() {
        // From 0.9 to 1.3 the part passes the control place 0.2 a run further.
        let c = course(&[(0.2, 1.0), (0.8, 2.0)], Transition::Straight, true);
        RunCourse::part(&c, 0.9, 1.3);
    }
}
