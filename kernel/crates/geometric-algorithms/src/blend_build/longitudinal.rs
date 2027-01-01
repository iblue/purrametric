//! Longitudinal sampling of a section family. A fit shares one ordered
//! table of exact solutions through refinement and coarsening. The
//! stations shape the fit; the interval checks decide only a fit the
//! stations accept, and a span they reject is halved again.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometry::{FIT_MAX_SPANS, Place, Progress, SectionRejection, SectionSolution};
use pm_numerics::{
    FIT_ACCURACY, SolveError, compare_exact, larger_exact, largest_exact, same_parameter, total_order_key,
};

use super::Build;
use super::chunks::nearest_solution;

/// How much the deviation of a span of the fit grows when it is merged with its neighbour of the same length into one
/// twice as long, and falls when it is halved: 2⁶, since the error of the quintic interpolation of a span of length h
/// is O(h⁶). The choice of the nodes a round of the coarsening tries to take out rests on it ([`Trial::coarsened`]);
/// whether one goes, the deviations at the exact cross sections decide. A deviation this much below the budget is
/// negligible ([`Trial::assess`]): halving the span once more would take less than this share of the budget off it.
const MERGED_GROWTH: f64 = 64.0;

/// The results of the interval checks of a trial of [`Stations::fit`], one per interval in their order.
pub(super) type Checks<R> = Vec<Result<R, SectionRejection>>;

/// The checks of the items of a fit one after the other by `check`, in their order: the form of the interval checks and
/// of the measurements of [`Stations::fit`] for one that is not worth spreading over threads.
pub(super) fn one_by_one<S, T: Copy, R>(
    mut check: impl FnMut(&S, T) -> Result<R, SectionRejection>,
) -> impl FnMut(&S, &[T]) -> Checks<R> {
    move |spline, items| items.iter().map(|&item| check(spline, item)).collect()
}

/// Solutions on one march, keyed by their guide coordinate. [`Stations::new`]
/// seeds the table with the marched breaks. [`Stations::exact`] adds each
/// new solution only after marching from the nearest known one.
pub(super) struct Stations<'a, 's> {
    build: &'a Build<'s>,
    /// All successful solutions, including midpoints and retired nodes.
    pub(super) known: BTreeMap<i64, SectionSolution>,
}

/// Measured distances at one station, all in model units. Supplied by
/// the profile on its fitted section and the two support images.
pub(super) struct Residual {
    pub(super) section: f64,
    pub(super) contacts: [f64; 2],
}

/// Unmet requirements on one interpolant in guide order. The first
/// rejection justifies the proposed subdivision if the next grid
/// cannot be represented. Only failed assessments create this value.
struct Refinement {
    split: Vec<bool>,
    first: SectionRejection,
}

/// One interpolant with a maximum per span and the maximum for the
/// section alone. [`Trial::record`] maintains these over the tested stations.
struct Trial<S, R> {
    spline: S,
    /// Successful interval checks in order. Only a fully accepted
    /// trial has one result for every span.
    checks: Vec<R>,
    worst: Vec<f64>,
    error: f64,
}

/// Whether the measured discrepancy meets the fitting budget. A tie meets it.
pub(super) fn within(error: f64) -> bool {
    compare_exact(
        error,
        FIT_ACCURACY,
        "the computed maximum against the inclusive fit budget",
    ) != Ordering::Greater
}

impl<S, R> Trial<S, R> {
    fn new(spline: S, spans: usize) -> Self {
        Self {
            spline,
            checks: Vec::with_capacity(spans),
            worst: vec![0.0; spans],
            error: 0.0,
        }
    }

    fn record(&mut self, span: usize, residual: Residual) {
        self.error = larger_exact(
            self.error,
            residual.section,
            "maximum of the measured section discrepancies",
        );
        self.worst[span] = largest_exact(
            residual.contacts,
            larger_exact(
                self.worst[span],
                residual.section,
                "the largest discrepancy on the span",
            ),
            "maximum of the section and contact discrepancies",
        );
    }

    /// A candidate must pass all station comparisons before its interval
    /// checks. An altered knot set changes the interpolant on both sides
    /// of the change, so no interval result belongs to a later trial.
    /// Return the spans that need refinement and their first rejection,
    /// or no refinement for an accepted interpolant.
    ///
    /// # Preconditions
    /// Every sample of this trial has been recorded. The increasing
    /// `ends` delimit exactly its spans, each checked once per stage;
    /// `progress` is that of the same spans.
    ///
    /// # Errors
    /// The first failing span whose refinement has stalled, or that the checks turn down twice in a row although its
    /// deviation is negligible ([`Progress::idles`]): a check halves its interval itself as far as that helps, so
    /// halving the span brings the fit closer to the exact sections and nothing else.
    fn assess(
        &mut self,
        ends: &[f64],
        check: &mut impl FnMut(&S, &[(f64, f64)]) -> Checks<R>,
        progress: &mut Progress,
    ) -> Result<Option<Refinement>, SectionRejection> {
        let mut first = None;
        let measured = self.worst.iter().copied().all(within);
        let mut split = Vec::with_capacity(self.worst.len());
        // The checks of every span at once, in their order: the outcome of a span does not depend on another's, and
        // those behind a stalled one are dropped as if never made.
        let intervals: Vec<(f64, f64)> = ends.windows(2).map(|w| (w[0], w[1])).collect();
        let mut checked = if measured {
            check(&self.spline, &intervals)
        } else {
            Vec::new()
        }
        .into_iter();
        for (i, &error) in self.worst.iter().enumerate() {
            let interval = intervals[i];
            let rejection = if measured {
                checked
                    .next()
                    .expect("a check of every span")
                    .map(|bound| self.checks.push(bound))
                    .err()
            } else {
                (!within(error)).then_some(SectionRejection::Fit {
                    interval,
                    error: SolveError::NotConverged,
                    deviation: Some(error),
                })
            };
            split.push(rejection.is_some());
            first = first.or(rejection);
            let stalled = progress.stalled(i, error);
            if let Some(reason) = rejection
                && (stalled || (measured && within(error * MERGED_GROWTH) && progress.idles(i)))
            {
                return Err(reason);
            }
        }
        Ok(first.map(|first| Refinement { split, first }))
    }

    /// Try merges of disjoint neighbouring spans, judged by the stations alone. A round removes only
    /// free nodes between spans with room for the error growth. Each rejected
    /// trial restores at least one node, each accepted round removes at
    /// least one. The last accepted interpolant survives a rejected round.
    ///
    /// # Preconditions
    /// `places` are the nodes of this fit, their parameters among `breaks` as for [`Place::t`]. The sorted parameters
    /// `fixed` separate fits with independent derivatives. `solve` measures all known stations.
    ///
    /// # Errors
    /// The interpolation or measurement failure of a trial.
    ///
    /// # Cost
    /// One solve and a scan of all known stations per trial. One binary
    /// search in `fixed` per candidate in a round. O(n) indices
    /// for n nodes in addition to the current and trial fits.
    fn coarsened(
        mut self,
        mut places: Vec<Place>,
        breaks: &[f64],
        fixed: &[f64],
        mut solve: impl FnMut(&[f64]) -> Result<Self, SectionRejection>,
    ) -> Result<(Self, Vec<Place>), SectionRejection> {
        loop {
            let ts: Vec<f64> = places.iter().map(|p| p.t(breaks)).collect();
            let mut out = vec![false; ts.len()];
            let mut i = 1;
            while i + 1 < ts.len() {
                let free = fixed
                    .binary_search_by_key(&total_order_key(ts[i]), |&t| total_order_key(t))
                    .is_err();
                if free && within(self.worst[i - 1] * MERGED_GROWTH) && within(self.worst[i] * MERGED_GROWTH) {
                    out[i] = true;
                    i += 2;
                } else {
                    i += 1;
                }
            }
            loop {
                if !out.contains(&true) {
                    return Ok((self, places));
                }
                let kept: Vec<Place> = places
                    .iter()
                    .zip(&out)
                    .filter_map(|(&p, &removed)| (!removed).then_some(p))
                    .collect();
                let trial = solve(&kept.iter().map(|p| p.t(breaks)).collect::<Vec<_>>())?;
                if trial.worst.iter().copied().all(within) {
                    self = trial;
                    places = kept;
                    break;
                }
                // Restore the removed nodes in each failing span and its
                // neighbours. A failure farther away rejects the entire round.
                let mut inside = vec![None; kept.len() - 1];
                let mut span = 0;
                for (j, &removed) in out.iter().enumerate().skip(1) {
                    if removed {
                        inside[span] = Some(j);
                    } else {
                        span += 1;
                    }
                }
                for (k, &error) in trial.worst.iter().enumerate() {
                    if within(error) {
                        continue;
                    }
                    let mut restored = false;
                    for &j in inside[k.saturating_sub(1)..(k + 2).min(inside.len())].iter().flatten() {
                        out[j] = false;
                        restored = true;
                    }
                    if !restored {
                        return Ok((self, places));
                    }
                }
            }
        }
    }
}

impl<'a, 's> Stations<'a, 's> {
    /// Start a table on a nonempty connected march through the breaks of a chunk.
    ///
    /// # Cost
    /// O(n log n) for n sections and O(n) storage.
    ///
    /// # Preconditions
    /// The solutions belong to `build` and follow a single branch.
    pub(super) fn new(build: &'a Build<'s>, marched: &[SectionSolution]) -> Self {
        assert!(!marched.is_empty(), "a station table needs a seed on the branch");
        let known = marched.iter().map(|s| (total_order_key(s.u), *s)).collect();
        Self { build, known }
    }

    /// Obtain one exact section, reusing an existing station at the same coordinate.
    ///
    /// # Preconditions
    /// `u` lies in this chunk's interval.
    ///
    /// # Errors
    /// The first rejection of an unsuccessful march.
    ///
    /// # Cost
    /// O(log n) table lookup plus the march for a new station.
    pub(super) fn exact(&mut self, u: f64) -> Result<SectionSolution, SectionRejection> {
        let key = total_order_key(u);
        if let Some(&s) = self.known.get(&key) {
            return Ok(s);
        }
        let nearest = nearest_solution(&self.known, u);
        let predicted = self.build.interpolated(&self.known, &nearest, u);
        let solution = self
            .build
            .march_trailed(&nearest, u, None, predicted)
            .map_err(super::system::Stopped::rejection)?;
        self.known.insert(key, solution);
        Ok(solution)
    }

    /// Fit through the breaks, halving spans that miss at their midpoint, then coarsen the fit the stations accept
    /// ([`Trial::coarsened`]): each merge is tested against all recorded sections. Only then are the profile's interval
    /// requirements checked, on every span of that fit; a span that fails is halved, and the next fit is checked once
    /// its stations accept it. No node is removed after the first check, so the repairs end. Return the fit, the
    /// largest measured section discrepancy and the checks in span order on that very fit. A failed trial contributes
    /// neither positions nor checks to a later fit.
    ///
    /// # Preconditions
    /// The breaks are increasing and span the march. `fixed` is the
    /// sorted subset required in every trial. `solve` interpolates
    /// exact node values and rates. `measure` gives the nonnegative errors of the stations of a trial in their order,
    /// up to the first that fails or all of them ([`one_by_one`] for a measurement made one station after the other).
    /// `check` tests the profile's additional requirements over the fitted intervals of a trial, all at once, and
    /// gives a result per interval in their order; the result of an interval does not depend on another
    /// ([`one_by_one`] for a check made one interval after the other).
    ///
    /// # Errors
    /// Propagates solve, march and measurement failures. A stalled refinement
    /// reports the failing span's discrepancy or its interval rejection.
    /// If the next grid exceeds the span limit or parameter resolution,
    /// retain the first rejection that required the refinement.
    ///
    /// # Cost
    /// O(n) storage for n spans, including n check results (no additional
    /// storage for `()`), besides the station cache and fit. One
    /// solve and n midpoint measurements per round, [`Trial::coarsened`] once, and the interval checks of every fit
    /// the stations accept after it.
    pub(super) fn fit<S, R>(
        &mut self,
        breaks: &[f64],
        fixed: &[f64],
        mut solve: impl FnMut(&[f64], &mut Self) -> Result<S, SectionRejection>,
        mut measure: impl FnMut(&S, &[SectionSolution]) -> Checks<Residual>,
        mut check: impl FnMut(&S, &[(f64, f64)]) -> Checks<R>,
    ) -> Result<(S, f64, Vec<R>), SectionRejection> {
        assert!(breaks.len() >= 2, "a longitudinal fit has at least one span");
        let mut requested = None;
        let mut places: Vec<_> = (0..breaks.len()).map(Place::start).collect();
        let mut progress = Progress::new(places.len() - 1);
        let mut coarsened = false;
        loop {
            let unresolved = |interval| {
                requested.unwrap_or(SectionRejection::Fit {
                    interval,
                    error: SolveError::NotConverged,
                    deviation: None,
                })
            };
            let n = places.len() - 1;
            if n > FIT_MAX_SPANS {
                return Err(unresolved((breaks[0], breaks[breaks.len() - 1])));
            }
            let ts: Vec<_> = places.iter().map(|p| p.t(breaks)).collect();
            if let Some(w) = ts.windows(2).find(|w| same_parameter(w[0], w[1])) {
                return Err(unresolved((w[0], w[1])));
            }
            let mut trial = Trial::new(solve(&ts, self)?, n);
            // The midpoints up to the first that has no solution are measured together; a failed measurement before
            // it comes first, as one after the other.
            let mut midpoints = Vec::with_capacity(n);
            let mut unsolved = None;
            for w in places.windows(2) {
                match self.exact(w[0].middle(w[1]).t(breaks)) {
                    Ok(s) => midpoints.push(s),
                    Err(error) => {
                        unsolved = Some(error);
                        break;
                    }
                }
            }
            for (i, residual) in measure(&trial.spline, &midpoints).into_iter().enumerate() {
                trial.record(i, residual?);
            }
            if let Some(error) = unsolved {
                return Err(error);
            }
            if !coarsened && trial.worst.iter().copied().all(within) {
                coarsened = true;
                (trial, places) = trial.coarsened(places, breaks, fixed, |kept| {
                    let mut trial = Trial::new(solve(kept, self)?, kept.len() - 1);
                    let known: Vec<SectionSolution> = self.known.values().copied().collect();
                    for (s, residual) in known.iter().zip(measure(&trial.spline, &known)) {
                        let at = kept.partition_point(|&t| {
                            compare_exact(t, s.u, "a stored station in the ordered table of knots") != Ordering::Greater
                        });
                        let span = at.saturating_sub(1).min(kept.len() - 2);
                        trial.record(span, residual?);
                    }
                    Ok(trial)
                })?;
                progress = Progress::new(places.len() - 1);
            }
            let ts: Vec<_> = places.iter().map(|p| p.t(breaks)).collect();
            let Some(Refinement { split, first }) = trial.assess(&ts, &mut check, &mut progress)? else {
                return Ok((trial.spline, trial.error, trial.checks));
            };
            requested = Some(first);
            places = Place::halved(&places, |i| split[i]);
            progress.halved(&split);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_candidate_passing_every_sample_can_supply_interval_checks() {
        let knots = [0.0, 1.0, 2.0];
        let mut trial = Trial::<_, ()>::new((), 2);
        trial.record(
            1,
            Residual {
                section: 2.0 * FIT_ACCURACY,
                contacts: [0.0; 2],
            },
        );
        let mut calls = Vec::new();
        let mut check = one_by_one(|_: &(), span: (f64, f64)| {
            calls.push(span);
            Ok(())
        });
        let requested = trial
            .assess(&knots, &mut check, &mut Progress::new(2))
            .unwrap()
            .unwrap();
        assert_eq!(requested.split, [false, true]);
        assert_eq!(
            requested.first,
            SectionRejection::Fit {
                interval: (1.0, 2.0),
                error: SolveError::NotConverged,
                deviation: Some(2.0 * FIT_ACCURACY),
            }
        );
        assert!(trial.checks.is_empty());
        let mut accepted = Trial::new((), 2);
        assert!(
            accepted
                .assess(&knots, &mut check, &mut Progress::new(2))
                .unwrap()
                .is_none()
        );
        drop(check);
        assert_eq!(calls, [(0.0, 1.0), (1.0, 2.0)]);
        assert_eq!(accepted.checks.len(), 2);
    }

    /// A trial of spans that deviate from the exact sections by `deviations`, each at its middle.
    fn deviating(deviations: &[f64]) -> Trial<(), ()> {
        let mut trial = Trial::new((), deviations.len());
        for (i, &section) in deviations.iter().enumerate() {
            let contacts = [0.0; 2];
            trial.record(i, Residual { section, contacts });
        }
        trial
    }

    #[test]
    fn a_span_the_checks_turn_down_twice_is_given_up_once_its_deviation_is_negligible() {
        // The place passes no check, whatever the fit, and is no knot of any round.
        const PLACE: f64 = 1.4;
        const NEGLIGIBLE: f64 = FIT_ACCURACY / (2.0 * MERGED_GROWTH);
        let mut check = one_by_one(|_: &(), (a, b): (f64, f64)| {
            if a < PLACE && PLACE < b {
                Err(SectionRejection::Solve {
                    at: PLACE,
                    error: SolveError::NotConverged,
                })
            } else {
                Ok(())
            }
        });
        let mut knots = vec![0.0, 1.0, 2.0];
        let mut progress = Progress::new(2);
        // A deviation that counts against the budget can be what the checks turn down, however often. With a negligible
        // one the span is halved once more.
        for deviation in [0.5, 0.25, 0.125]
            .map(|part| part * FIT_ACCURACY)
            .into_iter()
            .chain([NEGLIGIBLE])
        {
            let outcome = deviating(&vec![deviation; knots.len() - 1]).assess(&knots, &mut check, &mut progress);
            let split = outcome.unwrap().expect("the place is turned down").split;
            progress.halved(&split);
            let around = split.iter().position(|&halved| halved).unwrap();
            assert_eq!(split.iter().filter(|&&halved| halved).count(), 1);
            knots.insert(around + 1, f64::midpoint(knots[around], knots[around + 1]));
        }
        let last = deviating(&vec![NEGLIGIBLE / 2.0; knots.len() - 1]).assess(&knots, &mut check, &mut progress);
        assert!(matches!(last, Err(SectionRejection::Solve { at: PLACE, .. })));
    }

    #[test]
    fn a_refinement_keeps_the_first_unresolved_interval_in_guide_order() {
        let mut trial = Trial::<_, ()>::new((), 3);
        let mut check = one_by_one(|_: &(), (a, _): (f64, f64)| {
            Err(SectionRejection::Solve {
                at: a,
                error: SolveError::NotConverged,
            })
        });
        let requested = trial
            .assess(&[0.0, 1.0, 2.0, 3.0], &mut check, &mut Progress::new(3))
            .unwrap()
            .unwrap();
        assert_eq!(requested.split, [true; 3]);
        assert_eq!(
            requested.first,
            SectionRejection::Solve {
                at: 0.0,
                error: SolveError::NotConverged
            }
        );
    }

    /// The places of the nodes `ts`, each the start of its own interval between them as breaks.
    fn starts(ts: &[f64]) -> Vec<Place> {
        (0..ts.len()).map(Place::start).collect()
    }

    #[test]
    fn coarsening_preserves_the_joints_between_independent_fits() {
        let ts = vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
        let initial = Trial::<_, ()>::new(ts.clone(), ts.len() - 1);
        let (accepted, places) = initial
            .coarsened(starts(&ts), &ts, &[1.0, 4.0], |ts| {
                assert!(ts.contains(&1.0) && ts.contains(&4.0));
                Ok(Trial::new(ts.to_vec(), ts.len() - 1))
            })
            .unwrap();
        assert_eq!(accepted.spline, [0.0, 1.0, 4.0, 5.0]);
        assert_eq!(
            places.iter().map(|p| p.t(&ts)).collect::<Vec<_>>(),
            [0.0, 1.0, 4.0, 5.0]
        );
    }

    #[test]
    fn a_rejected_merge_retains_the_original_fit_without_another_solve() {
        let ts = [0.0, 1.0, 2.0];
        let initial = Trial::<_, ()>::new(0, 2);
        let (accepted, places) = initial
            .coarsened(starts(&ts), &ts, &[], |knots| {
                assert_eq!(knots, [0.0, 2.0]);
                let mut trial = Trial::new(1, 1);
                trial.record(
                    0,
                    Residual {
                        section: 0.0,
                        contacts: [0.0, 2.0 * FIT_ACCURACY],
                    },
                );
                Ok(trial)
            })
            .unwrap();
        assert_eq!(accepted.spline, 0);
        assert_eq!(places, starts(&ts));
    }

    /// A merge that the stations reject in one span keeps its nodes there and the merges far from it: the round is
    /// tried again without the rejected ones.
    #[test]
    fn a_merge_rejected_by_its_stations_restores_only_the_nodes_near_it() {
        let ts: Vec<f64> = (0..=8).map(f64::from).collect();
        let initial = Trial::<_, ()>::new(ts.clone(), ts.len() - 1);
        let mut trials = Vec::new();
        let (accepted, _) = initial
            .coarsened(starts(&ts), &ts, &[], |kept| {
                trials.push(kept.to_vec());
                let mut trial = Trial::new(kept.to_vec(), kept.len() - 1);
                for (span, w) in kept.windows(2).enumerate() {
                    // Every span longer than one misses beyond 6.
                    let error = if w[1] - w[0] > 1.0 && w[1] > 6.0 {
                        2.0 * FIT_ACCURACY
                    } else {
                        0.0
                    };
                    trial.record(
                        span,
                        Residual {
                            section: error,
                            contacts: [0.0; 2],
                        },
                    );
                }
                Ok(trial)
            })
            .unwrap();
        assert_eq!(trials[0], [0.0, 2.0, 4.0, 6.0, 8.0]);
        assert_eq!(trials[1], [0.0, 2.0, 4.0, 5.0, 6.0, 7.0, 8.0]);
        assert_eq!(accepted.spline, [0.0, 4.0, 5.0, 6.0, 7.0, 8.0]);
    }
}
